using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

/// <summary>Модульные проверки компонентов, которые раньше проверялись только в составе полного расчёта.</summary>
public class FluxSchemeUnitTests
{
    private static readonly CompressibleFlowModel Gas = new(new Material());

    private static double[][] States() => new[]
    {
        new[] { 1.2, 100.0, 5.0, 101325.0 },
        new[] { 0.9, 400.0, -30.0, 60000.0 },   // сверхзвук
        new[] { 1.0, 0.0, 0.0, 1e5 },
        new[] { 1.1, -50.0, 80.0, 90000.0 },
    };

    public static IEnumerable<object[]> Schemes() => new[]
    {
        new object[] { "roe" }, new object[] { "roe-lowmach" }, new object[] { "rusanov" }, new object[] { "ausm" }, new object[] { "hllc" },
    };

    private static IFluxScheme Make(string id) => id switch
    {
        "roe" => new RoeFlux(1.4), "roe-lowmach" => new RoeFlux(1.4, lowMach: true), "rusanov" => new RusanovFlux(),
        "ausm" => new AusmPlusUpFlux(1.4, 0.3), _ => new HllcFlux(1.4),
    };

    [Theory, MemberData(nameof(Schemes))]
    public void EqualStates_GivePhysicalFlux(string id)
    {
        var sch = Make(id);
        foreach (var q in States())
            foreach (var (nx, ny) in new[] { (1.0, 0.0), (0.0, 1.0), (0.6, -0.8) })
            {
                var f = new double[4]; var e = new double[4];
                sch.Flux(Gas, q, q, nx, ny, f);
                Gas.PhysicalFlux(q, nx, ny, e);
                for (int k = 0; k < 4; k++) Assert.True(Math.Abs(f[k] - e[k]) <= 1e-9 * (1 + Math.Abs(e[k])) + 1e-6, $"{id} k={k}: {f[k]} vs {e[k]}");
            }
    }

    [Theory, MemberData(nameof(Schemes))]
    public void Flux_IsConservative_UnderSwap(string id)
    {
        var sch = Make(id);
        var s = States();
        for (int i = 0; i < s.Length; i++)
            for (int j = 0; j < s.Length; j++)
            {
                var f1 = new double[4]; var f2 = new double[4];
                sch.Flux(Gas, s[i], s[j], 0.6, 0.8, f1);
                sch.Flux(Gas, s[j], s[i], -0.6, -0.8, f2);
                for (int k = 0; k < 4; k++) Assert.True(Math.Abs(f1[k] + f2[k]) <= 1e-7 * (1 + Math.Abs(f1[k])), $"{id} {i}-{j} k={k}");
            }
    }

    [Fact]
    public void IncompressibleSchemes_AreConsistent()
    {
        var setup = new FlowSetup { Solver = SolverKind.PressureBasedIncompressible };
        var bc = new BoundaryCondition { Zone = "in", Type = BcType.VelocityInlet, Velocity = 10 };
        var m = FlowModels.Create(setup, bc);
        Assert.False(m.IsCompressible);
        var q = new double[m.NFlow]; m.Freestream(bc, q);
        foreach (var kind in new[] { FluxScheme.Roe, FluxScheme.Rusanov })
        {
            var sch = m.CreateFluxScheme(kind);
            var f = new double[m.NFlow]; var e = new double[m.NFlow];
            sch.Flux(m, q, q, 0.8, 0.6, f); m.PhysicalFlux(q, 0.8, 0.6, e);
            for (int k = 0; k < m.NFlow; k++) Assert.Equal(e[k], f[k], 9);
        }
        var w = new double[m.NFlow]; var q2 = new double[m.NFlow];
        m.PrimToCons(q, w); m.ConsToPrim(w, q2);
        for (int k = 0; k < m.NFlow; k++) Assert.Equal(q[k], q2[k], 12);
        Assert.Equal(0, m.Mach(q));
    }

    [Fact]
    public void UnknownSolverKind_Throws() =>
        Assert.Throws<NotSupportedException>(() => FlowModels.Create(new FlowSetup { Solver = (SolverKind)99 }, new BoundaryCondition()));
}

public class BoundaryHandlerUnitTests
{
    private static (BoundaryContext Ctx, double[] Free) Context(BoundaryCondition free)
    {
        var flow = new CompressibleFlowModel(new Material());
        var ctx = new BoundaryContext(flow, null, viscous: false);
        return (ctx, ctx.Freestream(free));
    }

    [Fact]
    public void EveryRegisteredType_GivesAdmissibleState_FromFreestream()
    {
        var free = new BoundaryCondition { Zone = "ff", Type = BcType.PressureFarfield, Mach = 0.5, FlowAngleDeg = 3 };
        var (ctx, q) = Context(free);
        foreach (var t in Enum.GetValues<BcType>())
        {
            if (t == BcType.Interior)
            {
                // внутренняя грань не граница: обработчика нет
                Assert.Throws<NotSupportedException>(() => BoundaryHandlers.Create(new BoundaryCondition { Zone = "i", Type = t }, ctx));
                continue;
            }
            var bc = new BoundaryCondition { Zone = "z", Type = t, Mach = 0.5, Pressure = 101325, Temperature = 288.15, Velocity = 170, MassFlux = 150 };
            var h = BoundaryHandlers.Create(bc, ctx);
            Assert.Same(bc, h.Condition);
            var qb = new double[ctx.NVar];
            h.State(new Vec2(1, 0), q, qb);
            Assert.True(ctx.Flow.IsAdmissible(qb), t + ": " + string.Join(", ", qb));
            Assert.Equal(t == BcType.Wall, h.IsWall);
        }
    }

    [Fact]
    public void Symmetry_RemovesNormalVelocity_AndFarfield_KeepsFreestream()
    {
        var free = new BoundaryCondition { Zone = "ff", Type = BcType.PressureFarfield, Mach = 0.5, FlowAngleDeg = 3 };
        var (ctx, q) = Context(free);
        var sym = BoundaryHandlers.Create(new BoundaryCondition { Zone = "s", Type = BcType.Symmetry }, ctx);
        var qb = new double[4];
        sym.State(new Vec2(0, 1), q, qb);
        Assert.Equal(q[1], qb[1], 9); Assert.Equal(0, qb[2], 9); Assert.Equal(q[3], qb[3], 6);
        Assert.True(sym.Impermeable);
        var ff = BoundaryHandlers.Create(free, ctx);
        ff.State(new Vec2(-1, 0), q, qb);
        for (int k = 0; k < 4; k++) Assert.Equal(q[k], qb[k], 6);
    }

    [Fact]
    public void MassFlowVelocity_SolvesQuadratic()
    {
        double g = 150, p = 101325, t0 = 300, r = 287.05, gamma = 1.4;
        double v = MassFlowVelocity.Compressible(g, p, t0, r, gamma);
        double t = t0 - (gamma - 1) / (2 * gamma * r) * v * v;
        Assert.Equal(g, p / (r * t) * v, 6);
        var (dir, scale) = MassFlowVelocity.Direction(new BoundaryCondition { FlowAngleDeg = 0 }, new Vec2(-1, 0));
        Assert.Equal(1, dir.X, 9); Assert.Equal(1, scale, 9);
    }
}

public class GeometryUnitTests
{
    [Fact]
    public void Tridiag_SolvesSystem_AndCyclic()
    {
        int n = 6;
        var a = Enumerable.Repeat(1.0, n).ToArray(); var b = Enumerable.Repeat(4.0, n).ToArray(); var c = Enumerable.Repeat(1.0, n).ToArray();
        var x0 = Enumerable.Range(0, n).Select(i => i * 0.5 - 1).ToArray();
        var d = new double[n];
        for (int i = 0; i < n; i++) d[i] = b[i] * x0[i] + (i > 0 ? a[i] * x0[i - 1] : 0) + (i < n - 1 ? c[i] * x0[i + 1] : 0);
        var x = Tridiag.Solve(a, b, c, d);
        for (int i = 0; i < n; i++) Assert.Equal(x0[i], x[i], 10);
        for (int i = 0; i < n; i++) d[i] = b[i] * x0[i] + a[i] * x0[(i + n - 1) % n] + c[i] * x0[(i + 1) % n];
        x = Tridiag.SolveCyclic(a, b, c, d);
        for (int i = 0; i < n; i++) Assert.Equal(x0[i], x[i], 10);
    }

    [Fact]
    public void CubicSpline_PassesThroughNodes_AndIsLinearExact()
    {
        var t = new[] { 0.0, 0.5, 1.2, 2.0, 3.0 };
        var y = t.Select(v => 2 * v + 1).ToArray();
        var s = CubicSpline.Build(t, y, periodic: false);
        for (int i = 0; i < t.Length; i++) Assert.Equal(y[i], s.Eval(t[i]), 10);
        Assert.Equal(2 * 1.7 + 1, s.Eval(1.7), 9);
        var tp = Enumerable.Range(0, 9).Select(i => i * 2 * Math.PI / 8).ToArray();
        var sp = CubicSpline.Build(tp, tp.Select(Math.Sin).ToArray(), periodic: true);
        Assert.Equal(Math.Sin(1.0), sp.Eval(1.0), 2);
    }

    [Fact]
    public void Circumcenter_IsEquidistant()
    {
        var a = new Vec2(0, 0); var b = new Vec2(2, 0.3); var c = new Vec2(0.7, 1.9);
        var o = DelaunayMesher.Circumcenter(a, b, c);
        Assert.Equal((o - a).Length, (o - b).Length, 10);
        Assert.Equal((o - a).Length, (o - c).Length, 10);
        Assert.Equal(DelaunayMesher.Key(3, 7), DelaunayMesher.Key(7, 3));
    }

    [Fact]
    public void LayerHeights_SumAndGrow()
    {
        var h = LayerMarching.GeometricHeights(1e-3, 0.1, 10);
        Assert.Equal(10, h.Length);
        Assert.Equal(1e-3, h[0], 9);
        Assert.Equal(0.1, h.Sum(), 6);
        var g = LayerMarching.GrowthHeights(1e-3, 1.2, 5);
        Assert.Equal(1e-3 * 1.2, g[1], 12);
    }
}

public class MotionUnitTests
{
    [Fact]
    public void Rates_AreDerivativesOfPositions()
    {
        var m = new MotionSettings { Enabled = true, PitchAmplitudeDeg = 3, PitchMeanDeg = 1, Frequency = 4, PlungeAmplitude = 0.02 };
        const double h = 1e-6;
        foreach (var t in new[] { 0.0, 0.03, 0.11 })
        {
            Assert.Equal((m.Angle(t + h) - m.Angle(t - h)) / (2 * h), m.AngleRate(t), 5);
            Assert.Equal((m.Plunge(t + h) - m.Plunge(t - h)) / (2 * h), m.PlungeRate(t), 5);
        }
        var m2 = new MotionSettings { Frequency = MotionSettings.FrequencyFor(0.1, 1, 100) };
        Assert.Equal(0.1, m2.ReducedFrequency(1, 100), 9);
        Assert.Equal(0, m.ReducedFrequency(1, 0));
        var c = m.Clone(); c.Frequency = 9;
        Assert.Equal(4, m.Frequency);
    }

    [Fact]
    public void Frame_GridVelocity_IsRigidRotation()
    {
        var f = new MovingFrame(0.1, 2.0, new Vec2(0, 1), new Vec2(0.25, 0));
        var v = f.GridVelocity(new Vec2(1.25, 0));
        Assert.Equal(0, v.X, 12); Assert.Equal(1 + 2.0 * 1.0, v.Y, 12);
        var u = f.ToBody(new Vec2(1, 0));
        Assert.Equal(Math.Cos(0.1), u.X, 12); Assert.Equal(Math.Sin(0.1), u.Y, 12);
    }
}

public class ReportsAndPlotDataTests
{
    private static Project Solved()
    {
        var p = Cases.Structured("subsonic", 60, 16, 10);
        p.Solver = new FvSolver(p.Mesh!, p.Setup);
        p.Solver.Initialize(); p.Solver.Run(5);
        return p;
    }

    [Fact]
    public void ForceAndMeshReports_ContainValues()
    {
        var p = Solved();
        var f = p.Solver!.Forces();
        var r = Reports.Forces(f, p.Setup.Reference, 7);
        Assert.Contains("Cl  =", r); Assert.Contains("Итераций: 7", r);
        Assert.Contains("Проверка пройдена", Reports.MeshCheck(p.Mesh!));
        Assert.True(p.Mesh!.MaxClosureError() < 1e-10);
        var q = MeshQuality.Analyze(p.Mesh);
        var sum = Reports.MeshSummary(p.Mesh, q, 0.5);
        Assert.Contains($"ячеек {p.Mesh.CellCount}", sum); Assert.Contains("Зоны: ", sum);
        Assert.Null(Reports.Unsteady(p.Solver, p.Setup)); // нет истории по времени
    }

    [Fact]
    public void WallPlot_SplitsSurfaces_AndCsvHasHeader()
    {
        var p = Solved();
        var lines = PlotData.Wall(p, "wall", WallQuantity.Cp);
        Assert.Equal(new[] { "МКО, верх", "МКО, низ" }, lines.Select(l => l.Name));
        Assert.All(lines, l => Assert.True(l.Points.Zip(l.Points.Skip(1)).All(t => t.First.X <= t.Second.X)));
        Assert.All(lines.SelectMany(l => l.Points), pt => Assert.InRange(pt.X, -0.01, 1.01));
        foreach (var q in Enum.GetValues<WallQuantity>()) Assert.NotEmpty(PlotData.Wall(p, "wall", q));
        Assert.Empty(PlotData.Wall(p, "nosuch", WallQuantity.Cp));
        PanelCase.FromSetup(p);
        PanelCase.Run(p);
        Assert.Equal(4, PlotData.Wall(p, "wall", WallQuantity.Cp).Count);
        Assert.StartsWith("x;y;Cp;Cf\n", PlotData.WallCsv(p.Solver!, "wall"));
        Assert.Equal((0.0, 1.0), PlotData.WallScale(new Project { MeshKind = MeshKind.Channel }, "x"));
    }

    [Fact]
    public void PanelCase_TakesAngleAndMachFromSetup_AndReports()
    {
        var p = CaseTemplates.Find("subsonic")!.Create();
        Assert.True(PanelCase.FromSetup(p));
        var ff = p.Setup.Boundaries.First(b => b.Type == BcType.PressureFarfield);
        Assert.Equal(ff.FlowAngleDeg + p.Bodies[0].AngleDeg, p.Panel.AlphaDeg);
        Assert.Equal(ff.Mach, p.Panel.Mach);
        var r = PanelCase.Run(p);
        Assert.Same(r, p.PanelResult);
        var text = Reports.Panel(r, p.Panel);
        Assert.Contains("Cl =", text);
        p.Panel.Reynolds = 3e6;
        Assert.Contains("переход", Reports.Panel(PanelCase.Run(p), p.Panel));
        Assert.False(PanelCase.FromSetup(new Project().With(x => x.Bodies.Clear())));
        Assert.Throws<InvalidOperationException>(() => PanelCase.Run(new Project().With(x => x.Bodies.Clear())));
    }

    [Fact]
    public void PolarData_AllKinds()
    {
        var pts = new[] { new PolarPoint(0, 0.1, 0.01, -0.02, 0.005, 0.005, 10, true, "силы"), new PolarPoint(2, 0.3, 0.02, -0.03, 0.01, 0.01, 12, true, "силы") };
        Assert.Equal((2.0, 0.3), PlotData.Polar(pts, PolarPlot.ClAlpha)[1]);
        Assert.Equal((0.02, 0.3), PlotData.Polar(pts, PolarPlot.ClCd)[1]);
        Assert.Equal(15, PlotData.Polar(pts, PolarPlot.KAlpha)[1].Y, 9);
        Assert.Equal(-0.03, PlotData.Polar(pts, PolarPlot.CmAlpha)[1].Y);
        Assert.Equal(0.01, PlotData.Polar(pts, PolarPlot.CdAlpha)[0].Y);
        foreach (var k in Enum.GetValues<PolarPlot>()) Assert.False(string.IsNullOrEmpty(PlotData.PolarAxes(k).Y));
        Assert.Equal(Enum.GetValues<PolarPlot>().Length, PlotData.PolarPlotNames.Length);
    }

    [Fact]
    public void UnsteadyReport_HarmonicsForPitching_AndStrouhalOtherwise()
    {
        var p = Cases.Structured("pitching", 60, 16, 10);
        p.Setup.Unsteady.InnerIterations = 3;
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        s.RunUnsteady(12);
        var r = Reports.Unsteady(s, p.Setup)!;
        Assert.StartsWith("Движение тела", r); // меньше периода — гармоники не определены
        s.RunUnsteady(50);
        Assert.Contains("|dCl/dα|", Reports.Unsteady(s, p.Setup));
        var (cl, cm) = PlotData.Hysteresis(s);
        Assert.Equal(s.TimeHistory.Count, cl.Count); Assert.Equal(cl.Count, cm.Count);
        p.Setup.Motion.Enabled = false;
        Assert.StartsWith("Вторая половина записи", Reports.Unsteady(s, p.Setup));
    }

    /// <summary>Ошибка этапа 13: при одних вертикальных колебаниях (без качания) отчёт делил на нулевую амплитуду угла — |dCl/dα| = ∞.</summary>
    [Fact]
    public void UnsteadyReport_PlungeOnly_NoInfinity()
    {
        var p = Cases.Structured("pitching", 60, 16, 10);
        p.Setup.Unsteady.InnerIterations = 3;
        p.Setup.Motion.PitchAmplitudeDeg = 0; p.Setup.Motion.PlungeAmplitude = 0.02;
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        s.RunUnsteady(60);
        var r = Reports.Unsteady(s, p.Setup)!;
        Assert.Contains("вертикальные колебания", r);
        Assert.DoesNotContain("∞", r);
        Assert.DoesNotContain("dCl/dα", r);
        Assert.DoesNotContain("NaN", r);
    }
}

internal static class ProjectTestExtensions
{
    public static Project With(this Project p, Action<Project> a) { a(p); return p; }
}

/// <summary>Короткие прогоны всех схем по псевдовремени и моделей турбулентности на грубой сетке.</summary>
public class SolverComponentTests
{
    private static Project Coarse(string template)
    {
        var p = Cases.Structured(template, 60, 24, 10);
        return p;
    }

    public static IEnumerable<object[]> Schemes() => new[]
    {
        new object[] { TimeScheme.ImplicitGmres, true }, new object[] { TimeScheme.ImplicitGmres, false },
        new object[] { TimeScheme.ImplicitLuSgs, true }, new object[] { TimeScheme.ExplicitRungeKutta, true },
    };

    [Theory, MemberData(nameof(Schemes))]
    public void EveryPseudoTimeScheme_ReducesResidual(TimeScheme scheme, bool matrixFree)
    {
        var p = Coarse("subsonic");
        p.Setup.Controls.TimeScheme = scheme; p.Setup.Controls.MatrixFree = matrixFree;
        if (scheme == TimeScheme.ExplicitRungeKutta) { p.Setup.Controls.Cfl = 1; p.Setup.Controls.CflMax = 2; }
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        s.Run(30);
        Assert.Equal(30, s.Iteration);
        var r = s.ResidualHistory;
        Assert.True(r[^1].Max() < r[0].Max(), $"{scheme}: {r[0].Max():E2} → {r[^1].Max():E2}");
        Assert.All(s.W, v => Assert.True(double.IsFinite(v)));
        if (scheme == TimeScheme.ImplicitGmres) Assert.True(s.LastLinearIterations > 0);
    }

    [Theory]
    [InlineData(ViscousModel.SpalartAllmaras)]
    [InlineData(ViscousModel.KOmegaSst)]
    [InlineData(ViscousModel.Laminar)]
    public void ViscousModels_RunAndProduceEddyViscosity(ViscousModel model)
    {
        var p = Coarse("rans-sa");
        p.Setup.Viscous = model; p.Setup.Controls.CflMax = 20;
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        s.Run(15);
        Assert.All(s.W, v => Assert.True(double.IsFinite(v)));
        int nTurb = s.NVar - 4;
        Assert.Equal(model switch { ViscousModel.SpalartAllmaras => 1, ViscousModel.KOmegaSst => 2, _ => 0 }, nTurb);
        Assert.Equal(s.NVar, s.EquationNames.Length);
        if (nTurb > 0) Assert.Contains(s.MuT, m => m > 0);
        var f = s.Forces();
        Assert.True(f.CdViscous > 0);
        var wall = p.Mesh!.ZoneFaces(p.Mesh.FindZone("wall")!.Id).First();
        Assert.True(s.WallShear(wall).YPlus > 0);
        Assert.InRange(s.WallDistance.Min(), 0, 1e-3);
    }
}
