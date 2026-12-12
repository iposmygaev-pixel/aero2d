using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Этап 15: осесимметричная постановка, SA-neg и SA-RC, модель перехода γ–Re_θt.</summary>
public class Stage15PhysicsTests(ITestOutputHelper output)
{
    // ---------- осесимметричная постановка: сетка и постановка

    [Fact]
    public void AxisCut_OGrid_KeepsUpperHalfAndTagsAxis()
    {
        var p = CaseTemplates.Sphere();
        p.Structured.NormalLayers = 16; p.Structured.SurfacePoints = 32;
        var full = p.BuildPlanarMesh();
        var m = AxisCut.Cut(full);
        Assert.Equal(full.CellCount / 2, m.CellCount);
        Assert.All(Enumerable.Range(0, m.CellCount), c => Assert.True(m.CellCenter[c].Y > 0));
        var axis = m.FindZone(AxisCut.AxisZone)!;
        Assert.True(axis.FaceCount > 0);
        for (int f = m.InternalFaceCount; f < m.FaceCount; f++)
            if (m.FaceZoneId[f] == axis.Id) Assert.Equal(0, m.FaceCenter[f].Y, 12);
        // сетка уже в полуплоскости — без изменений
        Assert.Same(m, AxisCut.Cut(m));
    }

    [Fact]
    public void AxisCut_CellsAcrossAxis_Throw()
    {
        // один ряд ячеек от y = −1 до 2: центры выше оси, но ячейки её пересекают
        var m = StructuredGenerator.Rectangle(new Vec2(0, -1), new Vec2(1, 2), 2, 1);
        Assert.Throws<InvalidOperationException>(() => AxisCut.Cut(m));
    }

    [Fact]
    public void Axisymmetric_SetupRules()
    {
        var s = new FlowSetup { Axisymmetric = true };
        s.AutoAssign(new[] { "axis" });
        Assert.Equal(BcType.Symmetry, s.Bc("axis")!.Type);
        Assert.DoesNotContain(s.Validate(), e => e.Contains("Осесимметричная"));
        s.Solver = SolverKind.PressureBasedIncompressible;
        Assert.Contains(s.Validate(), e => e.Contains("Осесимметричная"));
        s.Solver = SolverKind.DensityBased; s.Motion.Enabled = true;
        Assert.Contains(s.Validate(), e => e.Contains("осесимметричной"));
    }

    [Fact]
    public void Axisymmetric_ProjectMeshAndReference()
    {
        var p = CaseTemplates.Sphere();
        p.Structured.NormalLayers = 16; p.Structured.SurfacePoints = 32;
        p.PrepareMesh();
        Assert.Contains(p.Mesh!.Zones, z => z.Name == AxisCut.AxisZone);
        Assert.Equal(Math.PI * 0.25, p.Setup.Reference.Area, 3);
        var pipe = CaseTemplates.Pipe();
        pipe.PrepareMesh();
        Assert.Contains(pipe.Mesh!.Zones, z => z.Name == AxisCut.AxisZone);
        Assert.DoesNotContain(pipe.Mesh.Zones, z => z.Name == "bottom-wall");
    }

    /// <summary>Объёмы и площади граней взвешены радиусом; несколько итераций трубы дают конечное решение.</summary>
    [Fact]
    public void Axisymmetric_Pipe_ShortRun_WeightsByRadius()
    {
        var p = CaseTemplates.Pipe();
        p.Channel.Nx = 20; p.Channel.Ny = 8;
        p.PrepareMesh();
        var fv = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(fv.Axisymmetric);
        var m = p.Mesh!;
        for (int c = 0; c < m.CellCount; c += 7) Assert.Equal(m.CellArea[c] * m.CellCenter[c].Y, fv.CellVolume[c], 12);
        fv.Run(20);
        Assert.All(fv.ResidualHistory[^1], r => Assert.True(double.IsFinite(r)));
        // расход через вход — на полный оборот: ρUπR²
        double rho = 101325 / (287.0 * 300);
        Assert.InRange(-fv.ZoneMassFlow("inlet"), 0.9 * rho * 10 * Math.PI * 0.25, 1.1 * rho * 10 * Math.PI * 0.25);
    }

    /// <summary>Течение Пуазейля в трубе: скорость на оси 2U, параболический профиль.</summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void Axisymmetric_Pipe_Poiseuille()
    {
        var p = CaseTemplates.Pipe();
        p.PrepareMesh();
        var fv = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(fv.Run(p.IterationsToRun), "Расчёт трубы не сошёлся");
        var m = p.Mesh!;
        double err = 0, ucl = 0, ymin = 1;
        for (int c = 0; c < m.CellCount; c++)
        {
            var cc = m.CellCenter[c];
            if (Math.Abs(cc.X - 8) > 0.07) continue;
            double u = fv.Q[c * fv.NVar + 1];
            err = Math.Max(err, Math.Abs(u - 20 * (1 - cc.Y * cc.Y / 0.25)));
            if (cc.Y < ymin) { ymin = cc.Y; ucl = u; }
        }
        output.WriteLine($"итераций {fv.Iteration}, u на оси {ucl:F3} (2U = 20), макс. отклонение {err / 20:P2}");
        Assert.InRange(ucl, 19.6, 20.2);
        Assert.True(err / 20 < 0.02);
    }

    /// <summary>Невязкое обтекание шара: Cp у носка 1, минимум −1.25 (потенциальное течение), сопротивление ≈ 0.</summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void Axisymmetric_Sphere_Inviscid_PotentialFlow()
    {
        var p = CaseTemplates.Sphere();
        p.Structured.FirstCellHeight = 0.01;
        p.Setup.Viscous = ViscousModel.Inviscid;
        foreach (var b in p.Setup.Boundaries) b.SlipWall = true;
        p.PrepareMesh();
        var fv = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(fv.Run(800), "Расчёт шара не сошёлся");
        p.Solver = fv;
        var cp = PlotData.Wall(p, "wall", WallQuantity.Cp).SelectMany(l => l.Points).ToList();
        double cd = fv.Forces().Cd;
        output.WriteLine($"итераций {fv.Iteration}, Cd = {cd:F4}, Cp от {cp.Min(q => q.Y):F3} до {cp.Max(q => q.Y):F3}");
        Assert.InRange(cp.Min(q => q.Y), -1.32, -1.15);
        Assert.InRange(cp.Max(q => q.Y), 0.97, 1.03);
        Assert.InRange(cd, -0.01, 0.01);
        Assert.Equal(0, fv.Forces().Cl, 6);
    }

    /// <summary>Шар, Re = 100: Cd ≈ 1.09 (Клифт, Грейс, Вебер).</summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void Axisymmetric_Sphere_Re100_Drag()
    {
        var p = CaseTemplates.Sphere();
        p.PrepareMesh();
        var fv = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(fv.Run(p.IterationsToRun), "Расчёт шара не сошёлся");
        double cd = fv.Forces().Cd;
        output.WriteLine($"итераций {fv.Iteration}, Cd = {cd:F4}");
        Assert.InRange(cd, 1.03, 1.15);
    }

    // ---------- SA-neg и SA-RC

    [Fact]
    public void SaVariants_CreatedFromSetup()
    {
        var s = new FlowSetup { Viscous = ViscousModel.SpalartAllmaras, SaNegative = true, SaRotationCurvature = true };
        var m = Assert.IsType<SpalartAllmarasModel>(TurbulenceModels.Create(s));
        Assert.True(m.Negative); Assert.True(m.RotationCurvature);
        Assert.False(m.IsPositive(0));
        Assert.True(new SpalartAllmarasModel().IsPositive(0));
        // отрицательная ν̃: ограничение приращения по модулю
        Assert.Equal(-0.5e-5 * 1.5, m.ClampIncrement(0, -1e-5, -1, 1e-6), 12);
    }

    [Fact]
    public void SaNeg_NegativeNut_DiffusionStaysPositive()
    {
        var m = new SpalartAllmarasModel { Negative = true };
        var flow = new CompressibleFlowModel(new Material());
        Span<double> fv = stackalloc double[1];
        // ν = 1e-5, ν̃ = −5e-6: коэффициент ν + ν̃·f_n > 0, поток идёт против градиента
        m.CompactDiffusionFlux(flow, 0, 1, 1, 1e-5, 0, new[] { -5e-6 }, new[] { -5e-6 + 1e-7 }, 0.1, fv);
        Assert.True(fv[0] > 0);
        var std = new SpalartAllmarasModel();
        std.CompactDiffusionFlux(flow, 0, 1, 1, 1e-5, 0, new[] { -5e-6 }, new[] { -5e-6 + 1e-7 }, 0.1, fv);
        Assert.Equal(1e-5 / SpalartAllmarasModel.Sigma * 1e-7 / 0.1, fv[0], 15);
    }

    /// <summary>SA-neg и SA-RC на коротком расчёте профиля: конечная невязка, f_r1 в [0, 1.25].</summary>
    [Fact]
    public void SaVariants_ShortRun()
    {
        foreach (var (neg, rc) in new[] { (true, false), (false, true) })
        {
            var p = CaseTemplates.Find("rans-sa")!.Create();
            p.Structured.SurfacePoints = 48; p.Structured.NormalLayers = 24; p.Structured.FirstCellHeight = 1e-4;
            p.Setup.SaNegative = neg; p.Setup.SaRotationCurvature = rc;
            p.PrepareMesh();
            var fv = new FvSolver(p.Mesh!, p.Setup);
            fv.Run(15);
            Assert.All(fv.ResidualHistory[^1], r => Assert.True(double.IsFinite(r)));
            if (rc)
            {
                var fr1 = ((SpalartAllmarasModel)fv.Turbulence!).Fr1;
                Assert.Equal(p.Mesh!.CellCount, fr1.Length);
                Assert.All(fr1, f => Assert.InRange(f, 0, 1.25));
                Assert.Contains(fr1, f => f != 1);
            }
        }
    }

    // ---------- модель перехода γ–Re_θt

    [Fact]
    public void Transition_Correlations()
    {
        // Tu = 1 %: 1173.51 − 589.428 + 0.2196
        Assert.Equal(584.3016, TransitionSstModel.ReThetaTEquilibrium(1, 0), 3);
        Assert.Equal(331.5 * Math.Pow(3 - 0.5658, -0.671), TransitionSstModel.ReThetaTEquilibrium(3, 0), 6);
        // благоприятный градиент давления затягивает переход, неблагоприятный — ускоряет
        Assert.True(TransitionSstModel.ReThetaTEquilibrium(1, 1e-7) > 584.3);
        Assert.True(TransitionSstModel.ReThetaTEquilibrium(1, -1e-7) < 584.3);
        Assert.True(TransitionSstModel.ReThetaTEquilibrium(100, 0) >= 20);
        // Re_θc < Re_θt и непрерывность на стыках
        foreach (double r in new[] { 100.0, 500, 1000, 1870, 3000 }) Assert.True(TransitionSstModel.CriticalReynolds(r) < r);
        // у опубликованной корреляции на стыке скачок около 1.2
        Assert.InRange(Math.Abs(TransitionSstModel.CriticalReynolds(1870 - 1e-9) - TransitionSstModel.CriticalReynolds(1870 + 1e-9)), 0, 2);
        Assert.Equal(TransitionSstModel.LengthFunction(1199.999), TransitionSstModel.LengthFunction(1200), 2);
        Assert.Equal(TransitionSstModel.LengthFunction(595.999), TransitionSstModel.LengthFunction(596), 2);
    }

    [Fact]
    public void Transition_SetupAndFreestream()
    {
        var s = new FlowSetup { Viscous = ViscousModel.TransitionSst };
        Assert.True(s.IsTurbulent && s.IsSst);
        var m = Assert.IsType<TransitionSstModel>(TurbulenceModels.Create(s));
        Assert.Equal(4, m.NEq);
        Span<double> qt = stackalloc double[4];
        m.Freestream(new BoundaryCondition { TurbIntensity = 1, TurbViscosityRatio = 10 }, 1.5e-5, 50, qt);
        Assert.Equal(1.5 * 0.25, qt[0], 12);
        Assert.Equal(1, qt[2]);
        Assert.Equal(584.3016, qt[3], 3);
        // на стенке γ и Re_θt не задаются (нулевой поток)
        qt[2] = 0.3; qt[3] = 400;
        m.WallValue(qt, 1.5e-5, 1e-5);
        Assert.Equal(0, qt[0]); Assert.Equal(0.3, qt[2]); Assert.Equal(400, qt[3]);
    }

    /// <summary>Короткий расчёт пластины: поля γ и Re_θt доступны, перемежаемость в пограничном слое у кромки меньше 1.</summary>
    [Fact]
    public void Transition_Plate_ShortRun()
    {
        var p = CaseTemplates.FlatPlate(nx: 30);
        p.Channel.Ny = 30; p.Channel.WallGrowth = 1.2;
        p.PrepareMesh();
        var fv = new FvSolver(p.Mesh!, p.Setup);
        fv.Run(30);
        Assert.All(fv.ResidualHistory[^1], r => Assert.True(double.IsFinite(r)));
        Assert.True(Fields.Available(fv, FieldKind.Intermittency));
        Assert.True(Fields.Available(fv, FieldKind.TransitionReynolds));
        var g = Fields.CellValues(p.Mesh!, fv, FieldKind.Intermittency);
        Assert.All(g, v => Assert.InRange(v, -1e-9, 1.5));
        var re = Fields.CellValues(p.Mesh!, fv, FieldKind.TransitionReynolds);
        Assert.All(re, v => Assert.True(v > 0));
        var tm = (TransitionSstModel)fv.Turbulence!;
        Assert.InRange(tm.EffectiveIntermittency(0), 0, 2);
        var pipe = CaseTemplates.Pipe();
        Assert.False(Fields.Available(new FvSolver(pipe.PrepareMesh(), pipe.Setup), FieldKind.Intermittency));
    }

    /// <summary>
    /// Пластина T3A (Tu = 3.3 %): Cf у кромки — ламинарный (Блазиус), за переходом — турбулентный; минимум Cf между
    /// Re_x = 4·10⁴ и 1.5·10⁵. Без модели перехода (SST) пограничный слой турбулентный почти с кромки.
    /// </summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void Transition_T3A_SkinFriction()
    {
        var p = CaseTemplates.FlatPlate(nx: 100);
        p.PrepareMesh();
        var fv = new FvSolver(p.Mesh!, p.Setup);
        fv.Run(1200);
        p.Solver = fv;
        var cf = PlotData.Wall(p, "bottom-wall", WallQuantity.Cf).SelectMany(l => l.Points).OrderBy(q => q.X).ToList();
        double At(double rex) => cf.MinBy(q => Math.Abs(q.X * 6e5 - rex)).Y;
        var min = cf.Where(q => q.X > 0.03 && q.X < 0.6).MinBy(q => q.Y);
        output.WriteLine($"итераций {fv.Iteration}; Cf(3e4) = {At(3e4):F5} (Блазиус {0.664 / Math.Sqrt(3e4):F5}), " +
                         $"минимум при Re_x = {min.X * 6e5:F0}, Cf(4e5) = {At(4e5):F5} (турб. {0.0576 * Math.Pow(4e5, -0.2):F5})");
        Assert.InRange(At(3e4) / (0.664 / Math.Sqrt(3e4)), 0.9, 1.45);
        Assert.InRange(min.X * 6e5, 4e4, 1.5e5);
        Assert.InRange(At(4e5) / (0.0576 * Math.Pow(4e5, -0.2)), 0.9, 1.15);
    }
}
