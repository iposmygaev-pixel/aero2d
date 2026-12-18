using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Этап 33: периодические границы, сетка решётки профилей, панельный метод решётки.</summary>
public class CascadeStage33Tests
{
    private readonly ITestOutputHelper _out;
    public CascadeStage33Tests(ITestOutputHelper output) => _out = output;

    private static Mesh2D Channel(int nx = 20, int ny = 10) =>
        StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(2, 1), nx, ny, 1, "inlet", "outlet", "bottom", "top", null);

    [Fact]
    public void PeriodicPair_RectangleBecomesInternalFaces()
    {
        var m0 = Channel();
        var m = m0.WithPeriodic(new[] { ("bottom", "top") });
        Assert.True(m.IsPeriodic);
        Assert.Equal(new[] { "inlet", "outlet" }, m.Zones.Select(z => z.Name));
        Assert.Equal(m0.InternalFaceCount + 20, m.InternalFaceCount);
        Assert.Equal(m0.FaceCount - 20, m.FaceCount);
        var pp = Assert.Single(m.Periodic);
        Assert.Equal(0, pp.Translation.X, 12); Assert.Equal(1, pp.Translation.Y, 12);
        Assert.Equal(20, pp.Faces.Length);
        Assert.True(m.MaxClosureError() < 1e-12);
        foreach (int f in pp.Faces)
        {
            Assert.True(m.IsPeriodicFace(f));
            var d = m.CenterDelta(f);
            Assert.Equal(0, d.X, 12); Assert.Equal(0.1, Math.Abs(d.Y), 12); // шаг ячейки по y, а не высота канала
            Assert.True(Vec2.Dot(d, m.FaceNormal[f]) > 0);
            int o = m.Owner[f], n = m.Neighbour[f];
            Assert.True(m.CellCenter[o].Y < 0.1 && m.CellCenter[n].Y > 0.9);
            Assert.Equal(m.FaceCenter[f].Y - (-1), m.FaceCenterFrom(f, n).Y, 12);
        }
        Assert.Contains(m.BoundaryZoneEdges(), z => z.Zone == "top" && z.Edges.Count == 20);
        // сетка с обычными гранями — без сдвигов
        Assert.False(m0.IsPeriodic); Assert.Null(m0.FaceShift);
        Assert.Same(m0, m0.WithPeriodic(Array.Empty<(string, string)>()));
        // деформация сохраняет пары
        var moved = m.WithNodes(m.Nodes.Select(p => p * 2).ToArray());
        Assert.True(moved.IsPeriodic);
        Assert.Equal(-2, moved.FaceShift![pp.Faces[0]].Y, 12);
    }

    [Fact]
    public void PeriodicPair_Errors()
    {
        var m = Channel();
        Assert.Contains("нет", Assert.Throws<ArgumentException>(() => m.WithPeriodic(new[] { ("bottom", "nope") })).Message);
        Assert.Contains("дважды", Assert.Throws<ArgumentException>(() => m.WithPeriodic(new[] { ("top", "top") })).Message);
        Assert.Contains("число граней", Assert.Throws<InvalidOperationException>(() => m.WithPeriodic(new[] { ("bottom", "inlet") })).Message);
        Assert.Contains("уже", Assert.Throws<ArgumentException>(() => m.WithPeriodic(new[] { ("bottom", "top"), ("top", "inlet") })).Message);
        Assert.Contains("уже содержит", Assert.Throws<InvalidOperationException>(() => m.WithPeriodic(new[] { ("bottom", "top") }).WithPeriodic(new[] { ("inlet", "outlet") })).Message);
        // одна ячейка по шагу: ячейка касается обеих сторон
        var thin = Channel(4, 1);
        Assert.Contains("двух ячеек", Assert.Throws<InvalidOperationException>(() => thin.WithPeriodic(new[] { ("bottom", "top") })).Message);
        // стороны не совпадают после сдвига (сгущение только у одной стенки)
        var skew = StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(2, 1), 6, 6, 1, "inlet", "outlet", "bottom", "top",
            x => x > 0.5 && x < 1.5 ? 0.05 * Math.Sin(Math.PI * (x - 0.5)) : 0);
        Assert.Contains("нет пары", Assert.Throws<InvalidOperationException>(() => skew.WithPeriodic(new[] { ("bottom", "top") })).Message);
        Assert.Equal(new[] { ("a", "b"), ("c", "d") }, MeshImportSettings.ParsePeriodic(" a:b ; c : d "));
        Assert.Empty(MeshImportSettings.ParsePeriodic(""));
        Assert.Throws<ArgumentException>(() => MeshImportSettings.ParsePeriodic("a-b"));
    }

    private static FlowSetup ObliqueSetup(SolverKind kind, double angle)
    {
        bool comp = kind == SolverKind.DensityBased;
        var s = new FlowSetup { Solver = kind, Viscous = ViscousModel.Inviscid };
        if (!comp) { s.Material.Density = 1; }
        var inl = new BoundaryCondition { Zone = "inlet", Type = BcType.VelocityInlet, Velocity = comp ? 100 : 1, FlowAngleDeg = angle };
        s.Boundaries.Add(inl);
        s.Boundaries.Add(new BoundaryCondition { Zone = "outlet", Type = BcType.PressureOutlet, Pressure = comp ? 101325 : 0 });
        s.ComputeReferenceFrom(inl);
        s.Controls.CflMax = 1e4; s.Controls.CflRamp = 1.3; s.Controls.FirstOrderIterations = 5;
        return s;
    }

    [Theory]
    [InlineData(SolverKind.PressureBasedIncompressible)]
    [InlineData(SolverKind.DensityBased)]
    public void ObliqueUniformFlow_CrossesPeriodicBoundary(SolverKind kind)
    {
        // наклонный поток в канале с периодическими стенками остаётся однородным: поперечная скорость проходит границу
        var m = Channel(24, 12).WithPeriodic(new[] { ("bottom", "top") });
        var setup = ObliqueSetup(kind, 30);
        var s = new FvSolver(m, setup);
        // начальное поле — поток вдоль оси: направление должно установиться через периодические грани
        double u0 = setup.Reference.Velocity;
        s.InitializeVelocity(x => new Vec2(u0, 0));
        s.Run(300);
        double t = Math.Tan(30 * Math.PI / 180), worst = 0;
        for (int c = 0; c < m.CellCount; c++)
        {
            var v = s.Velocity(c);
            worst = Math.Max(worst, Math.Abs(v.Y / v.X - t));
        }
        Assert.True(worst < 1e-6, $"отклонение направления {worst:G3}");
        // стенки вместо периодических границ поток бы развернули
        Assert.True(s.ResidualHistory[^1].Max() < 1e-6);
    }

    /// <summary>Профиль NACA 00tt с хордой 1, повёрнутый на угол установки λ (носок в начале координат).</summary>
    private static Polyline Blade(string code, double staggerDeg, int perSide = 200)
    {
        var b = new BodySpec { NacaCode = code, PointsPerSide = perSide, Chord = 1, AngleDeg = -staggerDeg };
        return b.Build();
    }

    /// <summary>
    /// Вихревая решётка плоских пластин (вихри в 1/4, контрольные точки в 3/4 панелей, ядро cth) — независимая
    /// эталонная модель: для пластины она сходится к точному решению Вейнига. Отношение Cl решётки к 2π·sin α_m.
    /// </summary>
    private static double FlatPlateCascadeK(double pitch, double staggerDeg, int n = 300)
    {
        double lam = staggerDeg * Math.PI / 180, am = lam + 5 * Math.PI / 180;
        var e = new System.Numerics.Complex(Math.Cos(lam), Math.Sin(lam));
        var nrm = new Vec2(-Math.Sin(lam), Math.Cos(lam));
        var zv = new System.Numerics.Complex[n]; var zc = new System.Numerics.Complex[n];
        for (int i = 0; i < n; i++)
        {
            double a = 0.5 * (1 - Math.Cos(Math.PI * i / n)), b = 0.5 * (1 - Math.Cos(Math.PI * (i + 1) / n));
            zv[i] = e * (a + 0.25 * (b - a)); zc[i] = e * (a + 0.75 * (b - a));
        }
        var A = new double[n, n]; var rhs = new double[n];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                var dz = zc[i] - zv[j];
                // ряд вихрей (против ч.с.) единичной циркуляции: u − iv = cth(π·dz/s)/(2is)
                var w = (CascadePanelMethod.CothMinusInverse(Math.PI * dz / pitch) + pitch / (Math.PI * dz)) / (new System.Numerics.Complex(0, 2 * pitch));
                A[i, j] = w.Real * nrm.X - w.Imaginary * nrm.Y;
            }
            rhs[i] = -(Math.Cos(am) * nrm.X + Math.Sin(am) * nrm.Y);
        }
        var g = SolveDense(A, rhs);
        return -2 * g.Sum() / (2 * Math.PI * Math.Sin(5 * Math.PI / 180));
    }

    private static double[] SolveDense(double[,] a0, double[] b0)
    {
        int n = b0.Length; var a = (double[,])a0.Clone(); var b = (double[])b0.Clone();
        for (int k = 0; k < n; k++)
        {
            int p = k; for (int i = k + 1; i < n; i++) if (Math.Abs(a[i, k]) > Math.Abs(a[p, k])) p = i;
            for (int j = 0; j < n; j++) (a[k, j], a[p, j]) = (a[p, j], a[k, j]); (b[k], b[p]) = (b[p], b[k]);
            for (int i = k + 1; i < n; i++) { double f = a[i, k] / a[k, k]; for (int j = k; j < n; j++) a[i, j] -= f * a[k, j]; b[i] -= f * b[k]; }
        }
        for (int i = n - 1; i >= 0; i--) { double s = b[i]; for (int j = i + 1; j < n; j++) s -= a[i, j] * b[j]; b[i] = s / a[i, i]; }
        return b;
    }

    [Fact]
    public void FlatPlateReference_MatchesWeinigClosedForms()
    {
        // Вейниг: λ = 0 — k = (2s/πc)·th(πc/2s); λ = 90° (пластины на одной прямой) — k = (2s/πc)·tg(πc/2s)
        foreach (double s in new[] { 0.5, 1.0, 2.0 })
            Assert.Equal(2 * s / Math.PI * Math.Tanh(Math.PI / (2 * s)), FlatPlateCascadeK(s, 0), 6);
        foreach (double s in new[] { 1.5, 2.0 })
            Assert.Equal(2 * s / Math.PI * Math.Tan(Math.PI / (2 * s)), FlatPlateCascadeK(s, 90), 6);
    }

    [Fact]
    public void PanelCascade_LargePitchIsIsolatedAirfoil()
    {
        var blade = Blade("0012", 0);
        var iso = new PanelMethod(blade, 200).Solve(new PanelSettings { AlphaDeg = 4, Reynolds = 0 });
        var r = new CascadePanelMethod(blade, 200, 200).SolveMean(4);
        double dcp = r.Surface.Zip(iso.Surface, (a, b) => Math.Abs(a.Cp - b.Cp)).Max();
        _out.WriteLine($"iso Cl {iso.Cl:F5}, cascade Cl {r.Cl:F5}, b2 {r.OutletAngleDeg:F4}, max |ΔCp| {dcp:G3}");
        // Cl одиночного профиля — интегрированием давления, решётки — по циркуляции (Жуковский): расхождение — дискретизация
        Assert.Equal(iso.Cl, r.Cl, 0.006 * iso.Cl);
        Assert.Equal(r.Surface.Count, iso.Surface.Count);
        Assert.True(dcp < 0.01, $"max |ΔCp| = {dcp}");
        // поворот потока на шаге 200 хорд: Γ/s ≈ 0.0012 рад
        Assert.InRange(r.DeflectionDeg, 0.05, 0.09);
    }

    [Theory]
    [InlineData(1.0, 0)]
    [InlineData(0.5, 0)]
    [InlineData(2.0, 0)]
    [InlineData(1.0, 30)]
    [InlineData(1.0, 45)]
    [InlineData(1.0, 60)]
    [InlineData(1.5, 70)]
    public void PanelCascade_ThinBlade_MatchesFlatPlateTheory(double pitch, double stagger)
    {
        // множитель Вейнига k: Cl решётки / Cl одиночного профиля при том же угле атаки среднего потока (5°).
        // Толщина в решётке заметно снижает k (стеснение канала): k экстраполируется к нулевой толщине по профилям 1 % и 2 %
        double K(string code)
        {
            var blade = Blade(code, stagger, 400);
            double cl = new CascadePanelMethod(blade, pitch, 300).SolveMean(stagger + 5).Cl;
            double iso = new CascadePanelMethod(blade, 1e4, 300).SolveMean(stagger + 5).Cl;
            return cl / iso;
        }
        double k1 = K("0001"), k2 = K("0002");
        double k0 = 2 * k1 - k2, kRef = FlatPlateCascadeK(pitch, stagger);
        _out.WriteLine($"s/c {pitch} λ {stagger}: k(1%) {k1:F5}, k(2%) {k2:F5}, k(0) {k0:F5}, Вейниг {kRef:F5}");
        Assert.Equal(kRef, k0, 0.003 * kRef);
    }

}

public class CascadeMeshScratch
{
    private readonly Xunit.Abstractions.ITestOutputHelper _out;
    public CascadeMeshScratch(Xunit.Abstractions.ITestOutputHelper o) => _out = o;
    [Theory]
    [InlineData("cascade")]
    [InlineData("cascade-euler")]
    public void Templates(string id)
    {
        var p = CaseTemplates.Find(id)!.Create();
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var m = p.PrepareMesh();
        _out.WriteLine($"mesh {m.CellCount} cells, {sw.ElapsedMilliseconds} ms, zones {string.Join(",", m.Zones.Select(z => z.Name))}");
        foreach (var b in p.Setup.Boundaries) _out.WriteLine($"{b.Zone}: {b.Type} V={b.Velocity} a={b.FlowAngleDeg} p={b.Pressure}");
        var s = new FvSolver(m, p.Setup);
        s.Initialize();
        PanelCase.InitializePotential(p, s);
        p.Solver = s;
        sw.Restart();
        bool conv = s.Run(p.IterationsToRun);
        _out.WriteLine($"run {sw.ElapsedMilliseconds} ms, it {s.Iteration}, conv {conv}, res {s.ResidualHistory[^1].Max():G3}");
        var r = p.CascadeReport()!;
        _out.WriteLine(r.ToText());
        var pr = PanelCase.RunCascade(p);
        var c = p.CascadePanelResult!;
        _out.WriteLine($"panel b2 {c.OutletAngleDeg:F3} defl {c.DeflectionDeg:F3} Cl {c.Cl:F4} ratio {c.VelocityRatio:F4} prise {c.PressureRise:F4}");
    }
}
