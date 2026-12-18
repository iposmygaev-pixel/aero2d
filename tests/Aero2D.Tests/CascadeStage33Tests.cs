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

/// <summary>Этап 33: сетка межлопаточного канала и течение в решётке (МКО против панельного метода решётки).</summary>
public class CascadeFlowStage33Tests
{
    private readonly ITestOutputHelper _out;
    public CascadeFlowStage33Tests(ITestOutputHelper output) => _out = output;

    private static Project Template(string id = "cascade") => CaseTemplates.Find(id)!.Create();

    /// <summary>Площадь, ограниченная зоной стенки (по рёбрам сетки).</summary>
    private static double WallArea(Mesh2D m)
    {
        var z = m.FindZone("wall")!; double a = 0;
        foreach (int f in m.ZoneFaces(z.Id))
        {
            var p0 = m.Nodes[m.FaceN0[f]]; var p1 = m.Nodes[m.FaceN1[f]];
            a += 0.5 * (p0.X * p1.Y - p1.X * p0.Y);
        }
        return Math.Abs(a);
    }

    [Fact]
    public void CascadeMesh_PeriodicChannelGeometry()
    {
        var p = Template();
        var m = p.PrepareMesh();
        Assert.True(p.IsCascade);
        Assert.Equal(new[] { "inlet", "outlet", "wall" }, m.Zones.Select(z => z.Name).OrderBy(x => x, StringComparer.Ordinal));
        var pp = Assert.Single(m.Periodic);
        Assert.Equal(CascadeSpec.LowerZone, pp.ZoneA); Assert.Equal(CascadeSpec.UpperZone, pp.ZoneB);
        Assert.Equal(0, pp.Translation.X, 9); Assert.Equal(p.Cascade.Pitch, pp.Translation.Y, 9);
        Assert.True(pp.Faces.Length > 40, $"периодических граней {pp.Faces.Length}");
        // канал — полоса шириной s между входом и выходом без лопатки: периодические стороны — копии друг друга
        double x0 = m.Nodes.Min(n => n.X), x1 = m.Nodes.Max(n => n.X);
        double area = p.Cascade.Pitch * (x1 - x0) - WallArea(m);
        Assert.Equal(area, m.TotalArea, 1e-9 * area);
        Assert.True(m.MaxClosureError() < 1e-10);
        var q = MeshQuality.Analyze(m);
        Assert.Equal(0, q.NegativeCells);
        Assert.True(q.MinOrthogonalQuality > 0.3, q.ToString());
        // вход и выход — на заданных расстояниях (в хордах) от крайних точек лопатки
        var blade = p.Bodies[0].Build();
        var (le, te) = Parametric.ChordLine(blade);
        double c = Vec2.Dist(le, te);
        Assert.Equal(blade.Points.Min(q => q.X) - p.Cascade.InletDistance * c, x0, 1e-9);
        Assert.Equal(blade.Points.Max(q => q.X) + p.Cascade.OutletDistance * c, x1, 1e-9);
        // каждая периодическая грань соединяет ячейки по разные стороны канала, вектор между центрами — короткий
        foreach (int f in pp.Faces)
        {
            var d = m.CenterDelta(f);
            Assert.True(d.Length < 0.2, $"грань {f}: |d| = {d.Length}");
            Assert.True(Vec2.Dot(d, m.FaceNormal[f]) > 0);
        }
    }

    [Fact]
    public void CascadeMesh_HybridLayersAndWallDistanceWithImages()
    {
        var p = Template();
        p.MeshKind = MeshKind.Hybrid;
        p.Unstructured.LayerCount = 8; p.Unstructured.FirstLayerHeight = 2e-3;
        var m = p.PrepareMesh();
        Assert.True(m.IsPeriodic);
        Assert.True(MeshQuality.Analyze(m).Quads > 8 * 100);
        // расстояние до стенки учитывает соседние лопатки: перебор по копиям лопатки со сдвигом k·s
        p.Setup.Viscous = ViscousModel.SpalartAllmaras;
        var s = new FvSolver(m, p.Setup);
        var wall = m.FindZone("wall")!;
        var segs = m.ZoneFaces(wall.Id).Select(f => (m.Nodes[m.FaceN0[f]], m.Nodes[m.FaceN1[f]])).ToList();
        double worst = 0, maxD = 0;
        for (int cell = 0; cell < m.CellCount; cell += 7)
        {
            double best = double.MaxValue;
            for (int k = -2; k <= 2; k++)
                foreach (var (a, b) in segs)
                    best = Math.Min(best, SegmentDistance(m.CellCenter[cell], a + new Vec2(0, k * p.Cascade.Pitch), b + new Vec2(0, k * p.Cascade.Pitch)));
            worst = Math.Max(worst, Math.Abs(s.WallDistance[cell] - best));
            maxD = Math.Max(maxD, s.WallDistance[cell]);
        }
        Assert.True(worst < 1e-9, $"ошибка расстояния {worst}");
        // в канале шириной s никакая точка не дальше s/2·… от лопаток, кроме входа и выхода
        Assert.True(maxD < 1.6, $"max d = {maxD}");
    }

    private static double SegmentDistance(Vec2 p, Vec2 a, Vec2 b)
    {
        var ab = b - a; double t = Math.Clamp(Vec2.Dot(p - a, ab) / Math.Max(ab.LengthSq, 1e-300), 0, 1);
        return Vec2.Dist(p, a + ab * t);
    }

    [Fact]
    public void CascadeMesh_SaveLoadAndExportKeepPeriodicPairs()
    {
        var p = Template();
        var m = p.PrepareMesh();
        int nper = m.Periodic[0].Faces.Length;
        var dir = Path.Combine(Path.GetTempPath(), "a2d-s33-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        try
        {
            var file = Path.Combine(dir, "cascade.a2d");
            CaseIO.Save(file, p);
            var q = CaseIO.Load(file);
            Assert.True(q.Cascade.Enabled);
            Assert.Equal(p.Cascade.Pitch, q.Cascade.Pitch);
            Assert.NotNull(q.Mesh);
            Assert.True(q.Mesh!.IsPeriodic);
            Assert.Equal(nper, q.Mesh.Periodic[0].Faces.Length);
            Assert.Equal(m.CellCount, q.Mesh.CellCount);
            Assert.Equal(m.InternalFaceCount, q.Mesh.InternalFaceCount);
            Assert.Equal(m.TotalArea, q.Mesh.TotalArea, 1e-9);

            // SU2 и Gmsh: периодические стороны пишутся обычными зонами, при импорте снова сшиваются
            foreach (var (name, write, fmt) in new (string, Action<string, Mesh2D>, MeshFileFormat)[]
                     { ("c.su2", MeshImport.WriteSu2, MeshFileFormat.Su2), ("c.msh", MeshImport.WriteGmsh, MeshFileFormat.Gmsh) })
            {
                var path = Path.Combine(dir, name);
                write(path, m);
                var text = File.ReadAllText(path);
                Assert.Contains(CascadeSpec.LowerZone, text, StringComparison.Ordinal);
                Assert.Contains(CascadeSpec.UpperZone, text, StringComparison.Ordinal);
                var plain = MeshImport.Load(new MeshImportSettings { Path = path, Format = fmt });
                Assert.False(plain.IsPeriodic);
                Assert.Equal(5, plain.Zones.Count);
                var r = new Project { MeshKind = MeshKind.Imported };
                r.Import.Path = path; r.Import.Format = fmt;
                r.Import.Periodic = $"{CascadeSpec.LowerZone}:{CascadeSpec.UpperZone}";
                var mi = r.PrepareMesh();
                Assert.True(mi.IsPeriodic, name);
                Assert.Equal(nper, mi.Periodic[0].Faces.Length);
                Assert.Equal(m.InternalFaceCount, mi.InternalFaceCount);
                Assert.Equal(p.Cascade.Pitch, mi.Periodic[0].Translation.Y, 9);
            }
        }
        finally { Directory.Delete(dir, true); }
    }

    [Fact]
    public void EnableCascade_SetsInletOutletFromFreestream()
    {
        var p = new Project();
        Assert.Equal(MeshKind.CGrid, p.MeshKind);
        p.EnableCascade(true);
        Assert.True(p.IsCascade);
        Assert.Equal(MeshKind.Triangular, p.MeshKind);
        var ff = p.Setup.Boundaries.First(b => b.Type == BcType.PressureFarfield);
        var inl = p.Setup.Bc(CascadeSpec.InletZone)!; var outl = p.Setup.Bc(CascadeSpec.OutletZone)!;
        Assert.Equal(BcType.VelocityInlet, inl.Type);
        Assert.Equal(ff.FlowAngleDeg, inl.FlowAngleDeg);
        Assert.Equal(ff.Mach * Math.Sqrt(p.Setup.Material.Gamma * p.Setup.Material.R * ff.Temperature), inl.Velocity, 1e-9);
        Assert.Equal(BcType.PressureOutlet, outl.Type);
        Assert.Equal(ff.Pressure, outl.Pressure);
        // уже настроенный вход не меняется; выключение сохраняет условия
        inl.Velocity = 50; inl.FlowAngleDeg = 33;
        p.EnableCascade(false); Assert.False(p.IsCascade);
        p.EnableCascade(true);
        Assert.Equal(50, p.Setup.Bc(CascadeSpec.InletZone)!.Velocity);
        p.PrepareMesh();
        Assert.Equal(50, p.Setup.Reference.Velocity, 1e-12);
        Assert.Equal(33, PanelCase.CascadeInletAngle(p));
    }

    [Fact]
    public void Cascade_UnsupportedCombinationsAreRefused()
    {
        var p = Template();
        p.MeshKind = MeshKind.CGrid; p.Cascade.Enabled = true;
        Assert.False(p.IsCascade);
        Assert.Contains("треугольной или гибридной", Assert.Throws<InvalidOperationException>(() => p.BuildMesh()).Message);
        p.MeshKind = MeshKind.Triangular; p.Setup.Axisymmetric = true;
        Assert.Contains("осесимметричной", Assert.Throws<InvalidOperationException>(() => p.BuildMesh()).Message);
        p.Setup.Axisymmetric = false;
        p.Cascade.Pitch = 0.05;
        Assert.Contains("пересекаются", Assert.Throws<InvalidOperationException>(() => p.BuildMesh()).Message);
        p.Cascade.Pitch = 1;
        p.PrepareMesh();
        Assert.Contains("периодическими", Assert.Throws<InvalidOperationException>(() => Adaptation.Adapt(p)).Message);
        // движение тела
        p.Setup.Solver = SolverKind.DensityBased;
        foreach (var b in p.Setup.Boundaries) { b.Velocity = 100; b.Pressure = 101325; }
        p.UpdateReference();
        p.Setup.Unsteady.Enabled = true; p.Setup.Unsteady.TimeStep = 1e-4;
        p.Setup.Motion.Enabled = true; p.Setup.Motion.Frequency = 10;
        Assert.Contains("решётке", Assert.Throws<NotSupportedException>(() => new FvSolver(p.Mesh!, p.Setup)).Message);
    }

    /// <summary>Шаблон решётки, сошедшийся расчёт (несжимаемый) — общий для нескольких проверок.</summary>
    private static readonly Lazy<(Project P, FvSolver S, int Iterations, double Seconds)> Incompressible = new(() =>
    {
        var p = Template();
        var m = p.PrepareMesh();
        var s = new FvSolver(m, p.Setup);
        s.Initialize();
        PanelCase.InitializePotential(p, s);
        p.Solver = s;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        Assert.True(s.Run(p.IterationsToRun));
        return (p, s, s.Iteration, sw.Elapsed.TotalSeconds);
    });

    [Fact]
    public void IncompressibleCascade_MatchesPanelMethod()
    {
        var (p, s, it, sec) = Incompressible.Value;
        var r = p.CascadeReport()!;
        PanelCase.Run(p);
        var c = p.CascadePanelResult!;
        _out.WriteLine($"{it} итераций, {sec:F1} с; МКО: β₂ {r.Outlet.AngleDeg:F3}, Δβ {r.DeflectionDeg:F3}, W₂/W₁ {r.VelocityRatio:F4}, " +
                       $"Δp {r.PressureRise:F4}, Cl {r.Cl:F4}, ω {r.LossCoefficient:G3}; панели: β₂ {c.OutletAngleDeg:F3}, Δβ {c.DeflectionDeg:F3}, " +
                       $"W₂/W₁ {c.VelocityRatio:F4}, Δp {c.PressureRise:F4}, Cl {c.Cl:F4}");
        Assert.Equal(40, r.Inlet.AngleDeg, 1e-3);
        Assert.Equal(c.OutletAngleDeg, r.Outlet.AngleDeg, 0.1);
        Assert.Equal(c.VelocityRatio, r.VelocityRatio, 0.002);
        Assert.Equal(c.PressureRise, r.PressureRise, 0.003);
        Assert.Equal(c.Cl, r.Cl, 0.02 * c.Cl);
        Assert.True(Math.Abs(r.MassImbalance) < 1e-6, $"небаланс {r.MassImbalance}");
        Assert.InRange(r.LossCoefficient, -1e-3, 2e-3);
        Assert.InRange(r.Cd, -2e-3, 2e-3);
        // баланс импульса в канале: сила на лопатку = −Σ(ṁ·v + p·n·A) по входу и выходу (периодические стороны сокращаются)
        var m = s.Mesh; var fMom = new Vec2(0, 0);
        foreach (var zn in new[] { "inlet", "outlet" })
            foreach (int f in m.ZoneFaces(m.FindZone(zn)!.Id))
            {
                int o = m.Owner[f];
                fMom -= s.Velocity(o) * s.FaceMassFlow(f) + m.FaceNormal[f] * s.Pressure(o); // нормаль — с длиной грани
            }
        var em = r.MeanVelocity / r.MeanVelocity.Length;
        double clMom = (-fMom.X * em.Y + fMom.Y * em.X) / (0.5 * r.Inlet.Density * r.MeanVelocity.LengthSq * r.Chord);
        _out.WriteLine($"сила: по давлению на стенке ({r.Force.X:F3}, {r.Force.Y:F3}), по импульсу ({fMom.X:F3}, {fMom.Y:F3}), Cl по импульсу {clMom:F4}");
        // давление на стенке берётся из пристенных ячеек (первый порядок) — сила по нему на ~1 % меньше
        Assert.True(Vec2.Dist(r.Force, fMom) < 0.02 * r.Force.Length, "баланс импульса");
        Assert.Equal(c.Cl, clMom, 0.005 * c.Cl);
        // распределение давления: Cp МКО (от давления за решёткой) переводится к давлению перед решёткой
        double shift = r.PressureRise * r.Inlet.Velocity.LengthSq / p.Setup.Reference.Velocity / p.Setup.Reference.Velocity;
        var wall = Aero2D.Core.Post.Fields.WallDistribution(s, "wall");
        var (le, te) = Parametric.ChordLine(p.Bodies[0].Build());
        var e = (te - le) / Vec2.Dist(le, te);
        double sum = 0; int n = 0;
        foreach (var (x, y, cp, _) in wall)
        {
            var pt = new Vec2(x, y);
            double xc = Vec2.Dot(pt - le, e);
            if (xc < 0.05 || xc > 0.9) continue;
            var nearest = c.Surface.MinBy(q => Vec2.Dist(new Vec2(q.X, q.Y), pt))!;
            sum += Math.Abs(cp + shift - nearest.Cp); n++;
        }
        _out.WriteLine($"средняя |ΔCp| = {sum / n:F4} по {n} точкам");
        Assert.True(sum / n < 0.02, $"средняя |ΔCp| = {sum / n}");
    }

    [Fact]
    public void PotentialInitialization_StartsNearPanelSolution()
    {
        var p = Template();
        var m = p.PrepareMesh();
        var s = new FvSolver(m, p.Setup);
        s.Initialize();
        PanelCase.InitializePotential(p, s);
        p.Solver = s;
        var cm = new CascadePanelMethod(p.Bodies[0].Build(), p.Cascade.Pitch, 200).Solve(40);
        // начальное поле уже повёрнуто решёткой: средний по сечению угол на выходе — как у панельного метода
        var oz = m.FindZone("outlet")!;
        double mu = 0, mv = 0;
        foreach (int f in m.ZoneFaces(oz.Id)) { var v = s.Velocity(m.Owner[f]); double w = v.X * m.FaceLength[f]; mu += w * v.X; mv += w * v.Y; }
        double b2 = Math.Atan2(mv, mu) * 180 / Math.PI;
        _out.WriteLine($"начальный угол на выходе {b2:F3}°, панельный метод {cm.OutletAngleDeg:F3}°");
        Assert.Equal(cm.OutletAngleDeg, b2, 0.3);
        // без инициализации поток на выходе не повёрнут
        var u = new FvSolver(m, p.Setup); u.Initialize();
        var v0 = u.Velocity(m.Owner[m.ZoneFaces(oz.Id).First()]);
        Assert.Equal(40, Math.Atan2(v0.Y, v0.X) * 180 / Math.PI, 1e-6);
    }

    [Fact]
    public void CompressibleCascade_CoarseMeshAgreesWithIncompressibleTrend()
    {
        // M₁ = 0.3, грубая сетка: поворот близок к несжимаемому, расход сохраняется, потери малы
        var p = Template("cascade-euler");
        p.Unstructured.SurfacePoints = 120; p.Unstructured.MaxCellSize = 0.1;
        var inl = p.Setup.Bc(CascadeSpec.InletZone)!;
        inl.Velocity = 0.3 * Math.Sqrt(p.Setup.Material.Gamma * p.Setup.Material.R * inl.Temperature);
        var m = p.PrepareMesh();
        var s = new FvSolver(m, p.Setup);
        s.Initialize();
        PanelCase.InitializePotential(p, s);
        p.Solver = s;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        bool conv = s.Run(400);
        var r = p.CascadeReport()!;
        var c = new CascadePanelMethod(p.Bodies[0].Build(), 1, 200).Solve(40);
        _out.WriteLine($"{s.Iteration} итераций, {sw.Elapsed.TotalSeconds:F1} с; β₂ {r.Outlet.AngleDeg:F3} (панели {c.OutletAngleDeg:F3}), " +
                       $"M₁ {r.Inlet.Mach:F3}, M₂ {r.Outlet.Mach:F3}, ω {r.LossCoefficient:G3}, небаланс {r.MassImbalance:G3}");
        Assert.True(conv);
        Assert.Equal(0.3, r.Inlet.Mach, 0.005);
        Assert.True(r.Outlet.Mach < r.Inlet.Mach);
        Assert.Equal(c.OutletAngleDeg, r.Outlet.AngleDeg, 0.6);
        Assert.True(Math.Abs(r.MassImbalance) < 1e-5);
        Assert.InRange(r.LossCoefficient, -2e-3, 0.01);
        Assert.Contains("M₁", r.ToText(), StringComparison.Ordinal);
    }

    [Fact]
    public void Batch_CascadeCommands()
    {
        var log = new List<string>();
        var b = new BatchRunner(log.Add) { LogEvery = 0 };
        b.RunScript(string.Join("\n",
            "template subsonic",
            "cascade",
            "cascade on",
            "set unstructured.surfacepoints 80", "set unstructured.maxcellsize 0.15",
            "cascade pitch 1.2 inlet 1.2 outlet 2",
            "panel",
            "mesh",
            "run 60",
            "cascade report",
            "cascade off"));
        string all = string.Join("\n", log);
        _out.WriteLine(all);
        Assert.Contains("Решётка выключена (cascade on — включить).", all);
        Assert.Contains("Решётка: шаг s = 1.2 м, вход за 1.2 хорды, выход за 2 хорды", all);
        Assert.Contains("Решётка, панельный метод (несжимаемый потенциальный поток), шаг s = 1.2 м", all);
        Assert.Contains("Угол потока на входе β₁ = 2.00°", all); // угол дальнего поля шаблона перенесён на вход
        Assert.Contains("Коэффициент потерь ω", all);
        Assert.False(b.Project.Cascade.Enabled);
        Assert.Null(b.Project.Mesh);
        var bad = new BatchRunner(log.Add) { LogEvery = 0 };
        Assert.ThrowsAny<Exception>(() => bad.RunScript("template subsonic\ncascade pitch -1"));
    }

    [Fact]
    public void PanelCase_CascadeFillsResultAndNotes()
    {
        var p = Template();
        var res = PanelCase.Run(p);
        var c = p.CascadePanelResult!;
        Assert.Equal(c.Cl, res.Cl);
        Assert.Equal(40, c.InletAngleDeg, 1e-12);
        Assert.InRange(c.DeflectionDeg, 10, 17);
        Assert.Contains("β₁", res.Notes, StringComparison.Ordinal);
        Assert.NotEmpty(res.Surface);
        // поворот растёт с густотой
        p.Cascade.Pitch = 0.7;
        PanelCase.Run(p);
        Assert.True(p.CascadePanelResult!.DeflectionDeg > c.DeflectionDeg);
    }
}
