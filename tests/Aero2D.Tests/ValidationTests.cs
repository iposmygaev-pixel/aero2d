using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Длительный тест: выполняется, только если задана переменная окружения A2D_SLOW_TESTS=1.</summary>
public sealed class SlowFactAttribute : FactAttribute
{
    public SlowFactAttribute()
    {
        if (Environment.GetEnvironmentVariable("A2D_SLOW_TESTS") != "1")
            Skip = "Длительный тест: задайте A2D_SLOW_TESTS=1";
    }
}

/// <summary>
/// Валидация по опубликованным данным. Допуски соответствуют разбросу эталонных данных
/// и разрешению сеток умеренного размера.
/// </summary>
public class ValidationTests(ITestOutputHelper output)
{
    /// <summary>
    /// Ламинарное обтекание цилиндра, Re = 40 (несжимаемый решатель).
    /// Эталон: Cd = 1.50–1.62, длина зоны возврата L/D = 2.13–2.35
    /// (Dennis &amp; Chang 1970; Fornberg 1980; Coutanceau &amp; Bouard 1977).
    /// </summary>
    [Fact]
    public void Cylinder_Re40_DragAndRecirculation()
    {
        var p = new Project { MeshKind = MeshKind.Hybrid };
        p.Bodies[0].Source = BodySource.Circle; p.Bodies[0].PointsPerSide = 60; p.Bodies[0].Chord = 1;
        p.Unstructured.SurfacePoints = 120; p.Unstructured.FarfieldRadius = 30; p.Unstructured.MaxCellSize = 2;
        p.Unstructured.LayerCount = 10; p.Unstructured.FirstLayerHeight = 0.005; p.Unstructured.LayerGrowth = 1.15;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        var s = p.Setup;
        s.Solver = SolverKind.PressureBasedIncompressible; s.Viscous = ViscousModel.Laminar;
        s.Material.Density = 1; s.Material.Viscosity = 1.0 / 40;
        foreach (var b in s.Boundaries) { b.Velocity = 1; b.FlowAngleDeg = 0; b.SlipWall = false; b.Pressure = 0; }
        p.UpdateReference();
        s.ConvergenceCriterion = 1e-6;
        var f = new FvSolver(p.Mesh, s);
        Assert.True(f.Run(400), "Расчёт не сошёлся");
        var fc = f.Forces();

        // Зона возврата: первая смена знака u на оси за цилиндром (задняя точка x = 1)
        var m = p.Mesh;
        double U(double x) => f.Velocity(Enumerable.Range(0, m.CellCount).MinBy(c => (m.CellCenter[c] - new Vec2(x, 0)).LengthSq)).X;
        double xr = double.NaN, prev = U(1.01);
        for (double x = 1.02; x < 6; x += 0.01)
        {
            double u = U(x);
            if (prev < 0 && u >= 0) { xr = x - 0.01 * u / (u - prev); break; }
            prev = u;
        }
        output.WriteLine($"Cd = {fc.Cd:F4} (давление {fc.CdPressure:F4}, трение {fc.CdViscous:F4}), L/D = {xr - 1:F3}, итераций {f.Iteration}");
        Assert.InRange(fc.Cd, 1.45, 1.65);
        Assert.InRange(xr - 1, 2.0, 2.45);
        Assert.InRange(Math.Abs(fc.Cl), 0, 0.01);
    }

    /// <summary>
    /// Трансзвуковое невязкое обтекание NACA 0012, M = 0.8, α = 1.25° (AGARD-AR-211).
    /// Эталон: Cl ≈ 0.35–0.36, Cd ≈ 0.022–0.023, скачок на верхней стороне x/c ≈ 0.62.
    /// Внешняя граница в 20 хордах без поправки на циркуляцию занижает Cl на ~5–8 %.
    /// </summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void Transonic_Naca0012_M08_ShockAndForces()
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        foreach (var b in p.Setup.Boundaries) { b.Mach = 0.8; b.FlowAngleDeg = 1.25; }
        p.UpdateReference();
        p.Setup.ConvergenceCriterion = 1e-6;
        var f = new FvSolver(p.Mesh, p.Setup);
        Assert.True(f.Run(400), "Расчёт не сошёлся");
        var fc = f.Forces();
        var upper = Fields.WallDistribution(f, "wall").Where(w => w.Y > 0).OrderBy(w => w.X).ToList();
        double xs = 0, best = 0;
        for (int i = 1; i < upper.Count; i++)
        {
            double d = (upper[i].Cp - upper[i - 1].Cp) / Math.Max(upper[i].X - upper[i - 1].X, 1e-9);
            if (d > best) { best = d; xs = 0.5 * (upper[i].X + upper[i - 1].X); }
        }
        output.WriteLine($"Cl = {fc.Cl:F4}, Cd = {fc.Cd:F4}, скачок x/c = {xs:F3}, итераций {f.Iteration}");
        Assert.InRange(fc.Cl, 0.31, 0.37);
        Assert.InRange(fc.Cd, 0.020, 0.025);
        Assert.InRange(xs, 0.57, 0.68);
    }

    /// <summary>
    /// Дозвуковое невязкое обтекание на треугольной сетке: второй порядок сходится до глубокой невязки
    /// (безматричный Ньютон–Крылов), а подъёмная сила согласуется с C-сеткой.
    /// </summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void Euler_TriangularMesh_ConvergesAndMatchesCGrid()
    {
        ForceCoefficients Solve(MeshKind kind, out int it)
        {
            var p = new Project { MeshKind = kind };
            p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
            p.Setup.ConvergenceCriterion = 1e-7;
            var f = new FvSolver(p.Mesh, p.Setup);
            Assert.True(f.Run(500), $"{kind}: расчёт не сошёлся");
            it = f.Iteration;
            return f.Forces();
        }
        var tri = Solve(MeshKind.Triangular, out int itTri);
        var cg = Solve(MeshKind.CGrid, out int itC);
        output.WriteLine($"треуг.: Cl = {tri.Cl:F4} Cd = {tri.Cd:F5} ({itTri} ит.);  C-сетка: Cl = {cg.Cl:F4} Cd = {cg.Cd:F5} ({itC} ит.)");
        Assert.InRange(tri.Cl / cg.Cl, 0.97, 1.03);
        Assert.InRange(tri.Cd, -0.002, 0.004);
    }

    /// <summary>В следе C-сетки высота первой ячейки растёт от задней кромки (удлинение ячеек ограничено).</summary>
    [Fact]
    public void CGrid_WakeCellsAreNotWallSpaced()
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Structured.FirstCellHeight = 2e-6;
        var m = p.BuildMesh();
        double maxAr = 0;
        for (int c = 0; c < m.CellCount; c++)
        {
            var cc = m.CellCenter[c];
            if (cc.X < 1.5 || Math.Abs(cc.Y) > 0.01) continue;
            var pts = m.Cells[c].Select(i => m.Nodes[i]).ToArray();
            double h = pts.Max(q => q.Y) - pts.Min(q => q.Y), w = pts.Max(q => q.X) - pts.Min(q => q.X);
            maxAr = Math.Max(maxAr, w / h);
        }
        output.WriteLine($"Максимальное удлинение ячеек следа на оси (x > 1.5): {maxAr:F0}");
        Assert.InRange(maxAr, 1, 1e4);
    }

    /// <summary>
    /// RANS Спаларта–Аллмараса, NACA 0012, M = 0.15, Re = 6·10⁶, α = 0° (NASA Turbulence Modeling Resource).
    /// Эталон CFL3D/FUN3D: Cd ≈ 0.0081. На C-сетке 160×48 допуск ±10 %.
    /// </summary>
    [SlowFact]
    public void Rans_SA_Naca0012_NasaTmr()
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Structured.FirstCellHeight = 4e-6;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        var s = p.Setup;
        s.Viscous = ViscousModel.SpalartAllmaras;
        double T = 300, M = 0.15, V = M * Math.Sqrt(s.Material.Gamma * s.Material.R * T);
        double rho = 6e6 * s.Material.Mu(T) / V;
        foreach (var b in s.Boundaries) { b.Mach = M; b.FlowAngleDeg = 0; b.Temperature = T; b.Pressure = rho * s.Material.R * T; b.SlipWall = false; }
        s.Controls.CflMax = 1000; // как в шаблоне rans-sa
        p.UpdateReference();
        var f = new FvSolver(p.Mesh, s);
        f.Run(900);
        var fc = f.Forces();
        output.WriteLine($"Cd = {fc.Cd:F5} (давление {fc.CdPressure:F5}, трение {fc.CdViscous:F5}), Cl = {fc.Cl:F5}, итераций {f.Iteration}, отклонено шагов {f.RejectedSteps}");
        Assert.InRange(fc.Cd, 0.0073, 0.0089);
        Assert.InRange(Math.Abs(fc.Cl), 0, 0.002);
    }
}
