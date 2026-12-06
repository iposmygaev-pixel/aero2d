using Aero2D.Core.Case;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Схемы AUSM+-up и HLLC: согласованность потока и трансзвуковая валидация.</summary>
public class FluxTests(ITestOutputHelper output)
{
    [Theory]
    [InlineData(FluxScheme.AusmPlusUp)]
    [InlineData(FluxScheme.Hllc)]
    [InlineData(FluxScheme.Roe)]
    public void Flux_IsConsistent(FluxScheme kind)
    {
        var model = new CompressibleFlowModel(new Material(), false, 0.5);
        var flux = model.CreateFluxScheme(kind);
        double g = 1.4;
        foreach (var (r, u, v, p) in new[] { (1.2, 100.0, 20.0, 1e5), (0.8, -300.0, 50.0, 6e4), (1.0, 500.0, -10.0, 9e4), (1.1, 1.0, 0.5, 1e5) })
        {
            double nx = 0.6, ny = 0.8, vn = u * nx + v * ny, E = p / (g - 1) + 0.5 * r * (u * u + v * v);
            double[] q = { r, u, v, p }, F = new double[4];
            flux.Flux(model, q, q, nx, ny, F);
            double[] ex = { r * vn, r * u * vn + p * nx, r * v * vn + p * ny, (E + p) * vn };
            for (int k = 0; k < 4; k++)
                Assert.True(Math.Abs(F[k] - ex[k]) <= 1e-9 * (Math.Abs(ex[k]) + p), $"{kind}: компонент {k}: {F[k]} ≠ {ex[k]}");
        }
    }

    /// <summary>
    /// NACA 0012, M = 0.8, α = 1.25°: те же эталоны, что и для схемы Роу (AGARD-AR-211).
    /// AUSM+-up вносит мало диссипации на скачке: с ограничителем Венкатакришнана нужен K ≈ 5
    /// (при K = 20 расчёт второго порядка неустойчив), невязка при этом останавливается около 1e-2 —
    /// расчёт завершается по установлению сил.
    /// </summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void Transonic_Naca0012_Hllc() => Transonic(FluxScheme.Hllc);

    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [SlowFact]
    public void Transonic_Naca0012_AusmPlusUp() => Transonic(FluxScheme.AusmPlusUp);

    private void Transonic(FluxScheme kind)
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        foreach (var b in p.Setup.Boundaries) { b.Mach = 0.8; b.FlowAngleDeg = 1.25; }
        p.Setup.Methods.Flux = kind;
        if (kind == FluxScheme.AusmPlusUp) { p.Setup.Methods.VenkatK = 5; p.Setup.ForceTolerance = 1e-3; }
        p.UpdateReference();
        p.Setup.ConvergenceCriterion = 1e-6;
        var f = new FvSolver(p.Mesh, p.Setup);
        bool ok = f.Run(500);
        var fc = f.Forces();
        // скачок — наибольший рост Cp вдоль верхней стороны вне окрестности передней кромки
        var upper = Fields.WallDistribution(f, "wall").Where(w => w.Y > 0 && w.X > 0.2 && w.X < 0.95).OrderBy(w => w.X).ToList();
        double xs = 0, best = 0;
        for (int i = 1; i < upper.Count; i++)
        {
            double d = (upper[i].Cp - upper[i - 1].Cp) / Math.Max(upper[i].X - upper[i - 1].X, 1e-9);
            if (d > best) { best = d; xs = 0.5 * (upper[i].X + upper[i - 1].X); }
        }
        output.WriteLine($"{kind}: сошёлся {ok} ({f.StopReason}), Cl = {fc.Cl:F4}, Cd = {fc.Cd:F4}, скачок x/c = {xs:F3}, итераций {f.Iteration}");
        Assert.True(ok, "Расчёт не сошёлся");
        Assert.InRange(fc.Cl, 0.31, 0.37);
        Assert.InRange(fc.Cd, 0.020, 0.025);
        Assert.InRange(xs, 0.57, 0.68);
    }

    /// <summary>Дозвуковое обтекание NACA 0012, M = 0.5, α = 2°: Cl согласуется со схемой Роу, Cd близок к нулю.</summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Theory]
    [InlineData(FluxScheme.AusmPlusUp)]
    [InlineData(FluxScheme.Hllc)]
    public void Subsonic_MatchesRoe(FluxScheme kind)
    {
        ForceCoefficients Solve(FluxScheme k)
        {
            var p = new Project { MeshKind = MeshKind.CGrid };
            p.Structured.SurfacePoints = 100; p.Structured.NormalLayers = 32; p.Structured.WakePoints = 24;
            p.Mesh = p.BuildMesh(); p.SyncBoundaries();
            foreach (var b in p.Setup.Boundaries) { b.Mach = 0.5; b.FlowAngleDeg = 2; }
            p.Setup.Methods.Flux = k;
            p.UpdateReference();
            p.Setup.ConvergenceCriterion = 1e-6;
            var f = new FvSolver(p.Mesh, p.Setup);
            Assert.True(f.Run(500), $"{k}: не сошёлся");
            return f.Forces();
        }
        var a = Solve(kind); var r = Solve(FluxScheme.Roe);
        output.WriteLine($"{kind}: Cl = {a.Cl:F4} Cd = {a.Cd:F5};  Роу: Cl = {r.Cl:F4} Cd = {r.Cd:F5}");
        Assert.InRange(a.Cl / r.Cl, 0.97, 1.03);
        Assert.InRange(a.Cd, -0.004, 0.008);
    }
}
