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
        var f = new FvSolver(p.Mesh!, p.Setup);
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
            var f = new FvSolver(p.Mesh!, p.Setup);
            Assert.True(f.Run(500), $"{k}: не сошёлся");
            return f.Forces();
        }
        var a = Solve(kind); var r = Solve(FluxScheme.Roe);
        output.WriteLine($"{kind}: Cl = {a.Cl:F4} Cd = {a.Cd:F5};  Роу: Cl = {r.Cl:F4} Cd = {r.Cd:F5}");
        Assert.InRange(a.Cl / r.Cl, 0.97, 1.03);
        Assert.InRange(a.Cd, -0.004, 0.008);
    }

    private static IFlowModel Model(bool compressible, bool lowMach = false)
    {
        if (compressible) return new CompressibleFlowModel(new Material(), lowMach, 0.2);
        var setup = new FlowSetup { Solver = SolverKind.PressureBasedIncompressible };
        return new IncompressibleFlowModel(setup, new BoundaryCondition { Velocity = 20 });
    }

    private static readonly (double[] L, double[] R)[] CompressiblePairs =
    {
        (new[] { 1.2, 100.0, 20.0, 1e5 }, new[] { 1.1, 90.0, -15.0, 0.95e5 }),
        (new[] { 0.8, -300.0, 50.0, 6e4 }, new[] { 1.0, 250.0, 40.0, 9e4 }),
        (new[] { 1.4, 600.0, 0.0, 1.2e5 }, new[] { 0.6, 450.0, 30.0, 4e4 }), // сверхзвук, скачок
    };

    private static readonly (double[] L, double[] R)[] IncompressiblePairs =
    {
        (new[] { 10.0, 20.0, 1.0 }, new[] { -5.0, 18.0, -2.0 }),
        (new[] { 0.0, -3.0, 4.0 }, new[] { 30.0, 2.0, 1.0 }),
    };

    public static IEnumerable<object[]> AllSchemes()
    {
        foreach (var k in Enum.GetValues<FluxScheme>())
        {
            yield return new object[] { k, true, false };
            yield return new object[] { k, true, true };
            yield return new object[] { k, false, false };
        }
    }

    /// <summary>Консервативность: поток из ячейки L в R через грань равен минус потоку из R в L через ту же грань.</summary>
    [Theory]
    [MemberData(nameof(AllSchemes))]
    public void Flux_IsConservative(FluxScheme kind, bool compressible, bool lowMach)
    {
        var model = Model(compressible, lowMach);
        var flux = model.CreateFluxScheme(kind);
        int n = model.NFlow;
        double nx = Math.Cos(0.7), ny = Math.Sin(0.7);
        foreach (var (L, R) in compressible ? CompressiblePairs : IncompressiblePairs)
        {
            var f1 = new double[n]; var f2 = new double[n];
            flux.Flux(model, L, R, nx, ny, f1);
            flux.Flux(model, R, L, -nx, -ny, f2);
            for (int k = 0; k < n; k++)
                Assert.True(Math.Abs(f1[k] + f2[k]) <= 1e-10 * (Math.Abs(f1[k]) + 1), $"{kind}: компонент {k}: {f1[k]} и {f2[k]}");
        }
    }

    /// <summary>
    /// Инвариантность к повороту: поворот скоростей обоих состояний и нормали на один угол поворачивает
    /// поток импульса и не меняет поток массы и энергии.
    /// </summary>
    [Theory]
    [MemberData(nameof(AllSchemes))]
    public void Flux_IsRotationInvariant(FluxScheme kind, bool compressible, bool lowMach)
    {
        var model = Model(compressible, lowMach);
        var flux = model.CreateFluxScheme(kind);
        int n = model.NFlow;
        double[] Rot(double[] q, double a)
        {
            var r = (double[])q.Clone();
            r[1] = q[1] * Math.Cos(a) - q[2] * Math.Sin(a); r[2] = q[1] * Math.Sin(a) + q[2] * Math.Cos(a);
            return r;
        }
        double nx = 0.6, ny = 0.8;
        foreach (var (L, R) in compressible ? CompressiblePairs : IncompressiblePairs)
            foreach (double a in new[] { 0.3, 2.1, -1.2 })
            {
                var f = new double[n]; var fr = new double[n];
                flux.Flux(model, L, R, nx, ny, f);
                flux.Flux(model, Rot(L, a), Rot(R, a), nx * Math.Cos(a) - ny * Math.Sin(a), nx * Math.Sin(a) + ny * Math.Cos(a), fr);
                var fRot = Rot(f, a);
                for (int k = 0; k < n; k++)
                    Assert.True(Math.Abs(fr[k] - fRot[k]) <= 1e-9 * (Math.Abs(fRot[k]) + Math.Abs(f[0]) + 1), $"{kind}: компонент {k}: {fr[k]} ≠ {fRot[k]}");
            }
    }

    /// <summary>Противопоточность в сверхзвуке: при M &gt; 1 вдоль нормали поток определяется только левым состоянием.</summary>
    [Theory]
    [InlineData(FluxScheme.Roe)]
    [InlineData(FluxScheme.Hllc)]
    [InlineData(FluxScheme.AusmPlusUp)]
    public void Flux_SupersonicIsUpwind(FluxScheme kind)
    {
        var model = Model(true);
        var flux = model.CreateFluxScheme(kind);
        double[] L = { 1.2, 800, 30, 1e5 };
        var f1 = new double[4]; var f2 = new double[4]; var phys = new double[4];
        flux.Flux(model, L, new[] { 1.0, 700, -20, 0.9e5 }, 1, 0, f1);
        flux.Flux(model, L, new[] { 2.0, 900, 50, 1.5e5 }, 1, 0, f2);
        model.PhysicalFlux(L, 1, 0, phys);
        for (int k = 0; k < 4; k++)
        {
            Assert.Equal(f1[k], f2[k], 1e-8 * Math.Abs(phys[k]) + 1e-8);
            Assert.Equal(phys[k], f1[k], 1e-8 * Math.Abs(phys[k]) + 1e-8);
        }
    }
}
