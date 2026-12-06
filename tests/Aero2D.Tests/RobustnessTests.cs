using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Устойчивость неявного решателя при больших CFL (этап 10): заморозка ограничителя при застое невязки,
/// начальное поле ω по пристенному решению, откат к лучшему состоянию.
/// </summary>
public class RobustnessTests(ITestOutputHelper output)
{
    private static Project Coarse(string template, int surface = 60, int layers = 24, int wake = 10)
    {
        var p = CaseTemplates.Find(template)!.Create();
        p.Structured.SurfacePoints = surface; p.Structured.NormalLayers = layers; p.Structured.WakePoints = wake;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        return p;
    }

    private double Run(Project p, int iterations, out FvSolver s)
    {
        s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        s.Run(iterations);
        double r = s.ResidualHistory[^1].Take(4).Max();
        output.WriteLine($"итераций {s.Iteration}, невязка течения {r:E1}, ограничитель заморожен на {s.LimiterFrozenAt}, Cl = {s.Forces().Cl:F4}");
        return r;
    }

    /// <summary>
    /// Трансзвук при CFL 1000: без заморозки невязка застывает (ограничитель «дрожит» у скачка),
    /// с заморозкой — сходится на порядки дальше, а силы не меняются.
    /// </summary>
    [Trait("Category", "Heavy")] // сетка шаблона (15 тыс. ячеек): на грубой сетке застоя нет
    [Fact]
    public void LimiterFreeze_ConvergesPastLimiterStall()
    {
        var p = CaseTemplates.Find("transonic")!.Create();
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        p.Setup.Controls.CflMax = 1000;
        p.Setup.ConvergenceCriterion = 1e-8;
        p.Setup.Methods.FreezeLimiter = false;
        double rFree = Run(p, 150, out var s0);
        Assert.Equal(-1, s0.LimiterFrozenAt);
        p.Setup.Methods.FreezeLimiter = true;
        double rFrozen = Run(p, 150, out var s1);
        Assert.True(s1.LimiterFrozenAt > 0);
        Assert.True(s1.LimiterFrozen);
        Assert.True(rFrozen < 1e-3 * rFree, $"с заморозкой {rFrozen:E1}, без неё {rFree:E1}");
        Assert.Equal(s0.Forces().Cl, s1.Forces().Cl, 2e-3);
    }

    /// <summary>Заморозка не срабатывает в первом порядке, без ограничителя и при нестационарном расчёте.</summary>
    [Fact]
    public void LimiterFreeze_OnlyForSteadySecondOrderWithLimiter()
    {
        var p = Coarse("transonic", 96, 32, 16);
        p.Setup.Controls.CflMax = 1000;
        p.Setup.Methods.Order = SpatialOrder.First;
        Run(p, 150, out var s);
        Assert.Equal(-1, s.LimiterFrozenAt);
        p.Setup.Methods.Order = SpatialOrder.Second;
        p.Setup.Methods.Limiter = LimiterKind.None;
        p.Setup.Methods.FreezeLimiter = true;
        var s2 = new FvSolver(p.Mesh!, p.Setup); s2.Initialize();
        try { s2.Run(150); } catch (InvalidOperationException) { } // без ограничителя трансзвук может разойтись — важно лишь, что заморозки нет
        Assert.Equal(-1, s2.LimiterFrozenAt);
    }

    /// <summary>ω в начальном поле: у стенки — пристенное решение 6ν/(β₁d²), вдали — значение набегающего потока.</summary>
    [Fact]
    public void Sst_InitialOmegaFollowsNearWallSolution()
    {
        var p = Coarse("rans-sa");
        p.Setup.Viscous = ViscousModel.KOmegaSst;
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        int nv = s.NVar, kw = nv - 1, nc = p.Mesh!.CellCount;
        int near = Enumerable.Range(0, nc).MinBy(c => s.WallDistance[c]);
        int far = Enumerable.Range(0, nc).MaxBy(c => s.WallDistance[c]);
        double nu = s.Mu[near] / s.Q[near * nv];
        double expected = 6 * nu / (KOmegaSstModel.Beta1 * s.WallDistance[near] * s.WallDistance[near]);
        Assert.Equal(expected, s.Q[near * nv + kw], expected * 1e-12);
        Assert.True(s.Q[near * nv + kw] > 1e6 * s.Q[far * nv + kw]);
        // консервативные переменные согласованы с примитивными, μt пересчитана (у стенки ω велика — μt мала)
        Assert.Equal(s.Q[near * nv] * s.Q[near * nv + kw], s.W[near * nv + kw], s.W[near * nv + kw] * 1e-12);
        Assert.True(s.MuT[near] < 1e-3 * s.MuT[far]);

        // модель SA пристенной инициализации не имеет: поле однородно
        p.Setup.Viscous = ViscousModel.SpalartAllmaras;
        var sa = new FvSolver(p.Mesh!, p.Setup); sa.Initialize();
        int t = sa.NVar - 1;
        Assert.Equal(sa.Q[far * sa.NVar + t], sa.Q[near * sa.NVar + t]);
    }

    /// <summary>
    /// SST при заведомо слишком быстром росте CFL: невязка уходит вверх медленно (без скачка в 3 раза за шаг),
    /// решатель откатывается к состоянию с наименьшей невязкой и продолжает с меньшим CFL; решение остаётся физичным.
    /// </summary>
    [Fact]
    public void RollBack_KeepsAggressiveSstRunPhysical()
    {
        var p = Coarse("rans-sa");
        var c = p.Setup.Controls;
        p.Setup.Viscous = ViscousModel.KOmegaSst;
        c.Cfl = 20; c.CflRamp = 1.5; c.CflMax = 1e6; c.FirstOrderIterations = 10;
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        s.Run(200);
        var r = s.ResidualHistory[^1];
        var f = s.Forces();
        double mutMax = Enumerable.Range(0, p.Mesh!.CellCount).Max(i => s.MuT[i] / s.Mu[i]);
        output.WriteLine($"откатов {s.RollBacks}, отклонено {s.RejectedSteps}, невязки {string.Join(" ", r.Select(x => x.ToString("E1")))}, Cd = {f.Cd:F5}, макс. μt/μ = {mutMax:F0}");
        Assert.True(s.RollBacks + s.RejectedSteps > 0);
        Assert.All(s.W, x => Assert.True(double.IsFinite(x)));
        Assert.True(r.Take(4).Max() < 0.1); // на порядок ниже начального уровня
        Assert.InRange(f.Cd, 0.005, 0.05);
        Assert.InRange(mutMax, 1, 1e4);
    }
}
