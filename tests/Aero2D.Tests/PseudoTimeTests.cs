using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Контроллер псевдовремени (этап 11) и повторное использование предобуславливателя.</summary>
public class PseudoTimeTests(ITestOutputHelper output)
{
    private static Project Coarse(string template) => Cases.Structured(template, 48, 20, 8);

    /// <summary>CFL растёт геометрически с множителем CflRamp до наибольшего и не выше него.</summary>
    [Fact]
    public void Cfl_RampsToMaximum()
    {
        var p = Coarse("subsonic");
        var c = p.Setup.Controls;
        c.Cfl = 2; c.CflRamp = 1.5; c.CflMax = 40;
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        Assert.Equal(2, s.Cfl);
        var seen = new List<double>();
        s.Run(30, (_, _) => { seen.Add(s.Cfl); return true; });
        Assert.All(seen, x => Assert.InRange(x, 0.2, 40));
        Assert.Equal(40, seen[^1]);
        Assert.Same(s.PseudoTime, s.PseudoTime);
        Assert.Equal(s.Cfl, s.PseudoTime.Cfl);
    }

    /// <summary>Повторная инициализация возвращает начальный CFL и обнуляет счётчики защиты.</summary>
    [Fact]
    public void Initialize_ResetsController()
    {
        var p = Coarse("rans-sa");
        var c = p.Setup.Controls;
        p.Setup.Viscous = ViscousModel.KOmegaSst;
        c.Cfl = 20; c.CflRamp = 1.5; c.CflMax = 1e6; c.FirstOrderIterations = 10;
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        s.Run(80);
        output.WriteLine($"отклонено {s.RejectedSteps}, откатов {s.RollBacks}, CFL {s.Cfl:G3}");
        Assert.True(s.RejectedSteps + s.RollBacks > 0);
        s.Initialize();
        Assert.Equal(0, s.RejectedSteps);
        Assert.Equal(0, s.RollBacks);
        Assert.Equal(-1, s.LimiterFrozenAt);
        Assert.False(s.LimiterFrozen);
        Assert.Equal(20, s.Cfl);
        Assert.Equal(0, s.Iteration);
    }

    /// <summary>Защита (отклонение и откат) — только для стационарного Ньютона–Крылова: LU-SGS и Рунге–Кутта шаги не отклоняют.</summary>
    /// <summary>
    /// Наибольший CFL меньше начального — ограничение действует уже на первом шаге (раньше первый шаг шёл
    /// с начальным CFL, и явная схема могла разойтись сразу).
    /// </summary>
    [Fact]
    public void CflMaxBelowStart_CapsFirstStep()
    {
        var p = Coarse("subsonic");
        p.Setup.Controls.Cfl = 5; p.Setup.Controls.CflMax = 1.5;
        Assert.Empty(p.Setup.Validate());
        var s = new FvSolver(p.Mesh!, p.Setup);
        Assert.Equal(1.5, s.PseudoTime.Cfl);
        s.Initialize();
        Assert.Equal(1.5, s.PseudoTime.Cfl);
    }

    [Theory]
    [InlineData(TimeScheme.ImplicitLuSgs)]
    [InlineData(TimeScheme.ExplicitRungeKutta)]
    public void Guards_OnlyForNewtonKrylov(TimeScheme scheme)
    {
        var p = Coarse("subsonic");
        p.Setup.Controls.TimeScheme = scheme;
        p.Setup.Controls.CflMax = scheme == TimeScheme.ExplicitRungeKutta ? 1.5 : 20;
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        s.Run(40);
        Assert.Equal(0, s.RejectedSteps);
        Assert.Equal(0, s.RollBacks);
        Assert.All(s.W, x => Assert.True(double.IsFinite(x)));
    }

    /// <summary>
    /// Предобуславливатель на несколько шагов (при наибольшем CFL): шаги действительно пропускают сборку якобиана,
    /// а решение совпадает с расчётом, где предобуславливатель пересчитывается каждый шаг.
    /// </summary>
    [Fact]
    public void PreconditionerReuse_SameSolution()
    {
        (ForceCoefficients F, int Reuses, double R) Solve(int reuse)
        {
            var p = Coarse("subsonic");
            p.Setup.Controls.CflMax = 200; p.Setup.Controls.FirstOrderIterations = 10;
            p.Setup.Controls.PreconditionerReuse = reuse;
            p.Setup.ConvergenceCriterion = 1e-9;
            var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
            s.Run(150);
            return (s.Forces(), ((NewtonKrylovIntegrator)s.Integrator).PreconditionerReuses, s.ResidualHistory[^1].Max());
        }
        var a = Solve(1); var b = Solve(3);
        output.WriteLine($"каждый шаг: Cl {a.F.Cl:F5}, невязка {a.R:E1}; на 3 шага: Cl {b.F.Cl:F5}, невязка {b.R:E1}, повторов {b.Reuses}");
        Assert.Equal(0, a.Reuses);
        Assert.True(b.Reuses > 0);
        Assert.True(b.R < 1e-6);
        Assert.Equal(a.F.Cl, b.F.Cl, 1e-5);
        Assert.Equal(a.F.Cd, b.F.Cd, 1e-5);
    }

    /// <summary>Шаблоны RANS SA и SST отличаются только моделью и турбулентностью набегающего потока.</summary>
    [Fact]
    public void RansTemplates_DifferOnlyInModel()
    {
        var sa = CaseTemplates.Find("rans-sa")!.Create();
        var sst = CaseTemplates.Find("rans-sst")!.Create();
        Assert.Equal(ViscousModel.SpalartAllmaras, sa.Setup.Viscous);
        Assert.Equal(ViscousModel.KOmegaSst, sst.Setup.Viscous);
        Assert.Equal(sa.Structured.FirstCellHeight, sst.Structured.FirstCellHeight);
        Assert.Equal(sa.Setup.Controls.CflMax, sst.Setup.Controls.CflMax);
        Assert.Equal(sa.IterationsToRun, sst.IterationsToRun);
        Assert.Equal(sa.Setup.Boundaries.Count, sst.Setup.Boundaries.Count);
        for (int i = 0; i < sa.Setup.Boundaries.Count; i++)
        {
            var a = sa.Setup.Boundaries[i]; var b = sst.Setup.Boundaries[i];
            Assert.Equal(a.Mach, b.Mach); Assert.Equal(a.Pressure, b.Pressure); Assert.Equal(a.Temperature, b.Temperature);
            Assert.Equal(0.01, b.TurbViscosityRatio); Assert.Equal(0.05, b.TurbIntensity);
            Assert.NotEqual(b.TurbViscosityRatio, a.TurbViscosityRatio);
        }
        // Re = ρVc/μ = 6·10⁶
        var bc = sa.Setup.Boundaries[0]; var m = sa.Setup.Material;
        double rho = bc.Pressure / (m.R * bc.Temperature), v = bc.Mach * Math.Sqrt(m.Gamma * m.R * bc.Temperature);
        Assert.Equal(6e6, rho * v / m.Mu(bc.Temperature), 1);
    }
}
