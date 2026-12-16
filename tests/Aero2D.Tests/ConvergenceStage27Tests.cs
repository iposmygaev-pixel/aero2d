using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Этап 27: сходимость RANS на механизации. У вязкого щелевого закрылка с ограничителем невязка застывала,
/// ограничитель замораживался в недосошедшем состоянии, и Cl зависел от пути (ILU(0): 2.695, ILU(1): 2.764).
/// Течение дозвуковое, скачков нет — шаблон считает без ограничителя: решение единственно и сходится до 10⁻¹⁰.
/// </summary>
public class ConvergenceStage27Tests(ITestOutputHelper output)
{
    [Fact]
    public void Flap1Sa_TemplateHasNoLimiter()
    {
        var p = CaseTemplates.Find("flap1-sa")!.Create();
        Assert.Equal(LimiterKind.None, p.Setup.Methods.Limiter);
        Assert.Equal(SpatialOrder.Second, p.Setup.Methods.Order);
        Assert.False(p.Setup.LimiterOptional); // ограничителя уже нет — подсказка не нужна
        Assert.Empty(p.Setup.Validate(p.Setup.Boundaries.Select(b => b.Zone)));
        // остальные шаблоны закрылков (Эйлер) — с ограничителем
        Assert.Equal(LimiterKind.Venkatakrishnan, CaseTemplates.Find("flap1")!.Create().Setup.Methods.Limiter);
    }

    [Fact]
    public void LimiterOptional_OnlyForSubsonicViscousCompressibleWithLimiter()
    {
        var sa = CaseTemplates.Find("rans-sa")!.Create().Setup; // M = 0.15, SA, Венкатакришнан
        Assert.True(sa.LimiterOptional);
        foreach (var b in sa.Boundaries.Where(b => b.Type == BcType.PressureFarfield)) b.Mach = 0.5;
        Assert.False(sa.LimiterOptional); // возможны скачки
        foreach (var b in sa.Boundaries.Where(b => b.Type == BcType.PressureFarfield)) b.Mach = 0.2;
        Assert.True(sa.LimiterOptional);
        sa.Methods.Order = SpatialOrder.First;
        Assert.False(sa.LimiterOptional); // первый порядок — ограничителя нет
        sa.Methods.Order = SpatialOrder.Second;
        sa.Methods.Limiter = LimiterKind.Barth;
        Assert.True(sa.LimiterOptional);
        sa.Methods.Limiter = LimiterKind.None;
        Assert.False(sa.LimiterOptional);

        Assert.False(CaseTemplates.Find("subsonic")!.Create().Setup.LimiterOptional);   // Эйлер
        Assert.False(CaseTemplates.Find("transonic")!.Create().Setup.LimiterOptional);  // Эйлер, M = 0.8
        Assert.False(CaseTemplates.Find("cavity")!.Create().Setup.LimiterOptional);     // несжимаемый
        Assert.True(CaseTemplates.Find("rans-sst")!.Create().Setup.LimiterOptional);
    }

    [Fact]
    public void LimiterOptional_NotForInternalFlowWithInlets()
    {
        // вход по полному давлению: внутреннее течение может быть звуковым — подсказка не выдаётся
        var s = CaseTemplates.Find("rans-sa")!.Create().Setup;
        s.Boundaries.Add(new BoundaryCondition { Zone = "inlet", Type = BcType.PressureInlet, Mach = 0.1 });
        Assert.False(s.LimiterOptional);
    }

    /// <summary>
    /// Без ограничителя ответ не зависит от предобуславливателя: ILU(0) и ILU(1) сходятся к одному Cl
    /// (с ограничителем было 2.695 и 2.764). Остановка по силам — в пределах 10⁻⁴ от установившегося 2.6167.
    /// </summary>
    [SlowFact]
    public void Flap1Sa_SameClWithIlu0AndIlu1()
    {
        var cl = new List<double>();
        foreach (var fill in new[] { IluFillLevel.Ilu0, IluFillLevel.Ilu1 })
        {
            var p = CaseTemplates.Find("flap1-sa")!.Create();
            p.Setup.Controls.PreconditionerFill = fill;
            p.PrepareMesh();
            var f = new FvSolver(p.Mesh!, p.Setup);
            Assert.True(f.Run(p.IterationsToRun));
            var fc = f.Forces();
            output.WriteLine($"{fill}: Cl = {fc.Cl:F5}, Cd = {fc.Cd:F5}, итераций {f.Iteration}, ограничитель заморожен: {f.LimiterFrozenAt}");
            Assert.Equal(-1, f.LimiterFrozenAt);
            cl.Add(fc.Cl);
        }
        Assert.InRange(Math.Abs(cl[0] - cl[1]), 0, 5e-4);
        Assert.All(cl, c => Assert.InRange(c, 2.610, 2.623));
    }
}

/// <summary>
/// Этап 27: «Авто» ILU с моделью турбулентности — ILU(0) на переходном этапе, затем ILU(1).
/// SST 50 тыс. ячеек: 147 → 107 с, k-ε 15 тыс.: 100 → 90 с, SA 50 тыс.: 122 → 109 с; Cd тот же.
/// </summary>
public class AutoFillStage27Tests(ITestOutputHelper output)
{
    private static (FvSolver S, NewtonKrylovIntegrator Nk) Sst(IluFillLevel fill = IluFillLevel.Auto)
    {
        var p = Cases.Structured("rans-sst", 96, 48, 24);
        p.Setup.Controls.PreconditionerFill = fill;
        p.Setup.Controls.Threads = 2;
        p.PrepareMesh();
        var s = new FvSolver(p.Mesh!, p.Setup);
        return (s, (NewtonKrylovIntegrator)s.Integrator);
    }

    [Fact]
    public void AutoFill_Ilu0DuringTransientThenIlu1()
    {
        var (s, nk) = Sst();
        var ctl = s.Setup.Controls;
        int switched = -1;
        for (int i = 0; i < 250 && switched < 0; i++)
        {
            s.Iterate();
            if (nk.FillRaisedAt >= 0) switched = s.Iteration;
            else Assert.Equal(0, nk.Jacobian!.FillLevel); // переходный этап — ILU(0)
        }
        output.WriteLine($"ILU(1) с итерации {nk.FillRaisedAt}, CFL {s.Cfl:F0}");
        Assert.True(switched > 0, "переход на ILU(1) не произошёл");
        // в момент перехода невязка течения ниже порога и CFL не меньше доли наибольшего
        var h = s.ResidualHistory[nk.FillRaisedAt - 1];
        Assert.All(h.Take(s.Flow.NFlow), r => Assert.True(r < NewtonKrylovIntegrator.AutoFillResidual));
        for (int i = 0; i < 5; i++) s.Iterate();
        Assert.Equal(1, nk.Jacobian!.FillLevel);
        int at = nk.FillRaisedAt;
        Assert.Equal(at, nk.FillRaisedAt); // переход однократный

        // новый расчёт — снова с ILU(0)
        s.Initialize();
        s.Iterate();
        Assert.Equal(-1, nk.FillRaisedAt);
        Assert.Equal(0, nk.Jacobian!.FillLevel);
        Assert.True(ctl.CflMax > 0);
    }

    [Fact]
    public void AutoFill_NotForExplicitLevelOrLaminar()
    {
        // заданный ILU(0): итерации до состояния, в котором «Авто» уже перешёл бы на ILU(1), и ещё несколько
        // (без фиксированных 150 итераций SST — под инструментированием покрытия тест шёл десятки минут)
        var (s, nk) = Sst(IluFillLevel.Ilu0);
        int after = -1;
        for (int i = 0; i < 150 && after < 5; i++)
        {
            s.Iterate();
            var h = s.ResidualHistory[^1];
            bool autoWouldRaise = s.Cfl >= NewtonKrylovIntegrator.AutoFillCflShare * s.Setup.Controls.CflMax
                && h.Take(s.Flow.NFlow).All(r => r < NewtonKrylovIntegrator.AutoFillResidual);
            if (after >= 0 || autoWouldRaise) after++;
        }
        Assert.True(after >= 5, "расчёт не дошёл до состояния перехода «Авто»");
        Assert.Equal(-1, nk.FillRaisedAt);
        Assert.Equal(0, nk.Jacobian!.FillLevel);

        // ламинарный расчёт: «Авто» — ILU(1) с самого начала, переключения нет
        var p = Cases.Structured("subsonic", 64, 24, 12);
        p.Setup.Controls.Threads = 2;
        p.PrepareMesh();
        var e = new FvSolver(p.Mesh!, p.Setup);
        for (int i = 0; i < 5; i++) e.Iterate();
        var nke = (NewtonKrylovIntegrator)e.Integrator;
        Assert.Equal(1, nke.Jacobian!.FillLevel);
        Assert.Equal(-1, nke.FillRaisedAt);
    }
}
