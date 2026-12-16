using Aero2D.Core.Solvers;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.LogicalTree;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 29 в интерфейсе: выбор обработки у стенки (SA, SST) и варианта k-ε на странице «Модели».</summary>
public class WallFunctionStage29UiTests
{
    private static List<T> InPanel<T>(MainWindow w) where T : ILogical =>
        w.TaskPanelControl.GetLogicalDescendants().OfType<T>().ToList();

    private static ComboBox Combo(MainWindow w, string item) =>
        InPanel<ComboBox>(w).Single(c => c.ItemsSource is IEnumerable<string> l && l.Contains(item));

    [AvaloniaFact]
    public async Task ModelsPage_WallTreatmentAndKEpsilonVariant()
    {
        var w = WindowTests.Create();
        await Run(w, "template rans-sa");
        var p = w.CurrentProject;
        var s = p.Setup;
        Coarse(p);
        await Run(w, "mesh");
        w.Open("models");
        // сетка шаблона — до стенки (y⁺ ≈ 1); выбор обработки у стенки — только для SA и SST
        var wall = Combo(w, "Пристенные функции (y⁺ 30–300)");
        Assert.Equal(0, wall.SelectedIndex);
        Assert.DoesNotContain(InPanel<ComboBox>(w), c => c.ItemsSource is IEnumerable<string> l && l.Contains("Реализуемая (пристенные функции)"));
        Assert.Contains("SA", w.OutlineTips().Single(t => t.StartsWith("Модели", StringComparison.Ordinal)));

        wall.SelectedIndex = 1;
        Assert.Equal(WallTreatment.WallFunctions, s.WallTreatment);
        Assert.True(s.WallFunctionsActive);
        var texts = w.TaskPanelTexts();
        Assert.Contains(texts, t => t.StartsWith("Пристенные функции: трение на стенке", StringComparison.Ordinal) && t.Contains("ν̃ = 0 на стенке"));
        Assert.Contains(texts, t => t.Contains("κ = 0.41") && t.Contains("B = 5.2"));
        Assert.Contains(texts, t => t.StartsWith("Шаг подходит: закон стенки Сполдинга", StringComparison.Ordinal));
        Assert.Contains("SA + закон стенки", w.OutlineTips().Single(t => t.StartsWith("Модели", StringComparison.Ordinal)));

        // k-ε: вариант модели; стандартная и реализуемая — с пристенными функциями
        await Run(w, "viscous ke");
        w.Open("models");
        Assert.False(s.WallFunctionsActive);
        Assert.DoesNotContain(InPanel<ComboBox>(w), c => c.ItemsSource is IEnumerable<string> l && l.Contains("Пристенные функции (y⁺ 30–300)"));
        var variant = Combo(w, "Реализуемая (пристенные функции)");
        Assert.Equal(0, variant.SelectedIndex);
        variant.SelectedIndex = 2;
        Assert.Equal(KEpsilonVariant.Realizable, s.KEpsilonVariant);
        Assert.True(s.WallFunctionsActive);
        texts = w.TaskPanelTexts();
        Assert.Contains(texts, t => t.StartsWith("Реализуемая k-ε (Shih и др., 1995)", StringComparison.Ordinal));
        Assert.Contains(texts, t => t.Contains("A₀ = 4.04"));
        Assert.Contains(texts, t => t.Contains("ε в пристенной ячейке"));
        // сетка с y⁺ ≈ 1 — высокорейнольдсовой k-ε мала
        Assert.Contains(texts, t => t.StartsWith("⚠ Высокорейнольдсовая k-ε: y⁺ < 15", StringComparison.Ordinal));
        Assert.DoesNotContain(texts, t => t.StartsWith("⚠ Для k-ε малая Tu", StringComparison.Ordinal));
        Assert.Contains("k-ε реализуемая", w.OutlineTips().Single(t => t.StartsWith("Модели", StringComparison.Ordinal)));

        // отмена возвращает низкорейнольдсовый вариант
        await Run(w, "undo");
        Assert.Equal(KEpsilonVariant.LowReynolds, w.CurrentProject.Setup.KEpsilonVariant);

        await Run(w, "viscous sst-wf");
        Assert.Contains(w.ConsoleLog.Split('\n'), l => l.Contains("Модель: k-ω SST (RANS), Пристенные функции (y⁺ 30–300)"));
        Assert.True(w.CurrentProject.Setup.WallFunctionsActive);
        WindowTests.AssertNoErrors(w);
    }

    /// <summary>Шаблон с пристенными функциями: y⁺ ≈ 50, совет по шагу — «подходит»; расчёт идёт.</summary>
    [AvaloniaFact]
    public async Task WallFunctionTemplate_YPlusAdviceAndRun()
    {
        var w = WindowTests.Create();
        await Run(w, "template rans-ke-wf");
        var p = w.CurrentProject;
        p.Structured.SurfacePoints = 80; p.Structured.WakePoints = 16;
        await Run(w, "mesh");
        w.Open("models");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Шаг подходит для пристенных функций (y⁺ 30–300)", StringComparison.Ordinal));
        await Run(w, "it 20");
        Assert.NotNull(p.Solver);
        Assert.True(p.Solver!.WallFunctions);
        Assert.True(double.IsFinite(p.Solver.Forces().Cd));
        WindowTests.AssertNoErrors(w);
    }
}
