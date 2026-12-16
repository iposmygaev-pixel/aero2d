using Aero2D.Core.Solvers;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.LogicalTree;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 30 в интерфейсе: плавучесть (Буссинеск) на странице «Модели», β в «Материалах», теплообмен с Nu.</summary>
public class BuoyancyStage30UiTests
{
    private static List<T> InPanel<T>(MainWindow w) where T : ILogical =>
        w.TaskPanelControl.GetLogicalDescendants().OfType<T>().ToList();

    /// <summary>Флажок свойства в таблице: в той же строке, что и подпись <paramref name="label"/>.</summary>
    private static CheckBox Box(MainWindow w, string label)
    {
        var tb = InPanel<TextBlock>(w).Single(t => t.Text == label && t.Parent is Views.PropertyGrid);
        var grid = (Views.PropertyGrid)tb.Parent!;
        return grid.Children.OfType<CheckBox>().Single(c => Grid.GetRow(c) == Grid.GetRow(tb));
    }

    private static bool HasLabel(MainWindow w, string label) => InPanel<TextBlock>(w).Any(t => t.Text == label);

    [AvaloniaFact]
    public async Task ModelsPage_BuoyancyToggleAndNotes()
    {
        var w = WindowTests.Create();
        await Run(w, "template cavity-natural");
        var p = w.CurrentProject;
        var s = p.Setup;
        p.Channel.Nx = 12; p.Channel.Ny = 12;
        await Run(w, "mesh");
        Assert.Equal("Естественная конвекция в каверне, Ra = 10⁵", p.Name);
        w.Open("models");
        var texts = w.TaskPanelTexts();
        Assert.Contains(texts, t => t.StartsWith("Сила плавучести −β·(T − T₀)·g", StringComparison.Ordinal) && t.Contains("T₀ = 300 К") && t.Contains("ΔT = 10 К"));
        Assert.Contains(texts, t => t.StartsWith("Ra = gβΔT·L³/(ν·a) = 10⁵, Pr = 0.71", StringComparison.Ordinal));
        Assert.Contains(texts, t => t.StartsWith("Давление в решении — без гидростатической части", StringComparison.Ordinal));
        Assert.True(Box(w, "Плавучесть (приближение Буссинеска)").IsChecked);

        Box(w, "Плавучесть (приближение Буссинеска)").IsChecked = false;
        Assert.False(s.Buoyancy);
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Естественная и смешанная конвекция", StringComparison.Ordinal));
        Assert.Contains(w.ConsoleLog.Split('\n'), l => l.Contains("Плавучесть выключена"));
        await Run(w, "undo");
        Assert.True(w.CurrentProject.Setup.Buoyancy);

        // β — в «Материалах» только при действующей плавучести
        w.Open("materials");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Коэффициент теплового расширения β"));
        // выключенное уравнение энергии выключает и плавучесть
        w.Open("models");
        Box(w, "Уравнение энергии (температура)").IsChecked = false;
        Assert.False(w.CurrentProject.Setup.EnergyEquation);
        Assert.False(w.CurrentProject.Setup.Buoyancy);
        Assert.False(HasLabel(w, "Плавучесть (приближение Буссинеска)"));
        w.Open("materials");
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.Contains("Коэффициент теплового расширения β"));
        // одна отмена возвращает и уравнение энергии, и плавучесть
        await Run(w, "undo");
        Assert.True(w.CurrentProject.Setup.EnergyEquation);
        Assert.True(w.CurrentProject.Setup.BuoyancyActive);
        await Run(w, "redo");
        Assert.False(w.CurrentProject.Setup.EnergyEquation);
        Assert.False(w.CurrentProject.Setup.Buoyancy);
        WindowTests.AssertNoErrors(w);
    }

    /// <summary>Расчёт шаблона: теплообмен с числом Нуссельта в консоли, поле температуры; все страницы открываются.</summary>
    [AvaloniaFact]
    public async Task CavityNatural_RunHeatAndPages()
    {
        var w = WindowTests.Create();
        await Run(w, "template cavity-natural");
        var p = w.CurrentProject;
        p.Channel.Nx = 16; p.Channel.Ny = 16;
        await Run(w, "mesh", "init", "it 40", "heat", "contour t");
        Assert.NotNull(p.Solver);
        Assert.Contains(w.ConsoleLog.Split('\n'), l => l.Contains("left-wall") && l.Contains("Вт/м размаха") && l.Contains("Nu = "));
        Assert.Contains("Температура", w.GraphicsControl.Title);
        w.Open("mesh");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Сгущение каверны к стенкам"));
        Assert.Equal(OpenAllPages(w), w.OutlineTags().Count);
        WindowTests.AssertNoErrors(w);
    }
}
