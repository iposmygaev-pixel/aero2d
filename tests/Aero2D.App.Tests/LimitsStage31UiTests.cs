using Aero2D.Core.Case;
using Aero2D.App.Views;
using Aero2D.Core.Mesh;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>
/// Этап 31 в интерфейсе: огрубление при адаптации (страница, команда, кнопка «Исходная сетка» на ленте и странице),
/// двоичные Gmsh и Plot3D в описании импорта.
/// </summary>
public class LimitsStage31UiTests
{
    private static bool HasLabel(MainWindow w, string label) => w.TaskPanelTexts().Any(t => t == label);

    private static bool HasTaskButton(MainWindow w, string text)
    {
        try { DialogTests.TaskButton(w, text); return true; }
        catch (InvalidOperationException) { return false; }
    }

    [AvaloniaFact]
    public async Task AdaptPage_CoarsenOptionsAndResetButton()
    {
        var w = WindowTests.Create();
        var p = w.CurrentProject;
        Coarse(p);
        p.Adaptation.Criterion = AdaptCriterion.Gradient;
        p.Adaptation.Coarsen = false;
        w.Open("adapt");
        Assert.True(HasLabel(w, "Огрубление"));
        Assert.True(HasLabel(w, "Огрублять, где течение гладкое"));
        Assert.False(HasLabel(w, "Порог огрубления (индикатор 0…1)"));
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Огрубление: ячейки, полученные дроблением", StringComparison.Ordinal));
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.Contains("постройте её заново"));
        // порог — только у критериев с индикатором (градиент, скачки)
        await Run(w, "adapt coarsen");
        Assert.True(p.Adaptation.Coarsen);
        w.Open("adapt");
        Assert.True(HasLabel(w, "Порог огрубления (индикатор 0…1)"));
        p.Adaptation.Criterion = AdaptCriterion.Region;
        w.Open("adapt");
        Assert.False(HasLabel(w, "Порог огрубления (индикатор 0…1)"));
        await Run(w, "adapt nocoarsen");
        Assert.False(p.Adaptation.Coarsen);

        // без сетки и до адаптации — сообщения, кнопки на странице нет
        await Run(w, "adapt reset");
        Assert.Contains("Сначала постройте сетку", w.ConsoleLog);
        await Run(w, "mesh");
        int n0 = p.Mesh!.CellCount;
        w.Open("adapt");
        Assert.False(HasTaskButton(w, "Исходная сетка"));
        await Run(w, "adapt reset");
        Assert.Contains("Сетка не адаптировалась.", w.ConsoleLog);

        await Run(w, "init", "it 5", "adapt grad 0.2");
        int n1 = p.Mesh!.CellCount;
        Assert.True(n1 > n0);
        Assert.NotNull(p.Mesh.History);
        w.Open("adapt");
        Assert.True(HasTaskButton(w, "Исходная сетка"));
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Исходная сетка"));
        Assert.Equal(n0, p.Mesh!.CellCount);
        Assert.Contains($"ячеек {n1} → {n0}; решение перенесено.", w.ConsoleLog);
        Assert.NotNull(p.Solver);
        Assert.Equal(n0, p.Solver!.Mesh.CellCount);
        // страница перестроилась: уровня измельчения больше нет
        Assert.False(HasTaskButton(w, "Исходная сетка"));
        await Run(w, "adapt reset");
        Assert.Contains("Сетка не адаптировалась.", w.ConsoleLog);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task AdaptCommand_WithCoarsen_ReportsMerged_AndRibbonButtonRestores()
    {
        var w = WindowTests.Create();
        var p = w.CurrentProject;
        Coarse(p);
        await Run(w, "mesh", "init", "it 5", "adapt grad 0.3");
        int n0 = p.Mesh!.History!.OriginalNodeCount;
        // смена области измельчения: прежние семьи сливаются, если индикатор у них мал
        await Run(w, "adapt region -0.2 -0.2 0.2 0.2 coarsen");
        Assert.True(p.Adaptation.Coarsen);
        Assert.Matches(@"слито \d+", w.ConsoleLog);
        // кнопка ленты «Исходная сетка» — значок adapt-undo
        var b = w.RibbonControl.Commands().Select(c => c.Button).First(x => Ribbon.IconOf(x)?.Kind == "adapt-undo");
        Assert.Equal("Огрубить все измельчённые ячейки — вернуть исходную сетку, решение переносится", ToolTip.GetTip(b)?.ToString());
        await DialogTests.Click(w, b);
        Assert.Equal(n0, p.Mesh!.NodeCount);
        Assert.All(p.Mesh.CellLevel ?? Array.Empty<int>(), l => Assert.Equal(0, l));
        Assert.Contains("Исходная сетка восстановлена", w.ConsoleLog);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public void ImportPage_MentionsBinaryFormats()
    {
        var w = WindowTests.Create();
        w.CurrentProject.MeshKind = MeshKind.Imported;
        w.Open("mesh");
        var texts = w.TaskPanelTexts();
        Assert.Contains(texts, t => t.StartsWith("Gmsh: формат 2.2 или 4.1, текстовый или двоичный", StringComparison.Ordinal));
        Assert.Contains(texts, t => t.Contains("Plot3D: текстовый или двоичный"));
        WindowTests.AssertNoErrors(w);
    }
}
