using Aero2D.App.Views;
using Aero2D.Core.Case;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.LogicalTree;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>
/// Этап 34 в интерфейсе: страница «Аэроупругость» (включение флажком, теория Теодорсена, шаг по частоте моды),
/// команды aeroelastic и flutter, диаграмма V–g, отклик по времени на графике сил, отчёт, лента и дерево, проект.
/// </summary>
public class AeroelasticStage34UiTests
{
    private static List<T> InPanel<T>(MainWindow w) where T : ILogical =>
        w.TaskPanelControl.GetLogicalDescendants().OfType<T>().ToList();

    private static CheckBox Box(MainWindow w, string label)
    {
        var all = InPanel<TextBlock>(w).Where(t => t.Parent is PropertyGrid).Select(t => t.Text).ToList();
        var tb = InPanel<TextBlock>(w).SingleOrDefault(t => t.Text == label && t.Parent is PropertyGrid) ?? throw new InvalidOperationException(string.Join("|", all));
        var grid = (PropertyGrid)tb.Parent!;
        return grid.Children.OfType<CheckBox>().Single(c => Grid.GetRow(c) == Grid.GetRow(tb));
    }

    private static Button PanelButton(MainWindow w, string text) =>
        InPanel<Button>(w).First(b => b.Content is string s && s == text
            || b.GetLogicalDescendants().OfType<TextBlock>().Any(t => t.Text == text));

    private static async Task<MainWindow> Flutter()
    {
        var w = WindowTests.Create();
        await Run(w, "template flutter");
        var p = w.CurrentProject;
        p.Structured.SurfacePoints = 48; p.Structured.NormalLayers = 12; p.Structured.WakePoints = 8;
        return w;
    }

    [AvaloniaFact]
    public async Task AeroelasticPage_ToggleEnablesUnsteadyAndShowsTheory()
    {
        var w = WindowTests.Create();
        await Run(w, "template subsonic");
        var p = w.CurrentProject;
        w.Open("aeroelastic");
        Assert.Equal("Аэроупругость (2 степени свободы)", w.TaskTitleText);
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Профиль на пружинах — типовое сечение крыла", StringComparison.Ordinal));
        Box(w, "Аэроупругость (2 степени свободы)").IsChecked = true;
        await WaitIdle(w);
        Assert.True(p.Setup.Aeroelastic.Enabled);
        Assert.True(p.Setup.Unsteady.Enabled);
        Assert.False(p.Setup.Motion.Enabled);
        Assert.Equal(6 * 48, p.Setup.Unsteady.Steps);
        Assert.Contains("Аэроупругость включена: нестационарный расчёт", w.ConsoleLog);
        // параметры и теория Теодорсена (значения по умолчанию — учебное сечение)
        Assert.Contains(InPanel<TextBlock>(w), t => t.Text == "Приведённая скорость V*");
        var texts = string.Join("\n", w.TaskPanelTexts());
        Assert.Contains("граница флаттера: V*_F = 0.4883 (U/(bω_α) = 2.1839)", texts);
        Assert.Contains("моды p-k-метода", texts);
        Assert.Contains("шагов на период наименее демпфированной моды.", texts);
        Assert.Contains(w.OutlineTips(), t => t.StartsWith("Аэроупругость — V* = 0.4", StringComparison.Ordinal));
        // крупный шаг по времени — предупреждение, кнопка возвращает 48 шагов на период
        p.Setup.Unsteady.TimeStep *= 4;
        w.Open("aeroelastic");
        Assert.Contains(w.TaskPanelTexts(), t => t.EndsWith("мало, нажмите «Шаг по частоте моды».", StringComparison.Ordinal));
        await DialogTests.Click(w, PanelButton(w, "Шаг по частоте моды"));
        Assert.Contains("(48 шагов на период)", w.ConsoleLog);
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.Contains("мало, нажмите", StringComparison.Ordinal));
        // заданное движение вместе с аэроупругостью — ошибка постановки на странице и отказ расчёта
        p.Setup.Motion.Enabled = true; p.Setup.Motion.PitchAmplitudeDeg = 1; p.Setup.Motion.Frequency = 2;
        w.Open("aeroelastic");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("одновременно не допускаются", StringComparison.Ordinal));
        w.Open("motion");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("выключите аэроупругость", StringComparison.Ordinal));
        p.Setup.Motion.Enabled = false;
        // выключение
        w.Open("aeroelastic");
        Box(w, "Аэроупругость (2 степени свободы)").IsChecked = false;
        await WaitIdle(w);
        Assert.False(p.Setup.Aeroelastic.Enabled);
        Assert.Contains("Аэроупругость выключена.", w.ConsoleLog);
        Assert.DoesNotContain(InPanel<TextBlock>(w), t => t.Text == "Приведённая скорость V*");
    }

    [AvaloniaFact]
    public async Task FlutterAndAeroelasticCommands()
    {
        var w = await Flutter();
        var p = w.CurrentProject;
        await Run(w, "flutter");
        Assert.Contains("Флаттер по теории Теодорсена (несжимаемый поток, тонкий профиль):", w.ConsoleLog);
        Assert.Contains("k-метод: флаттер при V* = 0.4883", w.ConsoleLog);
        Assert.StartsWith("Диаграмма V–g (k-метод): флаттер при V* = 0.4883", w.XyPlotControl.Title);
        Assert.Equal(5, w.XyPlotControl.Series.Count);
        Assert.Equal(2, w.ViewTab);
        // ветвь g пересекает ноль у границы флаттера
        var g = w.XyPlotControl.Series.Where(s => s.Name.StartsWith("g, ", StringComparison.Ordinal)).ToList();
        Assert.Contains(g, s => s.Points.Any(q => q.Y > 0) && s.Points.Any(q => q.Y < 0));
        await Run(w, "aeroelastic vstar 0.45 mu 25", "aeroelastic");
        Assert.Equal(0.45, p.Setup.Aeroelastic.SpeedIndex);
        Assert.Equal(25, p.Setup.Aeroelastic.MassRatio);
        Assert.Contains("V* = 0.45", w.ConsoleLog);
        await Run(w, "aeroelastic mu -1", "aeroelastic foo 1", "aeroelastic report");
        Assert.Equal(25, p.Setup.Aeroelastic.MassRatio);
        Assert.Contains("Относительная масса μ должна быть положительной", w.ConsoleLog);
        Assert.Contains("Неизвестный параметр аэроупругости: foo", w.ConsoleLog);
        Assert.Contains("Нет аэроупругого расчёта", w.ConsoleLog);
        await Run(w, "aeroelastic off", "aeroelastic");
        Assert.False(p.Setup.Aeroelastic.Enabled);
        Assert.Contains("Аэроупругость выключена (aeroelastic on — включить).", w.ConsoleLog);
        w.Open("aeroelastic-report");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Аэроупругость выключена: включите её", StringComparison.Ordinal));
        await Run(w, "aeroelastic on");
        Assert.True(p.Setup.Aeroelastic.Enabled && p.Setup.Unsteady.Enabled);
    }

    [AvaloniaFact]
    public async Task CoupledRun_ResponsePlotAndReport()
    {
        var w = await Flutter();
        var p = w.CurrentProject;
        await Run(w, "set setup.unsteady.steps 16", "mesh", "it 16");
        var s = p.Solver!;
        Assert.Equal(16, s.AeroelasticHistory.Count);
        Assert.Null(s.AeroelasticStop);
        Assert.Contains("Аэроупругость: μ = 20", w.ConsoleLog);
        Assert.Contains("Аэроупругий отклик за", w.ConsoleLog);
        // отклик: начальная скорость кручения — угол растёт с нуля
        Assert.InRange(s.AeroelasticHistory[2].Alpha, 1e-5, 0.05);
        var force = w.AllPlots.Single(v => v.Title == "Аэроупругий отклик");
        Assert.Equal(4, force.Series.Count);
        Assert.Equal(16, force.Series[0].Points.Count);
        Assert.Contains(force.Series, x => x.Name == "α, теория" && x.Dashed);
        w.Open("aeroelastic-report");
        Assert.Equal("Аэроупругий отклик", w.TaskTitleText);
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Аэроупругий отклик за", StringComparison.Ordinal));
        Assert.Contains(w.OutlineTips(), t => t.StartsWith("Аэроупругость — есть", StringComparison.Ordinal));
        // «Силы по времени» — обычный график сил, «Отклик по времени» — снова отклик
        await DialogTests.Click(w, PanelButton(w, "Силы по времени"));
        Assert.DoesNotContain(w.AllPlots, v => v.Title == "Аэроупругий отклик");
        await DialogTests.Click(w, PanelButton(w, "Отклик по времени"));
        Assert.Contains(w.AllPlots, v => v.Title == "Аэроупругий отклик");
        Assert.Equal(3, w.ViewTab);
    }

    [AvaloniaFact]
    public async Task Ribbon_Tree_PagesAndProjectFile()
    {
        var w = await Flutter();
        var icons = w.RibbonControl.Commands().Select(c => Ribbon.IconOf(c.Button)?.Kind).ToList();
        Assert.Equal(2, icons.Count(k => k == "aeroelastic"));
        var tags = w.OutlineTags();
        Assert.Contains("aeroelastic", tags);
        Assert.Contains("aeroelastic-report", tags);
        await Run(w, "set setup.unsteady.steps 2", "mesh", "it 2");
        Assert.True(OpenAllPages(w) > 30);
        await Run(w, "aeroelastic vstar 0.55 xa 0.15");
        using var tmp = new TempDir();
        var f = Path.Combine(tmp.Path, "f.a2d");
        await w.SaveAsync(f);
        var w2 = WindowTests.Create();
        await w2.OpenAsync(f);
        var a = w2.CurrentProject.Setup.Aeroelastic;
        Assert.True(a.Enabled);
        Assert.Equal(0.55, a.SpeedIndex);
        Assert.Equal(0.15, a.StaticImbalance);
        w2.Open("aeroelastic");
        Assert.Contains(w2.TaskPanelTexts(), t => t.Contains("граница флаттера: V*_F = ", StringComparison.Ordinal));
    }
}

/// <summary>
/// Подписи таблиц свойств: на всех страницах — русские подписи, а не имена свойств. Прежде подписи
/// нестационарного расчёта, анимации и движения тела лежали в словаре перечислений, и страницы «Время»,
/// «Движение тела» показывали «Enabled», «TimeStep»…
/// </summary>
public class PropertyLabelsTests
{
    [Fact]
    public void EnumLabelKeys_ReferToEnums()
    {
        var types = new[] { typeof(Aero2D.Core.Case.Project).Assembly, typeof(MainWindow).Assembly }
            .SelectMany(a => a.GetTypes()).GroupBy(t => t.Name).ToDictionary(g => g.Key, g => g.ToList());
        var wrong = Aero2D.App.Services.Labels.EnumKeys
            .Where(key => !types.TryGetValue(key[..key.IndexOf('.')], out var ts) || !ts.Any(t => t.IsEnum)).ToList();
        Assert.True(wrong.Count == 0, "Не подписи перечислений: " + string.Join(", ", wrong));
        // и наоборот: подписи свойств — у свойств, а не у значений перечислений (иначе списки показывают сырые имена)
        var notProps = Aero2D.App.Services.Labels.PropKeys
            .Where(key => !types.TryGetValue(key[..key.IndexOf('.')], out var ts) ||
                          !ts.Any(t => !t.IsEnum && t.GetProperty(key[(key.IndexOf('.') + 1)..]) != null)).ToList();
        Assert.True(notProps.Count == 0, "Не подписи свойств: " + string.Join(", ", notProps));
        Assert.True(Aero2D.App.Services.Labels.HasProp(typeof(Aero2D.Core.Solvers.UnsteadySettings), "TimeStep"));
        Assert.True(Aero2D.App.Services.Labels.HasProp(typeof(Aero2D.Core.Aeroelastic.AeroelasticSettings), "SpeedIndex"));
    }

    [AvaloniaFact]
    public async Task AllPages_PropertyGridsHaveLabels()
    {
        var raw = new SortedSet<string>(StringComparer.Ordinal);
        int seen = 0;
        foreach (var tpl in new[] { "subsonic", "pitching", "flutter", "cylinder-re100", "cylinder-heat-inc", "cascade", "rans-sst", "cavity-natural", "cht-tube" })
        {
            var w = WindowTests.Create();
            await Run(w, "template " + tpl);
            foreach (var tag in w.OutlineTags())
            {
                w.Open(tag);
                foreach (var tb in w.TaskPanelControl.GetLogicalDescendants().OfType<TextBlock>().Where(t => t.Parent is PropertyGrid))
                {
                    seen++;
                    if (ToolTip.GetTip(tb) is string name && tb.Text == name) raw.Add($"{tag}: {name}");
                }
            }
        }
        Assert.True(seen > 300, "проверено подписей: " + seen);
        Assert.True(raw.Count == 0, "Подписи без перевода:\n" + string.Join("\n", raw));
    }
}
