using Aero2D.App.Views;
using Aero2D.Core.Conjugate;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.LogicalTree;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>
/// Этап 35 в интерфейсе: страница «Твёрдые тела» (добавление, материал, полость, сетка тела, проверки постановки),
/// температура тела на графике вместе с газом, отчёт и экспорт, команда solid, лента, дерево, проект.
/// </summary>
public class ConjugateStage35UiTests
{
    private static List<T> InPanel<T>(MainWindow w) where T : ILogical =>
        w.TaskPanelControl.GetLogicalDescendants().OfType<T>().ToList();

    private static Control Editor(MainWindow w, string label)
    {
        var tb = InPanel<TextBlock>(w).SingleOrDefault(t => t.Text == label && t.Parent is PropertyGrid)
                 ?? throw new InvalidOperationException(string.Join("|", InPanel<TextBlock>(w).Where(t => t.Parent is PropertyGrid).Select(t => t.Text)));
        var grid = (PropertyGrid)tb.Parent!;
        return grid.Children.OfType<Control>().Single(c => c != tb && Grid.GetRow(c) == Grid.GetRow(tb));
    }

    private static Button PanelButton(MainWindow w, string text) =>
        InPanel<Button>(w).First(b => b.Content is string s && s == text
            || b.GetLogicalDescendants().OfType<TextBlock>().Any(t => t.Text == text));

    private static async Task<MainWindow> Case(string template)
    {
        var w = WindowTests.Create();
        await Run(w, "template " + template);
        var p = w.CurrentProject;
        p.Unstructured.SurfacePoints = 40; p.Unstructured.LayerCount = 4; p.Unstructured.FarfieldRadius = 10; p.Unstructured.MaxCellSize = 3;
        return w;
    }

    [AvaloniaFact]
    public async Task SolidsPage_AddEditMeshAndDelete()
    {
        var w = await Case("cylinder-heat-inc");
        var p = w.CurrentProject;
        await Run(w, "mesh");
        w.Open("solids");
        Assert.Equal("Твёрдые тела (сопряжённый теплообмен)", w.TaskTitleText);
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("В стенке «wall» твёрдого тела нет", StringComparison.Ordinal));
        await DialogTests.Click(w, PanelButton(w, "Добавить твёрдое тело"));
        var z = Assert.Single(p.Setup.Solids);
        Assert.Equal(("wall", SolidMaterial.Steel, true), (z.Zone, z.Material, z.Enabled));
        Assert.Contains("Твёрдое тело «wall»: углеродистая сталь, λ = 45 Вт/(м·К)", w.ConsoleLog);
        Assert.Contains(w.OutlineTips(), t => t.StartsWith("Твёрдые тела — 1 шт.", StringComparison.Ordinal));
        // свой материал — появляется теплопроводность; полость — её радиус и условие
        Assert.DoesNotContain(InPanel<TextBlock>(w), t => t.Text == "Теплопроводность λ, Вт/(м·К)");
        var mat = (ComboBox)Editor(w, "Материал");
        mat.SelectedIndex = 0; // свой
        await WaitIdle(w);
        Assert.Equal(SolidMaterial.Custom, z.Material);
        Assert.Contains(InPanel<TextBlock>(w), t => t.Text == "Теплопроводность λ, Вт/(м·К)");
        ((CheckBox)Editor(w, "Круглая полость")).IsChecked = true;
        await WaitIdle(w);
        Assert.True(z.Cavity);
        Assert.Contains(InPanel<TextBlock>(w), t => t.Text == "Радиус полости, м");
        Assert.Contains(InPanel<TextBlock>(w), t => t.Text == "Температура полости, К");
        ((ComboBox)Editor(w, "Условие в полости")).SelectedIndex = 1;
        await WaitIdle(w);
        Assert.Equal(CavityCondition.HeatFlux, z.CavityCondition);
        Assert.Contains(InPanel<TextBlock>(w), t => t.Text == "Поток из полости в тело, Вт/м²");
        // сетка тела — в журнале и на графике вместе с сеткой газа
        await DialogTests.Click(w, PanelButton(w, "Сетка тела"));
        Assert.Contains("Сетка тела «wall»: ", w.ConsoleLog);
        var solids = w.GraphicsControl.Solids;
        Assert.NotNull(solids);
        var (mesh, values) = Assert.Single(solids!);
        Assert.True(mesh.CellCount > 50);
        Assert.Null(values);
        // проверки постановки на странице
        p.Setup.EnergyEquation = false;
        w.Open("solids");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("требует уравнения энергии", StringComparison.Ordinal));
        // выключение тела флажком и обратно (уравнение энергии включается снова)
        ((CheckBox)Editor(w, "Твёрдое тело в стенке")).IsChecked = false;
        await WaitIdle(w);
        Assert.False(z.Enabled);
        Assert.DoesNotContain(InPanel<TextBlock>(w), t => t.Text == "Материал");
        ((CheckBox)Editor(w, "Твёрдое тело в стенке")).IsChecked = true;
        await WaitIdle(w);
        Assert.True(z.Enabled && p.Setup.EnergyEquation);
        // удаление
        await DialogTests.Click(w, PanelButton(w, "Удалить тело"));
        Assert.Empty(p.Setup.Solids);
        Assert.Contains("Твёрдое тело в стенке «wall» удалено.", w.ConsoleLog);
        w.Open("solids-report");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Твёрдых тел нет", StringComparison.Ordinal));
    }

    [AvaloniaFact]
    public async Task CoupledRun_SolidTemperatureOnPlot_ReportAndExport()
    {
        var w = await Case("cht-tube");
        var p = w.CurrentProject;
        await Run(w, "mesh", "it 40");
        Assert.Contains("температура тела: от ", w.ConsoleLog);
        Assert.Contains("баланс: подведено к телу", w.ConsoleLog);
        var cht = p.Solver!.Conjugate!;
        var sc = Assert.Single(cht.Solids);
        // поле «Температура»: тело раскрашено, шкала — общая для газа и тела
        await Run(w, "contour t");
        var solids = w.GraphicsControl.Solids!;
        var nv = Assert.Single(solids).NodeValues;
        Assert.NotNull(nv);
        Assert.Equal(sc.Mesh.NodeCount, nv!.Length);
        Assert.True(w.GraphicsControl.RangeMax >= nv.Max() - 1e-9);
        Assert.True(w.GraphicsControl.RangeMax > 340); // полость 350 К — горячее газа
        // другое поле — тело серым
        await Run(w, "contour mach");
        Assert.Null(Assert.Single(w.GraphicsControl.Solids!).NodeValues);
        // отчёт и экспорт
        w.Open("solids-report");
        Assert.Equal("Твёрдые тела: температура и баланс", w.TaskTitleText);
        var rep = InPanel<TextBox>(w).Single();
        Assert.Contains("поток из полости", rep.Text);
        Assert.Contains(w.OutlineTips(), t => t.StartsWith("Твёрдые тела — есть", StringComparison.Ordinal));
        await DialogTests.Click(w, PanelButton(w, "Температура"));
        Assert.NotNull(Assert.Single(w.GraphicsControl.Solids!).NodeValues);
        using var tmp = new TempDir();
        var f = Path.Combine(tmp.Path, "solid.csv");
        await Run(w, "export solid " + f);
        var lines = File.ReadAllLines(f);
        Assert.Equal(sc.Mesh.CellCount + 1, lines.Length);
        // команда solid: смена материала — новые параметры при следующем запуске
        await Run(w, "solid material copper", "solid report");
        Assert.Equal(SolidMaterial.Copper, p.Setup.Solids[0].Material);
        Assert.Contains("Твёрдое тело «wall»: медь", w.ConsoleLog);
        await Run(w, "it 2");
        Assert.Equal(390, p.Solver!.Conjugate!.Solids[0].Conductivity);
    }

    [AvaloniaFact]
    public async Task Ribbon_Tree_PagesAndProjectFile()
    {
        var w = await Case("cht-cylinder");
        var icons = w.RibbonControl.Commands().Select(c => Ribbon.IconOf(c.Button)?.Kind).ToList();
        Assert.Equal(2, icons.Count(k => k == "solid"));
        var tags = w.OutlineTags();
        Assert.Contains("solids", tags);
        Assert.Contains("solids-report", tags);
        await Run(w, "mesh", "it 2");
        Assert.True(OpenAllPages(w) > 30);
        await Run(w, "solid source 250 size 0.05");
        using var tmp = new TempDir();
        var f = Path.Combine(tmp.Path, "c.a2d");
        await w.SaveAsync(f);
        var w2 = WindowTests.Create();
        await w2.OpenAsync(f);
        var z = Assert.Single(w2.CurrentProject.Setup.Solids);
        Assert.Equal((SolidMaterial.Copper, 250.0, 0.05), (z.Material, z.HeatSource, z.CellSize));
        w2.Open("solids");
        Assert.Contains(w2.TaskPanelTexts(), t => t.StartsWith("Твёрдое тело «wall»: медь", StringComparison.Ordinal));
    }
}
