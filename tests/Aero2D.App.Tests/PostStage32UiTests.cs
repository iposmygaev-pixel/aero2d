using Aero2D.App.Views;
using Aero2D.Core.Case;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Threading;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>
/// Этап 32 в интерфейсе: поля пользователя (страница, команда calc, контуры и график вдоль линии), зонды (страница,
/// команды, маркеры на графике, история, спектр, CSV) и интегралы (страница, команда integrate), узлы дерева и лента.
/// </summary>
public class PostStage32UiTests
{
    private static TextBox Box(MainWindow w, string watermark)
    {
        TextBox? found = null;
        void Walk(Avalonia.LogicalTree.ILogical c)
        {
            if (c is TextBox { Watermark: { } wm } t && wm == watermark) found ??= t;
            foreach (var ch in c.LogicalChildren) Walk(ch);
        }
        Walk(w.TaskPanelControl);
        return found ?? throw new InvalidOperationException("нет поля «" + watermark + "»");
    }

    private static string ResultText(MainWindow w) =>
        w.TaskPanelControl.Children.OfType<TextBox>().Single(t => Equals(t.Tag, "integral-result")).Text ?? "";

    private static ComboBox FirstCombo(MainWindow w)
    {
        ComboBox? found = null;
        void Walk(Avalonia.LogicalTree.ILogical c)
        {
            if (c is ComboBox cb) found ??= cb;
            foreach (var ch in c.LogicalChildren) Walk(ch);
        }
        Walk(w.TaskPanelControl);
        return found ?? throw new InvalidOperationException("нет списка");
    }

    private static async Task<MainWindow> Subsonic(int iterations)
    {
        var w = WindowTests.Create();
        await Run(w, "template subsonic");
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it " + iterations);
        return w;
    }

    [AvaloniaFact]
    public async Task Calc_PageAndCommand_ContoursLinePlot_EditDelete()
    {
        var w = await Subsonic(5);
        var p = w.CurrentProject;
        w.Open("calc");
        Assert.Contains("Полей пока нет — задайте первое ниже.", w.TaskPanelTexts());
        // ошибка имени и выражения — сообщение на странице, поле не добавлено
        Box(w, "имя: буквы, цифры, _").Text = "1bad";
        Box(w, "например, (p0 - p_inf)/q_inf").Text = "cp*";
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Проверить"));
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Имя «1bad»", StringComparison.Ordinal));
        Box(w, "имя: буквы, цифры, _").Text = "cpt";
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Добавить"));
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("(позиция"));
        Assert.Empty(p.Setup.CustomFields);
        Box(w, "например, (p0 - p_inf)/q_inf").Text = "(p0 - p_inf)/q_inf";
        Box(w, "например, Па").Text = "-";
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Сохранить и показать"));
        Assert.Single(p.Setup.CustomFields);
        Assert.Equal("cpt, -", w.GraphicsControl.Title);
        Assert.Contains("cpt = (p0 - p_inf)/q_inf", w.ConsoleLog);
        Assert.Contains("calc", w.OutlineTags());

        // команда: поле со ссылкой на другое, круг ссылок запрещён, удаление используемого — нельзя
        await Run(w, "calc dp = cpt*q_inf [Па]");
        Assert.Contains("Поле задано: dp = cpt*q_inf [Па]; в ячейках от", w.ConsoleLog);
        await Run(w, "calc cpt = dp/q_inf");
        Assert.Contains("Поля ссылаются друг на друга по кругу: cpt → dp → cpt", w.ConsoleLog);
        await Run(w, "calc del cpt");
        Assert.Contains("Поле «cpt» используется в «dp» — сначала измените или удалите его", w.ConsoleLog);
        Assert.Equal(2, p.Setup.CustomFields.Count);
        await Run(w, "calc");
        Assert.Contains("  dp = cpt*q_inf [Па]", w.ConsoleLog);

        // контуры: поле в списке, показ командой; график вдоль линии — по полю пользователя
        w.Open("contours");
        var combo = FirstCombo(w);
        Assert.Contains("Поле: dp, Па", combo.Items.Cast<string>());
        await Run(w, "contour dp");
        Assert.Equal("dp, Па", w.GraphicsControl.Title);
        var cv = w.GraphicsControl.CellValues!;
        var s = p.Solver!;
        for (int c = 0; c < p.Mesh!.CellCount; c += 97)
            Assert.Equal(Aero2D.Core.Post.Fields.CellValue(s, Aero2D.Core.Post.FieldKind.TotalPressure, c) - p.Setup.Reference.Pressure, cv[c], 6);
        await Run(w, "line -0.5 0.2 1.5 0.2 50");
        Assert.StartsWith("dp, Па вдоль линии", w.XyPlotControl.Title);
        combo.SelectedIndex = 0; // встроенная величина
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Показать"));
        Assert.NotEqual("dp, Па", w.GraphicsControl.Title);

        // правка со страницы: «Изменить» → новое выражение; переименование используемого поля запрещено
        w.Open("calc");
        var edit = DialogTests.TaskButton(w, "Изменить"); // первое поле — cpt
        await DialogTests.Click(w, edit);
        Assert.Contains("Правка поля «cpt»", w.TaskPanelTexts());
        Box(w, "имя: буквы, цифры, _").Text = "cpt2";
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Сохранить"));
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Поле «cpt» используется в «dp»", StringComparison.Ordinal));
        await Run(w, "calc del dp", "calc del cpt");
        Assert.Empty(p.Setup.CustomFields);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Probes_PageCommandsMarkers_HistoryAndCsv()
    {
        using var tmp = new TempDir();
        var w = await Subsonic(3);
        var p = w.CurrentProject;
        w.Open("probes");
        Assert.Contains("Зондов пока нет — задайте точку ниже или щёлкните по графике.", w.TaskPanelTexts());
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Добавить"));
        Assert.Single(p.Setup.Probes);
        Assert.Equal("p1", p.Setup.Probes[0].Name);
        // маркеры: зонд и точка следующего
        Assert.NotNull(w.GraphicsControl.Markers);
        Assert.Contains(w.GraphicsControl.Markers!, m => m.Label == "p1" && m.Selected);
        await Run(w, "probe add up 0.5 0.3 vmag/v_inf", "probe add up 0 0", "probe add far 1e6 0", "probe add bad 0 0 p+");
        Assert.Contains("Зонд «up» уже есть", w.ConsoleLog);
        Assert.Contains("(позиция 3)", w.ConsoleLog);
        Assert.Equal(3, p.Setup.Probes.Count);
        await Run(w, "it 4");
        var tr = p.Solver!.Probes.Find("up")!;
        Assert.Equal(4, tr.Values.Count);
        Assert.InRange(tr.Last, 0.8, 1.5);
        await Run(w, "probe");
        Assert.Contains("  far        (1E+06; 0)  p  — точка вне расчётной области", w.ConsoleLog);
        Assert.Matches(@"up +\(0\.5; 0\.3\)  vmag/v_inf  = [\d.]+  \(4 итер\.\)", w.ConsoleLog);

        await Run(w, "probe plot up");
        Assert.Equal("Зонд up: vmag/v_inf", w.XyPlotControl.Title);
        Assert.Equal("Итерация", w.XyPlotControl.XLabel);
        Assert.Equal(4, w.XyPlotControl.Series.Single().Points.Count);
        await Run(w, "probe spectrum up");
        Assert.Contains("Спектр строится по истории нестационарного расчёта (по времени)", w.ConsoleLog);

        string csv = tmp.File("probes.csv");
        await Run(w, "probe csv " + csv);
        var lines = File.ReadAllLines(csv);
        Assert.Equal("iter;p1: p;up: vmag/v_inf;far: p", lines[0].TrimStart('\uFEFF'));
        Assert.Equal(5, lines.Length);

        // страница: строки зондов со значениями, удаление; дерево показывает число зондов
        w.Open("probes");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("up  (0.5; 0.3)  vmag/v_inf = ", StringComparison.Ordinal));
        Assert.Contains("far  (1E+06; 0)  p — вне области", w.TaskPanelTexts());
        await Run(w, "probe del far");
        Assert.Equal(2, p.Setup.Probes.Count);
        w.Open("forces");
        Assert.Null(w.GraphicsControl.Markers); // маркеры — только на странице зондов
        await Run(w, "probe del all");
        Assert.Empty(p.Setup.Probes);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Probes_Unsteady_SpectrumGivesStrouhal()
    {
        var w = WindowTests.Create();
        await Run(w, "template cylinder-re100");
        var p = w.CurrentProject;
        Coarse(p);
        p.Setup.Unsteady.Steps = 20;
        p.Setup.Unsteady.InnerIterations = 2;
        await Run(w, "mesh", "init", "probe add wake 3 0.5 v", "it 1");
        var tr = p.Solver!.Probes.Find("wake")!;
        Assert.True(tr.ByTime);
        Assert.Equal(20, tr.Values.Count);
        await Run(w, "probe plot wake");
        Assert.Equal("Время, с", w.XyPlotControl.XLabel);
        await Run(w, "probe spectrum wake");
        Assert.Contains("Зонд «wake» (v): пик спектра f = ", w.ConsoleLog);
        Assert.Contains("St = f·L/V = ", w.ConsoleLog);
        Assert.Equal("Частота, Гц", w.XyPlotControl.XLabel);
        Assert.Equal(2, w.XyPlotControl.Series.Count);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Integrals_PageAndCommand()
    {
        var w = await Subsonic(10);
        var p = w.CurrentProject;
        var s = p.Solver!;
        w.Open("integrals");
        Assert.Contains("integrals", w.OutlineTags());
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Вычислить"));
        Assert.Contains("Длина: ", ResultText(w));
        // интеграл p·nx по стенке = сила давления по x (как в отчёте сил)
        await Run(w, "integrate zone wall p*nx");
        Assert.Contains("Зона «wall», p*nx: длина ", w.ConsoleLog);
        Assert.Equal(s.Forces().Fx, w.LastIntegral!.Integral, 6);
        await Run(w, "integrate line -1 -1 -1 1 rho*u");
        Assert.Contains("расход ", w.ConsoleLog);
        await Run(w, "integrate area 0 -1 1 1 1", "integrate area", "integrate foo", "integrate zone nowhere");
        Assert.Contains("площадь ", w.ConsoleLog);
        Assert.Contains("Зоны «nowhere» нет: ", w.ConsoleLog);
        // страница: прямоугольник на графике пунктиром, отрезок — линией выборки
        w.Open("integrals");
        FirstCombo(w).SelectedIndex = 2;
        Dispatcher.UIThread.RunJobs();
        Assert.NotNull(w.GraphicsControl.Overlays);
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Вычислить"));
        Assert.Contains("Площадь: ", ResultText(w));
        FirstCombo(w).SelectedIndex = 1;
        Dispatcher.UIThread.RunJobs();
        Assert.NotNull(w.GraphicsControl.ProbeLine);
        Assert.Null(w.GraphicsControl.Overlays);
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Вычислить"));
        Assert.Contains("Расход: ", ResultText(w));
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Ribbon_HasPostCommands_AndPagesOpen()
    {
        var w = WindowTests.Create();
        var icons = w.RibbonControl.Commands().Select(c => Ribbon.IconOf(c.Button)?.Kind).ToHashSet();
        foreach (var k in new[] { "calc", "probe", "integral", "spectrum" }) Assert.Contains(k, icons);
        await Run(w, "template subsonic");
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it 2", "calc m2 = mach^2", "probe add a 0.5 0.2");
        var tags = w.OutlineTags();
        Assert.Contains("probes", tags);
        Assert.True(OpenAllPages(w) > 30);
        // проект с полями и зондами сохраняется и открывается
        using var tmp = new TempDir();
        string path = tmp.File("post.a2d");
        await w.SaveAsync(path);
        var w2 = WindowTests.Create();
        await w2.OpenAsync(path);
        Assert.Equal("mach^2", w2.CurrentProject.Setup.CustomFields.Single().Expression);
        Assert.Equal("a", w2.CurrentProject.Setup.Probes.Single().Name);
        WindowTests.AssertNoErrors(w);
    }
}
