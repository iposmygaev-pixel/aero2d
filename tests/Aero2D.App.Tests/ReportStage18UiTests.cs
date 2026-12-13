using Aero2D.Core.Post;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 18 в интерфейсе: отчёт, сравнение двух расчётов, эксперимент на графиках, MP4.</summary>
public class ReportStage18UiTests
{
    private static async Task<MainWindow> Solved(TempDir tmp, int it = 60)
    {
        var w = WindowTests.Create();
        w.Dialogs = new FakeDialogs(tmp.Path);
        await Run(w, "template subsonic");
        Coarse(w.CurrentProject);
        await Run(w, "mesh", $"it {it}");
        return w;
    }

    [AvaloniaFact]
    public async Task Report_HtmlFromPageAndCommand()
    {
        using var tmp = new TempDir();
        var w = await Solved(tmp);
        await Run(w, "contour p", "report " + tmp.File("r.html"));
        var html = File.ReadAllText(tmp.File("r.html"));
        Assert.Contains("Постановка", html);
        Assert.Contains("data:image/png;base64", html); // снимок графики
        Assert.Contains("Невязки", html);
        w.Open("report");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Отчёт одним файлом"));
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Сохранить HTML…"));
        Assert.Single(Directory.GetFiles(tmp.Path, "*_report_*.html"));
        await Run(w, "report");
        Assert.Contains("Укажите файл", w.ConsoleLog);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Report_PdfOrHtmlFallback()
    {
        using var tmp = new TempDir();
        var w = await Solved(tmp, 20);
        await Run(w, "report " + tmp.File("r.pdf"));
        if (ExternalTools.FindBrowser() != null) Assert.True(File.Exists(tmp.File("r.pdf")));
        else
        {
            Assert.True(File.Exists(tmp.File("r.html")));
            Assert.Contains("PDF не создан", w.ConsoleLog);
        }
    }

    [AvaloniaFact]
    public async Task Compare_TableDifferenceAndCp()
    {
        using var tmp = new TempDir();
        var w = await Solved(tmp);
        await w.SaveAsync(tmp.File("a.a2d"));
        await Run(w, "aoa 4", "it 60");
        await Run(w, "compare diff");
        Assert.Contains("Сначала откройте", w.ConsoleLog);
        await Run(w, "compare " + tmp.File("a.a2d"));
        Assert.Contains("одна сетка", w.ConsoleLog);
        Assert.Contains("compare", w.OutlineTags());
        w.Open("compare");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("B − A"));
        await Run(w, "compare diff mach");
        Assert.StartsWith("Разность B − A", w.GraphicsControl.Title);
        await Run(w, "compare cp");
        Assert.Contains(w.XyPlotControl.Series, s => s.Dashed);
        await Run(w, "report " + tmp.File("c.html"));
        Assert.Contains("Сравнение", File.ReadAllText(tmp.File("c.html")));
        await Run(w, "compare diff nope");
        Assert.Contains("Поле:", w.ConsoleLog);
        await Run(w, "compare");
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Разность B − A"));
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Cp: A и B"));
        await Run(w, "compare off");
        Assert.Contains("Сравнение закрыто", w.ConsoleLog);
        await Run(w, "compare " + tmp.File("нет.a2d"));
        Assert.Contains("Сравнение невозможно", w.ConsoleLog);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Experiments_LoadOverlayAndRemove()
    {
        using var tmp = new TempDir();
        File.WriteAllText(tmp.File("cp.csv"), "x;Cp\n0;1\n0,3;-0,4\n0,9;0,1\n");
        File.WriteAllText(tmp.File("cl.csv"), "a cl\n0 0\n2 0.2\n");
        File.WriteAllText(tmp.File("bad.csv"), "a;b\nx;y\n");
        var w = WindowTests.Create();
        await Run(w, "template subsonic");
        await Run(w, "exp " + tmp.File("cp.csv")); // без решения — только точки
        Assert.Single(w.CurrentProject.Experiments);
        Assert.Contains(w.XyPlotControl.Series, s => !s.Line && s.Markers);
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "it 40", "exp " + tmp.File("cp.csv") + " cp", "cp");
        Assert.Contains(w.XyPlotControl.Series, s => s.Name == "cp" && !s.Line);
        await Run(w, "exp " + tmp.File("cl.csv") + " cl", "polar 0 2 2");
        Assert.Contains(w.XyPlotControl.Series, s => s.Name == "cl" && !s.Line);
        foreach (var t in new[] { "cf", "cd", "cm", "clcd", "series" }) await Run(w, "exp " + tmp.File("cl.csv") + " " + t);
        await Run(w, "exp " + tmp.File("bad.csv"));
        Assert.Contains("Файл не прочитан", w.ConsoleLog);
        w.Open("experiments");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Загружено"));
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Показать"));
        await DialogTests.Click(w, DialogTests.TaskButton(w, "✕"));
        await Run(w, "exp");
        await Run(w, "exp clear");
        Assert.Empty(w.CurrentProject.Experiments);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Animation_Mp4()
    {
        using var tmp = new TempDir();
        var w = WindowTests.Create();
        w.Dialogs = new FakeDialogs(tmp.Path);
        await w.NewFromTemplateAsync("pitching");
        var p = w.CurrentProject;
        Coarse(p);
        p.Setup.Unsteady.Steps = 3; p.Setup.Unsteady.InnerIterations = 2;
        await Run(w, "mesh", "init", "it", "anim mp4 " + tmp.File("a.mp4"));
        if (ExternalTools.FindFfmpeg() != null)
        {
            Assert.True(new FileInfo(tmp.File("a.mp4")).Length > 0);
            w.Open("animation");
            await DialogTests.Click(w, DialogTests.TaskButton(w, "Видео MP4…"));
            Assert.Single(Directory.GetFiles(tmp.Path, "*_anim_*.mp4"));
        }
        else Assert.Contains("ffmpeg", w.ConsoleLog);
        WindowTests.AssertNoErrors(w);
    }
}
