using Aero2D.App.Services;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Threading;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Подмена системных диалогов: «Открыть» берёт пути из очереди, «Сохранить» — пишет в папку теста.</summary>
internal sealed class FakeDialogs : IFileDialogs
{
    private readonly string _dir;
    public FakeDialogs(string dir) => _dir = dir;
    public Queue<string?> ToOpen { get; } = new();
    public bool CancelSave { get; set; }
    public List<string> Saved { get; } = new();
    public List<string> Titles { get; } = new();

    public Task<string?> OpenAsync(string title, string filterName, params string[] patterns)
    {
        Titles.Add(title);
        Assert.NotEmpty(patterns);
        return Task.FromResult(ToOpen.Count > 0 ? ToOpen.Dequeue() : null);
    }

    public Task<string?> SaveAsync(string title, string suggestedName, string ext, string? filterName = null)
    {
        Titles.Add(title);
        if (CancelSave) return Task.FromResult<string?>(null);
        var path = Path.Combine(_dir, $"{suggestedName}_{Saved.Count}.{ext}");
        Saved.Add(path);
        return Task.FromResult<string?>(path);
    }
}

/// <summary>Команды, которые идут через диалоги выбора файла, и выбор отрезка мышью.</summary>
public class DialogTests
{
    internal static async Task Click(MainWindow w, Button b)
    {
        b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        for (int i = 0; i < 4000; i++)
        {
            Dispatcher.UIThread.RunJobs();
            await Task.Delay(5);
            if (!w.IsBusy && i > 3) break;
        }
        Assert.False(w.IsBusy);
    }

    /// <summary>Все кнопки ленты с данным значком (на всех вкладках).</summary>
    private static List<Button> RibbonButtons(MainWindow w, string kind) =>
        w.RibbonControl.Commands().Where(c => Ribbon.IconOf(c.Button)?.Kind == kind).Select(c => c.Button)
            .GroupBy(b => b.Tag ?? ToolTip.GetTip(b)?.ToString() ?? b.GetHashCode().ToString(System.Globalization.CultureInfo.InvariantCulture)).Select(g => g.First()).ToList();

    internal static Button TaskButton(MainWindow w, string text)
    {
        Button? found = null;
        void Walk(Avalonia.LogicalTree.ILogical c)
        {
            if (c is Button { Content: string s } b && s == text) found ??= b;
            foreach (var ch in c.LogicalChildren) Walk(ch);
        }
        Walk(w.FindControl<Control>("TaskPanel")!);
        return found ?? throw new InvalidOperationException("нет кнопки «" + text + "»");
    }

    [AvaloniaFact]
    public async Task RibbonFileCommands_ThroughDialogs()
    {
        using var tmp = new TempDir();
        var w = WindowTests.Create();
        var fake = new FakeDialogs(tmp.Path);
        w.Dialogs = fake;
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it 3");

        // сохранить как → открыть
        await Click(w, RibbonButtons(w, "saveas")[0]);
        var a2d = fake.Saved.Last();
        Assert.True(File.Exists(a2d));
        Assert.False(w.Dirty);
        fake.ToOpen.Enqueue(a2d);
        await Click(w, RibbonButtons(w, "open")[0]);
        Assert.Contains("Открыт", w.ConsoleLog);
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it 2");

        // экспорт: все кнопки CSV/VTK/сетки и изображение
        int before = fake.Saved.Count;
        foreach (var kind in new[] { "vtk", "csv", "mesh-export", "image" })
            foreach (var b in RibbonButtons(w, kind)) await Click(w, b);
        var written = fake.Saved.Skip(before).Where(File.Exists).ToList();
        Assert.True(written.Count >= 5, "записано " + written.Count);
        Assert.Contains(written, p => p.EndsWith(".vtk", StringComparison.Ordinal));
        Assert.Contains(written, p => p.EndsWith(".png", StringComparison.Ordinal));
        Assert.Contains("Поляра ещё не рассчитана.", w.ConsoleLog); // поляра не считалась — диалог не открывается
        var msh = written.First(p => p.EndsWith(".msh", StringComparison.Ordinal));

        // импорт сетки через диалог
        fake.ToOpen.Enqueue(msh);
        await Click(w, RibbonButtons(w, "mesh-import")[0]);
        Assert.Equal(MeshKind.Imported, w.CurrentProject.MeshKind);
        Assert.NotNull(w.CurrentProject.Mesh);

        // контур профиля из файла координат
        var dat = tmp.File("naca0012.dat");
        var pts = new List<string> { "naca0012" };
        for (int i = 0; i <= 40; i++)
        {
            double x = 0.5 * (1 + Math.Cos(Math.PI * i / 40)), y = 0.6 * (0.2969 * Math.Sqrt(x) - 0.126 * x - 0.3516 * x * x + 0.2843 * x * x * x - 0.1036 * x * x * x * x);
            pts.Add(FormattableString.Invariant($"{x:F6} {y:F6}"));
        }
        for (int i = 39; i >= 0; i--) { var s = pts[i + 1].Split(' '); pts.Add(s[0] + " " + (-double.Parse(s[1], System.Globalization.CultureInfo.InvariantCulture)).ToString("F6", System.Globalization.CultureInfo.InvariantCulture)); }
        File.WriteAllLines(dat, pts);
        await w.NewFromTemplateAsync("subsonic");
        fake.ToOpen.Enqueue(dat);
        await Click(w, RibbonButtons(w, "import")[0]);
        Assert.Equal(BodySource.Points, w.CurrentProject.Bodies[0].Source);
        Assert.Equal("naca0012", w.CurrentProject.Bodies[0].Name);
        await Run(w, "import-dat " + dat, "import-dat");
        Assert.Contains("Укажите путь к файлу координат.", w.ConsoleLog);

        // отказ в диалоге — ничего не происходит
        int saved = fake.Saved.Count;
        fake.CancelSave = true;
        await Click(w, RibbonButtons(w, "saveas")[0]);
        await Click(w, RibbonButtons(w, "image")[0]);
        await Click(w, RibbonButtons(w, "open")[0]);
        await Click(w, RibbonButtons(w, "mesh-import")[0]);
        await Click(w, RibbonButtons(w, "import")[0]);
        Assert.Equal(saved, fake.Saved.Count);
        Assert.Contains(fake.Titles, t => t.Contains("Импорт сетки"));
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task LinePlot_PickWithMouse_ExportCsv_AndStreamlineRake()
    {
        using var tmp = new TempDir();
        var w = WindowTests.Create();
        var fake = new FakeDialogs(tmp.Path);
        w.Dialogs = fake;
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it 3");
        var g = w.GraphicsControl;

        void ClickAt(double dx, double dy)
        {
            var c = g.TranslatePoint(new Point(g.Bounds.Width / 2 + dx, g.Bounds.Height / 2 + dy), w)!.Value;
            w.MouseDown(c, MouseButton.Left); w.MouseUp(c, MouseButton.Left);
            Dispatcher.UIThread.RunJobs();
        }

        w.Open("line-plot");
        await Click(w, TaskButton(w, "Задать мышью"));
        Assert.Contains("начало отрезка", w.StatusLine);
        await Task.Delay(600); // не двойной щелчок
        ClickAt(-150, -80);
        Assert.Contains("конец отрезка", w.StatusLine);
        await Task.Delay(600);
        ClickAt(150, -80);
        Assert.Equal("Отрезок задан", w.StatusLine);
        Assert.Contains("График вдоль линии:", w.ConsoleLog);
        Assert.Equal(2, w.ViewTab);

        w.Open("line-plot");
        await Click(w, TaskButton(w, "Экспорт CSV…"));
        var csv = fake.Saved.Single();
        Assert.StartsWith("﻿s;x;y;", File.ReadAllText(csv));
        Assert.True(File.ReadAllLines(csv).Length > 10);

        // гребёнка линий тока; Esc отменяет выбор
        w.Open("streamlines");
        await Click(w, TaskButton(w, "Задать гребёнку мышью"));
        w.KeyPressQwerty(PhysicalKey.Escape, RawInputModifiers.None);
        Assert.Equal("Выбор отрезка отменён", w.StatusLine);
        await Click(w, TaskButton(w, "Задать гребёнку мышью"));
        await Task.Delay(600);
        ClickAt(-200, -100);
        await Task.Delay(600);
        ClickAt(-200, 100);
        for (int i = 0; i < 400 && !w.ConsoleLog.Contains("Линии тока:"); i++) { Dispatcher.UIThread.RunJobs(); await Task.Delay(10); }
        Assert.Contains("Линии тока:", w.ConsoleLog);
        await Click(w, TaskButton(w, "Убрать"));
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task AnimationExport_PlayStep_ThroughDialogs()
    {
        using var tmp = new TempDir();
        var w = WindowTests.Create();
        var fake = new FakeDialogs(tmp.Path);
        w.Dialogs = fake;
        await w.NewFromTemplateAsync("pitching");
        var p = w.CurrentProject;
        Coarse(p);
        p.Setup.Unsteady.Steps = 3; p.Setup.Unsteady.InnerIterations = 2;
        await Run(w, "mesh", "init", "it");
        w.Open("animation");
        await Click(w, TaskButton(w, "◀"));
        await Click(w, TaskButton(w, "▶"));
        var play = TaskButton(w, "▶ Воспроизвести");
        await Click(w, play);
        Assert.Equal("❚❚ Пауза", play.Content);
        await Task.Delay(400); Dispatcher.UIThread.RunJobs();
        await Click(w, play);
        await Click(w, TaskButton(w, "Сохранить GIF…"));
        await Click(w, TaskButton(w, "Кадры PNG…"));
        Assert.Equal(2, fake.Saved.Count);
        Assert.True(File.Exists(fake.Saved[0]));
        Assert.Equal(3, Directory.GetFiles(tmp.Path, "*.png").Length);
        await Click(w, TaskButton(w, "Текущее решение"));
        w.Open("animation");
        await Click(w, TaskButton(w, "Удалить кадры"));
        await Run(w, "anim");
        Assert.Contains("Записано кадров: 0", w.ConsoleLog);
        WindowTests.AssertNoErrors(w);
    }
}
