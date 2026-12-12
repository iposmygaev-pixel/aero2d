using Aero2D.App.Views;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.Media.Imaging;
using Avalonia.Threading;
using Xunit;

namespace Aero2D.App.Tests;

/// <summary>Лента: у каждой команды есть иконка, иконки рисуются, команды выполняются без ошибок.</summary>
public class RibbonTests
{
    /// <summary>Команды, которые открывают системные диалоги или внешние программы (в тестах не нажимаются).</summary>
    private static readonly HashSet<string> Interactive = new()
    {
        "open", "example", "save", "saveas", "import", "mesh-import", "vtk", "csv", "mesh-export", "image", "info", "exit", "manual", "template",
    };

    [AvaloniaFact]
    public void EveryCommand_HasIcon_ThatDrawsSomething()
    {
        var w = WindowTests.Create();
        var cmds = w.RibbonControl.Commands().ToList();
        Assert.True(cmds.Count > 60, "команд " + cmds.Count);
        Assert.Equal(new[] { "Файл", "Геометрия", "Сетка", "Постановка", "Решение", "Результаты", "Вид", "Справка" }, w.RibbonControl.Titles);
        var kinds = new HashSet<string>();
        foreach (var (tab, b) in cmds)
        {
            var icon = Ribbon.IconOf(b);
            Assert.NotNull(icon);
            Assert.False(string.IsNullOrEmpty(icon!.Kind), tab);
            kinds.Add(icon.Kind);
        }
        foreach (var k in kinds) Assert.True(InkPixels(k) > 20, "пустая иконка " + k);
        Assert.Equal(0, InkPixels(""));
    }

    /// <summary>Число непрозрачных пикселей иконки 32×32.</summary>
    private static int InkPixels(string kind)
    {
        var icon = new IconView(kind, 32);
        icon.Measure(new Size(32, 32)); icon.Arrange(new Rect(0, 0, 32, 32));
        using var bmp = new RenderTargetBitmap(new PixelSize(32, 32));
        bmp.Render(icon);
        var px = new byte[32 * 32 * 4];
        unsafe { fixed (byte* p = px) bmp.CopyPixels(new PixelRect(0, 0, 32, 32), (nint)p, px.Length, 32 * 4); }
        int n = 0;
        for (int i = 3; i < px.Length; i += 4) if (px[i] > 0) n++;
        return n;
    }

    [AvaloniaFact]
    public async Task NonInteractiveCommands_RunWithoutErrors()
    {
        var w = WindowTests.Create();
        w.CurrentProject.IterationsToRun = 3;
        Helpers.Coarse(w.CurrentProject);
        int clicked = 0;
        foreach (var title in w.RibbonControl.Titles.ToList())
        {
            w.RibbonControl.Select(title);
            foreach (var (tab, b) in w.RibbonControl.Commands().Where(c => c.Tab == title || c.Tab == "").ToList())
            {
                if (Interactive.Contains(Ribbon.IconOf(b)!.Kind) || !b.IsEnabled) continue;
                b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
                if (b is Avalonia.Controls.Primitives.ToggleButton t) t.IsChecked = !(t.IsChecked ?? false);
                clicked++;
                for (int i = 0; i < 2000 && w.IsBusy; i++) { Dispatcher.UIThread.RunJobs(); await Task.Delay(5); }
                Assert.False(w.IsBusy, "занято после " + Ribbon.IconOf(b)!.Kind);
            }
        }
        Assert.True(clicked > 40, "нажато " + clicked);
        Assert.NotNull(w.CurrentProject.Mesh);
        WindowTests.AssertNoErrors(w);
    }
}
