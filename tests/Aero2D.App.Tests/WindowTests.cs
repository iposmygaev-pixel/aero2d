using Avalonia.Headless.XUnit;
using Xunit;

namespace Aero2D.App.Tests;

public class WindowTests
{
    internal static MainWindow Create()
    {
        var w = new MainWindow();
        w.Show();
        return w;
    }

    internal static void AssertNoErrors(MainWindow w)
    {
        var errors = w.ConsoleLog.Split('\n').Where(l => l.Contains("ОШИБКА")).ToList();
        Assert.True(errors.Count == 0, string.Join("\n", errors));
    }

    [AvaloniaFact]
    public void Window_Starts_WithVersionInTitle_AndProjectOutline()
    {
        var w = Create();
        Assert.StartsWith("Aero2D " + MainWindow.AppVersion, w.Title);
        Assert.Matches(@"^\d+\.\d+\.\d+$", MainWindow.AppVersion);
        var tags = w.OutlineTags();
        foreach (var t in new[] { "geometry", "mesh", "general", "models", "run", "contours", "animation", "motion" })
            Assert.Contains(t, tags);
        Assert.Equal("geometry", w.CurrentPage);
        Assert.Contains("help", w.ConsoleLog);
        AssertNoErrors(w);
    }
}
