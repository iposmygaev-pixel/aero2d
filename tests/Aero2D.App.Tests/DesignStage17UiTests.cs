using Aero2D.Core.Case;
using Aero2D.Core.Design;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 17 в интерфейсе: серии, чувствительность, оптимизация формы.</summary>
public class DesignStage17UiTests
{
    [AvaloniaFact]
    public async Task Series_PageCommandAndExport()
    {
        using var tmp = new TempDir();
        var w = WindowTests.Create();
        await Run(w, "template subsonic");
        var p = w.CurrentProject;
        Coarse(p);
        await Run(w, "mesh");
        w.Open("series");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Серия расчётов"));
        p.Series.IterationsPerPoint = 30;
        await Run(w, "series mach 0.3 0.4 0.1");
        Assert.Equal(2, p.SeriesResult.Count);
        Assert.Equal(SeriesParameter.Mach, p.SeriesResultParameter);
        w.Open("series");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Показать график"));
        await w.ExportAsync("series", tmp.File("s.csv"));
        Assert.True(File.Exists(tmp.File("s.csv")));
        await Run(w, "series nope");
        Assert.Contains("Параметр серии:", w.ConsoleLog);
        p.Series.Values = "abc";
        w.Open("series");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains('⚠'));
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Sensitivity_And_Optimization()
    {
        using var tmp = new TempDir();
        var w = WindowTests.Create();
        await Run(w, "template subsonic");
        var p = w.CurrentProject;
        Coarse(p);
        await Run(w, "sensitivity cd"); // нет решения
        Assert.Contains("Нет решения", w.ConsoleLog);
        await w.ExportAsync("sensitivity", tmp.File("none.csv"));
        Assert.Contains("ещё не рассчитана", w.ConsoleLog);
        await Run(w, "mesh", "it 150", "sensitivity cl");
        Assert.NotNull(p.Sensitivity);
        Assert.Equal(DesignObjective.Lift, p.SensitivityObjective);
        Assert.NotNull(w.GraphicsControl.Hairs);
        w.Open("sensitivity");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Наибольшая по модулю"));
        await w.ExportAsync("sensitivity", tmp.File("sens.csv"));
        Assert.True(File.Exists(tmp.File("sens.csv")));
        await Run(w, "sensitivity xx");
        Assert.Contains("Величина: cl", w.ConsoleLog);

        p.OptimizationSettings.FlowIterations = 60;
        p.OptimizationSettings.BumpsPerSide = 3;
        await Run(w, "optimize 1 cd adjoint");
        Assert.NotNull(p.Optimization);
        Assert.NotNull(w.GraphicsControl.Overlays);
        Assert.Equal(2, w.GraphicsControl.Overlays!.Count);
        w.Open("optimize");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Формы на графике"));
        await w.ExportAsync("optimization", tmp.File("opt.csv"));
        Assert.True(File.Exists(tmp.File("opt.csv")));
        w.ApplyOptimized();
        Assert.Equal(BodySource.Points, p.Bodies[0].Source);
        Assert.Equal(p.Optimization!.FinalWall.Length, p.Bodies[0].Points.Count);
        await Run(w, "optimize zz");
        Assert.Contains("Неизвестный параметр", w.ConsoleLog);
        // переключение вида сбрасывает наложения
        await Run(w, "contour p");
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task DesignPages_InOutlineAndValidation()
    {
        var w = WindowTests.Create();
        var tags = w.OutlineTags();
        Assert.Contains("series", tags);
        Assert.Contains("sensitivity", tags);
        Assert.Contains("optimize", tags);
        w.CurrentProject.OptimizationSettings.DesignIterations = 0;
        w.Open("optimize");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains('⚠'));
        await Run(w, "optimize");
        Assert.Contains("Сначала постройте сетку", w.ConsoleLog);
        w.Open("sensitivity");
        WindowTests.AssertNoErrors(w);
    }
}
