using Aero2D.Core.Case;
using Aero2D.Core.Design;
using Aero2D.Core.Geometry;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 23 в интерфейсе: оптимизация механизации, перенос оптимизированной формы в геометрию.</summary>
public class DesignStage23UiTests
{
    [AvaloniaFact]
    public async Task FlapOptimize_PageCommandAndExport()
    {
        using var tmp = new TempDir();
        var w = WindowTests.Create();
        Assert.Contains("flap-optimize", w.OutlineTags());
        // без механизации — предупреждение на странице и отказ команды
        w.Open("flap-optimize");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("⚠") && t.Contains("механизация не задана"));
        await Run(w, "optimize-flap");
        Assert.Contains("механизация не задана", w.ConsoleLog);

        await Run(w, "template flap1");
        var p = w.CurrentProject;
        Coarse(p);
        p.Unstructured.FarfieldRadius = 8;
        p.HighLift.PointsPerSide = 40;
        p.HighLift.Apply(p);
        var o = p.HighLiftOptimizationSettings;
        o.FlowIterations = 80; o.ForceTolerance = 1e-2;
        await Run(w, "optimize-flap 2 flap");
        Assert.NotNull(p.HighLiftOptimization);
        Assert.Equal(2, p.HighLiftOptimization!.Evaluations.Count);
        Assert.Equal(new[] { SeriesParameter.FlapDeflection }, p.HighLiftOptimization.Parameters);
        Assert.NotNull(p.Solver);
        Assert.Contains("Оптимизация механизации: 2 расчётов", w.ConsoleLog);
        w.Open("flap-optimize");
        var texts = w.TaskPanelTexts();
        Assert.Contains(texts, t => t.Contains("поиск по образцу"));
        Assert.Contains(texts, t => t.Contains("История"));
        await w.ExportAsync("flapopt", tmp.File("flap.csv"));
        Assert.Equal(3, File.ReadAllLines(tmp.File("flap.csv")).Length);
        await Run(w, "optimize-flap wing");
        Assert.Contains("Неизвестный параметр оптимизации механизации", w.ConsoleLog);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task ApplyShape_CommandAndUndo()
    {
        var w = WindowTests.Create();
        await Run(w, "template subsonic");
        var p = w.CurrentProject;
        Coarse(p);
        await Run(w, "apply-shape");
        Assert.Contains("ещё не выполнялась", w.ConsoleLog);
        await Run(w, "mesh", "it 120");
        p.OptimizationSettings.FlowIterations = 60;
        p.OptimizationSettings.BumpsPerSide = 3;
        await Run(w, "optimize 1 cd adjoint");
        var r = p.Optimization!;
        await Run(w, "apply-shape cst 6");
        Assert.Contains("профилем CST степени 6", w.ConsoleLog);
        Assert.Equal(BodySource.Cst, p.Bodies[0].Source);
        Assert.Null(p.Mesh);
        Assert.True(r.FinalWall.Max(q => HighLiftSpec.Distance(p.Bodies[0].Build(), q)) < 2e-3);
        await Run(w, "apply-shape xx");
        Assert.Contains("Формат: apply-shape", w.ConsoleLog);
        await Run(w, "apply-shape");
        Assert.Equal(BodySource.Points, w.CurrentProject.Bodies[0].Source);
        await Run(w, "undo");
        Assert.Equal(BodySource.Cst, w.CurrentProject.Bodies[0].Source);
        w.Open("optimize");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Форму в геометрию (CST)"));
        WindowTests.AssertNoErrors(w);
    }
}
