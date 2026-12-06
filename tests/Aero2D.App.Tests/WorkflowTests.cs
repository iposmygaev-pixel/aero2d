using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Сценарии работы через консоль и дерево: сетка → инициализация → расчёт → результаты → экспорт.</summary>
public class WorkflowTests
{
    private static async Task<MainWindow> Solved(string template = "subsonic", int iterations = 5)
    {
        var w = WindowTests.Create();
        await w.NewFromTemplateAsync(template);
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it " + iterations);
        Assert.NotNull(w.CurrentProject.Solver);
        return w;
    }

    [AvaloniaFact]
    public async Task SteadyWorkflow_MeshInitIterate_AndAllPages()
    {
        var w = await Solved();
        var s = w.CurrentProject.Solver!;
        Assert.Equal(5, s.Iteration);
        Assert.Contains("Сетка построена", w.ConsoleLog);
        Assert.Contains("Решение инициализировано", w.ConsoleLog);
        await Run(w, "check", "forces");
        Assert.Contains("Проверка пройдена", w.ConsoleLog);
        Assert.Contains("Cl  =", w.ConsoleLog);
        int pages = OpenAllPages(w);
        Assert.True(pages > 25, "страниц " + pages);
    }

    [AvaloniaFact]
    public async Task ResultsCommands_Contours_Vectors_Lines_Streamlines()
    {
        var w = await Solved();
        await Run(w, "contour cp", "contour mach", "contour p0", "contour vort", "contour oq", "contour skew", "contour ar",
            "vectors", "cp", "cp wall", "line -0.5 0.1 1.5 0.1 20", "stream 4", "massflow", "massflow farfield", "panel 2", "fit");
        WindowTests.AssertNoErrors(w);
        Assert.Contains("Cl =", w.ConsoleLog); // отчёт панельного метода
        await w.Execute("contour nope");
        Assert.Contains("Укажите поле", w.ConsoleLog);
    }

    [AvaloniaFact]
    public async Task SetupCommands_ChangeProject_AndContinueFromField()
    {
        var w = await Solved();
        await Run(w, "aoa 3", "mach 0.4", "cfl 5 50", "flux hllc", "threads 2", "it 2");
        var p = w.CurrentProject;
        Assert.All(p.Setup.Boundaries.Where(b => b.Type == BcType.PressureFarfield), b => { Assert.Equal(3, b.FlowAngleDeg); Assert.Equal(0.4, b.Mach); });
        Assert.Equal(FluxScheme.Hllc, p.Setup.Methods.Flux);
        Assert.Equal(2, p.Setup.Controls.Threads);
        Assert.Contains("расчёт продолжается с текущего поля", w.ConsoleLog);
        await Run(w, "flux roe", "flux rusanov", "flux ausm", "threads 0");
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task ConsoleErrors_AreReported_NotThrown()
    {
        var w = WindowTests.Create();
        await Run(w, "", "nosuch", "line 1 2", "it abc", "forces", "massflow", "vectors", "contour cp", "export vtk", "export-mesh",
            "vtk", "check", "anim", "anim gif x.gif", "export polar x.csv", "export bad x.csv", "stop");
        var log = w.ConsoleLog;
        Assert.Contains("Неизвестная команда", log);
        Assert.Contains("Не хватает аргументов", log);
        Assert.Contains("Неверный аргумент", log);
        Assert.Contains("Нет решения", log);
        Assert.Contains("Сетки нет", log);
        Assert.Contains("Поляра ещё не рассчитана", log);
        Assert.Contains("Неизвестный вид экспорта", log);
        Assert.Contains("Нет записанных кадров", log);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Help_ListsEveryCommand_AndClearEmptiesConsole()
    {
        var w = WindowTests.Create();
        await Run(w, "help", "template");
        foreach (var c in new[] { "mesh", "check", "init", "polar", "motion", "massflow", "export vtk", "anim", "undo", "redo" })
            Assert.Contains("  " + c, w.ConsoleLog);
        foreach (var t in CaseTemplates.All) Assert.Contains(t.Id, w.ConsoleLog);
        await w.Execute("clear");
        Assert.Equal("", w.ConsoleLog);
    }

    [AvaloniaFact]
    public async Task Export_AllKinds_WriteFiles()
    {
        using var d = new TempDir();
        var w = await Solved();
        w.CurrentProject.PolarSettings.IterationsPerPoint = 3;
        await Run(w, "polar 0 2 2");
        Assert.Equal(2, w.CurrentProject.Polar.Count);
        foreach (var (kind, ext) in new[] { ("vtk", "vtk"), ("csv", "csv"), ("hist", "csv"), ("wall", "csv"), ("polar", "csv"), ("msh", "msh") })
        {
            var f = d.File(kind + "." + ext);
            await w.ExportAsync(kind, f);
            Assert.True(new FileInfo(f).Length > 50, kind);
        }
        Assert.StartsWith("x;y;Cp;Cf", File.ReadAllText(d.File("wall.csv")).TrimStart('﻿'));
        await Run(w, "export vtk " + d.File("cmd.vtk"), "vtk " + d.File("cmd2.vtk"), "export-mesh " + d.File("cmd.msh"));
        Assert.True(File.Exists(d.File("cmd.vtk")) && File.Exists(d.File("cmd2.vtk")) && File.Exists(d.File("cmd.msh")));
        // импорт записанной сетки: проект переключается на импортированную сетку
        await w.Execute("import-mesh " + d.File("cmd.msh"));
        Assert.Equal(MeshKind.Imported, w.CurrentProject.MeshKind);
        Assert.NotNull(w.CurrentProject.Mesh);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task SaveOpen_RoundTrip_KeepsSolution_AndClearsDirty()
    {
        using var d = new TempDir();
        var w = await Solved();
        Assert.True(w.Dirty);
        var f = d.File("case.a2d");
        await w.SaveAsync(f);
        Assert.False(w.Dirty);
        Assert.EndsWith("[case.a2d]", w.Title);
        double cl = w.CurrentProject.Solver!.Forces().Cl;

        var w2 = WindowTests.Create();
        await w2.OpenAsync(f);
        Assert.NotNull(w2.CurrentProject.Mesh);
        Assert.Equal(cl, w2.CurrentProject.Solver!.Forces().Cl, 10);
        Assert.False(w2.Dirty);
        await w2.Execute("save");
        WindowTests.AssertNoErrors(w2);
    }

    [AvaloniaFact]
    public async Task UndoRedo_RestoresParameters()
    {
        var w = WindowTests.Create();
        double a0 = w.CurrentProject.Setup.Boundaries.First(b => b.Type == BcType.PressureFarfield).FlowAngleDeg;
        await w.Execute("aoa 7");
        Assert.True(w.Dirty);
        w.Undo();
        Assert.Equal(a0, w.CurrentProject.Setup.Boundaries.First(b => b.Type == BcType.PressureFarfield).FlowAngleDeg);
        w.Redo();
        Assert.Equal(7, w.CurrentProject.Setup.Boundaries.First(b => b.Type == BcType.PressureFarfield).FlowAngleDeg);
        await Run(w, "undo", "undo", "undo");
        Assert.Contains("Нечего отменять", w.StatusLine);
    }

    [AvaloniaFact]
    public async Task InitPotential_AndAdaptation()
    {
        var w = WindowTests.Create();
        await w.NewFromTemplateAsync("subsonic");
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init potential", "it 3");
        Assert.Contains("потенциальное течение", w.ConsoleLog);
        int n0 = w.CurrentProject.Mesh!.CellCount;
        await Run(w, "adapt grad mach 0.05");
        Assert.True(w.CurrentProject.Mesh!.CellCount > n0);
        await Run(w, "adapt wall wall 0.02", "adapt region -0.1 -0.1 0.2 0.1 0.5", "adapt shock 0.02");
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task SaveImage_WritesPng()
    {
        using var d = new TempDir();
        var w = await Solved();
        await w.Execute("contour cp");
        var f = d.File("view.png");
        w.SaveImageTo(f);
        var head = File.ReadAllBytes(f).Take(4).ToArray();
        Assert.Equal(new byte[] { 0x89, (byte)'P', (byte)'N', (byte)'G' }, head);
    }
}
