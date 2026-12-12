using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Проверка постановки в интерфейсе: ошибка видна в консоли до расчёта, прежнее решение не портится.</summary>
public class SetupValidationUiTests
{
    [AvaloniaFact]
    public async Task InvalidCfl_ReportedOnInitAndRun()
    {
        var w = WindowTests.Create();
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it 2");
        var solver = w.CurrentProject.Solver;
        Assert.NotNull(solver);
        await Run(w, "cfl -1", "it 2");
        Assert.Contains("Ошибки в постановке задачи", w.ConsoleLog);
        Assert.Contains("Куранта", w.ConsoleLog);
        Assert.Same(solver, w.CurrentProject.Solver); // старое решение сохранено
        Assert.Equal(2, solver!.Iteration);
        await Run(w, "cfl 5 200", "it 2");
        Assert.True(w.CurrentProject.Solver!.Iteration >= 2);
    }

    [AvaloniaFact]
    public async Task InvalidMach_ReportedOnInit()
    {
        var w = WindowTests.Create();
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "mach -2", "init");
        Assert.Null(w.CurrentProject.Solver);
        Assert.Contains("число Маха не может быть отрицательным", w.ConsoleLog);
    }

    /// <summary>Файл без координат: сообщение об ошибке, тело не меняется.</summary>
    [AvaloniaFact]
    public async Task ImportDat_NotCoordinates_KeepsBody()
    {
        using var dir = new TempDir();
        var path = dir.File("notes.dat");
        await File.WriteAllTextAsync(path, "это не координаты\nа заметки\n");
        var w = WindowTests.Create();
        var body = w.CurrentProject.Bodies[0];
        await Run(w, "import-dat " + path);
        Assert.Contains("не найдены координаты", w.ConsoleLog);
        Assert.Equal(Aero2D.Core.Case.BodySource.Naca, body.Source);
        Assert.Single(w.CurrentProject.Bodies);
    }
}
