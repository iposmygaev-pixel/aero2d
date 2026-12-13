using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 20: консоль окна разбирает команды тем же синтаксисом, что и пакетный режим.</summary>
public class RefactorStage20UiTests
{
    [AvaloniaFact]
    public async Task Console_SharedCommands()
    {
        var w = WindowTests.Create();
        await Run(w, "aoa 3", "mach 0.6", "naca 2412", "viscous sa", "re 2e6", "set structured.surfacepoints 90", "get structured.surfacepoints");
        var p = w.CurrentProject;
        Assert.Equal(3, p.Setup.Reference.FlowAngleDeg);
        Assert.All(p.Setup.Boundaries.Where(b => b.Type == BcType.PressureFarfield), b => Assert.Equal(0.6, b.Mach));
        Assert.Equal("2412", p.Bodies[0].NacaCode);
        Assert.Equal(ViscousModel.SpalartAllmaras, p.Setup.Viscous);
        Assert.Equal(2e6, ParameterSeries.Reynolds(p), 2e6 * 1e-6);
        Assert.Equal(90, p.Structured.SurfacePoints);
        Assert.Contains("structured.surfacepoints = 90", w.ConsoleLog);
        Assert.Contains("Спаларт", w.ConsoleLog);
        Assert.True(w.Dirty);
        w.Undo();
        Assert.Equal(160, w.CurrentProject.Structured.SurfacePoints);

        await Run(w, "set nope 1", "series nope", "sensitivity nope", "optimize fast", "viscous magic");
        Assert.Contains("ОШИБКА", w.ConsoleLog);
        Assert.Contains("Неизвестный параметр: fast", w.ConsoleLog);
        Assert.Contains("Параметр серии", w.ConsoleLog);
    }
}
