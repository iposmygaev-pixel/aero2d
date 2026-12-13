using Aero2D.Core.Solvers;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 21 в интерфейсе: поправка дальнего поля на циркуляцию, шаблон вязкого закрылка.</summary>
public class AccuracyStage21UiTests
{
    [AvaloniaFact]
    public void MethodsPage_FarfieldVortexOption()
    {
        var w = WindowTests.Create();
        w.Open("methods");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Поправка дальнего поля на циркуляцию"));
        w.CurrentProject.Setup.Solver = SolverKind.PressureBasedIncompressible;
        w.Open("methods");
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.Contains("Поправка дальнего поля на циркуляцию"));
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task ViscousFlapTemplate_MeshAndIterations()
    {
        var w = WindowTests.Create();
        await Run(w, "template flap1-sa");
        var p = w.CurrentProject;
        Assert.Equal(ViscousModel.SpalartAllmaras, p.Setup.Viscous);
        Assert.Equal(2, p.Bodies.Count);
        await Run(w, "mesh", "init", "it 2");
        Assert.NotNull(p.Solver);
        Assert.True(p.Solver!.FarfieldVortexActive);
        WindowTests.AssertNoErrors(w);
    }
}
