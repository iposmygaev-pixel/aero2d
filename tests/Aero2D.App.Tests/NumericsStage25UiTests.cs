using Aero2D.Core.Solvers;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 25 в интерфейсе: уровень заполнения ILU на странице «Управление» и командой set.</summary>
public class NumericsStage25UiTests
{
    [AvaloniaFact]
    public async Task ControlsPage_IluFillLevel()
    {
        var w = WindowTests.Create();
        await Run(w, "template subsonic");
        w.Open("controls");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("ILU: уровень заполнения"));
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("ILU(1) без модели турбулентности сокращает время расчёта"));
        Assert.Equal(IluFillLevel.Auto, w.CurrentProject.Setup.Controls.PreconditionerFill);
        // без GMRES свойства нет
        w.CurrentProject.Setup.Controls.TimeScheme = TimeScheme.ImplicitLuSgs;
        w.Open("controls");
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.Contains("ILU: уровень заполнения"));
        w.CurrentProject.Setup.Controls.TimeScheme = TimeScheme.ImplicitGmres;
        await Run(w, "set setup.controls.preconditionerfill ilu2", "mesh", "init", "it 2");
        Assert.Equal(IluFillLevel.Ilu2, w.CurrentProject.Setup.Controls.PreconditionerFill);
        var nk = Assert.IsType<NewtonKrylovIntegrator>(w.CurrentProject.Solver!.Integrator);
        Assert.Equal(2, nk.Jacobian!.FillLevel);
        WindowTests.AssertNoErrors(w);
    }
}
