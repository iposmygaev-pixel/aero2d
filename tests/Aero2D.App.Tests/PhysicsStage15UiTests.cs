using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 15 в интерфейсе: варианты SA, модель перехода, осесимметричная постановка.</summary>
public class PhysicsStage15UiTests
{
    [AvaloniaFact]
    public void ModelsPage_SaVariantsAndTransition()
    {
        var w = WindowTests.Create();
        var s = w.CurrentProject.Setup;
        s.Viscous = ViscousModel.SpalartAllmaras;
        w.Open("models");
        var texts = w.TaskPanelTexts();
        Assert.Contains(texts, t => t.Contains("SA-neg"));
        Assert.Contains(texts, t => t.Contains("SA-RC"));
        s.SaNegative = true; s.SaRotationCurvature = true;
        w.Open("models");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("f_r1"));
        s.Viscous = ViscousModel.TransitionSst;
        w.Open("models");
        texts = w.TaskPanelTexts();
        Assert.Contains(texts, t => t.Contains("γ–Re_θt"));
        Assert.DoesNotContain(texts, t => t.Contains("SA-neg"));
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public void GeneralPage_AxisymmetricOption()
    {
        var w = WindowTests.Create();
        w.Open("general");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Осесимметричная задача"));
        w.CurrentProject.Setup.Axisymmetric = true;
        w.Open("general");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("миделево сечение"));
        w.CurrentProject.Setup.Solver = SolverKind.PressureBasedIncompressible;
        w.Open("general");
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.Contains("Осесимметричная задача (ось x)"));
    }

    [AvaloniaFact]
    public async Task TransitionTemplate_MeshAndFields()
    {
        var w = WindowTests.Create();
        await Run(w, "template plate-transition");
        var p = w.CurrentProject;
        Assert.Equal(ViscousModel.TransitionSst, p.Setup.Viscous);
        p.Channel.Nx = 20; p.Channel.Ny = 20; p.Channel.WallGrowth = 1.25;
        await Run(w, "mesh", "init", "it 3", "contour gamma", "contour retheta");
        Assert.NotNull(p.Solver);
        Assert.Equal(4, p.Solver!.Turbulence!.NEq);
        WindowTests.AssertNoErrors(w);
    }
}
