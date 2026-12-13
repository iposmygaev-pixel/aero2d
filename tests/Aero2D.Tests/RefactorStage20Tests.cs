using Aero2D.Core.Case;
using Aero2D.Core.Design;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

/// <summary>Этап 20: общий синтаксис команд (пакетный режим и консоль окна).</summary>
public class RefactorStage20Tests
{
    [Fact]
    public void Syntax_ExperimentTargetDensityNumber()
    {
        Assert.Equal(ExperimentTarget.ClCd, CommandSyntax.ParseExperimentTarget("CLCD"));
        Assert.True(CommandSyntax.TryParseExperimentTarget("series", out var t));
        Assert.Equal(ExperimentTarget.Series, t);
        Assert.False(CommandSyntax.TryParseExperimentTarget("x", out _));
        Assert.Throws<ArgumentException>(() => CommandSyntax.ParseExperimentTarget("x"));
        Assert.Equal(MeshDensity.Fine, CommandSyntax.ParseDensity("Fine"));
        Assert.Equal(1.5e-3, CommandSyntax.Number("1.5e-3"));
        Assert.Throws<ArgumentException>(() => CommandSyntax.Number("1,5"));
        Assert.Equal(ViscousModel.Inviscid, CommandSyntax.ParseModel("euler"));
    }

    [Fact]
    public void Syntax_OptimizeOptions()
    {
        var o = new OptimizationSettings();
        foreach (var x in new[] { "7", "ld", "fd", "lift", "thickness" }) Assert.True(CommandSyntax.ApplyOptimizeOption(o, x));
        Assert.Equal(7, o.DesignIterations);
        Assert.Equal(OptimizationGoal.MaximizeLiftToDrag, o.Goal);
        Assert.Equal(GradientMethod.FiniteDifferences, o.Gradient);
        Assert.True(o.KeepLift && o.KeepThickness);
        Assert.True(CommandSyntax.ApplyOptimizeOption(o, "cl"));
        Assert.True(CommandSyntax.ApplyOptimizeOption(o, "CD"));
        Assert.True(CommandSyntax.ApplyOptimizeOption(o, "adjoint"));
        Assert.Equal(GradientMethod.Adjoint, o.Gradient);
        Assert.False(CommandSyntax.ApplyOptimizeOption(o, "fast"));
    }

    [Fact]
    public void Syntax_WizardKeys()
    {
        var w = CommandSyntax.ParseWizard(new[] { "naca=4412", "chord=2", "aoa=3", "re=1e5", "model=laminar", "mesh=fine", "yplus=0.5", "mach=0.2" });
        Assert.Equal("4412", w.NacaCode);
        Assert.Equal(2, w.Chord);
        Assert.Equal(3, w.AlphaDeg);
        Assert.Equal(ViscousModel.Laminar, w.Model);
        Assert.Equal(MeshDensity.Fine, w.Density);
        Assert.Equal(0.5, w.TargetYPlus);
        Assert.Equal(0.5, CommandSyntax.ParseWizard(Array.Empty<string>()).Mach);
        Assert.Throws<ArgumentException>(() => CommandSyntax.ParseWizard(new[] { "=1" }));
    }

    [Fact]
    public void Batch_UsesSharedSyntax()
    {
        var log = new List<string>();
        var r = new BatchRunner(log.Add);
        r.RunScript("template subsonic\nset structured.surfacepoints 30\nget structured.surfacepoints\nviscous euler");
        Assert.Contains("structured.surfacepoints = 30", log);
        Assert.Throws<BatchException>(() => r.Execute("optimize fast")); // нет решения
        Assert.Throws<BatchException>(() => r.Execute("exp a.csv nope"));
        Assert.Contains("wizard", r.Help());
    }
}
