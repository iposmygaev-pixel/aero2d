using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Нестационарный расчёт в интерфейсе: качание профиля, запись кадров, анимация и её экспорт.</summary>
public class UnsteadyTests
{
    [AvaloniaFact]
    public async Task PitchingAirfoil_RecordsFrames_AndExportsAnimation()
    {
        using var d = new TempDir();
        var w = WindowTests.Create();
        await w.NewFromTemplateAsync("pitching");
        var p = w.CurrentProject;
        Coarse(p);
        p.Setup.Unsteady.Steps = 4; p.Setup.Unsteady.InnerIterations = 3;
        await Run(w, "mesh", "init", "it");
        Assert.Equal(4, w.CurrentProject.Solver!.TimeStepIndex);
        Assert.Contains("Выполнено шагов: 4", w.ConsoleLog);
        await w.Execute("anim");
        Assert.Contains("Записано кадров: 4", w.ConsoleLog);
        w.Open("animation");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Кадр ", StringComparison.Ordinal));
        await Run(w, "anim кадр 2", "anim gif " + d.File("a.gif"), "anim png " + d.File("f.png"));
        Assert.Equal("GIF89a", System.Text.Encoding.ASCII.GetString(File.ReadAllBytes(d.File("a.gif")), 0, 6));
        Assert.Equal(4, Directory.GetFiles(d.Path, "f_*.png").Length);
        OpenAllPages(w);
        await w.Execute("anim clear");
        await w.Execute("anim");
        Assert.Contains("Записано кадров: 0", w.ConsoleLog);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task TimeAndMotionCommands_SwitchModes()
    {
        var w = WindowTests.Create();
        await Run(w, "time 0.01 6 4");
        var u = w.CurrentProject.Setup.Unsteady;
        Assert.True(u.Enabled); Assert.Equal(0.01, u.TimeStep); Assert.Equal(6, u.Steps); Assert.Equal(4, u.InnerIterations);
        await Run(w, "motion 2 5 0.3 0.01");
        var m = w.CurrentProject.Setup.Motion;
        Assert.True(m.Enabled); Assert.Equal(2, m.PitchAmplitudeDeg); Assert.Equal(5, m.Frequency); Assert.Equal(0.3, m.Pivot.X); Assert.Equal(0.01, m.PlungeAmplitude);
        Assert.Contains("motion", w.OutlineTags());
        await Run(w, "motion off", "time off");
        Assert.False(m.Enabled); Assert.False(u.Enabled);
        Assert.Contains("Стационарный расчёт", w.ConsoleLog);
    }
}
