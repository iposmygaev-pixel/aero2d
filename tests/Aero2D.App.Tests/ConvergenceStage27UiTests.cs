using Aero2D.Core.Solvers;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 27 в интерфейсе: подсказка «ограничитель не обязателен» на странице «Методы решения».</summary>
public class ConvergenceStage27UiTests
{
    private const string Hint = "Течение дозвуковое (M∞ < 0.3), скачков нет";

    [AvaloniaFact]
    public async Task MethodsPage_LimiterHintForSubsonicViscousFlow()
    {
        var w = WindowTests.Create();
        await Run(w, "template rans-sa");
        w.Open("methods");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith(Hint, StringComparison.Ordinal));

        // ограничитель выключен — подсказки нет
        w.CurrentProject.Setup.Methods.Limiter = LimiterKind.None;
        w.Open("methods");
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.StartsWith(Hint, StringComparison.Ordinal));
        WindowTests.AssertNoErrors(w);

        // шаблон закрылка в вязком течении — уже без ограничителя
        var w2 = WindowTests.Create();
        await Run(w2, "template flap1-sa");
        Assert.Equal(LimiterKind.None, w2.CurrentProject.Setup.Methods.Limiter);
        w2.Open("methods");
        Assert.DoesNotContain(w2.TaskPanelTexts(), t => t.StartsWith(Hint, StringComparison.Ordinal));

        // невязкий трансзвук — подсказки нет
        var w3 = WindowTests.Create();
        await Run(w3, "template transonic");
        w3.Open("methods");
        Assert.DoesNotContain(w3.TaskPanelTexts(), t => t.StartsWith(Hint, StringComparison.Ordinal));
        WindowTests.AssertNoErrors(w3);
    }
}
