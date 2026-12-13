using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Дерево проекта: ширина по содержимому, подсказки с полным текстом, ручная ширина не сбрасывается.</summary>
public class OutlineLayoutTests
{
    [AvaloniaFact]
    public void Tips_ShowTitleAndState()
    {
        var w = WindowTests.Create();
        var tips = w.OutlineTips();
        Assert.Contains("Модели — Эйлер", tips);
        Assert.Contains(tips, t => t.StartsWith("Сетка — ", StringComparison.Ordinal));
        Assert.Contains("Материалы", tips);
    }

    [AvaloniaFact]
    public void LongBodyName_WidensColumn_UpToThirdOfWindow()
    {
        var w = WindowTests.Create();
        double before = w.OutlineColumnWidth;
        Assert.InRange(before, 200, 260);
        w.CurrentProject.Bodies[0].Name = "основной профиль с очень длинным названием";
        w.RebuildOutline();
        double after = w.OutlineColumnWidth;
        Assert.True(after > before + 50, $"{before} → {after}");
        Assert.True(after <= w.Bounds.Width / 3 + 1, after.ToString(System.Globalization.CultureInfo.InvariantCulture));

        // короткое имя: колонка не сужается сама (графика не прыгает) ...
        w.CurrentProject.Bodies[0].Name = "main";
        w.RebuildOutline();
        Assert.Equal(after, w.OutlineColumnWidth);
    }

    [AvaloniaFact]
    public void UserWidth_IsKept_UntilForcedFit()
    {
        var w = WindowTests.Create();
        w.SetOutlineWidthByUser(170);
        w.CurrentProject.Bodies[0].Name = "основной профиль с очень длинным названием";
        w.RebuildOutline();
        Assert.Equal(170, w.OutlineColumnWidth);
        w.FitOutlineWidth(force: true);
        Assert.True(w.OutlineColumnWidth > 250);
        Assert.True(w.OutlineRequiredWidth() > 250);
    }

    [AvaloniaFact]
    public async Task Expanding_DeepNodes_FitsWidth()
    {
        var w = WindowTests.Create();
        await Run(w, "example flap2");
        double req = w.OutlineRequiredWidth();
        Assert.True(req > 100);
        Assert.True(w.OutlineColumnWidth >= Math.Min(req, w.Bounds.Width / 3) - 1);
        WindowTests.AssertNoErrors(w);
    }
}
