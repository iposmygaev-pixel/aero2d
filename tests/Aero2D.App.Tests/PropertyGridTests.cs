using Aero2D.App.Views;
using Aero2D.Core.Solvers;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Interactivity;
using Xunit;

namespace Aero2D.App.Tests;

/// <summary>
/// Ошибка этапа 13: очищенное числовое поле любого свойства становилось NaN (например, число Маха), и расчёт
/// расходился. «Не задано» (NaN) теперь допустимо только там, где это значение по умолчанию.
/// </summary>
public class PropertyGridTests
{
    [Theory]
    [InlineData("1.5", 1.5)]
    [InlineData(" 2,25 ", 2.25)]
    [InlineData("-3e-2", -0.03)]
    public void TryParse_Numbers(string text, double expected)
    {
        Assert.True(PropertyGrid.TryParse(text, false, out double v));
        Assert.Equal(expected, v);
    }

    [Theory]
    [InlineData("")]
    [InlineData("нет")]
    [InlineData("-")]
    [InlineData("NaN")]
    public void TryParse_NotSet_OnlyWhereAllowed(string text)
    {
        Assert.False(PropertyGrid.TryParse(text, false, out _));
        Assert.True(PropertyGrid.TryParse(text, true, out double v));
        Assert.True(double.IsNaN(v));
    }

    [Theory]
    [InlineData("abc")]
    [InlineData("1e400")]
    [InlineData("1.2.3")]
    public void TryParse_Rejects(string text) => Assert.False(PropertyGrid.TryParse(text, true, out _));

    [Theory]
    [InlineData(typeof(BoundaryCondition), "WallTemperature", true)]
    [InlineData(typeof(PanelSettings), "ForcedTransitionUpper", true)]
    [InlineData(typeof(BoundaryCondition), "Mach", false)]
    [InlineData(typeof(SolutionControls), "Cfl", false)]
    public void NaNAllowed_ByDefaultValue(Type type, string property, bool expected) =>
        Assert.Equal(expected, PropertyGrid.NaNAllowed(type.GetProperty(property)!));

    private static void Enter(TextBox tb, string text)
    {
        tb.Text = text;
        tb.RaiseEvent(new KeyEventArgs { RoutedEvent = InputElement.KeyDownEvent, Key = Key.Enter });
    }

    [AvaloniaFact]
    public void ClearedField_KeepsValue_UnlessNaNAllowed()
    {
        var bc = new BoundaryCondition { Mach = 0.7, WallTemperature = 300 };
        var g = new PropertyGrid();
        g.AddObject(bc, "Mach", "WallTemperature");
        var changed = new List<string>();
        g.Changed += changed.Add;
        var boxes = g.Children.OfType<TextBox>().ToList();
        Assert.Equal(2, boxes.Count);

        Enter(boxes[0], "");
        Assert.Equal(0.7, bc.Mach);
        Assert.Equal("0.7", boxes[0].Text); // поле вернулось к прежнему значению
        Enter(boxes[0], "0.8");
        Assert.Equal(0.8, bc.Mach);

        Enter(boxes[1], "");
        Assert.True(double.IsNaN(bc.WallTemperature)); // адиабатическая стенка
        Assert.Equal("нет", boxes[1].Text);
        Assert.Equal(new[] { "Mach", "WallTemperature" }, changed);
    }
}
