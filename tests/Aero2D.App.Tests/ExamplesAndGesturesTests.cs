using Aero2D.App.Services;
using Aero2D.Core.Geometry;
using Avalonia;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Interactivity;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Готовые примеры (папка examples) и масштаб жестами тачпада.</summary>
public class ExamplesAndGesturesTests
{
    [AvaloniaFact]
    public void Examples_FolderHasDoubleSlottedFlap()
    {
        var f = Examples.Find(Examples.StartupId);
        Assert.NotNull(f);
        Assert.Contains("двухщелевым", Examples.Title(f!));
        Assert.Equal(f, Examples.Find("FLAP2"));
        Assert.Null(Examples.Find("нет-такого"));
        Assert.Equal("x", Examples.Title("/tmp/x.a2d"));
    }

    [AvaloniaFact]
    public async Task ExampleCommand_OpensSolvedProjectWithoutPath()
    {
        var w = WindowTests.Create();
        await Run(w, "example");
        Assert.Contains("flap2", w.ConsoleLog);
        await Run(w, "example flap2");
        var p = w.CurrentProject;
        Assert.Equal(new[] { "main", "vane", "flap" }, p.Bodies.Select(b => b.Name));
        Assert.NotNull(p.Mesh);
        Assert.NotNull(p.Solver);
        Assert.InRange(p.Solver!.Forces().Cl, 4.3, 4.6);
        Assert.False(w.Dirty);
        Assert.Contains("Сохранить свою копию", w.ConsoleLog);
        WindowTests.AssertNoErrors(w);
        await Run(w, "example нет");
        Assert.Contains("Нет примера «нет»", w.ConsoleLog);

        // путь примера не запоминается: сохранение идёт в новый файл, а не поверх примера
        using var dir = new TempDir();
        var copy = dir.File("copy.a2d");
        await w.SaveAsync(copy);
        Assert.True(File.Exists(copy));
    }

    [AvaloniaFact]
    public void ZoomAt_KeepsPointUnderCursor()
    {
        var w = WindowTests.Create();
        var g = w.GraphicsControl;
        var pt = new Point(g.Bounds.Width * 0.3, g.Bounds.Height * 0.7);
        var before = g.ToWorld(pt);
        double s = g.Scale;
        g.ZoomAt(pt, 2);
        Assert.Equal(2 * s, g.Scale, 9);
        var after = g.ToWorld(pt);
        Assert.Equal(before.X, after.X, 9);
        Assert.Equal(before.Y, after.Y, 9);
        g.ZoomAt(pt, double.NaN);
        g.ZoomAt(pt, -1);
        Assert.Equal(2 * s, g.Scale, 9);
    }

    [AvaloniaFact]
    public void TouchPadMagnify_Zooms()
    {
        var w = WindowTests.Create();
        var g = w.GraphicsControl;
        double s = g.Scale;
        var pointer = new Pointer(Pointer.GetNextFreeId(), PointerType.Mouse, true);
        var pos = new Point(g.Bounds.Width / 2, g.Bounds.Height / 2);
        g.RaiseEvent(new PointerDeltaEventArgs(Gestures.PointerTouchPadGestureMagnifyEvent, g, pointer, g, pos,
            0, new PointerPointProperties(), KeyModifiers.None, new Vector(0.25, 0)));
        Assert.Equal(1.25 * s, g.Scale, 9);
    }
}
