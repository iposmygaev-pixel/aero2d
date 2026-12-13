using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Avalonia;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 22 в интерфейсе: правка контура мышью, NACA 6-й серии, анизотропная адаптация, CGNS.</summary>
public class GeometryStage22UiTests
{
    private static string Temp(string ext) => Path.Combine(Path.GetTempPath(), $"a2d-ui-{Guid.NewGuid():N}{ext}");

    [AvaloniaFact]
    public async Task ContourEdit_DragWithMouse_ChangesBodyAndUndoes()
    {
        var w = WindowTests.Create();
        var p = w.CurrentProject;
        Coarse(p);
        w.Open("body:0");
        Assert.Contains(w.TaskPanelTexts(), t => t == "Править контур мышью");
        await Run(w, "edit-contour");
        Assert.Contains(w.TaskPanelTexts(), t => t == "Закончить правку");
        var g = w.GraphicsControl;
        Assert.NotNull(g.Handles);
        Assert.InRange(g.Handles!.Count, 15, 16);
        var before = p.Bodies[0].Build().Points.ToArray();
        // перетаскивание: опорная точка на верхней стороне вверх на 20 пикселей
        int h = Enumerable.Range(0, g.Handles.Count).Where(i => g.Handles[i].Y > 0.03).First();
        var from = g.ToScreen(g.Handles[h]);
        Assert.Equal(h, g.HandleAt(from));
        Assert.True(g.DragHandle(from, from + new Point(0, -20)));
        Assert.Equal(BodySource.Points, p.Bodies[0].Source);
        var after = p.Bodies[0].Build().Points;
        Assert.True(after.Max(q => q.Y) > before.Max(q => q.Y) || after.Zip(before).Any(z => Vec2.Dist(z.First, z.Second) > 1e-3));
        w.Undo();
        Assert.Equal(BodySource.Naca, w.CurrentProject.Bodies[0].Source);
        w.Redo();
        Assert.Equal(BodySource.Points, w.CurrentProject.Bodies[0].Source);
        await Run(w, "mesh");
        Assert.NotNull(w.CurrentProject.Mesh);
        await Run(w, "edit-contour off");
        Assert.Null(w.GraphicsControl.Handles);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task ContourEdit_DragPointCommand_RejectsSelfIntersection()
    {
        var w = WindowTests.Create();
        var p = w.CurrentProject;
        await Run(w, "drag-point 1 0 0.01");
        Assert.Contains("Сначала включите правку контура", w.ConsoleLog);
        await Run(w, "edit-contour", "drag-point 3 0 0.01");
        Assert.Equal(BodySource.Points, p.Bodies[0].Source);
        var pts = p.Bodies[0].Build().Points.ToArray();
        await Run(w, "drag-point 3 0 -0.5");
        Assert.Contains("пересекает сам себя", w.ConsoleLog);
        Assert.Equal(pts, p.Bodies[0].Build().Points.ToArray());
        await Run(w, "drag-point 99 0 0", "edit-contour 7");
        Assert.Contains("Номер опорной точки — от 1 до", w.ConsoleLog);
        Assert.Contains("Номер тела — от 1 до 1", w.ConsoleLog);
        // переход на другую страницу заканчивает правку
        w.Open("mesh");
        Assert.Null(w.GraphicsControl.Handles);
    }

    [AvaloniaFact]
    public async Task Naca6Series_BodyPageAndMesh()
    {
        var w = WindowTests.Create();
        var p = w.CurrentProject;
        Coarse(p);
        p.Bodies[0].NacaCode = "65-410";
        w.Open("body:0");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("6-я серия"));
        await Run(w, "mesh");
        Assert.NotNull(p.Mesh);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task AnisotropicAdaptation_PageAndCommand()
    {
        var w = WindowTests.Create();
        var p = w.CurrentProject;
        Coarse(p);
        p.Adaptation.Criterion = AdaptCriterion.Gradient;
        w.Open("adapt");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Анизотропно (", StringComparison.Ordinal));
        p.Adaptation.Criterion = AdaptCriterion.Region;
        w.Open("adapt");
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.StartsWith("Анизотропно (", StringComparison.Ordinal));
        await Run(w, "mesh", "init", "it 5", "adapt grad aniso");
        Assert.True(p.Adaptation.Anisotropic);
        Assert.Contains("Адаптация:", w.ConsoleLog);
        await Run(w, "adapt grad iso");
        Assert.False(p.Adaptation.Anisotropic);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Cgns_ExportAndImport()
    {
        var w = WindowTests.Create();
        var p = w.CurrentProject;
        Coarse(p);
        var path = Temp(".cgns");
        try
        {
            await Run(w, "mesh", "init", "it 2", "export-mesh " + path);
            Assert.True(File.Exists(path));
            int cells = p.Mesh!.CellCount;
            await Run(w, "import-mesh " + path);
            Assert.Equal(MeshKind.Imported, w.CurrentProject.MeshKind);
            Assert.True(w.CurrentProject.Mesh!.CellCount >= cells);
            Assert.NotNull(w.CurrentProject.Mesh.FindZone("wall"));
            await w.ExportAsync("cgns", path);
            Assert.True(new FileInfo(path).Length > 1000);
            WindowTests.AssertNoErrors(w);
        }
        finally { File.Delete(path); }
    }
}
