using Aero2D.Core.Case;
using Aero2D.Core.Mesh;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Профили CST и PARSEC, предкрылок, сетки SU2 — из консоли и на страницах дерева.</summary>
public class GeometryStage16UiTests
{
    [AvaloniaFact]
    public async Task CstFit_ReplacesBodyAndShowsWeights()
    {
        var w = WindowTests.Create();
        var b = w.CurrentProject.Bodies[0];
        b.NacaCode = "4412";
        await Run(w, "cst-fit 6");
        Assert.Equal(BodySource.Cst, b.Source);
        Assert.Equal(7, b.Cst.Upper.Count);
        Assert.Contains("профиль CST степени 6", w.ConsoleLog);
        w.Open("body:0");
        var texts = w.TaskPanelTexts();
        Assert.Contains(texts, t => t.Contains("Профиль CST (Кульфан)"));
        Assert.Contains(texts, t => t.Contains("многочлены Бернштейна"));
        await Run(w, "mesh");
        Assert.NotNull(w.CurrentProject.Mesh);
        WindowTests.AssertNoErrors(w);
        await Run(w, "cst-fit 4 5");
        Assert.Contains("Номер тела — от 1 до 1", w.ConsoleLog);
        await Run(w, "cst-fit 99");
        Assert.Contains("Степень CST — от 1 до 15", w.ConsoleLog);
        Assert.Equal(7, b.Cst.Upper.Count); // неверная степень не меняет тело
    }

    [AvaloniaFact]
    public async Task ParsecBody_PageAndMesh()
    {
        var w = WindowTests.Create();
        Coarse(w.CurrentProject);
        w.CurrentProject.Bodies[0].Source = BodySource.Parsec;
        w.Open("body:0");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Профиль PARSEC"));
        await Run(w, "mesh");
        Assert.NotNull(w.CurrentProject.Mesh);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Slat_CommandAddsBodyAndSwitchesMesh()
    {
        var w = WindowTests.Create();
        var p = w.CurrentProject;
        Coarse(p);
        await Run(w, "slat on");
        Assert.Equal(new[] { "main", "slat" }, p.Bodies.Select(b => b.Name));
        Assert.Equal(MeshKind.Triangular, p.MeshKind);
        w.Open("geometry");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Предкрылок ставится над носком"));
        await Run(w, "mesh");
        Assert.Contains("slat", p.Mesh!.Zones.Select(z => z.Name));
        Assert.Equal(p.HighLift.Chord, p.Setup.Reference.Length);
        await Run(w, "slat");
        Assert.Contains("Укажите on или off", w.ConsoleLog);
        await Run(w, "slat off");
        Assert.False(p.HighLift.Slat);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Su2_ExportAndImport()
    {
        using var dir = new TempDir();
        var path = dir.File("grid.su2");
        var w = WindowTests.Create();
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "export-mesh " + path);
        Assert.True(File.Exists(path));
        Assert.StartsWith("% Aero2D", await File.ReadAllTextAsync(path));
        int cells = w.CurrentProject.Mesh!.CellCount;
        await Run(w, "export su2 " + dir.File("b.su2"));
        Assert.True(File.Exists(dir.File("b.su2")));
        var w2 = WindowTests.Create();
        await Run(w2, "import-mesh " + path);
        Assert.Equal(MeshKind.Imported, w2.CurrentProject.MeshKind);
        Assert.Equal(cells, w2.CurrentProject.Mesh!.CellCount);
        Assert.Contains("wall", w2.CurrentProject.Mesh.Zones.Select(z => z.Name));
        WindowTests.AssertNoErrors(w);
        WindowTests.AssertNoErrors(w2);
    }
}
