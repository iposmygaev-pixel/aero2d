using Aero2D.App.Views;
using Aero2D.Core.Case;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.LogicalTree;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>
/// Этап 33 в интерфейсе: страница «Решётка» (включение флажком, параметры, сброс сетки), команда cascade, отчёт
/// «Характеристики решётки», панельный метод решётки, соседние лопатки на графике, лента и дерево.
/// </summary>
public class CascadeStage33UiTests
{
    private static List<T> InPanel<T>(MainWindow w) where T : ILogical =>
        w.TaskPanelControl.GetLogicalDescendants().OfType<T>().ToList();

    private static CheckBox Box(MainWindow w, string label)
    {
        var tb = InPanel<TextBlock>(w).Single(t => t.Text == label && t.Parent is PropertyGrid);
        var grid = (PropertyGrid)tb.Parent!;
        return grid.Children.OfType<CheckBox>().Single(c => Grid.GetRow(c) == Grid.GetRow(tb));
    }

    private static async Task<MainWindow> Cascade()
    {
        var w = WindowTests.Create();
        await Run(w, "template cascade");
        var p = w.CurrentProject;
        p.Unstructured.SurfacePoints = 80; p.Unstructured.MaxCellSize = 0.15;
        return w;
    }

    [AvaloniaFact]
    public async Task CascadePage_ToggleSetsBoundariesAndResetsMesh()
    {
        var w = WindowTests.Create();
        await Run(w, "template subsonic");
        Coarse(w.CurrentProject);
        await Run(w, "mesh");
        var p = w.CurrentProject;
        Assert.NotNull(p.Mesh);
        w.Open("cascade");
        Assert.Equal("Решётка профилей", w.TaskTitleText);
        Box(w, "Решётка профилей").IsChecked = true;
        await WaitIdle(w);
        Assert.True(p.IsCascade);
        Assert.Equal(MeshKind.Triangular, p.MeshKind);
        Assert.Null(p.Mesh);
        Assert.Equal(BcType.VelocityInlet, p.Setup.Bc(CascadeSpec.InletZone)!.Type);
        Assert.Equal(BcType.PressureOutlet, p.Setup.Bc(CascadeSpec.OutletZone)!.Type);
        Assert.Contains("Решётка включена", w.ConsoleLog);
        // на странице — параметры и пояснения, на графике — соседние лопатки и периодические линии
        Assert.Contains(InPanel<TextBlock>(w), t => t.Text == "Шаг решётки s, м");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Хорда c = ", StringComparison.Ordinal) && t.Contains("густота c/s"));
        Assert.NotNull(w.GraphicsControl.Overlays);
        Assert.Equal(7, w.GraphicsControl.Overlays!.Count);
        Assert.Equal(2, w.GraphicsControl.Overlays.Count(o => o.Dashed));
        // сетка — периодическая, на странице сетки — сведения о периодических границах
        p.Unstructured.SurfacePoints = 60; p.Unstructured.MaxCellSize = 0.2;
        await Run(w, "mesh");
        Assert.True(p.Mesh!.IsPeriodic);
        w.Open("mesh");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Периодические границы: «periodic-lower» ↔ «periodic-upper»", StringComparison.Ordinal));
        w.Open("cascade");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Сетка: ", StringComparison.Ordinal) && t.Contains("периодических граней"));
        // выключение — обычная задача, сетка сбрасывается
        Box(w, "Решётка профилей").IsChecked = false;
        await WaitIdle(w);
        Assert.False(p.IsCascade);
        Assert.Null(p.Mesh);
        Assert.Null(w.GraphicsControl.Overlays);
    }

    [AvaloniaFact]
    public async Task CascadeCommand_ParametersReportAndPanel()
    {
        var w = await Cascade();
        var p = w.CurrentProject;
        await Run(w, "cascade");
        Assert.Contains("Решётка: шаг s = 1 м, вход за 1 хорды, выход за 1.5 хорды", w.ConsoleLog);
        await Run(w, "cascade report");
        Assert.Contains("Нет расчёта решётки", w.ConsoleLog);
        await Run(w, "cascade pitch 0", "cascade foo 1", "cascade pitch");
        Assert.Contains("Шаг решётки должен быть положительным", w.ConsoleLog);
        Assert.Contains("Неизвестный параметр решётки: foo", w.ConsoleLog);
        Assert.Contains("Формат: cascade", w.ConsoleLog);
        await Run(w, "cascade pitch 0.9 outlet 2");
        Assert.Equal(0.9, p.Cascade.Pitch);
        Assert.Equal(2, p.Cascade.OutletDistance);
        Assert.Contains("решётка", w.OutlineTips().Select(t => t.ToLowerInvariant()).First(t => t.Contains("s = 0.9")));
        // панельный метод решётки: отчёт в консоли, график Cp по хорде
        await Run(w, "panel");
        Assert.NotNull(p.CascadePanelResult);
        Assert.Contains("Решётка, панельный метод (несжимаемый потенциальный поток), шаг s = 0.9 м", w.ConsoleLog);
        Assert.StartsWith("Панельный метод решётки: Cp, β₁ = 40°", w.XyPlotControl.Title);
        var pts = w.XyPlotControl.Series.SelectMany(s => s.Points).ToList();
        Assert.Equal(2, w.XyPlotControl.Series.Count);
        Assert.InRange(pts.Min(q => q.X), -0.01, 0.05);
        Assert.InRange(pts.Max(q => q.X), 0.95, 1.01);
        // расчёт и отчёт
        await Run(w, "mesh", "it 40");
        await Run(w, "cascade report");
        Assert.Contains("Угол потока на входе β₁ = 40.00°", w.ConsoleLog);
        Assert.Contains("Коэффициент потерь ω", w.ConsoleLog);
        w.Open("cascade-report");
        Assert.Equal("Характеристики решётки", w.TaskTitleText);
        var report = string.Join("\n", w.TaskPanelControl.Children.OfType<TextBox>().Select(t => t.Text));
        Assert.Contains("поворот Δβ", report);
        Assert.Contains("Сравнение (МКО / панельный метод):", report);
        // график по стенке: МКО и панельный метод по хорде, Cp от давления перед решёткой
        await Run(w, "cp");
        Assert.Equal(4, w.XyPlotControl.Series.Count);
        var fv = w.XyPlotControl.Series.Where(s => s.Name.StartsWith("МКО", StringComparison.Ordinal)).SelectMany(s => s.Points).ToList();
        Assert.InRange(fv.Min(q => q.X), -0.01, 0.1);
        Assert.InRange(fv.Max(q => q.X), 0.9, 1.01);
        // выключение — отчёт недоступен
        await Run(w, "cascade off", "cascade report");
        Assert.Contains("Решётка выключена (cascade on — включить).", w.ConsoleLog);
        w.Open("cascade-report");
        Assert.Contains("Решётка не включена: Геометрия → Решётка.", w.TaskPanelTexts());
    }

    [AvaloniaFact]
    public async Task Ribbon_TreeAndPages()
    {
        var w = await Cascade();
        var icons = w.RibbonControl.Commands().Select(c => Ribbon.IconOf(c.Button)?.Kind).ToList();
        Assert.Equal(2, icons.Count(k => k == "cascade"));
        var tags = w.OutlineTags();
        Assert.Contains("cascade", tags);
        Assert.Contains("cascade-report", tags);
        Assert.Contains(w.OutlineTips(), t => t.StartsWith("Решётка — s = 1", StringComparison.Ordinal));
        w.Open("panel");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Решётка: панельный метод Хесса–Смита", StringComparison.Ordinal));
        await Run(w, "mesh", "it 2", "panel");
        Assert.True(OpenAllPages(w) > 30);
        w.Open("geometry");
        await Run(w, "set meshkind ogrid");
        w.Open("cascade");
        Assert.Contains("Решётка строится треугольной или гибридной сеткой: выберите её на странице «Сетка».", w.TaskPanelTexts());
        await Run(w, "mesh");
        Assert.Contains("Решётка профилей строится треугольной или гибридной сеткой", w.ConsoleLog);
        // импорт: периодические пары в таблице свойств
        await Run(w, "set meshkind imported");
        w.Open("mesh");
        Assert.Contains(InPanel<TextBlock>(w), t => t.Text == "Периодические пары (зона1:зона2)");
    }

    [AvaloniaFact]
    public async Task SaveOpen_KeepsCascadeAndPeriodicMesh()
    {
        var w = await Cascade();
        await Run(w, "mesh");
        var p = w.CurrentProject;
        int faces = p.Mesh!.Periodic[0].Faces.Length;
        using var tmp = new TempDir();
        var f = Path.Combine(tmp.Path, "c.a2d");
        await w.SaveAsync(f);
        var w2 = WindowTests.Create();
        await w2.OpenAsync(f);
        var q = w2.CurrentProject;
        Assert.True(q.IsCascade);
        Assert.True(q.Mesh!.IsPeriodic);
        Assert.Equal(faces, q.Mesh.Periodic[0].Faces.Length);
        // экспорт сетки в SU2 сохраняет периодические зоны
        var su2 = Path.Combine(tmp.Path, "c.su2");
        await w2.ExportAsync("su2", su2);
        Assert.Contains("MARKER_TAG= periodic-upper", File.ReadAllText(su2));
    }
}
