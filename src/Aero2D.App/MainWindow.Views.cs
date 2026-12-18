using System.Diagnostics;
using System.Globalization;
using System.Text;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Platform.Storage;
using Avalonia.Threading;

namespace Aero2D.App;

// Графика и графики: геометрия, сетка, поля, невязки, силы, распределения по стенке.
public partial class MainWindow
{
    // ======================================================================
    // Графика
    // ======================================================================

    private void ShowGeometry()
    {
        _gfx = Gfx.Geometry;
        Graphics.Streamlines = null; Graphics.ProbeLine = null; Graphics.Overlays = null; Graphics.Hairs = null; Graphics.Solids = null;
        if (_p.MeshKind == MeshKind.Imported && _p.Mesh != null) { ShowMesh(); return; }
        Graphics.Bodies = _p.MeshKind is MeshKind.Channel or MeshKind.Imported && _p.Mesh == null ? Array.Empty<Polyline>() : SafeBodies();
        Graphics.SetMesh(null);
        Graphics.Title = "Геометрия";
        Graphics.Subtitle = _p.Name;
        Graphics.Overlays = CascadeOverlays();
        Graphics.ShowContours = Graphics.ShowVectors = false;
        ViewTabs.SelectedIndex = 0;
        Graphics.Refresh();
    }

    private void ShowMesh()
    {
        if (_p.Mesh == null) { ShowGeometry(); return; }
        _gfx = Gfx.Mesh;
        Graphics.Streamlines = null; Graphics.ProbeLine = null; Graphics.Overlays = CascadeOverlays(); Graphics.Hairs = null;
        Graphics.Solids = SolidsView(false);
        bool same = Graphics.Mesh == _p.Mesh;
        Graphics.Bodies = _p.MeshKind == MeshKind.Channel ? Array.Empty<Polyline>() : SafeBodies();
        if (!same) Graphics.SetMesh(_p.Mesh);
        Graphics.HighlightCells = null;
        Graphics.ShowMesh = true;
        Graphics.ShowContours = Graphics.ShowVectors = false;
        Graphics.Title = $"Сетка: {_p.Mesh.CellCount} ячеек";
        Graphics.Subtitle = _p.Name;
        ViewTabs.SelectedIndex = 0;
        if (!same) Graphics.Fit();
        Graphics.Refresh();
    }

    /// <summary>Отобразить контуры/векторы для текущего решения.</summary>
    private void ShowResults()
    {
        var m = _p.Mesh;
        if (m == null) return;
        if (Graphics.Mesh != m) { Graphics.SetMesh(m); Graphics.Fit(); }
        Graphics.Overlays = CascadeOverlays(); Graphics.Hairs = null;
        Graphics.Solids = SolidsView(true);
        Graphics.Bodies = _p.MeshKind == MeshKind.Channel ? Array.Empty<Polyline>() : SafeBodies();
        Graphics.HighlightCells = null;
        ViewTabs.SelectedIndex = 0;
        if (_gfx == Gfx.Vectors)
        {
            if (_p.Solver == null) return;
            var s = _p.Solver;
            Graphics.CellVectors = Enumerable.Range(0, m.CellCount).Select(s.Velocity).ToArray();
            Graphics.ShowVectors = true;
            Graphics.ShowMesh = _contourMesh;
            if (Graphics.CellValues == null) Graphics.ShowContours = false;
            Graphics.Title = "Векторы скорости";
            Graphics.Refresh();
            return;
        }
        if (_gfx == Gfx.Contours && _p.Solver == null) return;
        _quality ??= MeshQuality.Analyze(m);
        if (CurrentFieldValues(m, _p.Solver) is not { } cv) return;
        ApplyField(cv, Fields.ToNodes(m, cv));
    }

    /// <summary>Предпросмотр сетки твёрдых тел до расчёта (по сетке газа, для которой построен).</summary>
    private (Mesh2D Fluid, List<Mesh2D> Meshes)? _solidPreview;

    /// <summary>Твёрдые тела на графике: сетки и, для поля «Температура», значения в узлах; null — тел нет.</summary>
    private List<(Mesh2D Mesh, double[]? NodeValues)>? SolidsView(bool values)
    {
        if (_p.Solver?.Conjugate is { } cht && _p.Solver.Mesh == _p.Mesh)
        {
            bool t = values && FindCustom(_customField) == null && _field == FieldKind.Temperature;
            return cht.Solids.Select(sc => (sc.Mesh, t ? sc.NodeValues() : null)).ToList();
        }
        if (_solidPreview is { } pv && pv.Fluid == _p.Mesh && _p.Setup.Solids.Any(z => z.Enabled))
            return pv.Meshes.Select(m => (m, (double[]?)null)).ToList();
        return null;
    }

    private void ApplyField(double[] cv, double[] nv)
    {
        Graphics.Banded = _banded; Graphics.Levels = _levels;
        double? lo = _autoRange ? null : _rangeMin, hi = _autoRange ? null : _rangeMax;
        if (_autoRange && Graphics.Solids?.Any(x => x.NodeValues != null) == true)
        {
            // шкала — общая для газа и твёрдых тел
            var all = cv.Concat(Graphics.Solids.Where(x => x.NodeValues != null).SelectMany(x => x.NodeValues!)).Where(double.IsFinite).ToList();
            if (all.Count > 0) { lo = all.Min(); hi = all.Max(); }
        }
        Graphics.SetField(cv, nv, lo, hi);
        Graphics.ShowContours = true;
        Graphics.ShowVectors = _gfx == Gfx.Vectors;
        Graphics.ShowMesh = _contourMesh;
        Graphics.Title = CurrentFieldTitle();
        Graphics.Subtitle = _p.Solver != null ? $"{_p.Name} — итерация {_itOffset + _p.Solver.Iteration}" : _p.Name;
        Graphics.Refresh();
    }

    private void RefreshResidualPlot()
    {
        ResidualPlot.Series.Clear();
        ResidualPlot.Title = "Невязки (нормированные)";
        ResidualPlot.XLabel = "Итерация"; ResidualPlot.YLabel = "Невязка"; ResidualPlot.LogY = true;
        for (int k = 0; k < _eqNames.Length; k++)
        {
            var s = new PlotSeries { Name = _eqNames[k], Color = PlotView.Palette[k % PlotView.Palette.Length] };
            foreach (var (it, r) in _res) if (k < r.Length) s.Points.Add(new Point(it, r[k]));
            ResidualPlot.Series.Add(s);
        }
        ResidualPlot.Refresh();
    }

    private void RefreshForcePlot()
    {
        if (_forceVsAngle && _p.Setup.Motion.Enabled && _p.Solver is { MotionHistory.Count: > 1 } ms)
        {
            ForcePlot.Series.Clear();
            ForcePlot.Title = "Петля гистерезиса";
            ForcePlot.XLabel = "Добавка к углу атаки Δα, °"; ForcePlot.YLabel = "Коэффициент";
            var (hcl, hcm) = PlotData.Hysteresis(ms);
            var hl = Series(new PlotLine("Cl", hcl), 0);
            var hm = Series(new PlotLine("Cm", hcm), 2);
            ForcePlot.Series.AddRange(new[] { hl, hm });
            ForcePlot.Refresh();
            return;
        }
        if (PlotAeroResponse()) return;
        if (_p.Setup.Unsteady.Enabled && _p.Solver is { TimeHistory.Count: > 0 } us)
        {
            ForcePlot.Series.Clear();
            ForcePlot.Title = "Силы по времени";
            ForcePlot.XLabel = "Время, с"; ForcePlot.YLabel = "Коэффициент";
            var tl = new PlotSeries { Name = "Cl", Color = PlotView.Palette[0] };
            var td = new PlotSeries { Name = "Cd", Color = PlotView.Palette[1] };
            var tm = new PlotSeries { Name = "Cm", Color = PlotView.Palette[2] };
            foreach (var (t, f, _) in us.TimeHistory) { tl.Points.Add(new Point(t, f.Cl)); td.Points.Add(new Point(t, f.Cd)); tm.Points.Add(new Point(t, f.Cm)); }
            ForcePlot.Series.AddRange(new[] { tl, td, tm });
            ForcePlot.Refresh();
            return;
        }
        ForcePlot.Series.Clear();
        ForcePlot.Title = "Мониторы сил";
        ForcePlot.XLabel = "Итерация"; ForcePlot.YLabel = "Коэффициент";
        var cl = new PlotSeries { Name = "Cl", Color = PlotView.Palette[0] };
        var cd = new PlotSeries { Name = "Cd", Color = PlotView.Palette[1] };
        var cm = new PlotSeries { Name = "Cm", Color = PlotView.Palette[2] };
        foreach (var f in _forces) { cl.Points.Add(new Point(f.It, f.Cl)); cd.Points.Add(new Point(f.It, f.Cd)); cm.Points.Add(new Point(f.It, f.Cm)); }
        ForcePlot.Series.AddRange(new[] { cl, cd, cm });
        ForcePlot.Refresh();
    }

    private void PlotWall()
    {
        XyPlot.Series.Clear();
        var q = (WallQuantity)_wallQuantity;
        XyPlot.Title = "Распределение по стенке: " + PlotData.WallQuantityNames[_wallQuantity];
        XyPlot.XLabel = _p.MeshKind == MeshKind.Channel ? "x, м" : "x/c"; XyPlot.YLabel = PlotData.WallQuantityNames[_wallQuantity];
        XyPlot.InvertY = q == WallQuantity.Cp; XyPlot.LogY = false;
        int k = 0;
        foreach (var line in PlotData.Wall(_p, _wallZone, q))
        {
            bool panel = line.Name.StartsWith("Панельный", StringComparison.Ordinal);
            XyPlot.Series.Add(Series(line, panel ? 2 + (k++ % 2) : (line.Name.EndsWith("низ", StringComparison.Ordinal) ? 1 : 0), markers: !panel, drawLine: panel));
        }
        AddWallOverlays(q);
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
    }

    /// <summary>Серия графика из набора точек с цветом палитры.</summary>
    private static PlotSeries Series(PlotLine line, int color, bool markers = false, bool drawLine = true)
    {
        var sr = new PlotSeries { Name = line.Name, Color = PlotView.Palette[color % PlotView.Palette.Length], Markers = markers, Line = drawLine };
        foreach (var (x, y) in line.Points) sr.Points.Add(new Point(x, y));
        return sr;
    }

}
