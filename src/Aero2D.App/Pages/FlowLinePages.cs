using Aero2D.App.Services;
using System.Globalization;
using System.Text;
using Aero2D.App.Views;
using Aero2D.Core.Geometry;
using Aero2D.Core.Post;
using Avalonia;
using Avalonia.Controls;

namespace Aero2D.App;

// Страницы «Линии тока» и «График вдоль линии»: выборка поля в произвольных точках.
public partial class MainWindow
{
    private readonly StreamlineSettings _stream = new();
    private readonly LineProbeSettings _line = new();
    private FieldKind _lineField = FieldKind.PressureCoefficient;
    private FieldSampler? _sampler;
    private List<(double S, Vec2 P, double V)>? _lineData;
    private object? _rakeFor; // сетка, для которой выставлена гребёнка по умолчанию

    /// <summary>Выбор отрезка мышью: 0 — нет, 1/2 — ждём начало/конец; target — какой отрезок задаётся.</summary>
    private int _pickStep;
    private object? _pickTarget;
    private Vec2 _pickA;

    private FieldSampler Sampler() =>
        _sampler != null && _sampler.Mesh == _p.Mesh ? _sampler : (_sampler = new FieldSampler(_p.Mesh!));

    /// <summary>Гребёнка по умолчанию — перед телами, по размаху тел с запасом.</summary>
    private void DefaultRake()
    {
        if (_rakeFor == _p.Mesh || _p.Mesh == null) return;
        _rakeFor = _p.Mesh;
        var bodies = SafeBodies();
        if (bodies.Count == 0 || _p.MeshKind == Core.Case.MeshKind.Channel)
        {
            var (mn, mx) = _p.Mesh.Bounds();
            _stream.X1 = _stream.X2 = mn.X + 0.02 * (mx.X - mn.X);
            _stream.Y1 = mn.Y + 0.05 * (mx.Y - mn.Y); _stream.Y2 = mx.Y - 0.05 * (mx.Y - mn.Y);
            _line.X1 = _line.X2 = 0.5 * (mn.X + mx.X); _line.Y1 = mn.Y; _line.Y2 = mx.Y;
            return;
        }
        var pts = bodies.SelectMany(b => b.Points).ToList();
        double x0 = pts.Min(p => p.X), x1 = pts.Max(p => p.X), y0 = pts.Min(p => p.Y), y1 = pts.Max(p => p.Y);
        double c = Math.Max(x1 - x0, 1e-6);
        _stream.X1 = _stream.X2 = Math.Round(x0 - 0.5 * c, 3);
        _stream.Y1 = Math.Round(y0 - 0.4 * c, 3); _stream.Y2 = Math.Round(y1 + 0.4 * c, 3);
        _line.X1 = Math.Round(x0 - 0.5 * c, 3); _line.X2 = Math.Round(x1 + c, 3);
        _line.Y1 = _line.Y2 = Math.Round(y1 + 0.05 * c, 3);
    }

    private void PageStreamlines(string tag)
    {
        TaskTitle.Text = "Линии тока";
        if (_p.Solver == null || _p.Mesh == null) { Note("Нет решения."); return; }
        DefaultRake();
        var g = NewGrid();
        g.AddObject(_stream);
        g.Changed += _ => { if (Graphics.ProbeLine != null) Graphics.ProbeLine = (_stream.A, _stream.B); Graphics.Refresh(); };
        var row = Row();
        row.Children.Add(MakeButton("Построить", BuildStreamlines));
        row.Children.Add(MakeButton("Задать гребёнку мышью", () => StartPick(_stream)));
        row.Children.Add(MakeButton("Убрать", () => { Graphics.Streamlines = null; Graphics.ProbeLine = null; Graphics.Refresh(); }));
        ((Button)row.Children[0]).Classes.Add("accent");
        Note("Линии тока строятся через точки, равномерно расположенные на отрезке (гребёнке), в обе стороны по потоку. " +
             "Поле скорости интерполируется в узлы сетки; линия заканчивается у стенки, на внешней границе или в точке застоя.");
    }

    private async Task BuildStreamlines()
    {
        if (_p.Solver == null || _p.Mesh == null) { Log("Нет решения."); return; }
        var m = _p.Mesh; var s = _p.Solver;
        var u = Fields.ToNodes(m, Enumerable.Range(0, m.CellCount).Select(c => s.Velocity(c).X).ToArray());
        var v = Fields.ToNodes(m, Enumerable.Range(0, m.CellCount).Select(c => s.Velocity(c).Y).ToArray());
        var sampler = Sampler();
        int n = Math.Clamp(_stream.Count, 1, 500);
        var a = _stream.A; var b = _stream.B;
        var lines = await Task.Run(() =>
            Enumerable.Range(0, n).AsParallel().AsOrdered()
                .Select(i => sampler.Streamline(u, v, Vec2.Lerp(a, b, n == 1 ? 0.5 : i / (n - 1.0))))
                .Where(l => l.Length > 1).ToList());
        // векторы и линии тока вместе нечитаемы — фоном служат контуры текущей величины
        if (_gfx != Gfx.Contours || Graphics.ShowVectors) { _gfx = Gfx.Contours; ShowResults(); }
        ViewTabs.SelectedIndex = 0;
        Graphics.Streamlines = lines;
        Graphics.ProbeLine = (a, b);
        Graphics.Refresh();
        Log($"Линии тока: {lines.Count} из {n} (точки старта вне области пропущены).");
    }

    private void PageLinePlot(string tag)
    {
        TaskTitle.Text = "График вдоль линии";
        if (_p.Solver == null || _p.Mesh == null) { Note("Нет решения."); return; }
        DefaultRake();
        var g = NewGrid();
        var kinds = Enum.GetValues<FieldKind>().Where(Fields.NeedsSolution)
            .Where(k => Fields.Available(_p.Solver, k))
            .Where(k => _p.Solver.IsCompressible || k is not (FieldKind.Density or FieldKind.Mach) && (k != FieldKind.Temperature || _p.Solver.SolvesEnergy))
            .ToList();
        if (!kinds.Contains(_lineField)) _lineField = kinds[0];
        var custom = CustomFields.ToList();
        var titles = kinds.Select(Fields.Title).Concat(custom.Select(c => Loc.T("Поле") + ": " + c.Title)).ToList();
        int sel = FindCustom(_lineCustom) is { } cur ? kinds.Count + custom.IndexOf(cur) : kinds.IndexOf(_lineField);
        Combo(g, "Величина", titles, sel, i =>
        {
            if (i < kinds.Count) { _lineField = kinds[i]; _lineCustom = null; }
            else _lineCustom = custom[i - kinds.Count].Name;
        });
        g.AddObject(_line);
        g.Changed += _ => { Graphics.ProbeLine = (_line.A, _line.B); Graphics.Refresh(); };
        var row = Row();
        row.Children.Add(MakeButton("Построить", PlotLine));
        row.Children.Add(MakeButton("Задать мышью", () => StartPick(_line)));
        row.Children.Add(MakeButton("Экспорт CSV…", ExportLine));
        ((Button)row.Children[0]).Classes.Add("accent");
        Note("Значения интерполируются из узлов сетки; точки внутри тел и вне области пропускаются. По оси X — расстояние от начала отрезка.");
        Graphics.ProbeLine = (_line.A, _line.B);
        Graphics.Refresh();
    }

    private void PlotLine()
    {
        if (_p.Solver == null || _p.Mesh == null) { Log("Нет решения."); return; }
        var m = _p.Mesh;
        var lc = FindCustom(_lineCustom);
        if ((lc != null ? CustomValues(lc, _p.Solver) : Fields.CellValues(m, _p.Solver, _lineField)) is not { } cv) return;
        var nv = Fields.ToNodes(m, cv);
        _lineData = Sampler().SampleLine(nv, _line.A, _line.B, Math.Clamp(_line.Points, 2, 100000));
        string title = lc?.Title ?? Fields.Title(_lineField);
        XyPlot.Series.Clear();
        XyPlot.InvertY = false; XyPlot.LogY = false;
        XyPlot.Title = $"{title} вдоль линии " + string.Create(Ci, $"({_line.X1:G4}; {_line.Y1:G4}) – ({_line.X2:G4}; {_line.Y2:G4})");
        XyPlot.XLabel = "Расстояние от начала, м"; XyPlot.YLabel = title;
        // разрывы (тело на пути) — отдельными сериями, чтобы линия не проходила через тело
        PlotSeries? cur = null;
        foreach (var (s, _, v) in _lineData)
        {
            if (double.IsNaN(v)) { cur = null; continue; }
            if (cur == null)
            {
                cur = new PlotSeries { Name = XyPlot.Series.Count == 0 ? title : "", Color = PlotView.Palette[0] };
                XyPlot.Series.Add(cur);
            }
            cur.Points.Add(new Point(s, v));
        }
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
        Graphics.ProbeLine = (_line.A, _line.B);
        Graphics.Refresh();
        int inside = _lineData.Count(d => !double.IsNaN(d.V));
        Log($"График вдоль линии: {inside} из {_lineData.Count} точек в расчётной области.");
    }

    private async Task ExportLine()
    {
        if (_lineData == null) PlotLine();
        if (_lineData == null) return;
        if (await AskSavePath("График вдоль линии", _p.Name + "_line", "csv") is not { } path) return;
        var sb = new StringBuilder($"s;x;y;{FindCustom(_lineCustom)?.Name ?? _lineField.ToString()}\n");
        foreach (var (s, pt, v) in _lineData.Where(d => !double.IsNaN(d.V)))
            sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"{s:G9};{pt.X:G9};{pt.Y:G9};{v:G9}"));
        await File.WriteAllTextAsync(path, sb.ToString(), new UTF8Encoding(true));
        Log("Записан " + path);
    }

    private void StartPick(object target)
    {
        _pickTarget = target; _pickStep = 1;
        ViewTabs.SelectedIndex = 0;
        if (_gfx is not (Gfx.Contours or Gfx.Vectors) && _p.Solver != null) { _gfx = Gfx.Contours; ShowResults(); }
        SetStatus("Щёлкните начало отрезка в графическом окне (Esc — отмена)");
    }

    private void OnGraphicsClick(Vec2 w)
    {
        if (_pickStep == 0) return;
        if (PostPick(w)) return;
        if (_pickStep == 1) { _pickA = w; _pickStep = 2; SetStatus("Щёлкните конец отрезка"); return; }
        _pickStep = 0;
        var a = new Vec2(Math.Round(_pickA.X, 4), Math.Round(_pickA.Y, 4));
        var b = new Vec2(Math.Round(w.X, 4), Math.Round(w.Y, 4));
        if (_pickTarget == _stream) { _stream.X1 = a.X; _stream.Y1 = a.Y; _stream.X2 = b.X; _stream.Y2 = b.Y; }
        else { _line.X1 = a.X; _line.Y1 = a.Y; _line.X2 = b.X; _line.Y2 = b.Y; }
        Graphics.ProbeLine = (a, b);
        Graphics.Refresh();
        SetStatus("Отрезок задан");
        ShowPage(_currentPage);
        if (_pickTarget == _stream) _ = Safe(BuildStreamlines); else PlotLine();
    }
}
