using System.Globalization;
using Aero2D.App.Services;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;

namespace Aero2D.App;

/// <summary>Где считать интеграл на странице «Интегралы».</summary>
public enum IntegralPlace { Zone, Line, Box, Domain }

/// <summary>Настройки страницы «Интегралы»: место, выражение, зона, отрезок и прямоугольник.</summary>
public sealed class IntegralSettings
{
    public IntegralPlace Place { get; set; } = IntegralPlace.Zone;
    public string Expression { get; set; } = "p";
    public string Zone { get; set; } = "";
    public double X1 { get; set; }
    public double Y1 { get; set; }
    public double X2 { get; set; } = 1;
    public double Y2 { get; set; }
    public int Points { get; set; } = 400;
    public double XMin { get; set; }
    public double YMin { get; set; }
    public double XMax { get; set; } = 1;
    public double YMax { get; set; } = 1;
}

// Этап 32: поля пользователя (калькулятор полей), точечные зонды со спектром, интегралы по зоне, отрезку и области.
public partial class MainWindow
{
    /// <summary>Поле пользователя на контурах (null — встроенная величина <see cref="_field"/>).</summary>
    private string? _customField;
    /// <summary>Поле пользователя на графике вдоль линии (null — <see cref="_lineField"/>).</summary>
    private string? _lineCustom;
    /// <summary>Правится поле с этим именем (null — новое).</summary>
    private string? _calcEdit;
    private string? _probeSel;
    private readonly ProbeSpec _probeDraft = new("p1", 0, 0, "p");
    private readonly IntegralSettings _integral = new();
    private IntegralResult? _lastIntegral;
    private object? _integralFor; // сетка, для которой выставлены отрезок и прямоугольник по умолчанию

    private List<CustomField> CustomFields => _p.Setup.CustomFields;

    private CustomField? FindCustom(string? name) =>
        name == null ? null : CustomFields.FirstOrDefault(c => string.Equals(c.Name, name, StringComparison.OrdinalIgnoreCase));

    /// <summary>Значения поля пользователя в ячейках; ошибка — в журнал и null.</summary>
    private double[]? CustomValues(CustomField f, FvSolver? s)
    {
        if (_p.Mesh is not { } m) return null;
        try { return FieldContext.Evaluate(m, s, CustomFields.ToArray(), f.Expression, _quality); }
        catch (Exception e) when (e is InvalidOperationException or FormatException) { Log($"Поле «{f.Name}»: {e.Message}"); return null; }
    }

    /// <summary>Значения текущей величины контуров: поле пользователя или встроенная.</summary>
    private double[]? CurrentFieldValues(Mesh2D m, FvSolver? s) =>
        FindCustom(_customField) is { } cf ? CustomValues(cf, s) : Fields.CellValues(m, s, _field, _quality);

    private string CurrentFieldTitle() => FindCustom(_customField)?.Title ?? Fields.Title(_field);

    /// <summary>Показать поле пользователя контурами.</summary>
    private void ShowCustom(string name)
    {
        if (FindCustom(name) is not { } f) { Log($"Поля «{name}» нет."); return; }
        if (_p.Mesh == null) { Log("Нет сетки."); return; }
        _customField = f.Name;
        _gfx = _p.Solver != null ? Gfx.Contours : Gfx.Quality;
        ShowResults();
    }

    // ======================================================================
    // Поля пользователя
    // ======================================================================

    private void PageCalc(string tag)
    {
        TaskTitle.Text = "Поля пользователя";
        Note("Новая величина по формуле из величин решения, координат и опорных значений. Поле показывается контурами и " +
             "вдоль линии, записывается зондами, интегрируется и экспортируется в VTK, CSV и CGNS. Поля хранятся в проекте.");
        Header("Поля проекта");
        if (CustomFields.Count == 0) Note("Полей пока нет — задайте первое ниже.");
        foreach (var f in CustomFields.ToList())
        {
            var row = Row();
            var t = new TextBlock
            {
                Text = $"{f.Name} = {f.Expression}" + (f.Unit.Length > 0 ? $"  [{f.Unit}]" : ""), VerticalAlignment = VerticalAlignment.Center,
                MaxWidth = 230, TextTrimming = TextTrimming.CharacterEllipsis, FontWeight = f.Name == _calcEdit ? FontWeight.Bold : FontWeight.Normal,
            };
            ToolTip.SetTip(t, $"{f.Name} = {f.Expression}");
            row.Children.Add(t);
            row.Children.Add(MakeButton("Показать", () => ShowCustom(f.Name)));
            row.Children.Add(MakeButton("Изменить", () => { _calcEdit = f.Name; ShowPage("calc"); }));
            row.Children.Add(MakeButton("Удалить", () =>
            {
                if (FieldCalculator.Remove(CustomFields, f.Name) is { } err) { Log(err); return; }
                if (_customField == f.Name) _customField = null;
                if (_lineCustom == f.Name) _lineCustom = null;
                if (_calcEdit == f.Name) _calcEdit = null;
                CommitHistory(); BuildOutline(); ShowPage("calc");
                Log($"Поле «{f.Name}» удалено.");
            }));
        }
        var edit = FindCustom(_calcEdit);
        if (edit == null) _calcEdit = null;
        Header(edit == null ? "Новое поле" : $"Правка поля «{edit.Name}»");
        var g = NewGrid();
        var name = new TextBox { Text = edit?.Name ?? NextCustomName(), MinHeight = 24, Watermark = "имя: буквы, цифры, _" };
        var expr = new TextBox { Text = edit?.Expression ?? "", MinHeight = 24, Watermark = "например, (p0 - p_inf)/q_inf" };
        var unit = new TextBox { Text = edit?.Unit ?? "", MinHeight = 24, Watermark = "например, Па" };
        g.AddRow(GridLabel("Имя"), name);
        g.AddRow(GridLabel("Выражение"), expr);
        g.AddRow(GridLabel("Единица"), unit);
        var msg = Note("", dim: false);
        bool Save(bool show)
        {
            var err = FieldCalculator.Define(CustomFields, name.Text ?? "", expr.Text ?? "", unit.Text ?? "", edit?.Name);
            if (err != null) { msg.Text = Loc.T(err); return false; }
            string nm = (name.Text ?? "").Trim();
            if (edit != null && _customField == edit.Name) _customField = nm;
            if (edit != null && _lineCustom == edit.Name) _lineCustom = nm;
            _calcEdit = null;
            CommitHistory(); BuildOutline();
            Log(PostCommands.ListFields(CustomFields.Where(c => c.Name == nm).ToList()).Trim());
            ShowPage("calc");
            if (show) ShowCustom(nm);
            return true;
        }
        var buttons = Row();
        buttons.Children.Add(MakeButton("Проверить", () =>
        {
            var others = CustomFields.Where(c => c.Name != edit?.Name).ToList();
            var err = FieldExpression.NameError((name.Text ?? "").Trim()) ?? FieldExpression.Check(expr.Text ?? "", nm => others.Any(c => string.Equals(c.Name, nm, StringComparison.OrdinalIgnoreCase)));
            msg.Text = Loc.T(err ?? "Выражение верно.");
        }));
        buttons.Children.Add(MakeButton(edit == null ? "Добавить" : "Сохранить", () => Save(false), accent: true));
        buttons.Children.Add(MakeButton("Сохранить и показать", () => Save(true)));
        if (edit != null) buttons.Children.Add(MakeButton("Отмена", () => { _calcEdit = null; ShowPage("calc"); }));
        Header("Справка: что можно писать в выражении");
        Note("Операции: + − * / ^ (степень), сравнения < <= > >= == != (1 — да, 0 — нет), && || !, скобки. " +
             "Имена без учёта регистра; в выражении можно ссылаться на другие поля пользователя.");
        Report(CalcHelpText());
    }

    private static TextBlock GridLabel(string text) =>
        new() { Text = Loc.T(text), VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 1, 8, 1) };

    private string NextCustomName()
    {
        for (int i = 1; ; i++)
            if (FindCustom("f" + i) == null) return "f" + i;
    }

    /// <summary>Перечень переменных, постоянных и функций калькулятора (на языке интерфейса).</summary>
    internal static string CalcHelpText()
    {
        var sb = new System.Text.StringBuilder();
        sb.Append(Loc.T("Величины в ячейках:")).Append('\n');
        foreach (var (k, v) in FieldExpression.CellVariables) sb.Append(Ci, $"  {k,-14}{Loc.T(v.Description)}\n");
        sb.Append(Loc.T("В интегралах по зоне и по линии:")).Append('\n');
        foreach (var (k, v) in FieldExpression.FaceVariables) sb.Append(Ci, $"  {k,-14}{Loc.T(v)}\n");
        sb.Append(Loc.T("Постоянные:")).Append('\n');
        foreach (var (k, v) in FieldExpression.Constants) sb.Append(Ci, $"  {k,-14}{Loc.T(v)}\n");
        sb.Append(Loc.T("Функции:")).Append('\n');
        foreach (var (k, v) in FieldExpression.Functions) sb.Append(Ci, $"  {k,-14}{Loc.T(v.Description)}\n");
        sb.Append(Loc.T("Примеры:")).Append('\n');
        sb.Append("  cpt = (p0 - p_inf)/q_inf\n  vratio = vmag / v_inf\n  lambda2 = ddx(u)*ddy(v) - ddy(u)*ddx(v)\n  sep = if(u < 0, 1, 0)\n");
        return sb.ToString().TrimEnd('\n');
    }

    // ======================================================================
    // Зонды
    // ======================================================================

    private void PageProbes(string tag)
    {
        TaskTitle.Text = "Зонды";
        Note("Зонд записывает величину или выражение калькулятора в точке после каждой итерации (стационарный расчёт) или " +
             "каждого шага по времени (нестационарный). Значение — линейная реконструкция по ячейке, в которой лежит точка, и её соседям. " +
             "По истории по времени строится спектр: частота пика и число Струхаля.");
        var probes = _p.Setup.Probes;
        Header("Зонды проекта");
        if (probes.Count == 0) Note("Зондов пока нет — задайте точку ниже или щёлкните по графике.");
        foreach (var sp in probes.ToList())
        {
            var tr = _p.Solver?.Probes.Find(sp.Name);
            var row = Row();
            var t = new TextBlock
            {
                Text = string.Create(Ci, $"{sp.Name}  ({sp.X:G5}; {sp.Y:G5})  {sp.Expression}") + ProbeState(sp, tr),
                VerticalAlignment = VerticalAlignment.Center, MaxWidth = 250, TextTrimming = TextTrimming.CharacterEllipsis,
                FontWeight = string.Equals(sp.Name, _probeSel, StringComparison.OrdinalIgnoreCase) ? FontWeight.Bold : FontWeight.Normal,
            };
            ToolTip.SetTip(t, t.Text);
            row.Children.Add(t);
            row.Children.Add(MakeButton("История", () => { _probeSel = sp.Name; PlotProbes(sp.Name); ShowPage("probes"); }));
            row.Children.Add(MakeButton("Спектр", () => { _probeSel = sp.Name; ProbeSpectrum(sp.Name); }));
            row.Children.Add(MakeButton("Удалить", () => DeleteProbe(sp.Name)));
        }
        if (probes.Count > 0)
        {
            var all = Row();
            all.Children.Add(MakeButton("Все на одном графике", () => PlotProbes(null)));
            all.Children.Add(MakeButton("Экспорт CSV…", () => Export("probes")));
            all.Children.Add(MakeButton("Удалить все", () => { probes.Clear(); _probeSel = null; CommitHistory(); BuildOutline(); ShowPage("probes"); }));
        }
        Header("Новый зонд");
        if (probes.Any(p => string.Equals(p.Name, _probeDraft.Name, StringComparison.OrdinalIgnoreCase))) _probeDraft.Name = NextProbeName();
        var g = NewGrid();
        g.AddObject(_probeDraft, nameof(ProbeSpec.Name), nameof(ProbeSpec.X), nameof(ProbeSpec.Y), nameof(ProbeSpec.Expression));
        g.Changed += _ => UpdateProbeMarkers();
        var msg = Note("", dim: false);
        var add = Row();
        add.Children.Add(MakeButton("Добавить", () =>
        {
            try { PostCommands.AddProbe(_p.Setup, _probeDraft.Name, _probeDraft.X, _probeDraft.Y, _probeDraft.Expression); }
            catch (ArgumentException e) { msg.Text = Loc.T(e.Message); return; }
            _probeSel = _probeDraft.Name;
            Log(string.Create(Ci, $"Зонд «{_probeDraft.Name}» в точке ({_probeDraft.X:G6}; {_probeDraft.Y:G6}): {_probeDraft.Expression}"));
            _probeDraft.Name = NextProbeName();
            CommitHistory(); BuildOutline(); ShowPage("probes");
        }, accent: true));
        add.Children.Add(MakeButton("Указать точку мышью", StartProbePick));
        Note("Зонды, добавленные во время расчёта, начинают запись со следующей итерации. История хранится в решении " +
             "и начинается заново при инициализации; при продолжении расчёта она дописывается.");
        UpdateProbeMarkers();
    }

    private string ProbeState(ProbeSpec sp, ProbeTrace? tr)
    {
        if (_p.Solver == null) return "";
        if (tr?.Error is { } e) return " — " + e;
        if (tr is { Cell: < 0 }) return " — " + Loc.T("вне области");
        if (tr is { Values.Count: > 0 }) return string.Create(Ci, $" = {tr.Last:G5}");
        try
        {
            double v = ProbeMonitor.ValueAt(_p.Solver, sp.Expression, sp.Point, Sampler());
            return double.IsNaN(v) ? " — " + Loc.T("вне области") : string.Create(Ci, $" = {v:G5}");
        }
        catch (Exception ex) when (ex is InvalidOperationException or FormatException) { return " — " + ex.Message; }
    }

    private string NextProbeName()
    {
        for (int i = 1; ; i++)
            if (!_p.Setup.Probes.Any(p => string.Equals(p.Name, "p" + i, StringComparison.OrdinalIgnoreCase))) return "p" + i;
    }

    private void DeleteProbe(string name)
    {
        _p.Setup.Probes.RemoveAll(p => string.Equals(p.Name, name, StringComparison.OrdinalIgnoreCase));
        if (string.Equals(_probeSel, name, StringComparison.OrdinalIgnoreCase)) _probeSel = null;
        CommitHistory(); BuildOutline();
        if (_currentPage == "probes") ShowPage("probes");
        Log($"Зонд «{name}» удалён.");
    }

    /// <summary>Маркеры зондов на графике (и точка нового зонда пунктиром) — пока открыта страница «Зонды».</summary>
    private void UpdateProbeMarkers()
    {
        if (_p.Mesh == null && _p.Bodies.Count == 0) return;
        var list = _p.Setup.Probes.Select(p => (p.Point, p.Name, string.Equals(p.Name, _probeSel, StringComparison.OrdinalIgnoreCase))).ToList();
        if (!_p.Setup.Probes.Any(p => string.Equals(p.Name, _probeDraft.Name, StringComparison.OrdinalIgnoreCase)))
            list.Add((_probeDraft.Point, "+", false));
        Graphics.Markers = list;
        Graphics.Refresh();
    }

    private void StartProbePick()
    {
        _pickTarget = _probeDraft; _pickStep = 3;
        ViewTabs.SelectedIndex = 0;
        if (_gfx is not (Gfx.Contours or Gfx.Vectors) && _p.Solver != null) { _gfx = Gfx.Contours; ShowResults(); }
        SetStatus("Щёлкните точку зонда в графическом окне (Esc — отмена)");
    }

    /// <summary>История зонда (или всех зондов) на XY-графике.</summary>
    private void PlotProbes(string? name)
    {
        if (_p.Solver is not { } s) { Log("Нет решения."); return; }
        var traces = s.Probes.Traces.Where(t => name == null || string.Equals(t.Spec.Name, name, StringComparison.OrdinalIgnoreCase)).ToList();
        if (traces.Count == 0 || traces.All(t => t.Values.Count == 0)) { Log("Истории зондов нет: выполните расчёт (запись идёт после каждой итерации или шага по времени)."); return; }
        bool byTime = traces.Any(t => t.ByTime && t.Values.Count > 0);
        XyPlot.Series.Clear();
        XyPlot.InvertY = false; XyPlot.LogY = false;
        XyPlot.Title = name != null ? $"Зонд {traces[0].Spec.Name}: {traces[0].Spec.Expression}" : "Зонды";
        XyPlot.XLabel = byTime ? "Время, с" : "Итерация";
        XyPlot.YLabel = name != null ? traces[0].Spec.Expression : "Значение";
        int k = 0;
        foreach (var t in traces)
        {
            var sr = new PlotSeries { Name = $"{t.Spec.Name}: {t.Spec.Expression}", Color = PlotView.Palette[k++ % PlotView.Palette.Length] };
            for (int i = 0; i < t.Values.Count; i++) if (double.IsFinite(t.Values[i])) sr.Points.Add(new Point(t.X[i], t.Values[i]));
            XyPlot.Series.Add(sr);
        }
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
        foreach (var t in traces.Where(t => t.Values.Count > 0))
            Log(string.Create(Ci, $"Зонд «{t.Spec.Name}» ({t.Spec.Expression}): {t.Values.Count} записей, последнее значение {t.Last:G6}"));
    }

    /// <summary>Спектр истории зонда по времени: график и частота пика, число Струхаля.</summary>
    private void ProbeSpectrum(string name)
    {
        if (_p.Solver?.Probes.Find(name) is not { } tr) { Log($"У зонда «{name}» нет истории: выполните расчёт."); return; }
        Spectrum.Result r;
        try { r = PostCommands.SpectrumOf(tr); }
        catch (ArgumentException e) { Log(e.Message); return; }
        XyPlot.Series.Clear();
        XyPlot.InvertY = false; XyPlot.LogY = false;
        XyPlot.Title = $"Спектр: зонд {tr.Spec.Name} ({tr.Spec.Expression})";
        XyPlot.XLabel = "Частота, Гц"; XyPlot.YLabel = "Амплитуда";
        var sr = new PlotSeries { Name = "Амплитуда", Color = PlotView.Palette[0] };
        double fmax = Math.Min(r.Frequency[^1], Math.Max(4 * r.PeakFrequency, 10 * r.Frequency[1]));
        for (int i = 1; i < r.Frequency.Length && r.Frequency[i] <= fmax; i++) sr.Points.Add(new Point(r.Frequency[i], r.Amplitude[i]));
        XyPlot.Series.Add(sr);
        var peak = new PlotSeries { Name = string.Create(Ci, $"Пик f = {r.PeakFrequency:G4} Гц"), Color = PlotView.Palette[1], Markers = true, Line = false };
        peak.Points.Add(new Point(r.PeakFrequency, r.PeakAmplitude));
        XyPlot.Series.Add(peak);
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
        Log(PostCommands.SpectrumText(tr, r, _p.Setup.Reference));
    }

    // ======================================================================
    // Интегралы
    // ======================================================================

    private void DefaultIntegralGeometry()
    {
        if (_integralFor == _p.Mesh || _p.Mesh == null) return;
        _integralFor = _p.Mesh;
        DefaultRake();
        _integral.X1 = _line.X1; _integral.Y1 = _line.Y1; _integral.X2 = _line.X2; _integral.Y2 = _line.Y2;
        var (mn, mx) = _p.Mesh.Bounds();
        _integral.XMin = Math.Round(mn.X, 4); _integral.YMin = Math.Round(mn.Y, 4);
        _integral.XMax = Math.Round(mx.X, 4); _integral.YMax = Math.Round(mx.Y, 4);
        if (_p.Mesh.FindZone(_integral.Zone) == null && _p.Mesh.Zones.Count > 0) _integral.Zone = _p.Mesh.Zones[0].Name;
    }

    private void PageIntegrals(string tag)
    {
        TaskTitle.Text = "Интегралы";
        if (_p.Solver == null || _p.Mesh == null) { Note("Нет решения."); return; }
        DefaultIntegralGeometry();
        var ig = _integral;
        var g = NewGrid();
        var places = new[] { "По граничной зоне", "Вдоль отрезка", "По прямоугольнику", "По всей области" };
        Combo(g, "Где", places, (int)ig.Place, i => { ig.Place = (IntegralPlace)i; ShowPage("integrals"); });
        var expr = new TextBox { Text = ig.Expression, MinHeight = 24, Watermark = "например, p или rho*u" };
        expr.LostFocus += (_, _) => ig.Expression = expr.Text ?? "";
        g.AddRow(GridLabel("Выражение"), expr);
        switch (ig.Place)
        {
            case IntegralPlace.Zone:
                var zones = _p.Mesh.Zones.Select(z => z.Name).ToList();
                if (!zones.Contains(ig.Zone) && zones.Count > 0) ig.Zone = zones[0];
                Combo(g, "Зона", zones, zones.IndexOf(ig.Zone), i => ig.Zone = zones[i]);
                break;
            case IntegralPlace.Line:
                g.AddObject(ig, nameof(IntegralSettings.X1), nameof(IntegralSettings.Y1), nameof(IntegralSettings.X2), nameof(IntegralSettings.Y2), nameof(IntegralSettings.Points));
                g.Changed += _ => ShowIntegralPlace();
                break;
            case IntegralPlace.Box:
                g.AddObject(ig, nameof(IntegralSettings.XMin), nameof(IntegralSettings.YMin), nameof(IntegralSettings.XMax), nameof(IntegralSettings.YMax));
                g.Changed += _ => ShowIntegralPlace();
                break;
        }
        var row = Row();
        row.Children.Add(MakeButton("Вычислить", () => { ig.Expression = expr.Text ?? ""; ComputeIntegral(); }, accent: true));
        if (ig.Place == IntegralPlace.Line) row.Children.Add(MakeButton("Задать мышью", () => StartPick(_integral)));
        if (ig.Place == IntegralPlace.Box) row.Children.Add(MakeButton("Задать мышью", () => StartPick(_integral)));
        var rep = Report(_lastIntegral != null ? IntegralText(_lastIntegral) : Loc.T("Результат появится здесь."));
        rep.Tag = "integral-result";
        Note("Зона: значения пристенных ячеек на гранях (как у сил), nx, ny — единичная нормаль из области. Отрезок: значения в точках " +
             "(линейная реконструкция), правило средней точки; нормаль направлена вправо от направления «начало → конец». Расход " +
             "∫ρ(V·n)dS и среднее по расходу ∫ρ(V·n)φ dS / ∫ρ(V·n)dS — у зоны и отрезка. В осесимметричной задаче — на полный оборот вокруг оси.");
        ShowIntegralPlace();
    }

    /// <summary>Отрезок или прямоугольник интеграла на графике.</summary>
    private void ShowIntegralPlace()
    {
        if (_p.Mesh == null) return;
        var ig = _integral;
        Graphics.ProbeLine = ig.Place == IntegralPlace.Line ? (new Vec2(ig.X1, ig.Y1), new Vec2(ig.X2, ig.Y2)) : null;
        Graphics.Overlays = ig.Place == IntegralPlace.Box
            ? new() { (new[] { new Vec2(ig.XMin, ig.YMin), new Vec2(ig.XMax, ig.YMin), new Vec2(ig.XMax, ig.YMax), new Vec2(ig.XMin, ig.YMax), new Vec2(ig.XMin, ig.YMin) }, 0xFFC000C0, 1.6, true) }
            : null;
        Graphics.Refresh();
    }

    private string IntegralText(IntegralResult r)
    {
        var lines = new List<string>
        {
            Loc.T(r.Where) + ":  " + r.Expression,
            string.Create(Ci, $"{Loc.T(Capital(r.MeasureName.Name))}: {r.Measure:G6} {Loc.T(r.MeasureName.Unit)}"),
            string.Create(Ci, $"{Loc.T("Интеграл")}: {r.Integral:G6}"),
            string.Create(Ci, $"{Loc.T("Среднее")}: {r.Average:G6}"),
        };
        if (!r.Area && double.IsFinite(r.MassFlow))
        {
            lines.Add(string.Create(Ci, $"{Loc.T("Расход")}: {r.MassFlow:G6} {Loc.T("кг/с")}"));
            if (double.IsFinite(r.MassAverage)) lines.Add(string.Create(Ci, $"{Loc.T("Среднее по расходу")}: {r.MassAverage:G6}"));
        }
        return string.Join("\n", lines);
    }

    private static string Capital(string s) => s.Length == 0 ? s : char.ToUpperInvariant(s[0]) + s[1..];

    private IntegralResult? ComputeIntegral()
    {
        if (_p.Solver is not { } s || _p.Mesh == null) { Log("Нет решения."); return null; }
        var ig = _integral;
        try
        {
            _lastIntegral = ig.Place switch
            {
                IntegralPlace.Zone => Integrals.Zone(s, ig.Zone, ig.Expression),
                IntegralPlace.Line => Integrals.Line(s, new Vec2(ig.X1, ig.Y1), new Vec2(ig.X2, ig.Y2), ig.Expression, Math.Clamp(ig.Points, 2, 100000), Sampler()),
                IntegralPlace.Box => Integrals.Area(s, ig.Expression, new Vec2(Math.Min(ig.XMin, ig.XMax), Math.Min(ig.YMin, ig.YMax)), new Vec2(Math.Max(ig.XMin, ig.XMax), Math.Max(ig.YMin, ig.YMax))),
                _ => Integrals.Area(s, ig.Expression),
            };
        }
        catch (Exception e) when (e is ArgumentException or InvalidOperationException or FormatException) { Log("Интеграл: " + e.Message); return null; }
        Log(_lastIntegral.ToString());
        if (_currentPage == "integrals")
            foreach (var c in TaskPanel.Children)
                if (c is TextBox { Tag: "integral-result" } tb) tb.Text = IntegralText(_lastIntegral);
        return _lastIntegral;
    }

    /// <summary>Выбор точки зонда, отрезка или углов прямоугольника интеграла мышью.</summary>
    private bool PostPick(Vec2 w)
    {
        if (_pickStep == 3 && _pickTarget == _probeDraft)
        {
            _pickStep = 0;
            _probeDraft.X = Math.Round(w.X, 5); _probeDraft.Y = Math.Round(w.Y, 5);
            SetStatus("Точка зонда задана — нажмите «Добавить»");
            ShowPage("probes");
            return true;
        }
        if (_pickTarget != _integral || _pickStep != 2) return false;
        _pickStep = 0;
        var a = new Vec2(Math.Round(_pickA.X, 4), Math.Round(_pickA.Y, 4));
        var b = new Vec2(Math.Round(w.X, 4), Math.Round(w.Y, 4));
        if (_integral.Place == IntegralPlace.Box)
        {
            _integral.XMin = Math.Min(a.X, b.X); _integral.XMax = Math.Max(a.X, b.X);
            _integral.YMin = Math.Min(a.Y, b.Y); _integral.YMax = Math.Max(a.Y, b.Y);
        }
        else { _integral.X1 = a.X; _integral.Y1 = a.Y; _integral.X2 = b.X; _integral.Y2 = b.Y; }
        SetStatus("Отрезок задан");
        ShowPage("integrals");
        ComputeIntegral();
        return true;
    }
}
