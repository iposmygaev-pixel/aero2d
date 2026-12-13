using System.Globalization;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Avalonia;
using Avalonia.Controls;

namespace Aero2D.App;

// Отчёт HTML/PDF, сравнение двух расчётов, экспериментальные данные на графиках.
public partial class MainWindow
{
    private Comparison? _comparison;
    private FieldKind _compareField = FieldKind.PressureCoefficient;
    private ExperimentTarget _expTarget = ExperimentTarget.Cp;
    private bool _reportGraphics = true, _reportPlot = true, _reportResiduals = true;

    private static readonly string[] ExpTargetNames = { "Cp по стенке", "Cf по стенке", "Поляра Cl(α)", "Поляра Cd(α)", "Поляра Cm(α)", "Поляра Cl(Cd)", "Серия (Cl)" };

    // ======================================================================
    // Отчёт
    // ======================================================================

    private void PageReport(string tag)
    {
        TaskTitle.Text = "Отчёт";
        Note("Отчёт одним файлом: постановка, сетка, сходимость, силы, распределения по стенке, поляра, серия, оптимизация, " +
             "сравнение и экспериментальные точки. Графики — векторные (SVG), снимки окон встроены в файл. " +
             "PDF печатается из HTML браузером Chrome, Edge или Chromium без окна; если браузер не найден, откройте HTML и напечатайте в PDF.");
        var g = NewGrid();
        g.AddHeader("Снимки окон в отчёте");
        AddCheck(g, "Графика (контуры, сетка)", _reportGraphics, v => _reportGraphics = v);
        AddCheck(g, "Текущий график XY", _reportPlot, v => _reportPlot = v);
        AddCheck(g, "Невязки", _reportResiduals, v => _reportResiduals = v);
        var r = Row();
        var html = MakeButton("Сохранить HTML…", () => _ = Safe(() => SaveReport("html"))); html.Classes.Add("accent");
        r.Children.Add(html);
        r.Children.Add(MakeButton("Сохранить PDF…", () => _ = Safe(() => SaveReport("pdf"))));
        Note(ExternalTools.FindBrowser() is { } b ? "Браузер для PDF: " + b : "Браузер для PDF не найден: доступен только HTML.");
    }

    private void AddCheck(PropertyGrid g, string label, bool value, Action<bool> set)
    {
        var c = new CheckBox { Content = label, IsChecked = value };
        c.IsCheckedChanged += (_, _) => set(c.IsChecked == true);
        g.AddWide(c);
    }

    private async Task SaveReport(string ext)
    {
        if (await AskSavePath(ext == "pdf" ? "Сохранить отчёт PDF" : "Сохранить отчёт", _p.Name + "_report", ext) is not { } path) return;
        await SaveReportTo(path);
    }

    /// <summary>Записать отчёт (HTML или PDF — по расширению).</summary>
    private async Task SaveReportTo(string path)
    {
        var x = new ReportExtras { Comparison = _comparison, Label = Aero2D.App.Services.Labels.Enum, Version = AppVersion };
        void Shot(string cap, Control c, bool on)
        {
            if (!on || c.Bounds.Width < 10 || c.Bounds.Height < 10) return;
            try { x.Images.Add((cap, ControlPng(c))); } catch (Exception ex) { Log("Снимок «" + cap + "» не добавлен: " + ex.Message); }
        }
        if (_p.Mesh != null) Shot(Graphics.Title is { Length: > 0 } t ? t : "Графика", Graphics, _reportGraphics);
        if (XyPlot.Series.Count > 0) Shot(XyPlot.Title is { Length: > 0 } t2 ? t2 : "График", XyPlot, _reportPlot);
        if (_p.Solver != null) Shot("Невязки", ResidualPlot, _reportResiduals);
        SetStatus("Отчёт…");
        try
        {
            await Task.Run(() => HtmlReport.Save(path, _p, x));
            Log($"Записан отчёт {path}");
        }
        catch (InvalidOperationException ex) when (path.EndsWith(".pdf", StringComparison.OrdinalIgnoreCase))
        {
            var html = Path.ChangeExtension(path, ".html");
            await Task.Run(() => HtmlReport.Save(html, _p, x));
            Log("PDF не создан: " + ex.Message + " Записан HTML: " + html);
        }
        SetStatus("Готово");
    }

    /// <summary>PNG элемента интерфейса (удвоенное разрешение).</summary>
    private static byte[] ControlPng(Control view, double scale = 2)
    {
        var size = new PixelSize(Math.Max(1, (int)(view.Bounds.Width * scale)), Math.Max(1, (int)(view.Bounds.Height * scale)));
        using var bmp = new Avalonia.Media.Imaging.RenderTargetBitmap(size, new Vector(96 * scale, 96 * scale));
        bmp.Render(view);
        using var ms = new MemoryStream();
        bmp.Save(ms);
        return ms.ToArray();
    }

    // ======================================================================
    // Сравнение
    // ======================================================================

    private void PageCompare(string tag)
    {
        TaskTitle.Text = "Сравнение расчётов";
        Note("Текущий расчёт (A) сравнивается с другим проектом с решением (B, файл *.a2d): таблица сил, распределения по стенке " +
             "на одном графике (B — пунктиром) и разность полей B − A на сетке A. Если сетки разные, поле B интерполируется " +
             "в центры ячеек A; вне области B разность не определена.");
        var r = Row();
        var open = MakeButton("Открыть расчёт B…", () => _ = Safe(OpenComparison)); open.Classes.Add("accent");
        r.Children.Add(open);
        if (_comparison is not { } c) { if (_p.Solver == null) Note("Сначала получите решение текущего проекта."); return; }
        r.Children.Add(MakeButton("Закрыть", () => { _comparison = null; ShowResults(); BuildOutline(); ShowPage("compare"); }));
        Note($"A — «{c.NameA}», B — «{c.NameB}».", dim: false);
        Report(c.ForceTable());
        var g = NewGrid();
        var fields = ContourFields.Values.Where(k => Fields.NeedsSolution(k) && Fields.Available(_p.Solver, k) && Fields.Available(c.B.Solver, k)).Distinct().ToList();
        if (!fields.Contains(_compareField) && fields.Count > 0) _compareField = fields[0];
        Combo(g, "Величина", fields.Select(Fields.Title).ToList(), fields.IndexOf(_compareField), i => _compareField = fields[i]);
        var r2 = Row();
        r2.Children.Add(MakeButton("Разность B − A", ShowDifference));
        r2.Children.Add(MakeButton("Cp: A и B", () => { _wallQuantity = (int)WallQuantity.Cp; PlotWall(); }));
    }

    private async Task OpenComparison()
    {
        if (_p.Solver == null) { Log("Нет решения текущего проекта."); return; }
        if (await Dialogs.OpenAsync("Расчёт для сравнения", "Проект Aero2D", "*.a2d") is not { } path) return;
        await OpenComparisonFile(path);
    }

    private async Task OpenComparisonFile(string path)
    {
        try
        {
            _comparison = await Task.Run(() => Comparison.WithFile(_p, path));
            Log("Сравнение с «" + _comparison.NameB + "»:\n" + _comparison.ForceTable());
            PlotWallIfOpen();
            BuildOutline();
            if (_currentPage == "compare") ShowPage("compare");
        }
        catch (Exception ex) when (ex is InvalidOperationException or IOException or System.Text.Json.JsonException)
        {
            Log("Сравнение невозможно: " + ex.Message);
        }
    }

    private void PlotWallIfOpen() { if (_p.Solver != null) { _wallQuantity = (int)WallQuantity.Cp; PlotWall(); } }

    private void ShowDifference()
    {
        if (_comparison is not { } c || _p.Mesh == null) return;
        if (c.A.Mesh != _p.Mesh || c.A.Solver != _p.Solver) _comparison = c = new Comparison(_p, c.B, c.NameA, c.NameB);
        var d = c.Difference(_compareField);
        var (mx, rms, outside) = Comparison.Stats(d);
        if (Graphics.Mesh != _p.Mesh) { Graphics.SetMesh(_p.Mesh); Graphics.Fit(); }
        Graphics.Overlays = null; Graphics.Hairs = null; Graphics.ShowVectors = false;
        Graphics.Bodies = SafeBodies();
        var dv = d.Select(v => double.IsFinite(v) ? v : 0).ToArray();
        double lim = double.IsFinite(mx) && mx > 0 ? mx : 1;
        Graphics.Banded = _banded; Graphics.Levels = _levels;
        Graphics.SetField(dv, Fields.ToNodes(_p.Mesh, dv), -lim, lim);
        Graphics.ShowContours = true;
        Graphics.Title = "Разность B − A: " + Fields.Title(_compareField);
        Graphics.Subtitle = string.Create(CultureInfo.InvariantCulture, $"{c.NameB} − {c.NameA}: max |Δ| = {mx:G4}, ср. кв. {rms:G4}{(outside > 0 ? $", вне области B {100 * outside:F1} %" : "")}");
        Graphics.Refresh();
        ViewTabs.SelectedIndex = 0;
    }

    // ======================================================================
    // Экспериментальные данные
    // ======================================================================

    private void PageExperiments(string tag)
    {
        TaskTitle.Text = "Экспериментальные данные";
        Note("Точки из файла CSV или текста (два столбца: x и y; разделители «;», табуляция, запятая или пробелы; заголовки и " +
             "комментарии пропускаются; дополнительные столбцы — ещё кривые с тем же x) накладываются чёрными кружками на график " +
             "выбранного вида и попадают в отчёт. Для Cp и Cf x — в долях хорды. Точки сохраняются в проекте.");
        var g = NewGrid();
        Combo(g, "График", ExpTargetNames, (int)_expTarget, i => _expTarget = (ExperimentTarget)i);
        var r = Row();
        var add = MakeButton("Загрузить CSV…", () => _ = Safe(AddExperiment)); add.Classes.Add("accent");
        r.Children.Add(add);
        if (_p.Experiments.Count == 0) return;
        r.Children.Add(MakeButton("Удалить все", () => { _p.Experiments.Clear(); CommitHistory(); BuildOutline(); ShowPage("experiments"); }));
        Header("Загружено");
        foreach (var e in _p.Experiments.ToList())
        {
            var row = Row();
            row.Children.Add(new TextBlock { Text = $"{e.Name} — {ExpTargetNames[(int)e.Target]}, {e.Points.Count} точек", VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center });
            row.Children.Add(MakeButton("Показать", () => ShowExperimentPlot(e.Target)));
            row.Children.Add(MakeButton("✕", () => { _p.Experiments.Remove(e); CommitHistory(); BuildOutline(); ShowPage("experiments"); }));
        }
    }

    private async Task AddExperiment()
    {
        if (await Dialogs.OpenAsync("Экспериментальные данные", "Таблица", "*.csv", "*.txt", "*.dat") is not { } path) return;
        AddExperimentFile(path, _expTarget);
    }

    private void AddExperimentFile(string path, ExperimentTarget target)
    {
        try
        {
            var lines = ExperimentData.Load(path);
            foreach (var l in lines) _p.Experiments.Add(ExperimentCurve.From(l, target));
            CommitHistory();
            Log($"Загружено {lines.Count} кривых ({lines.Sum(l => l.Points.Count)} точек) для графика «{ExpTargetNames[(int)target]}» из {path}");
            ShowExperimentPlot(target);
            BuildOutline();
            if (_currentPage == "experiments") ShowPage("experiments");
        }
        catch (Exception ex) when (ex is FormatException or IOException) { Log("Файл не прочитан: " + ex.Message); }
    }

    private void ShowExperimentPlot(ExperimentTarget t)
    {
        switch (t)
        {
            case ExperimentTarget.Cp or ExperimentTarget.Cf:
                _wallQuantity = (int)(t == ExperimentTarget.Cp ? WallQuantity.Cp : WallQuantity.Cf);
                if (_p.Solver != null) PlotWall(); else PlotExperimentsOnly(t);
                break;
            case ExperimentTarget.Series:
                _seriesPlot = 0;
                if (_p.SeriesResult.Count > 0) PlotSeries(); else PlotExperimentsOnly(t);
                break;
            default:
                _polarPlot = t switch { ExperimentTarget.ClAlpha => 0, ExperimentTarget.CdAlpha => 1, ExperimentTarget.CmAlpha => 2, _ => 3 };
                if (_p.Polar.Count > 0) PlotPolar(); else PlotExperimentsOnly(t);
                break;
        }
    }

    private void PlotExperimentsOnly(ExperimentTarget t)
    {
        XyPlot.Series.Clear();
        XyPlot.Title = ExpTargetNames[(int)t] + " (эксперимент)";
        XyPlot.InvertY = t == ExperimentTarget.Cp; XyPlot.LogY = false;
        AddExperimentSeries(t, null);
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
    }

    /// <summary>Добавить на график XY экспериментальные точки вида <paramref name="t"/> (для стенки — зоны <paramref name="zone"/>).</summary>
    private void AddExperimentSeries(ExperimentTarget t, string? zone)
    {
        string firstWall = _p.Setup.Boundaries.FirstOrDefault(b => b.Type == BcType.Wall)?.Zone ?? "";
        foreach (var e in _p.Experiments.Where(e => e.Target == t))
        {
            if (zone != null && (e.Zone.Length > 0 ? e.Zone != zone : zone != firstWall)) continue;
            var sr = Series(e.Line, 0, markers: true, drawLine: false);
            sr.Color = Avalonia.Media.Color.FromRgb(0x11, 0x11, 0x11);
            XyPlot.Series.Add(sr);
        }
    }

    /// <summary>Наложения на график по стенке: эксперимент и расчёт B (пунктир).</summary>
    private void AddWallOverlays(WallQuantity q)
    {
        if (q is WallQuantity.Cp or WallQuantity.Cf) AddExperimentSeries(q == WallQuantity.Cp ? ExperimentTarget.Cp : ExperimentTarget.Cf, _wallZone);
        if (_comparison is { } c)
        {
            int k = 4;
            foreach (var l in c.Wall(_wallZone, q).Where(l => l.Name.StartsWith(c.NameB, StringComparison.Ordinal)))
            {
                var sr = Series(l, k++, markers: false, drawLine: true);
                sr.Dashed = true;
                XyPlot.Series.Add(sr);
            }
        }
    }
}
