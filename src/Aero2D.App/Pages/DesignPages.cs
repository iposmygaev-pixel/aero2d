using System.Diagnostics;
using System.Globalization;
using System.Text;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Aero2D.Core.Design;
using Aero2D.Core.Geometry;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Avalonia;
using Avalonia.Threading;

namespace Aero2D.App;

// Серии расчётов, чувствительность (сопряжённый метод), оптимизация формы.
public partial class MainWindow
{
    private int _seriesPlot; // 0 Cl, 1 Cd, 2 Cm, 3 Cl/Cd
    private static readonly string[] SeriesPlotNames = { "Cl", "Cd", "Cm", "Cl/Cd" };

    // ======================================================================
    // Серия расчётов
    // ======================================================================

    private void PageSeries(string tag)
    {
        var ss = _p.Series;
        TaskTitle.Text = "Серия расчётов";
        Note("Серия расчётов по числу Маха, Рейнольдса, углу потока или параметрам механизации. Параметры потока меняются " +
             "во всех зонах входа и дальнего поля, и каждая точка продолжает решение предыдущей. Параметры закрылка и предкрылка " +
             "меняют геометрию: для каждой точки сетка строится заново.");
        var g = NewGrid();
        g.AddObject(ss, "Parameter", "Start", "End", "Step", "Values", "IterationsPerPoint", "ForceTolerance");
        g.Changed += n => { if (n == "Parameter") ShowPage(tag); };
        double cur = double.NaN;
        try { cur = ParameterSeries.Current(_p, ss.Parameter); } catch (Exception) { }
        var errs = ss.Validate(_p);
        Note(errs.Count > 0
            ? "⚠ " + string.Join("; ", errs)
            : string.Create(Ci, $"Точек: {ss.Points().Count}. Текущее значение: {cur:G6}. Число Рейнольдса задаётся по опорной длине; " +
                                $"у сжимаемого решателя оно меняется давлением набегающего потока (M и T сохраняются)."));
        var r = Row();
        var run = MakeButton("▶ Рассчитать серию", () => _ = Safe(RunSeries)); run.Classes.Add("accent");
        r.Children.Add(run);
        r.Children.Add(MakeButton("■ Стоп", Stop));
        if (_p.SeriesResult.Count > 0)
        {
            var g2 = NewGrid();
            Combo(g2, "График", SeriesPlotNames, _seriesPlot, i => { _seriesPlot = i; PlotSeries(); });
            var r2 = Row();
            r2.Children.Add(MakeButton("Показать график", PlotSeries));
            r2.Children.Add(MakeButton("Экспорт CSV…", () => _ = Safe(() => Export("series"))));
            Report(ParameterSeries.Report(_p.SeriesResultParameter, _p.SeriesResult));
        }
    }

    private async Task RunSeries()
    {
        if (_busy) return;
        var ss = _p.Series;
        var errs = ss.Validate(_p);
        if (errs.Count > 0) { Log("Серия: " + string.Join("; ", errs)); return; }
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return; }
        if (_autoReference) _p.UpdateReference();
        var pts = ss.Points();
        var ct = BeginCancellable("Серия расчётов…");
        Log(string.Create(Ci, $"Серия: {ParameterSeries.Title(ss.Parameter)}, {pts.Count} точек ({string.Join(", ", pts.Select(v => v.ToString("G6", Ci)))}), до {ss.IterationsPerPoint} итераций на точку."));
        var sw = Stopwatch.StartNew(); var lastUi = Stopwatch.StartNew();
        var live = new List<SeriesPoint>();
        _p.SeriesResult = new();
        await RunCancellable(async () =>
        {
            await Task.Run(() => ParameterSeries.Run(_p, ss,
                (v, it, res) =>
                {
                    if (lastUi.ElapsedMilliseconds < 500) return;
                    lastUi.Restart();
                    double m = res.Max();
                    Dispatcher.UIThread.Post(() => SetStatus(string.Create(Ci, $"Серия: {v:G6}, итерация {it}, невязка {m:0.00e+00}")));
                },
                (pt, solver) => Dispatcher.UIThread.Post(() =>
                {
                    Log(string.Create(Ci, $"  {pt.Value,10:G6}  Cl = {pt.Cl,9:F5}  Cd = {pt.Cd,9:F6}  Cm = {pt.Cm,9:F5}  итераций {pt.Iterations}{(pt.Converged ? "" : " — не сошлась")}"));
                    live.Add(pt);
                    PlotSeries(live, ss.Parameter);
                }), ct), ct);
        }, "Серия остановлена пользователем.");
        _setupChanged = false;
        if (_p.Solver != null) _eqNames = _p.Solver.EquationNames;
        Log($"Серия: рассчитано {_p.SeriesResult.Count} точек за {sw.Elapsed.TotalSeconds:F0} с. Поле решения и сетка — для последней точки.");
        SetStatus("Серия рассчитана");
        PlotSeries();
        BuildOutline();
        if (_currentPage == "series") ShowPage("series");
    }

    private void PlotSeries() => PlotSeries(_p.SeriesResult, _p.SeriesResultParameter);

    private void PlotSeries(IReadOnlyList<SeriesPoint> pts, SeriesParameter par)
    {
        if (pts.Count == 0) return;
        Func<SeriesPoint, double> y = _seriesPlot switch
        {
            0 => p => p.Cl, 1 => p => p.Cd, 2 => p => p.Cm, _ => p => Math.Abs(p.Cd) > 1e-12 ? p.Cl / p.Cd : 0,
        };
        XyPlot.Series.Clear();
        XyPlot.InvertY = false; XyPlot.LogY = false;
        XyPlot.Title = "Серия: " + SeriesPlotNames[_seriesPlot];
        XyPlot.XLabel = ParameterSeries.Title(par); XyPlot.YLabel = SeriesPlotNames[_seriesPlot];
        XyPlot.Series.Add(Series(new PlotLine(_p.Name, pts.Select(p => (p.Value, y(p))).ToList()), 0, markers: true));
        if (_seriesPlot == 0) AddExperimentSeries(ExperimentTarget.Series, null);
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
    }

    // ======================================================================
    // Чувствительность
    // ======================================================================

    private void PageSensitivity(string tag)
    {
        TaskTitle.Text = "Чувствительность к форме (сопряжённый метод)";
        Note("Дискретный сопряжённый метод: одна дополнительная линейная задача даёт производные Cl, Cd или Cm по смещению " +
             "каждой точки стенки. Красные штрихи — смещение стенки наружу (в поток) увеличивает величину, синие — уменьшает; " +
             "длина пропорциональна чувствительности. Нужно сошедшееся стационарное решение.");
        var g = NewGrid();
        g.AddObject(_p, "SensitivityObjective");
        var r = Row();
        var run = MakeButton("▶ Рассчитать", () => _ = Safe(RunSensitivity)); run.Classes.Add("accent");
        r.Children.Add(run);
        r.Children.Add(MakeButton("■ Стоп", Stop));
        if (_p.Sensitivity is { } map)
        {
            var r2 = Row();
            r2.Children.Add(MakeButton("Показать на контуре", ShowSensitivity));
            r2.Children.Add(MakeButton("График по хорде", PlotSensitivity));
            r2.Children.Add(MakeButton("Экспорт CSV…", () => _ = Safe(() => Export("sensitivity"))));
            int iMax = Array.IndexOf(map.Values, map.Values.MaxBy(Math.Abs));
            Note(string.Create(Ci, $"{Aero2D.App.Services.Labels.Enum(map.Objective)}, зона «{map.Zone}», {map.Points.Length} точек. " +
                                   $"Наибольшая по модулю: {map.Values[iMax]:G4} при x/c = {map.ChordPosition[iMax]:F3} ({(map.Upper[iMax] ? "верх" : "низ")})."), dim: false);
        }
    }

    private async Task RunSensitivity()
    {
        if (_busy) return;
        if (_p.Solver == null) { Log("Нет решения: сначала выполните расчёт."); return; }
        var o = _p.SensitivityObjective;
        var ct = BeginCancellable("Сопряжённая задача…");
        Log($"Чувствительность: {Aero2D.App.Services.Labels.Enum(o)}.");
        var lastUi = Stopwatch.StartNew();
        await RunCancellable(async () =>
        {
            await Task.Run(() => DiscreteAdjoint.Compute(_p, o, null,
                s => Dispatcher.UIThread.Post(() => Log("  " + s)),
                (i, n) =>
                {
                    if (lastUi.ElapsedMilliseconds < 300 && i < n) return;
                    lastUi.Restart();
                    Dispatcher.UIThread.Post(() => SetStatus($"Чувствительность: узел {i} из {n}"));
                }, ct), ct);
        }, "Расчёт чувствительности остановлен.");
        if (_p.Sensitivity == null) return;
        SetStatus("Чувствительность рассчитана");
        ShowSensitivity();
        BuildOutline();
        if (_currentPage == "sensitivity") ShowPage("sensitivity");
    }

    private void ShowSensitivity()
    {
        if (_p.Sensitivity is not { } m) return;
        if (_p.Solver != null) ShowResults(); else ShowMesh();
        Graphics.Hairs = (m.Points, m.Normals, m.Values);
        Graphics.Subtitle = $"Чувствительность: {Aero2D.App.Services.Labels.Enum(m.Objective)} (красный — рост при смещении наружу)";
        Graphics.Refresh();
        ViewTabs.SelectedIndex = 0;
    }

    private void PlotSensitivity()
    {
        if (_p.Sensitivity is not { } m) return;
        XyPlot.Series.Clear();
        XyPlot.InvertY = false; XyPlot.LogY = false;
        XyPlot.Title = "Чувствительность: " + Aero2D.App.Services.Labels.Enum(m.Objective);
        XyPlot.XLabel = "x/c"; XyPlot.YLabel = "dI/dn";
        for (int side = 0; side < 2; side++)
        {
            var pts = Enumerable.Range(0, m.Points.Length).Where(i => m.Upper[i] == (side == 0))
                .Select(i => (m.ChordPosition[i], m.Values[i])).OrderBy(t => t.Item1).ToList();
            XyPlot.Series.Add(Series(new PlotLine(side == 0 ? "верх" : "низ", pts), side, markers: true));
        }
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
    }

    // ======================================================================
    // Оптимизация формы
    // ======================================================================

    private void PageOptimize(string tag)
    {
        var o = _p.OptimizationSettings;
        TaskTitle.Text = "Оптимизация формы";
        Note("Форма меняется горбами Хикса–Хенна на верхней и нижней сторонах (носок и задняя кромка неподвижны), сетка " +
             "деформируется без перестроения, расчёт на каждом шаге продолжается с предыдущего решения. Градиенты — сопряжённым " +
             "методом (два решения сопряжённой задачи на шаг, независимо от числа параметров) или конечными разностями " +
             "(расчёт течения на каждый параметр). Ограничения: Cl не ниже исходного, толщина не меньше исходной.");
        var g = NewGrid();
        g.AddObject(o, "Goal", "KeepLift", "MinLift", "KeepThickness", "MinThickness", "Zone", "BumpsPerSide",
            "DesignIterations", "FlowIterations", "TrustRadius", "MaxAmplitude", "Gradient");
        var errs = o.Validate();
        if (errs.Count > 0) Note("⚠ " + string.Join("; ", errs));
        var r = Row();
        var run = MakeButton("▶ Оптимизировать", () => _ = Safe(RunOptimization)); run.Classes.Add("accent");
        r.Children.Add(run);
        r.Children.Add(MakeButton("■ Стоп", Stop));
        if (_p.Optimization is { History.Count: > 0 } res)
        {
            var r2 = Row();
            r2.Children.Add(MakeButton("Формы на графике", ShowOptimizedShape));
            r2.Children.Add(MakeButton("История", PlotOptimization));
            r2.Children.Add(MakeButton("Экспорт CSV…", () => _ = Safe(() => Export("optimization"))));
            Button("Сохранить форму как тело (точки контура)", () => ApplyOptimizedShape());
            Report(res.Report());
        }
    }

    private async Task RunOptimization()
    {
        if (_busy) return;
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return; }
        var o = _p.OptimizationSettings;
        var errs = o.Validate();
        if (errs.Count > 0) { Log("Оптимизация: " + string.Join("; ", errs)); return; }
        if (_autoReference) _p.UpdateReference();
        var ct = BeginCancellable("Оптимизация формы…");
        var sw = Stopwatch.StartNew();
        var live = new List<DesignStep>();
        await RunCancellable(async () =>
        {
            await Task.Run(() => ShapeOptimizer.Run(_p, o,
                st => Dispatcher.UIThread.Post(() => { live.Add(st); PlotOptimization(live); SetStatus($"Оптимизация: шаг {st.Iteration}"); }),
                s => Dispatcher.UIThread.Post(() => Log("  " + s)), ct), ct);
        }, "Оптимизация остановлена пользователем.");
        if (_p.Optimization == null) return;
        _setupChanged = false;
        if (_p.Solver != null) _eqNames = _p.Solver.EquationNames;
        Log($"Оптимизация: {_p.Optimization.History.Count - 1} шагов за {sw.Elapsed.TotalSeconds:F0} с. Сетка и решение — для итоговой формы.");
        Log(_p.Optimization.Report());
        SetStatus("Оптимизация завершена");
        ShowOptimizedShape();
        BuildOutline();
        if (_currentPage == "optimize") ShowPage("optimize");
    }

    private void ShowOptimizedShape()
    {
        if (_p.Optimization is not { } r) return;
        if (_p.Solver != null) ShowResults(); else ShowMesh();
        static Vec2[] Close(Vec2[] a) => a.Length > 0 ? a.Append(a[0]).ToArray() : a;
        Graphics.Overlays = new()
        {
            (Close(r.InitialWall), 0xFF808080, 1.6, true),
            (Close(r.FinalWall), 0xFFD02020, 2.0, false),
        };
        Graphics.Subtitle = "Пунктир — исходная форма, красная линия — оптимизированная";
        Graphics.Refresh();
        ViewTabs.SelectedIndex = 0;
    }

    private void PlotOptimization() { if (_p.Optimization != null) PlotOptimization(_p.Optimization.History); }

    private void PlotOptimization(IReadOnlyList<DesignStep> h)
    {
        if (h.Count == 0) return;
        XyPlot.Series.Clear();
        XyPlot.InvertY = false; XyPlot.LogY = false;
        XyPlot.Title = "Оптимизация: Cd и Cl по шагам (принятые шаги)";
        XyPlot.XLabel = "шаг"; XyPlot.YLabel = "Cd / Cd₀, Cl / Cl₀";
        var acc = h.Where(s => s.Accepted).ToList();
        double cd0 = h[0].Cd, cl0 = Math.Abs(h[0].Cl) > 1e-12 ? h[0].Cl : 1;
        XyPlot.Series.Add(Series(new PlotLine("Cd / Cd₀", acc.Select(s => ((double)s.Iteration, s.Cd / cd0)).ToList()), 1, markers: true));
        XyPlot.Series.Add(Series(new PlotLine("Cl / Cl₀", acc.Select(s => ((double)s.Iteration, s.Cl / cl0)).ToList()), 0, markers: true));
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
    }

    /// <summary>Итоговая форма — в геометрию: тело зоны оптимизации задаётся точками контура.</summary>
    private void ApplyOptimizedShape()
    {
        if (_p.Optimization is not { FinalWall.Length: > 3 } r) return;
        if (_p.HighLift.Kind != FlapKind.None || _p.HighLift.Slat) { Log("Для профиля с механизацией форма в геометрию не переносится: тела строятся по параметрам механизации."); return; }
        var body = _p.Bodies.FirstOrDefault(b => b.Zone == r.Zone);
        if (body == null) { Log($"Нет тела с зоной «{r.Zone}»."); return; }
        body.Source = BodySource.Points;
        body.Points = r.FinalWall.ToList();
        body.Chord = 1; body.AngleDeg = 0; body.OffsetX = 0; body.OffsetY = 0;
        CommitHistory();
        Log($"Тело «{body.Name}» задано точками оптимизированного контура ({r.FinalWall.Length} точек). Сетка строится заново по новой геометрии.");
        BuildOutline();
    }
}
