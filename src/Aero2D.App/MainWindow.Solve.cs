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

// Решатель: инициализация, стационарный и нестационарный расчёт, поляра, панельный метод.
public partial class MainWindow
{
    // ======================================================================
    // Решатель
    // ======================================================================

    private bool Initialize(bool potential = false)
    {
        if (_busy) return false;
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return false; }
        try
        {
            if (_autoReference) _p.UpdateReference();
            var sw = Stopwatch.StartNew();
            var s = new FvSolver(_p.Mesh, _p.Setup);
            s.Initialize();
            if (potential)
            {
                PanelCase.InitializePotential(_p, s);
                Log("Начальное поле — потенциальное течение (панельный метод).");
            }
            _p.Solver = s;
            _setupChanged = false;
            ResetHistory();
            _eqNames = s.EquationNames;
            Log($"Решение инициализировано ({sw.Elapsed.TotalSeconds:F2} с): {s.NVar} уравнений, {_p.Mesh.CellCount} ячеек. " +
                $"Решатель: {Aero2D.App.Services.Labels.Enum(_p.Setup.Solver)}, {Aero2D.App.Services.Labels.Enum(_p.Setup.Viscous)}.");
            var rf = _p.Setup.Reference;
            Log(string.Create(Ci, $"Опорные: V = {rf.Velocity:G5} м/с, ρ = {rf.Density:G5} кг/м³, p = {rf.Pressure:G6} Па, L = {rf.Length:G4} м"));
            SetStatus("Инициализировано");
            if (_gfx is Gfx.Contours or Gfx.Vectors) ShowResults();
            return true;
        }
        catch (Exception ex) { Error(ex); return false; }
    }

    private async Task RunSolver(int? iterations = null)
    {
        if (_busy) return;
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return; }
        EndAnimation();
        if (_p.Solver == null && !Initialize()) return;
        var s = _p.Solver!;
        if (_setupChanged)
        {
            // Пересоздать решатель с новыми параметрами, сохранив поле, если число переменных не изменилось
            if (_autoReference) _p.UpdateReference();
            var ns = new FvSolver(_p.Mesh, _p.Setup);
            ns.Initialize();
            if (ns.NVar == s.NVar) { ns.ImportState(s.ExportState()); Log("Параметры постановки изменены — расчёт продолжается с текущего поля."); _itOffset += s.Iteration; }
            else { Log("Изменён набор уравнений — решение инициализировано заново."); ResetHistory(); _eqNames = ns.EquationNames; }
            _p.Solver = s = ns;
            _setupChanged = false;
        }
        if (_gfx is Gfx.Geometry or Gfx.Mesh) { _gfx = Gfx.Contours; }
        Graphics.Streamlines = null; // линии тока относятся к прежнему полю
        if (_p.Setup.Unsteady.Enabled) { await RunUnsteady(s); return; }
        int n = iterations ?? _p.IterationsToRun;
        var ct = BeginCancellable("Расчёт…");
        ViewTabs.SelectedIndex = _gfx == Gfx.Contours && _liveUpdateEvery > 0 ? ViewTabs.SelectedIndex : 1;
        if (ViewTabs.SelectedIndex == 0 && _gfx != Gfx.Contours && _gfx != Gfx.Vectors) ViewTabs.SelectedIndex = 1;
        Log($"Расчёт: до {n} итераций, критерий сходимости {_p.Setup.ConvergenceCriterion.ToString("G3", Ci)}, потоков {Par.Resolve(_p.Setup.Controls.Threads)}");
        Log(" итер  " + string.Join(" ", s.EquationNames.Select(e => e.PadLeft(10))) + "         Cl         Cd    CFL  лин.ит  с/итер");
        int offset = _itOffset;
        var sw = Stopwatch.StartNew();
        var lastUi = Stopwatch.StartNew();
        double lastT = 0;
        bool converged = false;
        int rej0 = s.RejectedSteps, back0 = s.RollBacks, frozen0 = s.LimiterFrozenAt;
        int raised0 = (s.Integrator as NewtonKrylovIntegrator)?.FillRaisedAt ?? -1;
        int live = _liveUpdateEvery;
        var field = _field;
        var custom = FindCustom(_customField);
        var customAll = CustomFields.ToArray();
        var mesh = _p.Mesh;
        await RunCancellable(async () =>
        {
            converged = await Task.Run(() => s.Run(n, (it, r) =>
            {
                var f = s.ForceHistory.Count > 0 ? s.ForceHistory[^1] : new ForceCoefficients(0, 0, 0, 0, 0, 0, 0);
                var copy = (double[])r.Clone();
                double t = sw.Elapsed.TotalSeconds;
                double per = t - lastT; lastT = t;
                int lin = s.LastLinearIterations;
                double cfl = s.Cfl;
                double[]? cv = null, nv = null;
                if (live > 0 && it % live == 0 && _gfx == Gfx.Contours && (custom != null || Fields.NeedsSolution(field)))
                {
                    if (custom == null) cv = Fields.CellValues(mesh, s, field);
                    else
                        try { cv = FieldContext.Evaluate(mesh, s, customAll, custom.Expression); }
                        catch (Exception e) when (e is InvalidOperationException or FormatException) { cv = null; }
                    nv = cv != null ? Fields.ToNodes(mesh, cv) : null;
                }
                Dispatcher.UIThread.Post(() =>
                {
                    _res.Add((offset + it, copy));
                    _forces.Add((offset + it, f.Cl, f.Cd, f.Cm));
                    if (it <= 3 || it % 10 == 0)
                        Log(string.Create(Ci, $"{offset + it,5} ") + string.Join(" ", copy.Select(x => x.ToString("0.0000e+00", Ci).PadLeft(10))) +
                            string.Create(Ci, $" {f.Cl,10:F5} {f.Cd,10:F6} {cfl,6:F0} {lin,6} {per,7:F3}"));
                    if (lastUi.ElapsedMilliseconds > 250 || it <= 2)
                    {
                        lastUi.Restart();
                        RefreshResidualPlot(); RefreshForcePlot();
                        SetStatus($"Итерация {offset + it}, невязка {copy.Max().ToString("0.00e+00", Ci)}");
                    }
                    if (cv != null && nv != null && _gfx == Gfx.Contours && _field == field && FindCustom(_customField) == custom && _p.Mesh == mesh) ApplyField(cv, nv);
                });
                return true;
            }, ct), ct);
        });
        RefreshResidualPlot(); RefreshForcePlot();
        double total = sw.Elapsed.TotalSeconds;
        if (converged) Log($"Решение сошлось за {s.Iteration} итераций ({total:F1} с).");
        else if (ct.IsCancellationRequested) Log($"Расчёт остановлен пользователем на итерации {offset + s.Iteration}.");
        else Log($"Выполнено {s.Iteration} итераций ({total:F1} с), критерий сходимости не достигнут.");
        if (s.RejectedSteps > rej0)
            Log($"Отклонено шагов: {s.RejectedSteps - rej0} (невязка после шага росла более чем в {FvSolver.RejectGrowth:G} раза — шаг повторён с меньшим CFL).");
        if (s.RollBacks > back0)
            Log($"Откатов к лучшему состоянию: {s.RollBacks - back0} (невязка превысила наименьшую более чем в {FvSolver.RollBackGrowth:G} раз — расчёт продолжен с него с меньшим CFL).");
        if (s.LimiterFrozenAt != frozen0 && s.LimiterFrozenAt >= 0)
        {
            Log($"Ограничитель заморожен на итерации {s.LimiterFrozenAt}: невязка перестала снижаться из-за его переключений у скачков{(s.LimiterFrozen ? "" : "; позже снова пересчитывался")}.");
            if (s.Setup.LimiterOptional)
                Log("Течение дозвуковое, скачков нет: без ограничителя («Методы решения» → «Ограничитель градиента»: «Нет») решение не зависит от момента заморозки.");
        }
        if (s.Integrator is NewtonKrylovIntegrator { FillRaisedAt: >= 0 } nk && nk.FillRaisedAt > raised0)
            Log($"Предобуславливатель: ILU(1) с итерации {nk.FillRaisedAt} — переходный этап закончился (невязка течения < 5·10⁻², CFL ≥ 0.2 от наибольшего).");
        var fc = s.Forces();
        Log(string.Create(Ci, $"Cl = {fc.Cl:F5}  Cd = {fc.Cd:F6} (давл. {fc.CdPressure:F6}, трение {fc.CdViscous:F6})  Cm = {fc.Cm:F5}"));
        if (ConjugateReports.Results(s) is { } cht) Log(cht);
        SetStatus(converged ? "Решение сошлось" : "Расчёт завершён");
        if (_gfx is Gfx.Contours or Gfx.Vectors) ShowResults();
        if (_currentPage is "run" or "forces") ShowPage(_currentPage);
    }

    /// <summary>Нестационарный расчёт: шаги по физическому времени с внутренними итерациями.</summary>
    private async Task RunUnsteady(FvSolver s)
    {
        var u = _p.Setup.Unsteady;
        var ct = BeginCancellable("Нестационарный расчёт…");
        ViewTabs.SelectedIndex = 1;
        Log(string.Create(Ci, $"Нестационарный расчёт: {u.Steps} шагов по {u.TimeStep:G4} с, до {u.InnerIterations} внутренних итераций (снижение невязки в {1 / u.InnerTolerance:G3} раз), {(u.Order == TimeOrder.SecondOrder ? "BDF2" : "BDF1")}"));
        var mo = _p.Setup.Motion;
        if (mo.Enabled)
            Log(string.Create(Ci, $"Движение тела: качание θ₀ = {mo.PitchAmplitudeDeg}° вокруг ({mo.Pivot.X:G4}; {mo.Pivot.Y:G4}), h₀ = {mo.PlungeAmplitude:G4} м, " +
                $"f = {mo.Frequency:G4} Гц, k = {mo.ReducedFrequency(_p.Setup.Reference.Length, _p.Setup.Reference.Velocity):G3}, {1 / (mo.Frequency * u.TimeStep):F1} шагов на период"));
        var ae = _p.Setup.Aeroelastic;
        if (ae.Enabled)
            Log(string.Create(Ci, $"Аэроупругость: μ = {ae.MassRatio:G4}, a = {ae.ElasticAxis:G4}, x_α = {ae.StaticImbalance:G4}, r_α² = {ae.GyrationRadiusSq:G4}, ω_h/ω_α = {ae.FrequencyRatio:G4}, V* = {ae.SpeedIndex:G4}") +
                (s.Structure != null ? " (продолжение)" : string.Create(Ci, $", возмущение θ₀ = {ae.InitialPitchDeg:G3}°")));
        Log("  шаг    время, с  внутр.         Cl         Cd");
        int offset = _itOffset;
        var sw = Stopwatch.StartNew();
        var lastUi = Stopwatch.StartNew();
        await RunCancellable(async () =>
        {
            await Task.Run(() => s.RunUnsteady(u.Steps, (step, time) =>
            {
                RecordFrame(s);
                var (t, f, inner) = s.TimeHistory[^1];
                int it = s.Iteration;
                var r = s.ResidualHistory.Count > 0 ? (double[])s.ResidualHistory[^1].Clone() : Array.Empty<double>();
                Dispatcher.UIThread.Post(() =>
                {
                    if (r.Length > 0) _res.Add((offset + it, r));
                    _forces.Add((offset + it, f.Cl, f.Cd, f.Cm));
                    if (step <= 3 || step % 10 == 0)
                        Log(string.Create(Ci, $"{step,6} {time,11:G6} {inner,7} {f.Cl,10:F5} {f.Cd,10:F6}"));
                    if (lastUi.ElapsedMilliseconds > 250)
                    {
                        lastUi.Restart();
                        RefreshResidualPlot(); RefreshForcePlot();
                        SetStatus(string.Create(Ci, $"Шаг {step}, t = {time:G5} с"));
                    }
                });
                return true;
            }, ct), ct);
        });
        RefreshResidualPlot(); RefreshForcePlot();
        Log(string.Create(Ci, $"Выполнено шагов: {s.TimeStepIndex}, t = {s.PhysicalTime:G6} с ({sw.Elapsed.TotalSeconds:F1} с)."));
        if (s.AeroelasticStop != null) Log(s.AeroelasticStop);
        if (_p.Setup.Aeroelastic.Enabled && AeroelasticReports.Response(s, _p.Setup) is { } aer) Log(aer);
        else if (Reports.Unsteady(s, _p.Setup) is { } rep) Log(rep);
        if (ConjugateReports.Results(s) is { } cht) Log(cht);
        _animRange = null;
        SetStatus("Нестационарный расчёт завершён");
        if (_gfx is Gfx.Contours or Gfx.Vectors) ShowResults();
        if (_currentPage is "run" or "forces") ShowPage(_currentPage);
    }

    private async Task RunPolar()
    {
        if (_busy) return;
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return; }
        if (_autoReference) _p.UpdateReference();
        var ps = _p.PolarSettings;
        var angles = ps.Angles();
        var ct = BeginCancellable("Поляра…");
        Log(string.Create(Ci, $"Поляра: {angles.Count} точек, α от {ps.AlphaStart} до {ps.AlphaEnd}° с шагом {ps.AlphaStep}°, до {ps.IterationsPerPoint} итераций на точку."));
        var sw = Stopwatch.StartNew();
        var lastUi = Stopwatch.StartNew();
        _p.Polar = new();
        var live = new List<PolarPoint>();
        await RunCancellable(async () =>
        {
            await Task.Run(() => PolarSweep.Run(_p, ps,
                (alpha, it, r) =>
                {
                    if (lastUi.ElapsedMilliseconds < 500) return;
                    lastUi.Restart();
                    var copy = r.Max();
                    Dispatcher.UIThread.Post(() => SetStatus(string.Create(Ci, $"Поляра: α = {alpha}°, итерация {it}, невязка {copy:0.00e+00}")));
                },
                (pt, solver) => Dispatcher.UIThread.Post(() =>
                {
                    Log(string.Create(Ci, $"  α = {pt.Alpha,6:F2}°  Cl = {pt.Cl,9:F5}  Cd = {pt.Cd,9:F6}  Cm = {pt.Cm,9:F5}  итераций {pt.Iterations}") +
                        (pt.Converged ? $" (сходимость: {pt.StopReason})" : " — не сошлась"));
                    live.Add(pt);
                    PlotPolar(live);
                }), ct), ct);
        }, "Поляра остановлена пользователем.");
        _setupChanged = false;
        if (_p.Solver != null) { _eqNames = _p.Solver.EquationNames; }
        Log($"Поляра: рассчитано {_p.Polar.Count} точек за {sw.Elapsed.TotalSeconds:F0} с. Поле решения — для последней точки.");
        SetStatus("Поляра рассчитана");
        PlotPolar();
        if (_currentPage == "polar") ShowPage("polar");
    }

    private void PlotPolar() => PlotPolar(_p.Polar);

    private void PlotPolar(IReadOnlyList<PolarPoint> points)
    {
        if (points.Count == 0) return;
        var kind = (PolarPlot)_polarPlot;
        XyPlot.Series.Clear();
        XyPlot.InvertY = false; XyPlot.LogY = false;
        XyPlot.Title = "Поляра: " + PlotData.PolarPlotNames[_polarPlot];
        (XyPlot.XLabel, XyPlot.YLabel) = PlotData.PolarAxes(kind);
        XyPlot.Series.Add(Series(new PlotLine(_p.Name, PlotData.Polar(points, kind)), 0, markers: true));
        if (kind != PolarPlot.KAlpha)
            AddExperimentSeries(kind switch { PolarPlot.ClAlpha => ExperimentTarget.ClAlpha, PolarPlot.CdAlpha => ExperimentTarget.CdAlpha, PolarPlot.CmAlpha => ExperimentTarget.CmAlpha, _ => ExperimentTarget.ClCd }, null);
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
    }

    private void Stop()
    {
        if (_cts != null) { _cts.Cancel(); SetStatus("Остановка…"); }
    }

    private string ForceReport() => Reports.Forces(_p.Solver!.Forces(), _p.Setup.Reference, _itOffset + _p.Solver.Iteration);

    // ======================================================================
    // Панельный метод
    // ======================================================================

    private void RunPanel()
    {
        if (_p.Bodies.Count == 0) return;
        try
        {
            var sw = Stopwatch.StartNew();
            var res = PanelCase.Run(_p);
            Log($"Панельный метод ({sw.Elapsed.TotalMilliseconds:F0} мс):");
            Log(_p.IsCascade && _p.CascadePanelResult is { } cr ? Reports.CascadePanel(cr, _p.Cascade.Pitch) : Reports.Panel(res, _p.Panel));
            _wallQuantity = 0;
            if (_p.Solver == null) PlotPanelOnly(res);
            else PlotWall();
            if (_currentPage == "panel") ShowPage("panel");
        }
        catch (Exception ex) { Error(ex); }
    }

    /// <summary>Угол атаки (с учётом угла установки тела), M∞ и Re по хорде — из постановки МКО.</summary>
    private void PanelFromSetup()
    {
        if (!PanelCase.FromSetup(_p, _autoReference)) return;
        Log(string.Create(Ci, $"Панельный метод: α = {_p.Panel.AlphaDeg:G4}°, M = {_p.Panel.Mach:G3}, Re = {_p.Panel.Reynolds:E3}"));
    }

    private void PlotPanelOnly(PanelResult res)
    {
        XyPlot.Series.Clear();
        XyPlot.Title = _p.IsCascade && _p.CascadePanelResult is { } cr
            ? string.Create(Ci, $"Панельный метод решётки: Cp, β₁ = {cr.InletAngleDeg:G4}°")
            : string.Create(Ci, $"Панельный метод: Cp, α = {_p.Panel.AlphaDeg:G4}°");
        XyPlot.XLabel = "x/c"; XyPlot.YLabel = "Cp"; XyPlot.InvertY = true; XyPlot.LogY = false;
        if (_p.IsCascade && _p.Bodies.Count > 0)
        {
            // решётка: точки лопатки в координатах области — по хорде и сторонам, как на графике по стенке
            int k = 0;
            foreach (var line in PlotData.Wall(_p, _p.Bodies[0].Zone, WallQuantity.Cp)) XyPlot.Series.Add(Series(line, k++));
        }
        else
        {
            var up = new PlotSeries { Name = "Верх", Color = PlotView.Palette[0] };
            var lo = new PlotSeries { Name = "Низ", Color = PlotView.Palette[1] };
            foreach (var sp in res.Surface) (sp.Upper ? up : lo).Points.Add(new Point(sp.X, sp.Cp));
            foreach (var sr in new[] { up, lo }) sr.Points.Sort((a, b) => a.X.CompareTo(b.X));
            XyPlot.Series.Add(up); XyPlot.Series.Add(lo);
        }
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
    }

    /// <summary>Начать отменяемую фоновую работу: кнопка «Стоп» становится доступной.</summary>
    private CancellationToken BeginCancellable(string status)
    {
        _cts = new CancellationTokenSource();
        SetBusy(true, status);
        return _cts.Token;
    }

    /// <summary>
    /// Выполнить фоновую работу, начатую <see cref="BeginCancellable"/>: отмена — без ошибки (с сообщением, если задано),
    /// исключение — в консоль; затем снять занятость и дождаться отрисовки отложенных сообщений.
    /// </summary>
    private async Task RunCancellable(Func<Task> work, string? cancelled = null)
    {
        try { await work(); }
        catch (OperationCanceledException) { if (cancelled != null) Log(cancelled); }
        catch (Exception ex) { Error(ex); }
        finally
        {
            _cts?.Dispose(); _cts = null;
            SetBusy(false);
        }
        await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Background);
    }
}
