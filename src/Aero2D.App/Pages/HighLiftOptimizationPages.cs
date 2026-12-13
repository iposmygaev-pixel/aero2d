using System.Diagnostics;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Aero2D.Core.Design;
using Aero2D.Core.Post;
using Avalonia.Threading;

namespace Aero2D.App;

// Оптимизация механизации: углы отклонения, зазоры и перекрытия закрылка и предкрылка (поиск по образцу).
public partial class MainWindow
{
    private void PageFlapOptimize(string tag)
    {
        var o = _p.HighLiftOptimizationSettings;
        TaskTitle.Text = "Оптимизация механизации";
        Note("Подбираются углы отклонения, зазоры и перекрытия закрылка и предкрылка. Каждая конфигурация — новая геометрия и " +
             "сетка, поэтому используется поиск по образцу без производных: из лучшей точки пробуются шаги ± по каждому " +
             "параметру, удачный шаг повторяется, а если ни один не улучшил цель — шаги уменьшаются вдвое. Поиск заканчивается, " +
             "когда шаги уменьшились в 8 раз или исчерпано число расчётов. В невязком расчёте нет отрыва, и Cl растёт с углом " +
             "закрылка до верхней границы — для подбора по Cl используйте вязкий расчёт (шаблон «flap1-sa»).");
        var g = NewGrid();
        g.AddObject(o, "Goal", "KeepLift", "MaxEvaluations", "FlowIterations", "ForceTolerance");
        foreach (var v in o.Variables)
        {
            Header(ParameterSeries.Title(v.Parameter));
            var gv = NewGrid();
            gv.AddObject(v, "Enabled", "Min", "Max", "Step");
        }
        var errs = o.Validate(_p);
        if (errs.Count > 0) Note("⚠ " + string.Join("; ", errs));
        var r = Row();
        r.Children.Add(MakeButton("▶ Оптимизировать", RunHighLiftOptimization, accent: true));
        r.Children.Add(MakeButton("■ Стоп", Stop));
        if (_p.HighLiftOptimization is { Evaluations.Count: > 0 } res)
        {
            var r2 = Row();
            r2.Children.Add(MakeButton("История", () => PlotFlapOptimization(res.Evaluations)));
            r2.Children.Add(MakeButton("Экспорт CSV…", () => Export("flapopt")));
            Report(res.Report());
        }
    }

    private async Task RunHighLiftOptimization()
    {
        if (_busy) return;
        var o = _p.HighLiftOptimizationSettings;
        var errs = o.Validate(_p);
        if (errs.Count > 0) { Log("Оптимизация механизации: " + string.Join("; ", errs)); return; }
        var ct = BeginCancellable("Оптимизация механизации…");
        var sw = Stopwatch.StartNew();
        var live = new List<HighLiftEvaluation>();
        bool done = false;
        await RunCancellable(async () =>
        {
            await Task.Run(() => HighLiftOptimizer.Run(_p, o,
                e => Dispatcher.UIThread.Post(() => { live.Add(e); PlotFlapOptimization(live); SetStatus($"Оптимизация механизации: расчёт {e.Index + 1}"); }),
                s => Dispatcher.UIThread.Post(() => Log("  " + s)), ct), ct);
            done = true;
        }, "Оптимизация механизации остановлена — восстановлена исходная конфигурация.");
        _setupChanged = false;
        if (_p.Solver != null) _eqNames = _p.Solver.EquationNames;
        CommitHistory();
        BuildOutline();
        if (!done || _p.HighLiftOptimization == null) { ShowGeometry(); return; }
        Log($"Оптимизация механизации: {_p.HighLiftOptimization.Evaluations.Count} расчётов за {sw.Elapsed.TotalSeconds:F0} с. В проекте — лучшая конфигурация с сеткой и решением.");
        SetStatus("Оптимизация механизации завершена");
        if (_p.Solver != null) ShowResults(); else ShowGeometry();
        PlotFlapOptimization(_p.HighLiftOptimization.Evaluations);
        if (_currentPage == "flap-optimize") ShowPage("flap-optimize");
    }

    private void PlotFlapOptimization(IReadOnlyList<HighLiftEvaluation> ev)
    {
        var ok = ev.Where(e => double.IsFinite(e.Cl)).ToList();
        if (ok.Count == 0) return;
        XyPlot.Series.Clear();
        XyPlot.InvertY = false; XyPlot.LogY = false;
        XyPlot.Title = "Оптимизация механизации: Cl и Cl/Cd по расчётам (маркеры — улучшения)";
        XyPlot.XLabel = "расчёт"; XyPlot.YLabel = "Cl, Cl/Cd / 100";
        XyPlot.Series.Add(Series(new PlotLine("Cl", ok.Select(e => ((double)e.Index, e.Cl)).ToList()), 0));
        XyPlot.Series.Add(Series(new PlotLine("Cl/Cd / 100", ok.Select(e => ((double)e.Index, e.Cl / e.Cd / 100)).ToList()), 1));
        var best = ok.Where(e => e.Improved || e.Index == 0).ToList();
        XyPlot.Series.Add(Series(new PlotLine("лучшие", best.Select(e => ((double)e.Index, e.Cl)).ToList()), 2, markers: true));
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
    }
}
