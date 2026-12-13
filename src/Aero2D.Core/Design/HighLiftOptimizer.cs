using System.Globalization;
using System.Text;
using Aero2D.Core.Case;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Design;

/// <summary>Переменная оптимизации механизации: параметр, границы и начальный шаг поиска.</summary>
public sealed class HighLiftVariable
{
    public SeriesParameter Parameter { get; set; }
    public bool Enabled { get; set; } = true;
    public double Min { get; set; }
    public double Max { get; set; }
    /// <summary>Начальный шаг поиска (в единицах параметра); поиск заканчивается, когда шаг уменьшится в 8 раз.</summary>
    public double Step { get; set; }

    public HighLiftVariable() { }
    public HighLiftVariable(SeriesParameter p, double min, double max, double step, bool enabled = true)
    { Parameter = p; Min = min; Max = max; Step = step; Enabled = enabled; }
}

/// <summary>Параметры оптимизации положения элементов механизации.</summary>
public sealed class HighLiftOptimizationSettings
{
    public OptimizationGoal Goal { get; set; } = OptimizationGoal.MaximizeLift;
    /// <summary>Для минимума Cd и максимума Cl/Cd: не допускать Cl ниже исходного.</summary>
    public bool KeepLift { get; set; } = true;
    /// <summary>Наибольшее число расчётов течения.</summary>
    public int MaxEvaluations { get; set; } = 24;
    /// <summary>Итераций на расчёт (расчёт останавливается раньше по установлению сил).</summary>
    public int FlowIterations { get; set; } = 400;
    /// <summary>Критерий установления сил для каждого расчёта.</summary>
    public double ForceTolerance { get; set; } = 1e-3;

    public List<HighLiftVariable> Variables { get; set; } = new()
    {
        new(SeriesParameter.FlapDeflection, 5, 45, 4),
        new(SeriesParameter.FlapGap, 0.005, 0.05, 0.006),
        new(SeriesParameter.FlapOverlap, -0.02, 0.05, 0.008),
        new(SeriesParameter.SlatDeflection, 5, 40, 4, enabled: false),
        new(SeriesParameter.SlatGap, 0.005, 0.05, 0.006, enabled: false),
    };

    public HighLiftVariable Variable(SeriesParameter p) => Variables.First(v => v.Parameter == p);

    public List<string> Validate(Project p)
    {
        var e = new List<string>();
        var h = p.HighLift;
        if (!h.Enabled) e.Add("механизация не задана (узел «Механизация»: закрылок или предкрылок)");
        var on = Variables.Where(v => v.Enabled).ToList();
        if (on.Count == 0) e.Add("не выбран ни один параметр");
        foreach (var v in on)
        {
            string name = ParameterSeries.Title(v.Parameter);
            if (!ParameterSeries.IsGeometric(v.Parameter)) e.Add($"{name}: не параметр механизации");
            else if (v.Parameter is SeriesParameter.SlatDeflection or SeriesParameter.SlatGap && !h.Slat) e.Add($"{name}: в проекте нет предкрылка");
            else if (v.Parameter is SeriesParameter.FlapDeflection or SeriesParameter.FlapGap or SeriesParameter.FlapOverlap && h.Kind == FlapKind.None)
                e.Add($"{name}: в проекте нет закрылка");
            if (!(v.Max > v.Min)) e.Add($"{name}: верхняя граница должна быть больше нижней");
            if (!(v.Step > 0)) e.Add($"{name}: шаг должен быть положительным");
        }
        if (MaxEvaluations < 2) e.Add("расчётов должно быть не меньше 2");
        if (FlowIterations < 1) e.Add("итераций на расчёт должно быть не меньше 1");
        return e;
    }
}

/// <summary>Расчёт одной конфигурации механизации.</summary>
public sealed record HighLiftEvaluation(int Index, double[] Values, double Cl, double Cd, double Cm, double Objective,
    bool Converged, int Iterations, bool Improved, string? Note);

/// <summary>Итог оптимизации механизации.</summary>
public sealed class HighLiftOptimizationResult
{
    public SeriesParameter[] Parameters { get; set; } = Array.Empty<SeriesParameter>();
    public List<HighLiftEvaluation> Evaluations { get; } = new();
    public double[] Initial { get; set; } = Array.Empty<double>();
    public double[] Best { get; set; } = Array.Empty<double>();
    public OptimizationGoal Goal { get; set; }
    public string StopReason { get; set; } = "";

    public HighLiftEvaluation? Start => Evaluations.FirstOrDefault();
    public HighLiftEvaluation? BestEvaluation => Evaluations.Where(e => e.Improved || e.Index == 0).LastOrDefault();

    public string Report()
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        if (Start is not { } a || BestEvaluation is not { } b) return "Оптимизация механизации не выполнялась.";
        sb.AppendLine(string.Create(ci, $"Расчётов течения: {Evaluations.Count}; {StopReason}"));
        for (int k = 0; k < Parameters.Length; k++)
            sb.AppendLine(string.Create(ci, $"{ParameterSeries.Title(Parameters[k])}: {Initial[k]:G4} → {Best[k]:G4}"));
        sb.Append(string.Create(ci, $"Cl {a.Cl:F4} → {b.Cl:F4}, Cd {a.Cd:F5} → {b.Cd:F5}, Cl/Cd {a.Cl / a.Cd:F1} → {b.Cl / b.Cd:F1}"));
        return sb.ToString();
    }

    public string ToCsv()
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.Append("n;").Append(string.Join(";", Parameters.Select(p => p.ToString()))).AppendLine(";Cl;Cd;Cm;objective;converged;iterations;improved;note");
        foreach (var e in Evaluations)
            sb.Append(e.Index).Append(';').Append(string.Join(";", e.Values.Select(v => v.ToString("G8", ci))))
              .Append(string.Create(ci, $";{e.Cl:G8};{e.Cd:G8};{e.Cm:G8};{e.Objective:G8};{(e.Converged ? 1 : 0)};{e.Iterations};{(e.Improved ? 1 : 0)};"))
              .AppendLine(e.Note ?? "");
        return sb.ToString();
    }
}

/// <summary>
/// Оптимизация положения элементов механизации: углы отклонения, зазоры, перекрытия. Каждая конфигурация —
/// новая геометрия и сетка, поэтому градиенты по форме здесь не годятся (сетка перестраивается, силы меняются
/// скачками на уровне погрешности сетки). Используется поиск по образцу (компасный поиск) с границами:
/// из лучшей точки пробуются шаги ± по каждому параметру; удачный шаг повторяется в том же направлении, если
/// ни один не улучшил цель — шаги уменьшаются вдвое. Не требует производных и устойчив к шуму.
/// </summary>
public static class HighLiftOptimizer
{
    /// <summary>
    /// Минимум функции <paramref name="f"/> (null — точка недопустима) поиском по образцу в прямоугольнике границ.
    /// Возвращает лучшую точку; <paramref name="onEval"/> вызывается после каждого вычисления.
    /// </summary>
    public static (double[] X, double F, string Reason) PatternSearch(Func<double[], double?> f, double[] x0, double[] step,
        double[] lo, double[] hi, int maxEval, Action<double[], double?, bool>? onEval = null, CancellationToken ct = default)
    {
        int n = x0.Length;
        var x = x0.Select((v, i) => Math.Clamp(v, lo[i], hi[i])).ToArray();
        var h = (double[])step.Clone();
        var minStep = step.Select(s => s / 8).ToArray();
        var cache = new Dictionary<string, double?>();
        int evals = 0;
        string Key(double[] p) => string.Join(";", p.Select(v => v.ToString("G10", CultureInfo.InvariantCulture)));
        double? Eval(double[] p, out bool cached)
        {
            var key = Key(p);
            cached = cache.TryGetValue(key, out var v);
            if (cached) return v;
            ct.ThrowIfCancellationRequested();
            v = f(p);
            evals++;
            cache[key] = v;
            return v;
        }
        double fx = Eval(x, out _) ?? throw new InvalidOperationException("Исходная конфигурация недопустима");
        onEval?.Invoke(x, fx, true);
        while (true)
        {
            if (evals >= maxEval) return (x, fx, "достигнуто наибольшее число расчётов");
            if (Enumerable.Range(0, n).All(i => h[i] <= minStep[i] * (1 + 1e-9))) return (x, fx, "шаг поиска уменьшен в 8 раз — точка найдена");
            bool improved = false;
            for (int i = 0; i < n && !improved; i++)
            {
                if (h[i] <= minStep[i] * (1 + 1e-9)) continue;
                foreach (int sgn in new[] { 1, -1 })
                {
                    if (evals >= maxEval) break;
                    var t = (double[])x.Clone();
                    t[i] = Math.Clamp(x[i] + sgn * h[i], lo[i], hi[i]);
                    if (t[i] == x[i]) continue;
                    var ft = Eval(t, out bool cached);
                    bool better = ft is { } v && v < fx - 1e-12 * Math.Max(1, Math.Abs(fx));
                    if (!cached) onEval?.Invoke(t, ft, better);
                    if (!better) continue;
                    x = t; fx = ft!.Value; improved = true;
                    // удачное направление — ещё шаг туда же
                    while (evals < maxEval)
                    {
                        var u = (double[])x.Clone();
                        u[i] = Math.Clamp(x[i] + sgn * h[i], lo[i], hi[i]);
                        if (u[i] == x[i]) break;
                        var fu = Eval(u, out bool c2);
                        bool b2 = fu is { } w && w < fx - 1e-12 * Math.Max(1, Math.Abs(fx));
                        if (!c2) onEval?.Invoke(u, fu, b2);
                        if (!b2) break;
                        x = u; fx = fu!.Value;
                    }
                    break;
                }
            }
            if (!improved) for (int i = 0; i < n; i++) h[i] = Math.Max(h[i] / 2, minStep[i]);
        }
    }

    /// <summary>
    /// Оптимизация механизации проекта. Итог — лучшая конфигурация в проекте (механизация, тела, сетка и решение).
    /// </summary>
    public static HighLiftOptimizationResult Run(Project p, HighLiftOptimizationSettings o, Action<HighLiftEvaluation>? onEval = null,
        Action<string>? log = null, CancellationToken ct = default)
    {
        var errs = o.Validate(p);
        if (errs.Count > 0) throw new InvalidOperationException(string.Join("; ", errs));
        var s = p.Setup;
        if (s.Unsteady.Enabled || s.Motion.Enabled) throw new InvalidOperationException("Оптимизация — только для стационарного расчёта без движения тела");
        var vars = o.Variables.Where(v => v.Enabled).ToArray();
        var pars = vars.Select(v => v.Parameter).ToArray();
        var res = new HighLiftOptimizationResult { Parameters = pars, Goal = o.Goal };
        var x0 = pars.Select(q => ParameterSeries.Current(p, q)).ToArray();
        res.Initial = x0;
        double savedTol = s.ForceTolerance;
        var solutions = new Dictionary<int, (FvSolver Solver, Mesh.Mesh2D Mesh)>();
        double clMin = double.NaN, scale = 1;
        int bestIndex = 0;
        try
        {
            s.ForceTolerance = o.ForceTolerance;
            double? F(double[] x)
            {
                for (int k = 0; k < pars.Length; k++) ParameterSeries.Apply(p, pars[k], x[k]);
                int idx = res.Evaluations.Count;
                FvSolver solver;
                try
                {
                    p.PrepareMesh();
                    solver = new FvSolver(p.Mesh!, s);
                }
                catch (Exception ex) when (ex is InvalidOperationException or ArgumentException)
                {
                    var bad = new HighLiftEvaluation(idx, x, double.NaN, double.NaN, double.NaN, double.NaN, false, 0, false, "геометрия недопустима: " + ex.Message);
                    res.Evaluations.Add(bad);
                    log?.Invoke($"Расчёт {idx}: {Values(pars, x)} — {bad.Note}");
                    return null;
                }
                bool conv = solver.Run(o.FlowIterations, null, ct);
                var fc = solver.Forces();
                bool finite = double.IsFinite(fc.Cl) && double.IsFinite(fc.Cd) && solver.ResidualHistory.Count > 0 && solver.ResidualHistory[^1].All(double.IsFinite);
                if (idx == 0)
                {
                    if (!finite) throw new InvalidOperationException("Расчёт исходной конфигурации разошёлся");
                    clMin = o.KeepLift && o.Goal != OptimizationGoal.MaximizeLift ? fc.Cl : double.NaN;
                    scale = Math.Max(Math.Abs(ShapeOptimizer.Goal(o.Goal, fc)), 1e-12);
                }
                double? obj = finite ? ShapeOptimizer.Goal(o.Goal, fc) / scale
                    + (double.IsNaN(clMin) ? 0 : 30 * Math.Max(0, (clMin - fc.Cl) / Math.Max(Math.Abs(clMin), 1e-3))) : null;
                var ev = new HighLiftEvaluation(idx, x, fc.Cl, fc.Cd, fc.Cm, obj ?? double.NaN, conv, solver.Iteration, false,
                    finite ? (conv ? null : "силы не установились") : "расчёт разошёлся");
                res.Evaluations.Add(ev);
                solutions[idx] = (solver, p.Mesh!);
                log?.Invoke(string.Create(CultureInfo.InvariantCulture,
                    $"Расчёт {idx}: {Values(pars, x)} — Cl = {fc.Cl:F4}, Cd = {fc.Cd:F5}, итераций {solver.Iteration}{(ev.Note != null ? " (" + ev.Note + ")" : "")}"));
                return obj;
            }
            var (best, _, reason) = PatternSearch(F, x0, vars.Select(v => v.Step).ToArray(), vars.Select(v => v.Min).ToArray(),
                vars.Select(v => v.Max).ToArray(), o.MaxEvaluations, (x, fx, better) =>
                {
                    var last = res.Evaluations[^1];
                    if (better && last.Index > 0)
                    {
                        res.Evaluations[^1] = last with { Improved = true };
                        bestIndex = last.Index;
                    }
                    onEval?.Invoke(res.Evaluations[^1]);
                    // хранить решения только для лучшей точки: память
                    foreach (var k in solutions.Keys.Where(k => k != bestIndex && k != res.Evaluations.Count - 1).ToList()) solutions.Remove(k);
                }, ct);
            res.Best = best;
            res.StopReason = reason;
            // лучшая конфигурация — в проект
            for (int k = 0; k < pars.Length; k++) ParameterSeries.Apply(p, pars[k], best[k]);
            if (solutions.TryGetValue(bestIndex, out var sol)) { p.Mesh = sol.Mesh; p.Solver = sol.Solver; }
            else { p.PrepareMesh(); p.Solver = null; }
            log?.Invoke(res.Report());
            p.HighLiftOptimization = res;
            return res;
        }
        catch (OperationCanceledException)
        {
            // прерывание: вернуть исходную конфигурацию
            for (int k = 0; k < pars.Length; k++) ParameterSeries.Apply(p, pars[k], x0[k]);
            p.PrepareMesh(); p.Solver = null;
            throw;
        }
        finally { s.ForceTolerance = savedTol; }
    }

    private static string Values(SeriesParameter[] pars, double[] x) =>
        string.Join(", ", pars.Select((q, k) => string.Create(CultureInfo.InvariantCulture, $"{Short(q)} {x[k]:G4}")));

    public static string Short(SeriesParameter q) => q switch
    {
        SeriesParameter.FlapDeflection => "δз",
        SeriesParameter.FlapGap => "зазор",
        SeriesParameter.FlapOverlap => "перекрытие",
        SeriesParameter.SlatDeflection => "δп",
        SeriesParameter.SlatGap => "зазор предкрылка",
        _ => q.ToString(),
    };
}
