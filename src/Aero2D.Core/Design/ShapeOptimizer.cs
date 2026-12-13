using System.Globalization;
using System.Text;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Design;

/// <summary>Цель оптимизации формы.</summary>
public enum OptimizationGoal { MinimizeDrag, MaximizeLiftToDrag, MaximizeLift }

/// <summary>Способ вычисления градиента.</summary>
public enum GradientMethod { Adjoint, FiniteDifferences }

/// <summary>Параметры оптимизации формы.</summary>
public sealed class OptimizationSettings
{
    public OptimizationGoal Goal { get; set; } = OptimizationGoal.MinimizeDrag;
    /// <summary>Не снижать подъёмную силу ниже исходной (или <see cref="MinLift"/>, если задана).</summary>
    public bool KeepLift { get; set; } = true;
    /// <summary>Наименьший Cl (NaN — исходный).</summary>
    public double MinLift { get; set; } = double.NaN;
    /// <summary>Не уменьшать наибольшую относительную толщину ниже исходной (или <see cref="MinThickness"/>).</summary>
    public bool KeepThickness { get; set; } = true;
    /// <summary>Наименьшая относительная толщина (NaN — исходная).</summary>
    public double MinThickness { get; set; } = double.NaN;
    /// <summary>Зона стенки, форма которой меняется (пусто — первая зона сил).</summary>
    public string Zone { get; set; } = "";
    /// <summary>Горбов Хикса–Хенна на каждой стороне.</summary>
    public int BumpsPerSide { get; set; } = 6;
    /// <summary>Шагов оптимизации.</summary>
    public int DesignIterations { get; set; } = 10;
    /// <summary>Наибольшее число итераций расчёта течения на шаг.</summary>
    public int FlowIterations { get; set; } = 400;
    /// <summary>Начальный радиус доверия — наибольшее изменение параметра формы за шаг, доли хорды.</summary>
    public double TrustRadius { get; set; } = 0.003;
    /// <summary>Наибольшая амплитуда горба, доли хорды.</summary>
    public double MaxAmplitude { get; set; } = 0.03;
    public GradientMethod Gradient { get; set; } = GradientMethod.Adjoint;

    public List<string> Validate()
    {
        var e = new List<string>();
        if (BumpsPerSide is < 1 or > 30) e.Add("Горбов на сторону — от 1 до 30");
        if (DesignIterations < 1) e.Add("Шагов оптимизации должно быть не меньше 1");
        if (FlowIterations < 10) e.Add("Итераций течения на шаг — не меньше 10");
        if (!(TrustRadius > 0 && TrustRadius <= 0.05)) e.Add("Радиус доверия — от 0 до 0.05 хорды");
        if (!(MaxAmplitude > 0 && MaxAmplitude <= 0.2)) e.Add("Наибольшая амплитуда горба — от 0 до 0.2 хорды");
        if (KeepLift && !double.IsNaN(MinLift) && !double.IsFinite(MinLift)) e.Add("Наименьший Cl должен быть числом");
        if (KeepThickness && !double.IsNaN(MinThickness) && !(MinThickness > 0 && MinThickness < 1)) e.Add("Наименьшая толщина — от 0 до 1");
        return e;
    }
}

/// <summary>Шаг оптимизации: значения после шага, параметры формы, принят ли шаг.</summary>
public sealed record DesignStep(int Iteration, double Cl, double Cd, double Cm, double Thickness, double Objective,
    double[] Variables, bool Accepted, double TrustRadius, int FlowIterations, string Note);

/// <summary>Результат оптимизации.</summary>
public sealed class OptimizationResult
{
    public List<DesignStep> History { get; } = new();
    public double[] Variables { get; set; } = Array.Empty<double>();
    public Mesh2D? Mesh { get; set; }
    public double[]? State { get; set; }
    /// <summary>Исходный и итоговый контуры стенки.</summary>
    public Vec2[] InitialWall { get; set; } = Array.Empty<Vec2>();
    public Vec2[] FinalWall { get; set; } = Array.Empty<Vec2>();
    public string Zone { get; set; } = "";

    public string Report()
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder("шаг       Cl          Cd       Cl/Cd   толщина   принят  примечание\n");
        foreach (var s in History)
            sb.AppendLine(string.Create(ci, $"{s.Iteration,3} {s.Cl,10:F5} {s.Cd,11:F6} {s.Cl / s.Cd,8:F2} {s.Thickness,8:F4}   {(s.Accepted ? "да " : "нет")}    {s.Note}"));
        if (History.Count > 1)
        {
            var a = History[0]; var b = History.Last(h => h.Accepted);
            sb.AppendLine(string.Create(ci, $"Итог: Cd {a.Cd:F6} → {b.Cd:F6} ({(b.Cd / a.Cd - 1) * 100:+0.0;-0.0} %), Cl {a.Cl:F4} → {b.Cl:F4}, Cl/Cd {a.Cl / a.Cd:F1} → {b.Cl / b.Cd:F1}"));
        }
        return sb.ToString();
    }

    public string ToCsv()
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder("step;Cl;Cd;Cm;L/D;thickness;accepted;trust_radius;flow_iterations;" +
                                   string.Join(";", Variables.Select((_, i) => $"a{i + 1}")) + "\n");
        foreach (var s in History)
            sb.AppendLine(string.Create(ci, $"{s.Iteration};{s.Cl:G8};{s.Cd:G8};{s.Cm:G8};{s.Cl / s.Cd:G6};{s.Thickness:G6};{(s.Accepted ? 1 : 0)};{s.TrustRadius:G4};{s.FlowIterations};")
                          + string.Join(";", s.Variables.Select(v => v.ToString("G6", ci))));
        return sb.ToString();
    }
}

/// <summary>
/// Оптимизация формы профиля: параметры — горбы Хикса–Хенна (<see cref="ShapeParameterization"/>), сетка
/// деформируется без перестроения, расчёт течения на каждом шаге продолжается с предыдущего решения.
/// Шаг — линеаризованная задача с ограничениями (Cl ≥ Cl₀, толщина ≥ t₀) в шаре радиуса доверия:
/// минимум g·d + |d|²/(2ρ) при Aᵢ·d ≥ bᵢ (перебор активных ограничений). Шаг принимается, если уменьшилась
/// штрафная функция f/|f₀| + 30·Σ относительных нарушений; иначе радиус уменьшается вдвое.
/// Градиенты — сопряжённым методом (два решения сопряжённой задачи на шаг) или конечными разностями (по расчёту
/// течения на каждый параметр — для проверки).
/// </summary>
public static class ShapeOptimizer
{
    public static OptimizationResult Run(Project p, OptimizationSettings o, Action<DesignStep>? onStep = null,
        Action<string>? log = null, CancellationToken ct = default)
    {
        var errs = o.Validate();
        if (errs.Count > 0) throw new InvalidOperationException(string.Join("; ", errs));
        if (p.Mesh == null) throw new InvalidOperationException("Сначала постройте сетку");
        var s = p.Setup;
        if (s.Unsteady.Enabled || s.Motion.Enabled) throw new InvalidOperationException("Оптимизация — только для стационарного расчёта без движения тела");
        var baseSolver0 = new FvSolver(p.Mesh, s);
        string zone = string.IsNullOrEmpty(o.Zone) ? baseSolver0.ForceZoneNames().OrderBy(z => z).FirstOrDefault() ?? "wall" : o.Zone;
        var shape = new ShapeParameterization(p.Mesh, zone, o.BumpsPerSide);
        int n = shape.Count;
        var res = new OptimizationResult { Zone = zone, Variables = new double[n] };
        res.InitialWall = shape.WallPoints(new double[n]);

        int savedFirst = s.Controls.FirstOrderIterations;
        try
        {
            // исходное решение
            var a = new double[n];
            double[]? state = p.Solver != null && p.Solver.W.Length == baseSolver0.W.Length ? p.Solver.ExportState() : null;
            var (fv, flowIt) = Solve(p.Mesh, s, state, o.FlowIterations, ref savedFirst, ct);
            var f0 = fv.Forces();
            double t0 = shape.MaxThickness(a);
            double clMin = o.KeepLift ? (double.IsNaN(o.MinLift) ? f0.Cl : o.MinLift) : double.NaN;
            double tMin = o.KeepThickness ? (double.IsNaN(o.MinThickness) ? t0 : o.MinThickness) : double.NaN;
            double obj0 = Goal(o.Goal, f0), scale = Math.Max(Math.Abs(obj0), 1e-12);
            // допуск на ограничения (доля величины): нарушение меньше допуска не штрафуется, а линеаризованная задача
            // целится на половину допуска выше границы — нелинейность не отбрасывает полезные шаги
            const double tol = 5e-3;
            double clTol = tol * Math.Max(Math.Abs(clMin), 0.2), tTol = tol * (double.IsNaN(tMin) ? 0 : tMin);
            double Merit(ForceCoefficients f, double t) =>
                Goal(o.Goal, f) / scale
                + 30 * (double.IsNaN(clMin) ? 0 : Math.Max(0, (clMin - clTol - f.Cl) / Math.Max(Math.Abs(clMin), 1e-3)))
                + 30 * (double.IsNaN(tMin) ? 0 : Math.Max(0, (tMin - tTol - t) / tMin));
            double radius = o.TrustRadius;
            var cur = (Solver: fv, F: f0, T: t0, M: Merit(f0, t0));
            var step0 = new DesignStep(0, f0.Cl, f0.Cd, f0.Cm, t0, obj0, (double[])a.Clone(), true, radius, flowIt, "исходная форма");
            res.History.Add(step0); onStep?.Invoke(step0);
            log?.Invoke($"Исходная форма: Cl = {f0.Cl:F5}, Cd = {f0.Cd:F6}, толщина {t0:F4}; параметров {n}, зона «{zone}»");

            for (int it = 1; it <= o.DesignIterations; it++)
            {
                ct.ThrowIfCancellationRequested();
                // градиенты цели и подъёмной силы
                var (gObj, gCl) = Gradients(o, shape, a, cur.Solver, p.Mesh, s, ref savedFirst, ct);
                var gT = new double[n];
                if (!double.IsNaN(tMin))
                    for (int k = 0; k < n; k++)
                    {
                        const double h = 1e-5;
                        var ap = (double[])a.Clone(); ap[k] += h; var am = (double[])a.Clone(); am[k] -= h;
                        gT[k] = (shape.MaxThickness(ap) - shape.MaxThickness(am)) / (2 * h);
                    }
                // линеаризованная задача: целевая функция — в нормировке merit
                var g = gObj.Select(v => v / scale).ToArray();
                var cons = new List<(double[] A, double B)>();
                if (!double.IsNaN(clMin)) cons.Add((gCl, clMin + 0.5 * clTol - cur.F.Cl));
                if (!double.IsNaN(tMin)) cons.Add((gT, tMin + 0.5 * tTol - cur.T));
                var d = TrustStep(g, cons, radius);
                // границы амплитуд
                for (int k = 0; k < n; k++) d[k] = Math.Clamp(a[k] + d[k], -o.MaxAmplitude, o.MaxAmplitude) - a[k];
                var trial = a.Zip(d, (x, y) => x + y).ToArray();
                Mesh2D mesh;
                try { mesh = shape.MeshAt(trial); }
                catch (Exception ex) { radius *= 0.5; log?.Invoke($"Шаг {it}: сетка не деформируется ({ex.Message}), радиус {radius:G3}"); continue; }
                if (mesh.CellArea.Any(x => !(x > 0)))
                {
                    radius *= 0.5;
                    var bad = new DesignStep(it, cur.F.Cl, cur.F.Cd, cur.F.Cm, cur.T, Goal(o.Goal, cur.F), trial, false, radius, 0, "вывернутые ячейки — шаг уменьшен");
                    res.History.Add(bad); onStep?.Invoke(bad);
                    continue;
                }
                var (fvt, itT) = Solve(mesh, s, cur.Solver.ExportState(), o.FlowIterations, ref savedFirst, ct);
                var ft = fvt.Forces();
                double tt = shape.MaxThickness(trial), mt = Merit(ft, tt);
                bool ok = double.IsFinite(mt) && mt < cur.M && fvt.ResidualHistory.Count > 0 && fvt.ResidualHistory[^1].All(double.IsFinite);
                string note;
                if (ok)
                {
                    a = trial; cur = (fvt, ft, tt, mt);
                    radius = Math.Min(radius * 1.5, 4 * o.TrustRadius);
                    note = "";
                }
                else { radius *= 0.5; note = "штрафная функция не уменьшилась — шаг отклонён"; }
                var st = new DesignStep(it, ft.Cl, ft.Cd, ft.Cm, tt, Goal(o.Goal, ft), trial, ok, radius, itT, note);
                res.History.Add(st); onStep?.Invoke(st);
                log?.Invoke(string.Create(CultureInfo.InvariantCulture,
                    $"Шаг {it}: Cl = {ft.Cl:F5}, Cd = {ft.Cd:F6}, Cl/Cd = {ft.Cl / ft.Cd:F2}, толщина {tt:F4}{(ok ? "" : " — отклонён")}"));
                if (radius < 1e-5) { log?.Invoke("Радиус доверия стал меньше 10⁻⁵ — оптимизация завершена."); break; }
            }
            res.Variables = a;
            res.Mesh = cur.Solver.Mesh;
            res.State = cur.Solver.ExportState();
            res.FinalWall = shape.WallPoints(a);
            // итоговая форма — в проект: деформированная сетка и решение
            p.Mesh = cur.Solver.Mesh;
            p.Solver = cur.Solver;
            p.Optimization = res;
            return res;
        }
        finally { s.Controls.FirstOrderIterations = savedFirst; }
    }

    /// <summary>
    /// Перенести итоговую форму в геометрию проекта: тело с зоной оптимизации задаётся точками контура в координатах
    /// области (положение и угол сохраняются), при <paramref name="cstOrder"/> &gt; 0 — подгоняется профилем CST этой
    /// степени (гладкая форма, которую удобно менять весами). У профиля с механизацией элементы переводятся в явные
    /// тела (закрылок и предкрылок перестают строиться по параметрам). Возвращает сообщение для журнала.
    /// </summary>
    public static string ApplyToGeometry(Project p, OptimizationResult r, int cstOrder = 0)
    {
        if (r.FinalWall.Length <= 3) throw new InvalidOperationException("Нет итоговой формы");
        if (cstOrder is < 0 or > 15) throw new ArgumentException("Степень CST — от 1 до 15 (0 — точки контура)");
        string note = "";
        if (p.HighLift.Enabled)
        {
            p.HighLift.Apply(p);
            p.HighLift.Kind = FlapKind.None;
            p.HighLift.Slat = false;
            note = " Механизация переведена в явные тела: положение элементов теперь задаётся на их страницах.";
        }
        var body = p.Bodies.FirstOrDefault(b => b.Zone == r.Zone) ?? throw new InvalidOperationException($"Нет тела с зоной «{r.Zone}»");
        var before = body.Build();
        body.SetWorldContour(r.FinalWall);
        string how = $"точками оптимизированного контура ({r.FinalWall.Length} точек)";
        if (cstOrder > 0)
        {
            body.ConvertToCst(cstOrder);
            double err = r.FinalWall.Max(q => HighLiftSpec.Distance(body.Build(), q)) / Math.Max(body.Chord, 1e-12);
            how = string.Create(CultureInfo.InvariantCulture, $"профилем CST степени {cstOrder}, отклонение от оптимизированного контура до {err:G2} хорды");
        }
        double moved = before.Points.Max(q => HighLiftSpec.Distance(body.Build(), q));
        p.Mesh = null; p.Solver = null;
        return string.Create(CultureInfo.InvariantCulture, $"Тело «{body.Name}» задано {how}; наибольшее отличие от прежнего контура {moved:G3} м.{note} Постройте сетку заново.");
    }

    public static double Goal(OptimizationGoal g, ForceCoefficients f) => g switch
    {
        OptimizationGoal.MinimizeDrag => f.Cd,
        OptimizationGoal.MaximizeLiftToDrag => -f.Cl / f.Cd,
        _ => -f.Cl,
    };

    private static (FvSolver, int) Solve(Mesh2D mesh, FlowSetup s, double[]? state, int iterations, ref int savedFirst, CancellationToken ct)
    {
        var fv = new FvSolver(mesh, s);
        if (state != null && state.Length == fv.W.Length)
        {
            fv.ImportState(state);
            s.Controls.FirstOrderIterations = 0;
        }
        try { fv.Run(iterations, null, ct); }
        finally { s.Controls.FirstOrderIterations = savedFirst; }
        return (fv, fv.Iteration);
    }

    private static (double[] Obj, double[] Cl) Gradients(OptimizationSettings o, ShapeParameterization shape, double[] a,
        FvSolver fv, Mesh2D baseMesh, FlowSetup s, ref int savedFirst, CancellationToken ct)
    {
        int n = shape.Count;
        if (o.Gradient == GradientMethod.Adjoint)
        {
            var adj = new DiscreteAdjoint(fv);
            adj.AssembleJacobian(ct);
            Vec2[] NodesAt(int k, double h) { var x = (double[])a.Clone(); x[k] += h; return shape.Nodes(x); }
            var psiL = adj.Adjoint(DesignObjective.Lift);
            var gl = adj.ShapeGradient(DesignObjective.Lift, psiL, n, NodesAt, 1e-5, ct);
            double[] gObj;
            switch (o.Goal)
            {
                case OptimizationGoal.MaximizeLift: gObj = gl.Select(v => -v).ToArray(); break;
                default:
                {
                    var psiD = adj.Adjoint(DesignObjective.Drag);
                    var gd = adj.ShapeGradient(DesignObjective.Drag, psiD, n, NodesAt, 1e-5, ct);
                    var f = fv.Forces();
                    gObj = o.Goal == OptimizationGoal.MinimizeDrag
                        ? gd
                        : gl.Zip(gd, (l, d) => -(l * f.Cd - f.Cl * d) / (f.Cd * f.Cd)).ToArray();
                    break;
                }
            }
            return (gObj, gl);
        }
        // конечные разности: расчёт течения на каждый параметр, с текущего решения
        var f0 = fv.Forces();
        double g0 = Goal(o.Goal, f0);
        var go = new double[n]; var gc = new double[n];
        const double hh = 2e-4;
        for (int k = 0; k < n; k++)
        {
            ct.ThrowIfCancellationRequested();
            var x = (double[])a.Clone(); x[k] += hh;
            var (fk, _) = Solve(baseMesh.WithNodes(shape.Nodes(x)), s, fv.ExportState(), Math.Max(o.FlowIterations, 200), ref savedFirst, ct);
            var ff = fk.Forces();
            go[k] = (Goal(o.Goal, ff) - g0) / hh;
            gc[k] = (ff.Cl - f0.Cl) / hh;
        }
        return (go, gc);
    }

    /// <summary>
    /// min g·d + |d|²/(2ρ) при Aᵢ·d ≥ bᵢ, затем |d|∞ ≤ r. ρ выбирается так, что шаг без ограничений равен r по наибольшей
    /// компоненте. Активные ограничения — перебором подмножеств (их не больше двух).
    /// </summary>
    public static double[] TrustStep(double[] g, IReadOnlyList<(double[] A, double B)> cons, double r)
    {
        int n = g.Length, m = cons.Count;
        double gmax = g.Max(Math.Abs);
        double rho = gmax > 0 ? r / gmax : r;
        double[]? best = null; double bestVal = double.PositiveInfinity;
        for (int mask = 0; mask < 1 << m; mask++)
        {
            var act = Enumerable.Range(0, m).Where(i => (mask >> i & 1) == 1).ToList();
            // d = −ρ(g − Σ λᵢAᵢ); Aⱼ·d = bⱼ для активных: ρ Σᵢ λᵢ Aⱼ·Aᵢ = bⱼ + ρ Aⱼ·g
            var lam = new double[act.Count];
            if (act.Count > 0)
            {
                var M = new double[act.Count, act.Count]; var rhs = new double[act.Count];
                for (int j = 0; j < act.Count; j++)
                {
                    var Aj = cons[act[j]].A;
                    rhs[j] = cons[act[j]].B + rho * Dot(Aj, g);
                    for (int i = 0; i < act.Count; i++) M[j, i] = rho * Dot(Aj, cons[act[i]].A);
                }
                if (!SolveSmall(M, rhs, lam)) continue;
                if (lam.Any(l => l < -1e-12)) continue;
            }
            var d = new double[n];
            for (int k = 0; k < n; k++)
            {
                double v = g[k];
                for (int i = 0; i < act.Count; i++) v -= lam[i] * cons[act[i]].A[k];
                d[k] = -rho * v;
            }
            bool feas = true;
            for (int i = 0; i < m && feas; i++) if (Dot(cons[i].A, d) < cons[i].B - 1e-12 * (1 + Math.Abs(cons[i].B))) feas = false;
            if (!feas) continue;
            double val = Dot(g, d) + Dot(d, d) / (2 * rho);
            if (val < bestVal) { bestVal = val; best = d; }
        }
        // несовместные ограничения: шаг наименьшей длины к восстановлению нарушенных ограничений
        if (best == null)
        {
            best = new double[n];
            foreach (var (A, B) in cons)
            {
                double aa = Dot(A, A);
                if (B > 0 && aa > 0) for (int k = 0; k < n; k++) best[k] += A[k] * B / aa;
            }
        }
        double dmax = best.Length > 0 ? best.Max(Math.Abs) : 0;
        if (dmax > r) for (int k = 0; k < n; k++) best[k] *= r / dmax;
        return best;
    }

    private static double Dot(double[] a, double[] b) { double s = 0; for (int i = 0; i < a.Length; i++) s += a[i] * b[i]; return s; }

    private static bool SolveSmall(double[,] M, double[] b, double[] x)
    {
        int n = b.Length;
        if (n == 1) { if (Math.Abs(M[0, 0]) < 1e-300) return false; x[0] = b[0] / M[0, 0]; return true; }
        double det = M[0, 0] * M[1, 1] - M[0, 1] * M[1, 0];
        if (Math.Abs(det) < 1e-300) return false;
        x[0] = (b[0] * M[1, 1] - M[0, 1] * b[1]) / det;
        x[1] = (M[0, 0] * b[1] - M[1, 0] * b[0]) / det;
        return true;
    }
}
