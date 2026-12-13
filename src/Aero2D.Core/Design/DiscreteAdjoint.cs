using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Design;

/// <summary>Целевая функция оптимизации и анализа чувствительности.</summary>
public enum DesignObjective { Lift, Drag, Moment, LiftToDrag }

/// <summary>
/// Дискретный сопряжённый (adjoint) метод для установившегося решения <see cref="FvSolver"/>.
/// <para>
/// Якобиан невязки второго порядка ∂R/∂W собирается конечными разностями с раскраской: невязка ячейки зависит от
/// состояний ячеек не дальше двух шагов по общим узлам (реконструкция по градиенту соседа, шаблон МНК по узлам),
/// поэтому ячейки одного цвета (попарно дальше четырёх шагов) возмущаются одновременно. Ограничитель заморожен
/// (стандартное приближение «frozen limiter»). Сопряжённая система (∂R/∂W)ᵀψ = −(∂I/∂W)ᵀ решается GMRES с ILU(0)
/// транспонированной матрицы.
/// </para>
/// <para>
/// Полная производная по любому изменению сетки X: dI/dX·δX = ∂L/∂X·δX, L = I(W, X) + ψ·R(W, X) — одна оценка
/// невязки на деформированной сетке (конечная разность) вместо расчёта течения.
/// </para>
/// </summary>
public sealed class DiscreteAdjoint
{
    public FvSolver Solver { get; }
    public Mesh2D Mesh => Solver.Mesh;
    private readonly bool _second;
    private readonly int[][] _deps;
    private readonly int[] _color;
    private BlockSparse? _at;
    private bool _factored;

    /// <summary>Число цветов раскраски (вычислений невязки на одну переменную).</summary>
    public int Colors { get; }
    /// <summary>Вычислений невязки при сборке якобиана.</summary>
    public int ResidualEvaluations { get; private set; }
    /// <summary>Достигнутое относительное снижение невязки и число итераций GMRES в последнем решении.</summary>
    public double LastLinearResidual { get; private set; } = double.NaN;
    public int LastLinearIterations { get; private set; }
    /// <summary>Относительный сдвиг диагонали в предобуславливателе, при котором сошёлся последний GMRES.</summary>
    public double LastShift { get; private set; }

    public DiscreteAdjoint(FvSolver solver)
    {
        Solver = solver;
        if (solver.Setup.Unsteady.Enabled) throw new InvalidOperationException("Сопряжённый метод — только для стационарного расчёта");
        if (solver.Setup.Motion.Enabled) throw new InvalidOperationException("Сопряжённый метод не поддерживает движение тела");
        _second = solver.Setup.Methods.Order == SpatialOrder.Second;
        var g = NodeGraph(solver.Mesh);
        _deps = Balls(g, 2);
        (_color, Colors) = Coloring(g, 4);
    }

    // ================= граф ячеек и раскраска =================

    /// <summary>Соседи ячеек по общим узлам (без самой ячейки).</summary>
    public static int[][] NodeGraph(Mesh2D m)
    {
        var byNode = new List<int>[m.NodeCount];
        for (int c = 0; c < m.CellCount; c++)
            foreach (int n in m.Cells[c]) (byNode[n] ??= new List<int>(8)).Add(c);
        var res = new int[m.CellCount][];
        var set = new HashSet<int>();
        for (int c = 0; c < m.CellCount; c++)
        {
            set.Clear();
            foreach (int n in m.Cells[c]) foreach (int d in byNode[n]) if (d != c) set.Add(d);
            res[c] = set.ToArray();
        }
        return res;
    }

    /// <summary>Для каждой ячейки — ячейки не дальше <paramref name="radius"/> шагов (включая её саму).</summary>
    public static int[][] Balls(int[][] g, int radius)
    {
        int n = g.Length;
        var res = new int[n][];
        var mark = new int[n]; Array.Fill(mark, -1);
        var cur = new List<int>(); var next = new List<int>(); var all = new List<int>();
        for (int c = 0; c < n; c++)
        {
            all.Clear(); cur.Clear(); cur.Add(c); all.Add(c); mark[c] = c;
            for (int r = 0; r < radius; r++)
            {
                next.Clear();
                foreach (int a in cur) foreach (int b in g[a]) if (mark[b] != c) { mark[b] = c; next.Add(b); all.Add(b); }
                (cur, next) = (next, cur);
            }
            res[c] = all.ToArray();
        }
        return res;
    }

    /// <summary>Жадная раскраска: ячейки одного цвета дальше <paramref name="distance"/> шагов друг от друга.</summary>
    public static (int[] Color, int Count) Coloring(int[][] g, int distance)
    {
        int n = g.Length, count = 0;
        var color = new int[n]; Array.Fill(color, -1);
        var mark = new int[n]; Array.Fill(mark, -1);
        var used = new List<bool>();
        var cur = new List<int>(); var next = new List<int>(); var seen = new List<int>();
        for (int c = 0; c < n; c++)
        {
            for (int k = 0; k < used.Count; k++) used[k] = false;
            cur.Clear(); cur.Add(c); mark[c] = c;
            for (int r = 0; r < distance; r++)
            {
                next.Clear();
                foreach (int a in cur)
                    foreach (int b in g[a])
                        if (mark[b] != c)
                        {
                            mark[b] = c; next.Add(b);
                            if (color[b] >= 0) used[color[b]] = true;
                        }
                (cur, next) = (next, cur);
            }
            int k0 = used.IndexOf(false);
            if (k0 < 0) { k0 = used.Count; used.Add(false); count++; }
            color[c] = k0;
        }
        return (color, count);
    }

    // ================= якобиан =================

    /// <summary>Собрать транспонированный якобиан невязки в текущем состоянии решателя.</summary>
    public void AssembleJacobian(CancellationToken ct = default)
    {
        var s = Solver;
        int nc = Mesh.CellCount, nv = s.NVar, n = nc * nv, bb = nv * nv;
        s.ComputeResidual(_second); // ограничитель по текущему полю
        var r0 = new double[n]; var r1 = new double[n]; var v = new double[n];
        s.PerturbedResidual(v, 0, _second, r0);
        _at ??= new BlockSparse(nc, nv, _deps.Select((d, i) => d.Where(j => j != i).ToArray()).ToList()) { Threads = s.Threads };
        _at.Clear();
        _factored = false;
        var byColor = new List<int>[Colors];
        for (int c = 0; c < nc; c++) (byColor[_color[c]] ??= new List<int>()).Add(c);
        var scale = new double[nv];
        for (int k = 0; k < nv; k++) scale[k] = Math.Max(Math.Abs(s.ConservativeScales[k]), 1e-12);
        const double eps = 1e-7;
        ResidualEvaluations = 1;
        var val = _at.Val;
        foreach (var cells in byColor)
        {
            if (cells == null) continue;
            for (int m = 0; m < nv; m++)
            {
                ct.ThrowIfCancellationRequested();
                Array.Clear(v);
                foreach (int c in cells) v[c * nv + m] = scale[m];
                s.PerturbedResidual(v, eps, _second, r1);
                ResidualEvaluations++;
                double inv = 1 / (eps * scale[m]);
                foreach (int j in cells)
                    foreach (int i in _deps[j])
                    {
                        // A_ij[r, m] = ∂R_i[r]/∂W_j[m]  →  Aᵀ_ji[m, r]
                        int off = _at.Find(j, i) * bb + m * nv;
                        for (int r = 0; r < nv; r++) val[off + r] = (r1[i * nv + r] - r0[i * nv + r]) * inv;
                    }
            }
        }
    }

    /// <summary>y = (∂R/∂W)ᵀ·x по собранной матрице.</summary>
    public void MultiplyTranspose(double[] x, double[] y)
    {
        if (_at == null) throw new InvalidOperationException("Сначала соберите якобиан");
        _at.Multiply(x, y);
    }

    /// <summary>Решить (∂R/∂W)ᵀψ = −g. Возвращает ψ.</summary>
    public double[] Solve(double[] g, double tolerance = 1e-8)
    {
        if (_at == null) AssembleJacobian();
        var at = _at!;
        var s = Solver;
        int nc = Mesh.CellCount, nv = s.NVar;
        var rhs = g.Select(x => -x).ToArray();
        double norm = Math.Sqrt(rhs.Sum(x => x * x));
        var psi = new double[rhs.Length];
        if (norm == 0) return psi;
        // предобуславливатель: ILU(0) от Aᵀ + σ·diag(|A_ii|); при σ = 0 — точная матрица
        var diagNorm = new double[nc];
        for (int c = 0; c < nc; c++)
        {
            int off = at.Find(c, c) * nv * nv; double d = 0;
            for (int k = 0; k < nv; k++) d = Math.Max(d, Math.Abs(at.Val[off + k * nv + k]));
            diagNorm[c] = d;
        }
        double[] shifts = _factored ? new[] { LastShift, 0.0, 1e-3, 1e-2, 0.1, 0.5 } : new[] { 0.0, 1e-3, 1e-2, 0.1, 0.5 };
        foreach (double sigma in shifts.Distinct())
        {
            if (!_factored || sigma != LastShift)
            {
                for (int c = 0; c < nc; c++) for (int k = 0; k < nv; k++) at.AddDiagScalar(c, k, sigma * diagNorm[c]);
                at.FactorIlu0();
                for (int c = 0; c < nc; c++) for (int k = 0; k < nv; k++) at.AddDiagScalar(c, k, -sigma * diagNorm[c]);
                _factored = true; LastShift = sigma;
            }
            Array.Clear(psi);
            LastLinearIterations = at.Gmres(rhs, psi, 80, 3000, tolerance);
            LastLinearResidual = at.LastRelativeResidual;
            if (LastLinearResidual <= Math.Max(tolerance * 10, 1e-6) && psi.All(double.IsFinite)) return psi;
        }
        throw new InvalidOperationException(
            $"Сопряжённая система не решена: невязка GMRES {LastLinearResidual:E1}. Доведите расчёт течения до сходимости.");
    }

    // ================= целевые функции =================

    public static double Value(DesignObjective o, ForceCoefficients f) => o switch
    {
        DesignObjective.Lift => f.Cl,
        DesignObjective.Drag => f.Cd,
        DesignObjective.Moment => f.Cm,
        _ => f.Cl / f.Cd,
    };

    public double Objective(DesignObjective o) => Value(o, Solver.Forces());

    /// <summary>∂I/∂W: силы зависят только от состояний пристенных ячеек (центральные разности).</summary>
    public double[] ObjectiveGradient(DesignObjective o)
    {
        var s = Solver;
        int nv = s.NVar;
        var g = new double[s.W.Length];
        var faces = s.ForceFaces();
        double px = 0, py = 0, vx = 0, vy = 0, mz = 0;
        foreach (int f in faces)
        {
            int c = Mesh.Owner[f];
            var t = s.FaceForce(f, s.Q.AsSpan(c * nv, nv), s.Mu[c]);
            px += t.Px; py += t.Py; vx += t.Vx; vy += t.Vy; mz += t.Mz;
        }
        var w = new double[nv]; var q = new double[nv];
        foreach (var grp in faces.GroupBy(f => Mesh.Owner[f]))
        {
            int c = grp.Key;
            double b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0;
            foreach (int f in grp)
            {
                var t = s.FaceForce(f, s.Q.AsSpan(c * nv, nv), s.Mu[c]);
                b0 += t.Px; b1 += t.Py; b2 += t.Vx; b3 += t.Vy; b4 += t.Mz;
            }
            for (int m = 0; m < nv; m++)
            {
                double h = 1e-6 * Math.Max(Math.Abs(s.W[c * nv + m]), Math.Abs(s.ConservativeScales[m]));
                double Eval(double sign)
                {
                    s.W.AsSpan(c * nv, nv).CopyTo(w);
                    w[m] += sign * h;
                    s.ConsToPrim(w, q);
                    double mu = s.Mu[c] > 0 ? s.Flow.LaminarViscosity(q) : 0;
                    double a0 = px - b0, a1 = py - b1, a2 = vx - b2, a3 = vy - b3, a4 = mz - b4;
                    foreach (int f in grp)
                    {
                        var t = s.FaceForce(f, q, mu);
                        a0 += t.Px; a1 += t.Py; a2 += t.Vx; a3 += t.Vy; a4 += t.Mz;
                    }
                    return Value(o, s.Coefficients(a0, a1, a2, a3, a4));
                }
                g[c * nv + m] = (Eval(1) - Eval(-1)) / (2 * h);
            }
        }
        return g;
    }

    /// <summary>Сопряжённое решение для целевой функции (собирает якобиан при первом вызове).</summary>
    public double[] Adjoint(DesignObjective o) => Solve(ObjectiveGradient(o));

    // ================= производные по форме =================

    /// <summary>
    /// L = I(W, X) + ψ·R(W, X) на сетке <paramref name="mesh"/> (той же связности) при текущем поле W.
    /// Невязка считается заново, с ограничителем по деформированной сетке.
    /// </summary>
    public double Lagrangian(Mesh2D mesh, DesignObjective o, double[] psi) => Lagrangian(mesh, Solver.Setup, o, psi);

    public double Lagrangian(Mesh2D mesh, FlowSetup setup, DesignObjective o, double[] psi)
    {
        var fv = new FvSolver(mesh, setup);
        fv.ImportState(Solver.W);
        if (fv.HasTurbulence) { fv.ComputeResidual(_second); fv.UpdateViscosity(); }
        fv.ComputeResidual(_second);
        double dot = 0;
        var r = fv.Residual;
        for (int i = 0; i < r.Length; i++) dot += psi[i] * r[i];
        return Value(o, fv.Forces()) + dot;
    }

    /// <summary>
    /// Производные целевой функции по параметрам формы: для каждого параметра k узлы сетки
    /// <paramref name="nodesAt"/>(k, ±h) — центральная разность лагранжиана.
    /// </summary>
    public double[] ShapeGradient(DesignObjective o, double[] psi, int count, Func<int, double, Vec2[]> nodesAt, double h,
        CancellationToken ct = default)
    {
        var grad = new double[count];
        for (int k = 0; k < count; k++)
        {
            ct.ThrowIfCancellationRequested();
            double lp = Lagrangian(Mesh.WithNodes(nodesAt(k, h)), o, psi);
            double lm = Lagrangian(Mesh.WithNodes(nodesAt(k, -h)), o, psi);
            grad[k] = (lp - lm) / (2 * h);
        }
        return grad;
    }

    /// <summary>
    /// Карта чувствительности для решения проекта: сборка якобиана, сопряжённая задача, производные по смещениям
    /// узлов стенки зоны <paramref name="zone"/> (пусто — первая зона сил).
    /// </summary>
    public static SurfaceSensitivity Compute(Aero2D.Core.Case.Project p, DesignObjective o, string? zone = null,
        Action<string>? log = null, Action<int, int>? progress = null, CancellationToken ct = default)
    {
        var fv = p.Solver ?? throw new InvalidOperationException("Нет решения: сначала выполните расчёт");
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var adj = new DiscreteAdjoint(fv);
        adj.AssembleJacobian(ct);
        log?.Invoke($"Якобиан: {adj.Colors} цветов, {adj.ResidualEvaluations} вычислений невязки, {sw.Elapsed.TotalSeconds:F1} с");
        var psi = adj.Adjoint(o);
        log?.Invoke($"Сопряжённая задача: {adj.LastLinearIterations} итераций GMRES, невязка {adj.LastLinearResidual:E1}, {sw.Elapsed.TotalSeconds:F1} с");
        string z = string.IsNullOrEmpty(zone) ? fv.ForceZoneNames().OrderBy(x => x).First() : zone;
        var shape = new ShapeParameterization(p.Mesh!, z, 1);
        var map = adj.SurfaceSensitivity(o, psi, shape, progress, ct);
        log?.Invoke($"Чувствительность по {map.Points.Length} узлам стенки «{z}»: {sw.Elapsed.TotalSeconds:F1} с");
        p.Sensitivity = map;
        return map;
    }

    /// <summary>
    /// Чувствительность целевой функции к нормальному смещению стенки: для каждого узла стенки — dI/dn, делённая
    /// на длину участка стенки у узла (плотность, на единицу площади смещения при хорде 1). Положительное значение —
    /// смещение наружу (в поток) увеличивает I. Объёмная сетка следует за узлом (IDW). Центральные разности
    /// лагранжиана, два вычисления невязки на узел.
    /// </summary>
    public SurfaceSensitivity SurfaceSensitivity(DesignObjective o, double[] psi, ShapeParameterization shape,
        Action<int, int>? progress = null, CancellationToken ct = default)
    {
        int nw = shape.WallNodes.Length;
        double c = shape.Chord, h = 1e-6 * c;
        var values = new double[nw];
        // длина стенки у каждого узла — половины соседних граней зоны
        var len = new double[nw];
        var idx = new Dictionary<int, int>();
        for (int i = 0; i < nw; i++) idx[shape.WallNodes[i]] = i;
        var z = Mesh.FindZone(shape.Zone)!;
        for (int f = Mesh.InternalFaceCount; f < Mesh.FaceCount; f++)
            if (Mesh.FaceZoneId[f] == z.Id)
            {
                len[idx[Mesh.FaceN0[f]]] += 0.5 * Mesh.FaceLength[f];
                len[idx[Mesh.FaceN1[f]]] += 0.5 * Mesh.FaceLength[f];
            }
        var disp = new Vec2[nw];
        for (int i = 0; i < nw; i++)
        {
            ct.ThrowIfCancellationRequested();
            disp[i] = shape.Normals[i] * h;
            double lp = Lagrangian(Mesh.WithNodes(shape.DeformNodes(disp)), o, psi);
            disp[i] = shape.Normals[i] * -h;
            double lm = Lagrangian(Mesh.WithNodes(shape.DeformNodes(disp)), o, psi);
            disp[i] = default;
            values[i] = (lp - lm) / (2 * h) / Math.Max(len[i] / c, 1e-12) / c;
            progress?.Invoke(i + 1, nw);
        }
        var order = shape.ContourOrder();
        return new SurfaceSensitivity(o, shape.Zone,
            order.Select(i => Mesh.Nodes[shape.WallNodes[i]]).ToArray(),
            order.Select(i => shape.Normals[i]).ToArray(),
            order.Select(i => shape.ChordPosition[i]).ToArray(),
            order.Select(i => shape.Upper[i]).ToArray(),
            order.Select(i => values[i]).ToArray());
    }
}

/// <summary>Чувствительность целевой функции к нормальному смещению стенки (по узлам стенки).</summary>
public sealed record SurfaceSensitivity(DesignObjective Objective, string Zone, Vec2[] Points, Vec2[] Normals,
    double[] ChordPosition, bool[] Upper, double[] Values)
{
    public string ToCsv()
    {
        var ci = System.Globalization.CultureInfo.InvariantCulture;
        var sb = new System.Text.StringBuilder("x;y;nx;ny;x_c;side;dI_dn\n");
        for (int i = 0; i < Points.Length; i++)
            sb.AppendLine(string.Create(ci, $"{Points[i].X:G8};{Points[i].Y:G8};{Normals[i].X:G6};{Normals[i].Y:G6};{ChordPosition[i]:G6};{(Upper[i] ? "upper" : "lower")};{Values[i]:G8}"));
        return sb.ToString();
    }
}
