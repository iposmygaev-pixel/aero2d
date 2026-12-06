namespace Aero2D.Core.Solvers;

/// <summary>
/// Блочная разреженная матрица (CSR с блоками b×b) с ILU(0)-разложением и GMRES.
/// Порядок исключения в ILU(0) задаётся рангами строк: без разбиения — заданная последовательность строк
/// (по умолчанию естественный порядок), с разбиением на подобласти — сначала внутренние строки каждой подобласти,
/// затем интерфейсные (граничащие с другими подобластями), внутри групп — в заданной последовательности. Внутренние строки разных подобластей независимы и обрабатываются параллельно, интерфейсные —
/// по связным компонентам. Разбиение задаёт вызывающий (по сетке), поэтому результат не зависит от числа потоков.
/// </summary>
public sealed class BlockSparse
{
    public int N { get; }
    public int B { get; }
    public int[] RowPtr { get; }
    /// <summary>Столбцы строки упорядочены по рангу (порядку исключения).</summary>
    public int[] Col { get; }
    public double[] Val { get; }
    private readonly int[] _diag;
    private readonly int[] _rank;
    /// <summary>Строки в порядке исключения без учёта разбиения.</summary>
    private readonly int[] _seq;
    /// <summary>Заданная последовательность строк (порядок исключения без учёта разбиения).</summary>
    public IReadOnlyList<int> Sequence => _seq;
    private double[]? _lu;
    private readonly Schedule? _partLower, _partUpper;

    /// <summary>Число подобластей (1 — без разбиения).</summary>
    public int Parts { get; }
    /// <summary>Доля интерфейсных строк (обрабатываемых после внутренних).</summary>
    public double InterfaceFraction { get; }

    /// <param name="neighbours">Списки соседей для каждой строки (без диагонали).</param>
    /// <param name="partition">Номер подобласти каждой строки (null — без разбиения).</param>
    /// <param name="order">Последовательность строк для исключения (перестановка 0..n−1; null — естественный порядок).</param>
    public BlockSparse(int n, int b, IReadOnlyList<int[]> neighbours, int[]? partition = null, int[]? order = null)
    {
        N = n; B = b;
        _rank = new int[n];
        if (order != null)
        {
            if (order.Length != n) throw new ArgumentException("Порядок исключения должен содержать все строки");
            var seen = new bool[n];
            foreach (int i in order) { if (seen[i]) throw new ArgumentException("Порядок исключения: повтор строки"); seen[i] = true; }
        }
        _seq = order ?? Enumerable.Range(0, n).ToArray();
        int nParts = partition == null || n == 0 ? 1 : partition.Max() + 1;
        Parts = nParts;
        if (nParts <= 1) for (int k = 0; k < n; k++) _rank[_seq[k]] = k;
        else (_partLower, _partUpper, InterfaceFraction) = BuildPartitionOrder(neighbours, partition!, nParts, _seq, _rank);
        RowPtr = new int[n + 1];
        for (int i = 0; i < n; i++) RowPtr[i + 1] = RowPtr[i] + neighbours[i].Length + 1;
        Col = new int[RowPtr[n]];
        _diag = new int[n];
        var rank = _rank;
        for (int i = 0; i < n; i++)
        {
            var cols = neighbours[i].Append(i).Distinct().OrderBy(c => rank[c]).ToArray();
            if (cols.Length != neighbours[i].Length + 1) throw new ArgumentException("Повторяющиеся соседи");
            for (int k = 0; k < cols.Length; k++)
            {
                Col[RowPtr[i] + k] = cols[k];
                if (cols[k] == i) _diag[i] = RowPtr[i] + k;
            }
        }
        Val = new double[RowPtr[n] * b * b];
    }

    /// <summary>
    /// Ранги строк при разбиении и расписания прямого/обратного хода: этап 1 — внутренние строки подобластей
    /// (по группе на подобласть), этап 2 — связные компоненты интерфейсных строк.
    /// </summary>
    private static (Schedule, Schedule, double) BuildPartitionOrder(IReadOnlyList<int[]> nb, int[] part, int nParts, int[] seq, int[] rank)
    {
        int n = part.Length;
        var seqPos = new int[n];
        for (int k = 0; k < n; k++) seqPos[seq[k]] = k;
        var iface = new bool[n];
        for (int i = 0; i < n; i++) foreach (int j in nb[i]) if (part[j] != part[i]) { iface[i] = true; break; }
        var groups1 = new List<int>[nParts];
        for (int p = 0; p < nParts; p++) groups1[p] = new List<int>();
        foreach (int i in seq) if (!iface[i]) groups1[part[i]].Add(i);
        // компоненты интерфейса (обход в ширину по интерфейсным соседям), строки компоненты — в заданном порядке
        var comp = new int[n]; Array.Fill(comp, -1);
        var groups2 = new List<List<int>>();
        var queue = new Queue<int>();
        foreach (int i in seq)
        {
            if (!iface[i] || comp[i] >= 0) continue;
            var g = new List<int>(); comp[i] = groups2.Count; queue.Enqueue(i);
            while (queue.Count > 0)
            {
                int r = queue.Dequeue(); g.Add(r);
                foreach (int j in nb[r]) if (iface[j] && comp[j] < 0) { comp[j] = groups2.Count; queue.Enqueue(j); }
            }
            g.Sort((a, b) => seqPos[a].CompareTo(seqPos[b])); groups2.Add(g);
        }
        int pos = 0;
        foreach (var g in groups1) foreach (int i in g) rank[i] = pos++;
        foreach (var g in groups2) foreach (int i in g) rank[i] = pos++;
        static Stage Make(IEnumerable<List<int>> groups, bool reverse)
        {
            var rows = new List<int>(); var ptr = new List<int> { 0 };
            foreach (var g in groups)
            {
                if (g.Count == 0) continue;
                if (reverse) for (int k = g.Count - 1; k >= 0; k--) rows.Add(g[k]); else rows.AddRange(g);
                ptr.Add(rows.Count);
            }
            return new Stage(rows.ToArray(), ptr.ToArray());
        }
        var lower = new Schedule(new[] { Make(groups1, false), Make(groups2, false) });
        var upper = new Schedule(new[] { Make(groups2, true), Make(groups1, true) });
        return (lower, upper, n > 0 ? (double)iface.Count(x => x) / n : 0);
    }

    public void Clear() => Array.Clear(Val);

    public int Find(int i, int j)
    {
        int lo = RowPtr[i], hi = RowPtr[i + 1] - 1, rj = _rank[j];
        while (lo <= hi)
        {
            int m = (lo + hi) >> 1;
            if (Col[m] == j) return m;
            if (_rank[Col[m]] < rj) lo = m + 1; else hi = m - 1;
        }
        throw new KeyNullException(i, j);
    }

    private sealed class KeyNullException : Exception { public KeyNullException(int i, int j) : base($"Нет блока ({i},{j})") { } }

    /// <summary>Прибавить s·M (M — b×b, по строкам) к блоку (i,j).</summary>
    public void Add(int i, int j, ReadOnlySpan<double> m, double s)
    {
        int off = Find(i, j) * B * B;
        for (int k = 0; k < B * B; k++) Val[off + k] += s * m[k];
    }

    public void AddDiagScalar(int i, int comp, double v) => Val[_diag[i] * B * B + comp * B + comp] += v;

    /// <summary>Число потоков (0 — все ядра). Результат от числа потоков не зависит.</summary>
    public int Threads { get; set; }

    public void Multiply(ReadOnlySpan<double> x, Span<double> y)
    {
        if (Par.Resolve(Threads) <= 1 || N < 1024) { MultiplyRows(x, y, 0, N); return; }
        var xa = x.ToArray(); var ya = new double[y.Length];
        Par.For(N, Threads, (s, e) => MultiplyRows(xa, ya, s, e), 256);
        ya.CopyTo(y);
    }

    public void Multiply(double[] x, double[] y) => Par.For(N, Threads, (s, e) => MultiplyRows(x, y, s, e), 256);

    private void MultiplyRows(ReadOnlySpan<double> x, Span<double> y, int from, int to)
    {
        int b = B, bb = b * b;
        for (int i = from; i < to; i++)
        {
            for (int r = 0; r < b; r++)
            {
                double s = 0;
                for (int p = RowPtr[i]; p < RowPtr[i + 1]; p++)
                {
                    int off = p * bb + r * b, xc = Col[p] * b;
                    for (int c = 0; c < b; c++) s += Val[off + c] * x[xc + c];
                }
                y[i * b + r] = s;
            }
        }
    }

    // ---------- расписание треугольных проходов ----------

    /// <summary>Этап расписания: группы строк (срезы Rows по GroupPtr); группы независимы, строки группы — по порядку.</summary>
    private sealed record Stage(int[] Rows, int[] GroupPtr)
    {
        public int Groups => GroupPtr.Length - 1;
    }

    /// <summary>
    /// Расписание треугольного прохода. Порядок операций в каждой строке тот же, что в последовательном алгоритме
    /// с тем же порядком исключения, поэтому результат совпадает с ним побитово.
    /// </summary>
    private sealed record Schedule(Stage[] Stages)
    {
        public int Levels { get; init; }
    }

    private Schedule? _lower, _upper;
    /// <summary>Наименьшая ширина уровня, обрабатываемого параллельно (без разбиения).</summary>
    public const int MinParallelLevel = 192;

    /// <summary>
    /// Без разбиения — планирование по уровням: строка зависит только от строк меньших уровней; широкий уровень —
    /// этап из одиночных строк (параллельно), подряд идущие узкие уровни — одна группа (последовательно).
    /// </summary>
    private Schedule BuildLevelSchedule(bool lower)
    {
        var level = new int[N];
        int maxLevel = 0;
        if (lower)
            foreach (int i in _seq)
            {
                int l = 0;
                for (int p = RowPtr[i]; p < _diag[i]; p++) l = Math.Max(l, level[Col[p]] + 1);
                level[i] = l; maxLevel = Math.Max(maxLevel, l);
            }
        else
            for (int k = N - 1; k >= 0; k--)
            {
                int i = _seq[k], l = 0;
                for (int p = _diag[i] + 1; p < RowPtr[i + 1]; p++) l = Math.Max(l, level[Col[p]] + 1);
                level[i] = l; maxLevel = Math.Max(maxLevel, l);
            }
        var count = new int[maxLevel + 2];
        for (int i = 0; i < N; i++) count[level[i] + 1]++;
        for (int l = 0; l <= maxLevel; l++) count[l + 1] += count[l];
        var rows = new int[N];
        var pos = (int[])count.Clone();
        if (lower) foreach (int i in _seq) rows[pos[level[i]]++] = i;
        else for (int k = N - 1; k >= 0; k--) rows[pos[level[_seq[k]]]++] = _seq[k];
        var stages = new List<Stage>();
        int runStart = -1;
        for (int l = 0; l <= maxLevel; l++)
        {
            int s = count[l], e = count[l + 1];
            if (e - s >= MinParallelLevel)
            {
                if (runStart >= 0) { stages.Add(new Stage(rows[runStart..s], new[] { 0, s - runStart })); runStart = -1; }
                stages.Add(new Stage(rows[s..e], Enumerable.Range(0, e - s + 1).ToArray()));
            }
            else if (runStart < 0) runStart = s;
        }
        if (runStart >= 0) stages.Add(new Stage(rows[runStart..N], new[] { 0, N - runStart }));
        return new Schedule(stages.ToArray()) { Levels = maxLevel + 1 };
    }

    private Schedule LowerSchedule => _lower ??= _partLower ?? BuildLevelSchedule(true);
    private Schedule UpperSchedule => _upper ??= _partUpper ?? BuildLevelSchedule(false);

    /// <summary>Число уровней прямого и обратного хода в естественном порядке (для диагностики).</summary>
    public (int Lower, int Upper) LevelCount => (BuildLevelSchedule(true).Levels, BuildLevelSchedule(false).Levels);

    private void Run(Schedule sc, Action<int> row)
    {
        int t = Par.Resolve(Threads);
        foreach (var st in sc.Stages)
        {
            if (t <= 1 || st.Groups <= 1) { foreach (int r in st.Rows) row(r); continue; }
            Par.For(st.Groups, t, (g0, g1) =>
            {
                for (int k = st.GroupPtr[g0]; k < st.GroupPtr[g1]; k++) row(st.Rows[k]);
            }, st.Groups >= 4 * MinParallelLevel ? 64 : 1);
        }
    }

    // ---------- ILU(0) ----------

    public void FactorIlu0()
    {
        _lu ??= new double[Val.Length];
        Array.Copy(Val, _lu, Val.Length);
        Run(LowerSchedule, FactorRow);
    }

    private void FactorRow(int i)
    {
        int b = B, bb = b * b;
        var lu = _lu!;
        Span<double> tmp = stackalloc double[bb];
        for (int p = RowPtr[i]; p < _diag[i]; p++)
        {
            int k = Col[p];
            // L_ik = A_ik * inv(U_kk)  (U_kk хранится уже обращённым)
            MatMul(lu, p * bb, lu, _diag[k] * bb, tmp, b);
            tmp.CopyTo(lu.AsSpan(p * bb, bb));
            // A_ij -= L_ik * U_kj для j > k, присутствующих в строке i
            int q = p + 1;
            for (int pk = _diag[k] + 1; pk < RowPtr[k + 1]; pk++)
            {
                int j = Col[pk], rj = _rank[j];
                while (q < RowPtr[i + 1] && _rank[Col[q]] < rj) q++;
                if (q >= RowPtr[i + 1]) break;
                if (Col[q] != j) continue;
                MatMul(lu, p * bb, lu, pk * bb, tmp, b);
                for (int t = 0; t < bb; t++) lu[q * bb + t] -= tmp[t];
            }
        }
        // Обратить диагональный блок
        Invert(lu.AsSpan(_diag[i] * bb, bb), b);
    }

    public void SolveIlu(ReadOnlySpan<double> rhs, Span<double> x)
    {
        var r = rhs.ToArray(); var xa = new double[x.Length];
        SolveIlu(r, xa);
        xa.CopyTo(x);
    }

    /// <summary>x = (LU)⁻¹·rhs по текущему разложению ILU(0).</summary>
    public void ApplyIlu(double[] rhs, double[] x) => SolveIlu(rhs, x);

    /// <summary>
    /// Предобуславливатель GMRES (z = M⁻¹·v). null — ILU(0) этой матрицы; иначе, например, многосеточный цикл,
    /// использующий ILU(0) как сглаживатель.
    /// </summary>
    public Action<double[], double[]>? Preconditioner { get; set; }

    private void Precondition(double[] v, double[] z)
    {
        if (Preconditioner != null) Preconditioner(v, z); else SolveIlu(v, z);
    }

    private void SolveIlu(double[] rhs, double[] x)
    {
        Run(LowerSchedule, i => ForwardRow(i, rhs, x));
        Run(UpperSchedule, i => BackwardRow(i, x));
    }

    /// <summary>Прямой ход: L y = r (L с единичной диагональю).</summary>
    private void ForwardRow(int i, ReadOnlySpan<double> rhs, Span<double> x)
    {
        int b = B, bb = b * b;
        var lu = _lu!;
        Span<double> s = stackalloc double[b];
        for (int r = 0; r < b; r++) s[r] = rhs[i * b + r];
        for (int p = RowPtr[i]; p < _diag[i]; p++)
        {
            int xc = Col[p] * b, off = p * bb;
            for (int r = 0; r < b; r++) { double a = 0; for (int c = 0; c < b; c++) a += lu[off + r * b + c] * x[xc + c]; s[r] -= a; }
        }
        for (int r = 0; r < b; r++) x[i * b + r] = s[r];
    }

    /// <summary>Обратный ход: U x = y.</summary>
    private void BackwardRow(int i, Span<double> x)
    {
        int b = B, bb = b * b;
        var lu = _lu!;
        Span<double> s = stackalloc double[b];
        for (int r = 0; r < b; r++) s[r] = x[i * b + r];
        for (int p = _diag[i] + 1; p < RowPtr[i + 1]; p++)
        {
            int xc = Col[p] * b, off = p * bb;
            for (int r = 0; r < b; r++) { double a = 0; for (int c = 0; c < b; c++) a += lu[off + r * b + c] * x[xc + c]; s[r] -= a; }
        }
        int d = _diag[i] * bb;
        for (int r = 0; r < b; r++) { double a = 0; for (int c = 0; c < b; c++) a += lu[d + r * b + c] * s[c]; x[i * b + r] = a; }
    }

    private static void MatMul(double[] A, int ao, double[] Bm, int bo, Span<double> C, int b)
    {
        for (int r = 0; r < b; r++)
            for (int c = 0; c < b; c++)
            {
                double s = 0;
                for (int k = 0; k < b; k++) s += A[ao + r * b + k] * Bm[bo + k * b + c];
                C[r * b + c] = s;
            }
    }

    /// <summary>Обращение малой матрицы методом Гаусса–Жордана с выбором ведущего элемента.</summary>
    public static void Invert(double[] a, int n) => Invert(a.AsSpan(0, n * n), n);

    public static void Invert(Span<double> a, int n)
    {
        Span<double> inv = stackalloc double[n * n];
        inv.Clear();
        for (int i = 0; i < n; i++) inv[i * n + i] = 1;
        for (int col = 0; col < n; col++)
        {
            int piv = col; double best = Math.Abs(a[col * n + col]);
            for (int r = col + 1; r < n; r++) if (Math.Abs(a[r * n + col]) > best) { best = Math.Abs(a[r * n + col]); piv = r; }
            if (best < 1e-300) { a[col * n + col] = 1e-300; best = 1e-300; }
            if (piv != col)
                for (int c = 0; c < n; c++)
                {
                    (a[col * n + c], a[piv * n + c]) = (a[piv * n + c], a[col * n + c]);
                    (inv[col * n + c], inv[piv * n + c]) = (inv[piv * n + c], inv[col * n + c]);
                }
            double d = a[col * n + col];
            for (int c = 0; c < n; c++) { a[col * n + c] /= d; inv[col * n + c] /= d; }
            for (int r = 0; r < n; r++)
            {
                if (r == col) continue;
                double f = a[r * n + col];
                if (f == 0) continue;
                for (int c = 0; c < n; c++) { a[r * n + c] -= f * a[col * n + c]; inv[r * n + c] -= f * inv[col * n + c]; }
            }
        }
        inv.CopyTo(a);
    }

    /// <summary>Достигнутое относительное снижение невязки в последнем вызове GMRES (‖b − Ax‖/‖b‖).</summary>
    public double LastRelativeResidual { get; private set; } = double.NaN;

    public int Gmres(double[] rhs, double[] x, int restart, int maxIter, double relTol) =>
        Gmres(rhs, x, restart, maxIter, relTol, Multiply);

    /// <summary>
    /// GMRES с правым предобуславливанием ILU(0) этой матрицы и произвольным оператором
    /// <paramref name="apply"/> (например, безматричное умножение на точный якобиан).
    /// Векторные операции и предобуславливатель выполняются параллельно.
    /// </summary>
    public int Gmres(double[] rhs, double[] x, int restart, int maxIter, double relTol, Action<double[], double[]> apply) =>
        Gmres(rhs, x, restart, maxIter, relTol, apply, null);

    /// <summary>
    /// GMRES для системы с масштабированными строками D·A·x = D·b, D = diag(<paramref name="rowScale"/>) по переменным блока.
    /// Норма невязки, которую минимизирует GMRES, тогда одинаково учитывает все уравнения (без масштабирования
    /// её определяют уравнения с наибольшими по величине невязками, например энергия). ILU(0) матрицы D·A равно
    /// (D·L·D⁻¹)(D·U), поэтому предобуславливатель масштабированной системы — M⁻¹·D⁻¹ без новой факторизации.
    /// </summary>
    public int Gmres(double[] rhs, double[] x, int restart, int maxIter, double relTol, Action<double[], double[]> apply, double[]? rowScale)
    {
        int n = N * B, th = Threads, bs = B;
        if (rowScale != null)
        {
            if (rowScale.Length != B) throw new ArgumentException("Масштаб строк задаётся по переменным блока");
            var d = rowScale;
            var tmp = new double[n];
            var srhs = new double[n];
            Par.For(n, th, (s, e) => { for (int i = s; i < e; i++) srhs[i] = d[i % bs] * rhs[i]; }, 8192);
            var inner = apply;
            Action<double[], double[]> sApply = (v, y) => { inner(v, y); Par.For(n, th, (s, e) => { for (int i = s; i < e; i++) y[i] *= d[i % bs]; }, 8192); };
            Action<double[], double[]> sPrec = (v, z) =>
            {
                Par.For(n, th, (s, e) => { for (int i = s; i < e; i++) tmp[i] = v[i] / d[i % bs]; }, 8192);
                Precondition(tmp, z);
            };
            return GmresCore(srhs, x, restart, maxIter, relTol, sApply, sPrec);
        }
        return GmresCore(rhs, x, restart, maxIter, relTol, apply, Precondition);
    }

    private int GmresCore(double[] rhs, double[] x, int restart, int maxIter, double relTol, Action<double[], double[]> apply, Action<double[], double[]> precond)
    {
        int n = N * B, th = Threads;
        var r = new double[n]; var w = new double[n];
        bool zeroStart = x.All(v => v == 0);
        if (zeroStart) Array.Clear(w); else apply(x, w);
        Par.For(n, th, (s, e) => { for (int i = s; i < e; i++) r[i] = rhs[i] - w[i]; }, 8192);
        double beta = Norm(r), b0 = Norm(rhs);
        if (b0 == 0) { Array.Clear(x); LastRelativeResidual = 0; return 0; }
        double tol = relTol * b0;
        int total = 0;
        var V = new double[restart + 1][];
        var Z = new double[restart][];
        var H = new double[restart + 1, restart];
        var cs = new double[restart]; var sn = new double[restart]; var g = new double[restart + 1];
        var hb = new double[restart + 1];
        while (beta > tol && total < maxIter)
        {
            V[0] ??= new double[n];
            Par.Scale(1 / beta, r, V[0], th);
            Array.Clear(g); g[0] = beta;
            int k;
            for (k = 0; k < restart && total < maxIter; k++, total++)
            {
                Z[k] ??= new double[n];
                precond(V[k], Z[k]);
                apply(Z[k], w);
                // классический Грам–Шмидт с повторной ортогонализацией (CGS2): все скалярные произведения
                // и вычитания за один проход по памяти — мало синхронизаций при параллельном счёте
                for (int j = 0; j <= k; j++) H[j, k] = 0;
                for (int pass = 0; pass < 2; pass++)
                {
                    MultiDot(V, k + 1, w, hb);
                    SubtractCombination(V, k + 1, hb, w);
                    for (int j = 0; j <= k; j++) H[j, k] += hb[j];
                }
                double hn = Norm(w); H[k + 1, k] = hn;
                V[k + 1] ??= new double[n];
                if (hn > 0) Par.Scale(1 / hn, w, V[k + 1], th); else Array.Clear(V[k + 1]);
                for (int j = 0; j < k; j++)
                {
                    double t = cs[j] * H[j, k] + sn[j] * H[j + 1, k];
                    H[j + 1, k] = -sn[j] * H[j, k] + cs[j] * H[j + 1, k];
                    H[j, k] = t;
                }
                double den = Math.Sqrt(H[k, k] * H[k, k] + H[k + 1, k] * H[k + 1, k]);
                cs[k] = den > 0 ? H[k, k] / den : 1; sn[k] = den > 0 ? H[k + 1, k] / den : 0;
                H[k, k] = den; H[k + 1, k] = 0;
                g[k + 1] = -sn[k] * g[k]; g[k] = cs[k] * g[k];
                if (Math.Abs(g[k + 1]) < tol) { k++; total++; break; }
            }
            // Решить треугольную систему
            var y = new double[k];
            for (int i = k - 1; i >= 0; i--)
            {
                double s = g[i];
                for (int j = i + 1; j < k; j++) s -= H[i, j] * y[j];
                y[i] = H[i, i] != 0 ? s / H[i, i] : 0;
            }
            int kk = k;
            Par.For(n, th, (s, e) =>
            {
                for (int j = 0; j < kk; j++) { var zj = Z[j]; double yj = y[j]; for (int i = s; i < e; i++) x[i] += yj * zj[i]; }
            }, 8192);
            apply(x, w);
            Par.For(n, th, (s, e) => { for (int i = s; i < e; i++) r[i] = rhs[i] - w[i]; }, 8192);
            beta = Norm(r);
        }
        LastRelativeResidual = beta / b0;
        return total;
    }

    /// <summary>h[j] = V[j]·w, j &lt; m — по фиксированным блокам (воспроизводимо при любом числе потоков).</summary>
    private void MultiDot(double[][] V, int m, double[] w, double[] h)
    {
        int n = w.Length, nb = (n + Par.ReduceBlock - 1) / Par.ReduceBlock;
        var part = new double[nb * m];
        Par.For(nb, Threads, (b0, b1) =>
        {
            for (int blk = b0; blk < b1; blk++)
            {
                int s = blk * Par.ReduceBlock, e = Math.Min(n, s + Par.ReduceBlock);
                for (int j = 0; j < m; j++)
                {
                    var v = V[j]; double a = 0;
                    for (int i = s; i < e; i++) a += v[i] * w[i];
                    part[blk * m + j] = a;
                }
            }
        }, 1);
        for (int j = 0; j < m; j++)
        {
            double a = 0;
            for (int blk = 0; blk < nb; blk++) a += part[blk * m + j];
            h[j] = a;
        }
    }

    /// <summary>w -= Σ h[j]·V[j].</summary>
    private void SubtractCombination(double[][] V, int m, double[] h, double[] w) =>
        Par.For(w.Length, Threads, (s, e) =>
        {
            for (int j = 0; j < m; j++) { var v = V[j]; double c = h[j]; for (int i = s; i < e; i++) w[i] -= c * v[i]; }
        }, 8192);

    private double Norm(double[] a) => Math.Sqrt(Par.Dot(a, a, Threads));
}
