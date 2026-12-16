namespace Aero2D.Core.Solvers;

/// <summary>
/// Блочная разреженная матрица (CSR с блоками b×b) с неполным LU-разложением ILU(k) и GMRES.
/// Порядок исключения задаётся рангами строк: без разбиения — заданная последовательность строк
/// (по умолчанию естественный порядок), с разбиением на подобласти — сначала внутренние строки каждой подобласти,
/// затем интерфейсные (граничащие с другими подобластями), внутри групп — в заданной последовательности.
/// Внутренние строки разных подобластей независимы и обрабатываются параллельно (заполнение ILU(k) не выходит
/// за подобласть), интерфейсные — по связным компонентам портрета разложения. Разбиение задаёт вызывающий (по сетке),
/// поэтому результат не зависит от числа потоков.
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
    /// <summary>Границы групп внутренних строк подобластей в пространстве рангов (null — без разбиения).</summary>
    private readonly int[]? _interiorPtr;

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
        else (_interiorPtr, InterfaceFraction) = BuildPartitionOrder(neighbours, partition!, nParts, _seq, _rank);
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
    /// Ранги строк при разбиении: сначала внутренние строки подобластей (по группе на подобласть), затем связные
    /// компоненты интерфейсных строк. Возвращает границы групп внутренних строк в пространстве рангов.
    /// </summary>
    private static (int[], double) BuildPartitionOrder(IReadOnlyList<int[]> nb, int[] part, int nParts, int[] seq, int[] rank)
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
        var ptr = new List<int> { 0 };
        foreach (var g in groups1)
        {
            if (g.Count == 0) continue;
            foreach (int i in g) rank[i] = pos++;
            ptr.Add(pos);
        }
        foreach (var g in groups2) foreach (int i in g) rank[i] = pos++;
        return (ptr.ToArray(), n > 0 ? (double)iface.Count(x => x) / n : 0);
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

    private unsafe void MultiplyRows(ReadOnlySpan<double> x, Span<double> y, int from, int to)
    {
        int b = B, bb = b * b;
        Span<double> acc = stackalloc double[b];
        fixed (double* val = Val, xp = x)
        fixed (int* col = Col, rp = RowPtr)
        {
            for (int i = from; i < to; i++)
            {
                acc.Clear();
                fixed (double* s = acc)
                    for (int p = rp[i]; p < rp[i + 1]; p++) BlockKernels.MulAdd(val + (long)p * bb, xp + col[p] * b, s, b);
                for (int r = 0; r < b; r++) y[i * b + r] = acc[r];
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
    private sealed record Schedule(Stage[] Stages);

    /// <summary>Наименьшая ширина уровня, обрабатываемого параллельно (без разбиения).</summary>
    public const int MinParallelLevel = 192;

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

    // ---------- неполное LU-разложение ILU(k) ----------

    // ---- разложение хранится в порядке исключения: строка k — строка с рангом k, столбцы — ранги ----
    // Прямой и обратный ходы тогда читают множители подряд (как умножение на матрицу), а не прыгают по памяти
    // в порядке исключения — промахи кэша на каждой строке были главной стоимостью хода ILU.
    private int[]? _rowOf, _pRowPtr, _pCol, _pDiag, _pSrc;
    private Schedule? _pLower, _pUpper;
    private double[]? _pr, _px;
    /// <summary>
    /// Множители разложения в одинарной точности для ходов ILU (смешанная точность: разложение и накопление —
    /// в двойной). Ходы ограничены пропускной способностью памяти, вдвое меньший объём ускоряет их; точность
    /// предобуславливателя на результат GMRES не влияет.
    /// </summary>
    private float[]? _luf;
    private int _fill;

    /// <summary>
    /// Уровень заполнения k неполного разложения ILU(k) (0 — портрет матрицы, ILU(0)). Заполнение уровня 1 — блоки
    /// между соседями соседей, связанными через уже исключённую строку: на вытянутых ячейках пограничного слоя
    /// при большом CFL такой предобуславливатель снижает невязку GMRES за то же число итераций на порядок сильнее.
    /// </summary>
    public int FillLevel
    {
        get => _fill;
        set
        {
            if (value is < 0 or > 3) throw new ArgumentOutOfRangeException(nameof(value), "Уровень заполнения ILU — от 0 до 3");
            if (value == _fill) return;
            _fill = value;
            _pSrc = null; _lu = null; _luf = null;
        }
    }

    /// <summary>Число блоков в разложении (с заполнением; 0 — разложения ещё не было).</summary>
    public int FactorBlocks => _pCol?.Length ?? 0;

    /// <summary>
    /// Символическое разложение ILU(k) в пространстве рангов: портрет строки — портрет матрицы плюс заполнение,
    /// уровень которого lev(k,j) = min(lev(k,c) + lev(c,j) + 1) не больше k (Саад, «Iterative methods for sparse
    /// linear systems», §10.3). Строка собирается в упорядоченном связном списке столбцов.
    /// </summary>
    private void BuildPermutedLayout()
    {
        int n = N;
        var rowOf = new int[n];
        for (int i = 0; i < n; i++) rowOf[_rank[i]] = i;
        var rp = new int[n + 1]; var diag = new int[n];
        var col = new List<int>(Col.Length * (1 + _fill)); var src = new List<int>(col.Capacity);
        var lev = new List<byte>(col.Capacity);
        var next = new int[n + 1]; var level = new int[n]; var from = new int[n];
        const int head = -1;
        for (int k = 0; k < n; k++)
        {
            int i = rowOf[k];
            // столбцы строки матрицы уже упорядочены по рангу
            int first = head, last = head;
            for (int p = RowPtr[i]; p < RowPtr[i + 1]; p++)
            {
                int c = _rank[Col[p]];
                level[c] = 0; from[c] = p;
                if (last == head) first = c; else next[last] = c;
                last = c;
            }
            next[last] = head;
            if (_fill > 0)
                for (int c = first; c != head && c < k; c = next[c])
                {
                    int lc = level[c];
                    if (lc >= _fill) continue;
                    int pos = c;
                    for (int q = diag[c] + 1; q < rp[c + 1]; q++)
                    {
                        int j = col[q], nl = lc + lev[q] + 1;
                        if (nl > _fill) continue;
                        while (next[pos] != head && next[pos] < j) pos = next[pos];
                        if (next[pos] == j) { if (nl < level[j]) level[j] = nl; }
                        else { next[j] = next[pos]; next[pos] = j; level[j] = nl; from[j] = -1; }
                        pos = j;
                    }
                }
            for (int c = first; c != head; c = next[c])
            {
                if (c == k) diag[k] = col.Count;
                col.Add(c); src.Add(from[c]); lev.Add((byte)level[c]);
            }
            rp[k + 1] = col.Count;
        }
        _rowOf = rowOf; _pRowPtr = rp; _pCol = col.ToArray(); _pDiag = diag; _pSrc = src.ToArray();
        if (_interiorPtr != null) (_pLower, _pUpper) = PartitionSchedules(_interiorPtr);
        else { _pLower = LevelSchedule(true); _pUpper = LevelSchedule(false); }
    }

    /// <summary>
    /// Расписания при разбиении: этап 1 — внутренние строки подобластей (группа на подобласть), этап 2 — связные
    /// компоненты интерфейсных строк по портрету разложения (заполнение может связать компоненты матрицы — они
    /// объединяются). Строки компоненты — по возрастанию ранга (обратный ход — по убыванию).
    /// </summary>
    private (Schedule, Schedule) PartitionSchedules(int[] interiorPtr)
    {
        int n = N, n1 = interiorPtr[^1], m = n - n1;
        var rp = _pRowPtr!; var col = _pCol!;
        var parent = new int[m];
        for (int r = 0; r < m; r++) parent[r] = r;
        int Root(int r) { while (parent[r] != r) r = parent[r] = parent[parent[r]]; return r; }
        for (int k = n1; k < n; k++)
            for (int p = rp[k]; p < rp[k + 1]; p++)
            {
                int c = col[p];
                if (c < n1 || c == k) continue;
                int a = Root(k - n1), b = Root(c - n1);
                if (a != b) parent[Math.Max(a, b)] = Math.Min(a, b);
            }
        // компоненты в порядке наименьшего ранга (без заполнения — те же, что при выборе рангов)
        var comp = new int[m]; var count = new List<int>();
        for (int r = 0; r < m; r++)
        {
            int root = Root(r);
            if (root == r) { comp[r] = count.Count; count.Add(0); } else comp[r] = comp[root];
            count[comp[r]]++;
        }
        var ptr = new int[count.Count + 1];
        for (int g = 0; g < count.Count; g++) ptr[g + 1] = ptr[g] + count[g];
        var fwd = new int[m]; var bwd = new int[m]; var atF = (int[])ptr.Clone(); var atB = new int[count.Count];
        for (int g = 0; g < count.Count; g++) atB[g] = ptr[g + 1];
        for (int r = 0; r < m; r++) { int g = comp[r]; fwd[atF[g]++] = n1 + r; bwd[--atB[g]] = n1 + r; }
        var inner = Enumerable.Range(0, n1).ToArray();
        var innerBack = new int[n1];
        for (int g = 0; g + 1 < interiorPtr.Length; g++)
            for (int k = interiorPtr[g], e = interiorPtr[g + 1]; k < e; k++) innerBack[interiorPtr[g] + e - 1 - k] = k;
        var lower = new Schedule(new[] { new Stage(inner, interiorPtr), new Stage(fwd, ptr) });
        var upper = new Schedule(new[] { new Stage(bwd, ptr), new Stage(innerBack, interiorPtr) });
        return (lower, upper);
    }

    /// <summary>
    /// Без разбиения — планирование по уровням портрета разложения: строка зависит только от строк меньших уровней;
    /// широкий уровень — этап из одиночных строк (параллельно), подряд идущие узкие уровни — одна группа (последовательно).
    /// </summary>
    private Schedule LevelSchedule(bool lower)
    {
        int n = N;
        var rp = _pRowPtr!; var col = _pCol!; var diag = _pDiag!;
        var level = new int[n];
        int maxLevel = 0;
        if (lower)
            for (int k = 0; k < n; k++)
            {
                int l = 0;
                for (int p = rp[k]; p < diag[k]; p++) l = Math.Max(l, level[col[p]] + 1);
                level[k] = l; maxLevel = Math.Max(maxLevel, l);
            }
        else
            for (int k = n - 1; k >= 0; k--)
            {
                int l = 0;
                for (int p = diag[k] + 1; p < rp[k + 1]; p++) l = Math.Max(l, level[col[p]] + 1);
                level[k] = l; maxLevel = Math.Max(maxLevel, l);
            }
        var count = new int[maxLevel + 2];
        for (int k = 0; k < n; k++) count[level[k] + 1]++;
        for (int l = 0; l <= maxLevel; l++) count[l + 1] += count[l];
        var rows = new int[n];
        var pos = (int[])count.Clone();
        if (lower) for (int k = 0; k < n; k++) rows[pos[level[k]]++] = k;
        else for (int k = n - 1; k >= 0; k--) rows[pos[level[k]]++] = k;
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
        if (runStart >= 0) stages.Add(new Stage(rows[runStart..n], new[] { 0, n - runStart }));
        return new Schedule(stages.ToArray());
    }

    /// <summary>ILU(0) — неполное разложение по портрету матрицы (уровень заполнения сбрасывается в 0).</summary>
    public void FactorIlu0()
    {
        FillLevel = 0;
        FactorIlu();
    }

    /// <summary>Неполное разложение ILU(<see cref="FillLevel"/>) текущих значений матрицы.</summary>
    public void FactorIlu()
    {
        if (_pSrc == null) BuildPermutedLayout();
        int bb = B * B; var src = _pSrc!; var val = Val;
        var lu = _lu ??= new double[src.Length * bb];
        Par.For(src.Length, Threads, (a, e) =>
        {
            for (int pp = a; pp < e; pp++)
                if (src[pp] >= 0) Array.Copy(val, src[pp] * bb, lu, pp * bb, bb);
                else Array.Clear(lu, pp * bb, bb);
        }, 2048);
        Run(_pLower!, FactorRow);
        var luf = _luf ??= new float[lu.Length];
        Par.For(lu.Length, Threads, (a, e) => { for (int i = a; i < e; i++) luf[i] = (float)lu[i]; }, 16384);
    }

    /// <summary>Строка k разложения (в пространстве рангов: столбцы упорядочены по возрастанию).</summary>
    private void FactorRow(int k)
    {
        int b = B, bb = b * b;
        var lu = _lu!; var rp = _pRowPtr!; var col = _pCol!; var diag = _pDiag!;
        Span<double> tmp = stackalloc double[bb];
        for (int p = rp[k]; p < diag[k]; p++)
        {
            int c = col[p];
            // L_kc = A_kc * inv(U_cc)  (U_cc хранится уже обращённым)
            MatMul(lu, p * bb, lu, diag[c] * bb, tmp, b);
            tmp.CopyTo(lu.AsSpan(p * bb, bb));
            // A_kj -= L_kc * U_cj для j > c, присутствующих в строке k
            int q = p + 1;
            for (int pk = diag[c] + 1; pk < rp[c + 1]; pk++)
            {
                int j = col[pk];
                while (q < rp[k + 1] && col[q] < j) q++;
                if (q >= rp[k + 1]) break;
                if (col[q] != j) continue;
                MatMul(lu, p * bb, lu, pk * bb, tmp, b);
                for (int t = 0; t < bb; t++) lu[q * bb + t] -= tmp[t];
            }
        }
        // Обратить диагональный блок
        Invert(lu.AsSpan(diag[k] * bb, bb), b);
    }

    public void SolveIlu(ReadOnlySpan<double> rhs, Span<double> x)
    {
        var r = rhs.ToArray(); var xa = new double[x.Length];
        SolveIlu(r, xa);
        xa.CopyTo(x);
    }

    /// <summary>x = (LU)⁻¹·rhs по текущему неполному разложению.</summary>
    public void ApplyIlu(double[] rhs, double[] x) => SolveIlu(rhs, x);

    /// <summary>
    /// Предобуславливатель GMRES (z = M⁻¹·v). null — ILU(k) этой матрицы; иначе, например, многосеточный цикл,
    /// использующий ILU(0) как сглаживатель.
    /// </summary>
    public Action<double[], double[]>? Preconditioner { get; set; }

    private void Precondition(double[] v, double[] z)
    {
        if (Preconditioner != null) Preconditioner(v, z); else SolveIlu(v, z);
    }

    private void SolveIlu(double[] rhs, double[] x)
    {
        int n = N * B, b = B;
        if (_pr == null || _pr.Length != n) { _pr = new double[n]; _px = new double[n]; }
        var pr = _pr; var px = _px!; var rowOf = _rowOf!;
        Par.For(N, Threads, (a, e) => { for (int k = a; k < e; k++) Array.Copy(rhs, rowOf[k] * b, pr, k * b, b); }, 4096);
        Run(_pLower!, k => ForwardRow(k, pr, px));
        Run(_pUpper!, k => BackwardRow(k, px));
        Par.For(N, Threads, (a, e) => { for (int k = a; k < e; k++) Array.Copy(px, k * b, x, rowOf[k] * b, b); }, 4096);
    }

    /// <summary>Прямой ход: L y = r (L с единичной диагональю), строка k в пространстве рангов.</summary>
    private unsafe void ForwardRow(int k, double[] rhs, double[] x)
    {
        int b = B, bb = b * b;
        double* s = stackalloc double[b];
        fixed (float* lu = _luf!)
        fixed (double* xp = x, rp = rhs)
        fixed (int* col = _pCol, ptr = _pRowPtr, diag = _pDiag)
        {
            for (int r = 0; r < b; r++) s[r] = -rp[k * b + r];
            for (int p = ptr[k]; p < diag[k]; p++) BlockKernels.MulAdd(lu + (long)p * bb, xp + col[p] * b, s, b);
            for (int r = 0; r < b; r++) xp[k * b + r] = -s[r];
        }
    }

    /// <summary>Обратный ход: U x = y, строка k в пространстве рангов.</summary>
    private unsafe void BackwardRow(int k, double[] x)
    {
        int b = B, bb = b * b;
        double* s = stackalloc double[b];
        double* t = stackalloc double[b];
        fixed (float* lu = _luf!)
        fixed (double* xp = x)
        fixed (int* col = _pCol, ptr = _pRowPtr, diag = _pDiag)
        {
            for (int r = 0; r < b; r++) { s[r] = -xp[k * b + r]; t[r] = 0; }
            for (int p = diag[k] + 1; p < ptr[k + 1]; p++) BlockKernels.MulAdd(lu + (long)p * bb, xp + col[p] * b, s, b);
            for (int r = 0; r < b; r++) s[r] = -s[r];
            BlockKernels.MulAdd(lu + (long)diag[k] * bb, s, t, b);
            for (int r = 0; r < b; r++) xp[k * b + r] = t[r];
        }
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
    /// GMRES с правым предобуславливанием ILU(k) этой матрицы и произвольным оператором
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

    // рабочие массивы GMRES — переиспользуются между вызовами (без выделения ~2·restart векторов на каждый шаг Ньютона)
    private double[][]? _gV;
    private double[][]? _gZ;
    private double[]? _gR, _gW, _gVk;

    /// <summary>
    /// GMRES(m) с правым предобуславливанием. Ортогонализация — классический Грам–Шмидт со слитыми ядрами
    /// (четыре вектора базиса за один проход по рабочему вектору) и повторной ортогонализацией по критерию DGKS.
    /// </summary>
    private int GmresCore(double[] rhs, double[] x, int restart, int maxIter, double relTol, Action<double[], double[]> apply, Action<double[], double[]> precond)
    {
        int n = N * B, th = Threads;
        if (_gR == null || _gR.Length != n) { _gR = new double[n]; _gW = new double[n]; _gVk = new double[n]; _gV = null; _gZ = null; }
        if (_gV == null || _gV.Length < restart + 1) { _gV = new double[restart + 1][]; _gZ = new double[restart][]; }
        var r = _gR; var w = _gW!; var vk = _gVk!; var V = _gV; var Z = _gZ!;
        bool zeroStart = x.All(v => v == 0);
        if (zeroStart) Array.Clear(w); else apply(x, w);
        Par.For(n, th, (s, e) => { for (int i = s; i < e; i++) r[i] = rhs[i] - w[i]; }, 8192);
        double beta = Norm(r), b0 = Norm(rhs);
        if (b0 == 0) { Array.Clear(x); LastRelativeResidual = 0; return 0; }
        double tol = relTol * b0;
        int total = 0;
        var H = new double[restart + 1, restart];
        var cs = new double[restart]; var sn = new double[restart]; var g = new double[restart + 1];
        var hb = new double[restart + 1]; var hb2 = new double[restart + 1];
        while (beta > tol && total < maxIter)
        {
            SetBasis(V, 0, r, 1 / beta, vk, n);
            Array.Clear(g); g[0] = beta;
            int k;
            for (k = 0; k < restart && total < maxIter; k++, total++)
            {
                Z[k] ??= new double[n];
                precond(vk, Z[k]);
                apply(Z[k], w);
                // классический Грам–Шмидт: скалярные произведения со всем базисом (и ‖w‖²) — один проход по памяти,
                // вычитание (и новая ‖w‖²) — второй; повторная ортогонализация — по критерию Даниэля–Грэгга–
                // Кауфмана–Стюарта (норма упала больше чем в √2 раз).
                // Проход 1 — h = Vᵀw; проход 2 — w −= V·h и в нём же h₂ = Vᵀw (базис уже в кэше); проход 3 (повторная
                // ортогонализация) — w −= V·h₂, только если он нужен. Без слияния повторная ортогонализация стоила
                // ещё двух проходов.
                double before = MultiDot(V, k + 1, w, hb);
                double after = SubtractAndDot(V, k + 1, hb, w, hb2);
                for (int j = 0; j <= k; j++) H[j, k] = hb[j];
                if (after <= 0.5 * before)
                {
                    after = SubtractCombination(V, k + 1, hb2, w);
                    for (int j = 0; j <= k; j++) H[j, k] += hb2[j];
                }
                double hn = Math.Sqrt(after);
                H[k + 1, k] = hn;
                SetBasis(V, k + 1, w, hn > 0 ? 1 / hn : 0, vk, n);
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
            if (total >= maxIter && Math.Abs(g[k]) > tol)
            {
                // итерации исчерпаны: истинная невязка не нужна для продолжения — оценка GMRES (без лишнего умножения)
                beta = Math.Abs(g[k]);
                break;
            }
            apply(x, w);
            Par.For(n, th, (s, e) => { for (int i = s; i < e; i++) r[i] = rhs[i] - w[i]; }, 8192);
            beta = Norm(r);
        }
        LastRelativeResidual = beta / b0;
        return total;
    }

    /// <summary>V[j] = a·src; vk — тот же вектор (вход предобуславливателя).</summary>
    private void SetBasis(double[][] V, int j, double[] src, double a, double[] vk, int n)
    {
        var vj = V[j] ??= new double[n];
        Par.For(n, Threads, (s, e) => { for (int i = s; i < e; i++) vj[i] = a * src[i]; }, 8192);
        Array.Copy(vj, vk, n);
    }

    /// <summary>
    /// h[j] = V[j]·w, j &lt; m, и возвращает ‖w‖² — по фиксированным блокам (воспроизводимо при любом числе потоков).
    /// Внутри блока произведения считаются по четыре вектора за проход: w читается один раз на четыре вектора,
    /// четыре независимых накопителя — в 3–4 раза быстрее поочерёдного счёта.
    /// </summary>
    private double MultiDot(double[][] V, int m, double[] w, double[] h)
    {
        int n = w.Length, nb = (n + Par.ReduceBlock - 1) / Par.ReduceBlock, m1 = m + 1;
        var part = new double[nb * m1];
        Par.For(nb, Threads, (b0, b1) =>
        {
            for (int blk = b0; blk < b1; blk++)
            {
                int s = blk * Par.ReduceBlock, e = Math.Min(n, s + Par.ReduceBlock), o = blk * m1;
                int j = 0;
                for (; j + 3 < m; j += 4)
                {
                    var v0 = V[j]; var v1 = V[j + 1]; var v2 = V[j + 2]; var v3 = V[j + 3];
                    double a0 = 0, a1 = 0, a2 = 0, a3 = 0;
                    for (int i = s; i < e; i++) { double x = w[i]; a0 += v0[i] * x; a1 += v1[i] * x; a2 += v2[i] * x; a3 += v3[i] * x; }
                    part[o + j] = a0; part[o + j + 1] = a1; part[o + j + 2] = a2; part[o + j + 3] = a3;
                }
                for (; j < m; j++) part[o + j] = Par.DotRange(V[j], w, s, e);
                part[o + m] = Par.DotRange(w, w, s, e);
            }
        }, 1);
        for (int j = 0; j <= m; j++)
        {
            double a = 0;
            for (int blk = 0; blk < nb; blk++) a += part[blk * m1 + j];
            if (j < m) h[j] = a; else return a;
        }
        return 0;
    }

    /// <summary>Длина отрезка блока суммирования, обрабатываемого за раз при слитом вычитании (векторы базиса — в кэше).</summary>
    private const int FusedChunk = 512;

    /// <summary>
    /// w −= Σ h[j]·V[j] и сразу h2[j] = V[j]·w (уже новое w) и ‖w‖² — за один проход по памяти. Блок суммирования
    /// обрабатывается отрезками по <see cref="FusedChunk"/>: вычитание, затем произведения с теми же (ещё в кэше)
    /// отрезками векторов базиса. Порядок операций над каждым элементом и порядок сложения те же, что у
    /// <see cref="SubtractCombination"/> и <see cref="MultiDot"/> — результат совпадает с ними побитово.
    /// </summary>
    private double SubtractAndDot(double[][] V, int m, double[] h, double[] w, double[] h2)
    {
        int n = w.Length, nb = (n + Par.ReduceBlock - 1) / Par.ReduceBlock, m1 = m + 1;
        var part = new double[nb * m1];
        Par.For(nb, Threads, (b0, b1) =>
        {
            Span<double> acc = stackalloc double[m];
            Span<double> rem = stackalloc double[4 * 4]; // по 4 накопителя на «хвостовые» векторы и на ‖w‖²
            int g4 = m & ~3;
            for (int blk = b0; blk < b1; blk++)
            {
                int s = blk * Par.ReduceBlock, e = Math.Min(n, s + Par.ReduceBlock), o = blk * m1;
                acc.Clear(); rem.Clear();
                for (int ss = s; ss < e; ss += FusedChunk)
                {
                    int se = Math.Min(e, ss + FusedChunk);
                    int j = 0;
                    for (; j < g4; j += 4)
                    {
                        var v0 = V[j]; var v1 = V[j + 1]; var v2 = V[j + 2]; var v3 = V[j + 3];
                        double c0 = h[j], c1 = h[j + 1], c2 = h[j + 2], c3 = h[j + 3];
                        for (int i = ss; i < se; i++) w[i] -= c0 * v0[i] + c1 * v1[i] + c2 * v2[i] + c3 * v3[i];
                    }
                    for (; j < m; j++) { var v = V[j]; double c = h[j]; for (int i = ss; i < se; i++) w[i] -= c * v[i]; }
                    for (j = 0; j < g4; j += 4)
                    {
                        var v0 = V[j]; var v1 = V[j + 1]; var v2 = V[j + 2]; var v3 = V[j + 3];
                        double a0 = acc[j], a1 = acc[j + 1], a2 = acc[j + 2], a3 = acc[j + 3];
                        for (int i = ss; i < se; i++) { double x = w[i]; a0 += v0[i] * x; a1 += v1[i] * x; a2 += v2[i] * x; a3 += v3[i] * x; }
                        acc[j] = a0; acc[j + 1] = a1; acc[j + 2] = a2; acc[j + 3] = a3;
                    }
                    for (int t = 0; j <= m; j++, t++)
                        DotChunk(j < m ? V[j] : w, w, ss, se, e, rem.Slice(4 * t, 4));
                }
                for (int j = 0; j < g4; j++) part[o + j] = acc[j];
                for (int j = g4, t = 0; j <= m; j++, t++) part[o + j] = (rem[4 * t] + rem[4 * t + 1]) + (rem[4 * t + 2] + rem[4 * t + 3]);
            }
        }, 1);
        for (int j = 0; j <= m; j++)
        {
            double a = 0;
            for (int blk = 0; blk < nb; blk++) a += part[blk * m1 + j];
            if (j < m) h2[j] = a; else return a;
        }
        return 0;
    }

    /// <summary>
    /// Часть <see cref="Par.DotRange"/> на отрезке [ss, se) блока, кончающегося в e: те же четыре накопителя r
    /// (переносятся между отрезками) и тот же «хвост» в конце блока — сумма совпадает с DotRange(a, b, s, e).
    /// </summary>
    private static void DotChunk(double[] a, double[] b, int ss, int se, int e, Span<double> r)
    {
        double r0 = r[0], r1 = r[1], r2 = r[2], r3 = r[3];
        int i = ss;
        for (; i + 3 < se; i += 4)
        {
            r0 += a[i] * b[i]; r1 += a[i + 1] * b[i + 1];
            r2 += a[i + 2] * b[i + 2]; r3 += a[i + 3] * b[i + 3];
        }
        if (se == e) for (; i < e; i++) r0 += a[i] * b[i];
        r[0] = r0; r[1] = r1; r[2] = r2; r[3] = r3;
    }

    /// <summary>w −= Σ h[j]·V[j] (по четыре вектора за проход); возвращает новое ‖w‖² (за тот же проход, по фиксированным блокам).</summary>
    private double SubtractCombination(double[][] V, int m, double[] h, double[] w)
    {
        int n = w.Length, nb = (n + Par.ReduceBlock - 1) / Par.ReduceBlock;
        var part = new double[nb];
        Par.For(nb, Threads, (b0, b1) =>
        {
            for (int blk = b0; blk < b1; blk++)
            {
                int s = blk * Par.ReduceBlock, e = Math.Min(n, s + Par.ReduceBlock);
                int j = 0;
                for (; j + 3 < m; j += 4)
                {
                    var v0 = V[j]; var v1 = V[j + 1]; var v2 = V[j + 2]; var v3 = V[j + 3];
                    double c0 = h[j], c1 = h[j + 1], c2 = h[j + 2], c3 = h[j + 3];
                    for (int i = s; i < e; i++) w[i] -= c0 * v0[i] + c1 * v1[i] + c2 * v2[i] + c3 * v3[i];
                }
                for (; j < m; j++) { var v = V[j]; double c = h[j]; for (int i = s; i < e; i++) w[i] -= c * v[i]; }
                part[blk] = Par.DotRange(w, w, s, e);
            }
        }, 1);
        double a = 0;
        for (int blk = 0; blk < nb; blk++) a += part[blk];
        return a;
    }

    private double Norm(double[] a) => Math.Sqrt(Par.Dot(a, a, Threads));
}
