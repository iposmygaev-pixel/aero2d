namespace Aero2D.Core.Solvers;

/// <summary>Блочная разреженная матрица (CSR с блоками b×b) с ILU(0)-разложением и GMRES.</summary>
public sealed class BlockSparse
{
    public int N { get; }
    public int B { get; }
    public int[] RowPtr { get; }
    public int[] Col { get; }
    public double[] Val { get; }
    private readonly int[] _diag;
    private double[]? _lu;

    /// <param name="neighbours">Списки соседей для каждой строки (без диагонали).</param>
    public BlockSparse(int n, int b, IReadOnlyList<int[]> neighbours)
    {
        N = n; B = b;
        RowPtr = new int[n + 1];
        for (int i = 0; i < n; i++) RowPtr[i + 1] = RowPtr[i] + neighbours[i].Length + 1;
        Col = new int[RowPtr[n]];
        _diag = new int[n];
        for (int i = 0; i < n; i++)
        {
            var cols = neighbours[i].Append(i).Distinct().OrderBy(c => c).ToArray();
            if (cols.Length != neighbours[i].Length + 1) throw new ArgumentException("Повторяющиеся соседи");
            for (int k = 0; k < cols.Length; k++)
            {
                Col[RowPtr[i] + k] = cols[k];
                if (cols[k] == i) _diag[i] = RowPtr[i] + k;
            }
        }
        Val = new double[RowPtr[n] * b * b];
    }

    public void Clear() => Array.Clear(Val);

    public int Find(int i, int j)
    {
        int lo = RowPtr[i], hi = RowPtr[i + 1] - 1;
        while (lo <= hi)
        {
            int m = (lo + hi) >> 1;
            if (Col[m] == j) return m;
            if (Col[m] < j) lo = m + 1; else hi = m - 1;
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

    public void Multiply(ReadOnlySpan<double> x, Span<double> y)
    {
        int b = B, bb = b * b;
        for (int i = 0; i < N; i++)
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

    // ---------- ILU(0) ----------

    public void FactorIlu0()
    {
        int b = B, bb = b * b;
        _lu ??= new double[Val.Length];
        Array.Copy(Val, _lu, Val.Length);
        var lu = _lu;
        var inv = new double[bb]; var tmp = new double[bb];
        for (int i = 0; i < N; i++)
        {
            for (int p = RowPtr[i]; p < _diag[i]; p++)
            {
                int k = Col[p];
                // L_ik = A_ik * inv(U_kk)  (U_kk хранится уже обращённым)
                MatMul(lu, p * bb, lu, _diag[k] * bb, tmp, b);
                Array.Copy(tmp, 0, lu, p * bb, bb);
                // A_ij -= L_ik * U_kj для j > k, присутствующих в строке i
                int q = p + 1;
                for (int pk = _diag[k] + 1; pk < RowPtr[k + 1]; pk++)
                {
                    int j = Col[pk];
                    while (q < RowPtr[i + 1] && Col[q] < j) q++;
                    if (q >= RowPtr[i + 1]) break;
                    if (Col[q] != j) continue;
                    MatMul(lu, p * bb, lu, pk * bb, tmp, b);
                    for (int t = 0; t < bb; t++) lu[q * bb + t] -= tmp[t];
                }
            }
            // Обратить диагональный блок
            Array.Copy(lu, _diag[i] * bb, inv, 0, bb);
            Invert(inv, b);
            Array.Copy(inv, 0, lu, _diag[i] * bb, bb);
        }
    }

    public void SolveIlu(ReadOnlySpan<double> rhs, Span<double> x)
    {
        int b = B, bb = b * b;
        var lu = _lu!;
        Span<double> s = stackalloc double[b];
        // Прямой ход: L y = r (L с единичной диагональю)
        for (int i = 0; i < N; i++)
        {
            for (int r = 0; r < b; r++) s[r] = rhs[i * b + r];
            for (int p = RowPtr[i]; p < _diag[i]; p++)
            {
                int xc = Col[p] * b, off = p * bb;
                for (int r = 0; r < b; r++) { double a = 0; for (int c = 0; c < b; c++) a += lu[off + r * b + c] * x[xc + c]; s[r] -= a; }
            }
            for (int r = 0; r < b; r++) x[i * b + r] = s[r];
        }
        // Обратный ход: U x = y
        for (int i = N - 1; i >= 0; i--)
        {
            for (int r = 0; r < b; r++) s[r] = x[i * b + r];
            for (int p = _diag[i] + 1; p < RowPtr[i + 1]; p++)
            {
                int xc = Col[p] * b, off = p * bb;
                for (int r = 0; r < b; r++) { double a = 0; for (int c = 0; c < b; c++) a += lu[off + r * b + c] * x[xc + c]; s[r] -= a; }
            }
            int d = _diag[i] * bb;
            for (int r = 0; r < b; r++) { double a = 0; for (int c = 0; c < b; c++) a += lu[d + r * b + c] * s[c]; x[i * b + r] = a; }
        }
    }

    private static void MatMul(double[] A, int ao, double[] Bm, int bo, double[] C, int b)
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
    public static void Invert(double[] a, int n)
    {
        var inv = new double[n * n];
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
        Array.Copy(inv, a, n * n);
    }

    /// <summary>GMRES(m) с правым ILU(0)-предобуславливанием. Возвращает число итераций.</summary>
    public int Gmres(double[] rhs, double[] x, int restart, int maxIter, double relTol) =>
        Gmres(rhs, x, restart, maxIter, relTol, (a, b) => Multiply(a, b));

    /// <summary>
    /// GMRES с правым предобуславливанием ILU(0) этой матрицы и произвольным оператором
    /// <paramref name="apply"/> (например, безматричное умножение на точный якобиан).
    /// </summary>
    public int Gmres(double[] rhs, double[] x, int restart, int maxIter, double relTol, Action<double[], double[]> apply)
    {
        int n = N * B;
        var r = new double[n]; var w = new double[n]; var z = new double[n];
        bool zeroStart = x.All(v => v == 0);
        if (zeroStart) Array.Clear(w); else apply(x, w);
        for (int i = 0; i < n; i++) r[i] = rhs[i] - w[i];
        double beta = Norm(r), b0 = Norm(rhs);
        if (b0 == 0) { Array.Clear(x); return 0; }
        double tol = relTol * b0;
        int total = 0;
        var V = new double[restart + 1][];
        var Z = new double[restart][];
        var H = new double[restart + 1, restart];
        var cs = new double[restart]; var sn = new double[restart]; var g = new double[restart + 1];
        while (beta > tol && total < maxIter)
        {
            V[0] = new double[n];
            for (int i = 0; i < n; i++) V[0][i] = r[i] / beta;
            Array.Clear(g); g[0] = beta;
            int k;
            for (k = 0; k < restart && total < maxIter; k++, total++)
            {
                Z[k] = new double[n];
                SolveIlu(V[k], Z[k]);
                apply(Z[k], w);
                for (int j = 0; j <= k; j++)
                {
                    double h = Dot(w, V[j]); H[j, k] = h;
                    for (int i = 0; i < n; i++) w[i] -= h * V[j][i];
                }
                double hn = Norm(w); H[k + 1, k] = hn;
                V[k + 1] = new double[n];
                if (hn > 0) for (int i = 0; i < n; i++) V[k + 1][i] = w[i] / hn;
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
            for (int j = 0; j < k; j++) for (int i = 0; i < n; i++) x[i] += y[j] * Z[j][i];
            apply(x, w);
            for (int i = 0; i < n; i++) r[i] = rhs[i] - w[i];
            beta = Norm(r);
        }
        return total;
    }

    private static double Dot(double[] a, double[] b) { double s = 0; for (int i = 0; i < a.Length; i++) s += a[i] * b[i]; return s; }
    private static double Norm(double[] a) => Math.Sqrt(Dot(a, a));
}
