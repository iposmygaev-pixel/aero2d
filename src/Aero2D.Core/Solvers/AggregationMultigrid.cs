using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

/// <summary>
/// Агломерационный многосеточный предобуславливатель для блочной матрицы якобиана.
/// Ячейки объединяются попарным сопоставлением по самой сильной связи (дважды за уровень — агрегаты по ~4 ячейки);
/// в пограничном слое сильная связь направлена по нормали к стенке, поэтому укрупнение там идёт вдоль линий
/// (полуукрупнение), как требует анизотропия. Матрица грубого уровня — сумма блоков (произведение Галёркина
/// с кусочно-постоянной интерполяцией), сглаживатель на каждом уровне — ILU(0).
/// Один V-цикл: ILU(0) → невязка → ограничение → грубый уровень → продолжение → ILU(0).
/// В отличие от одного ILU(0), грубые уровни гасят и глобальные (длинноволновые) составляющие ошибки, поэтому
/// число итераций GMRES почти не растёт с размером сетки и CFL.
/// Иерархия строится один раз для сетки, грубые матрицы пересчитываются на каждом шаге — результат не зависит
/// от числа потоков.
/// </summary>
public sealed class AggregationMultigrid
{
    /// <summary>Уровень укрупнения прекращается, когда ячеек меньше этого числа.</summary>
    public const int CoarsestSize = 400;
    public const int MaxLevels = 8;

    private readonly BlockSparse[] _A;      // _A[0] — матрица сетки
    private readonly int[][] _agg;          // _agg[l][i] — агрегат строки i уровня l на уровне l+1
    private readonly int[][] _blockMap;     // _blockMap[l][p] — ненулевой блок уровня l+1 для блока p уровня l
    private readonly double[][] _r, _x, _t; // рабочие векторы уровней
    private readonly int _b;

    public int Levels => _A.Length;
    /// <summary>Число строк каждого уровня (для диагностики).</summary>
    public IEnumerable<int> Sizes => _A.Select(a => a.N);

    private readonly double[][] _dx;

    /// <summary>Сглаживающих проходов ILU(0) на самом грубом уровне.</summary>
    public int CoarsestSweeps { get; set; } = 4;

    public AggregationMultigrid(Mesh2D mesh, BlockSparse fine)
    {
        _b = fine.B;
        // граф связей уровня 0: длина грани / расстояние между центрами
        int n = mesh.CellCount;
        var edgeList = new List<(int A, int B, double W)>(mesh.FaceCount);
        for (int f = 0; f < mesh.FaceCount; f++)
        {
            int a = mesh.Owner[f], c = mesh.Neighbour[f];
            if (c < 0 || a == c) continue;
            double d = Math.Max((mesh.CellCenter[c] - mesh.CellCenter[a]).Length, 1e-300);
            edgeList.Add((a, c, mesh.FaceLength[f] / d));
        }
        var levels = new List<BlockSparse> { fine };
        var centers = mesh.CellCenter.ToArray();
        var aggs = new List<int[]>(); var maps = new List<int[]>();
        var adj = Adjacency(n, edgeList);
        while (levels.Count < MaxLevels && n > CoarsestSize)
        {
            var agg = PairwiseAggregate(n, adj, out int nc1);
            // второй проход сопоставления — по графу агрегатов
            var adj1 = CoarsenGraph(n, adj, agg, nc1);
            var agg2 = PairwiseAggregate(nc1, adj1, out int nc);
            for (int i = 0; i < n; i++) agg[i] = agg2[agg[i]];
            if (nc > 0.8 * n) break; // укрупнение почти не идёт
            var adjC = CoarsenGraph(n, adj, agg, nc);
            var A = levels[^1];
            // соседи грубых строк — по ненулевым блокам мелкой матрицы
            var pairs = new List<(int, int, double)>();
            for (int i = 0; i < A.N; i++)
                for (int p = A.RowPtr[i]; p < A.RowPtr[i + 1]; p++)
                {
                    int I = agg[i], J = agg[A.Col[p]];
                    if (I < J) pairs.Add((I, J, 0));
                }
            var nbs = Adjacency(nc, pairs).Select(l => l.Select(e => e.Nb).ToArray()).ToArray();
            // порядок грубых строк — по первому появлению агрегата в порядке мелкого уровня (линии сохраняются),
            // разбиение — по центрам агрегатов, как у мелкого уровня (параллельный ILU(0))
            var seq = new List<int>(nc); var seen = new bool[nc];
            foreach (int i in A.Sequence) if (!seen[agg[i]]) { seen[agg[i]] = true; seq.Add(agg[i]); }
            var cc = new Geometry.Vec2[nc]; var cnt = new int[nc];
            for (int i = 0; i < n; i++) { cc[agg[i]] += centers[i]; cnt[agg[i]]++; }
            for (int I = 0; I < nc; I++) cc[I] /= cnt[I];
            int parts = Math.Min(Partition.MaxParts, nc / Partition.CellsPerPart);
            var C = new BlockSparse(nc, _b, nbs, parts >= 2 ? Partition.Rcb(cc, parts) : null, seq.ToArray()) { Threads = fine.Threads };
            var map = new int[A.RowPtr[A.N]];
            for (int i = 0; i < A.N; i++)
                for (int p = A.RowPtr[i]; p < A.RowPtr[i + 1]; p++)
                    map[p] = C.Find(agg[i], agg[A.Col[p]]);
            levels.Add(C); aggs.Add(agg); maps.Add(map);
            n = nc; adj = adjC; centers = cc;
        }
        _A = levels.ToArray(); _agg = aggs.ToArray(); _blockMap = maps.ToArray();
        _r = _A.Select(a => new double[a.N * _b]).ToArray();
        _x = _A.Select(a => new double[a.N * _b]).ToArray();
        _t = _A.Select(a => new double[a.N * _b]).ToArray();
        _dx = _A.Select(a => new double[a.N * _b]).ToArray();
    }

    /// <summary>Списки смежности (по возрастанию номера соседа); повторяющиеся рёбра складываются.</summary>
    private static (int Nb, double W)[][] Adjacency(int n, List<(int A, int B, double W)> edges)
    {
        var count = new int[n];
        foreach (var (a, b, _) in edges) { count[a]++; count[b]++; }
        var lists = new (int Nb, double W)[n][];
        for (int i = 0; i < n; i++) lists[i] = new (int, double)[count[i]];
        Array.Clear(count);
        foreach (var (a, b, w) in edges) { lists[a][count[a]++] = (b, w); lists[b][count[b]++] = (a, w); }
        for (int i = 0; i < n; i++)
        {
            var l = lists[i];
            if (l.Length < 2) continue;
            Array.Sort(l, (x, y) => x.Nb.CompareTo(y.Nb));
            int k = 0;
            for (int j = 1; j < l.Length; j++)
                if (l[j].Nb == l[k].Nb) l[k] = (l[k].Nb, l[k].W + l[j].W);
                else l[++k] = l[j];
            if (k + 1 < l.Length) lists[i] = l[..(k + 1)];
        }
        return lists;
    }

    /// <summary>Граф агрегатов: веса связей между агрегатами суммируются.</summary>
    private static (int Nb, double W)[][] CoarsenGraph(int n, (int Nb, double W)[][] adj, int[] agg, int nc)
    {
        var edges = new List<(int, int, double)>();
        for (int i = 0; i < n; i++)
            foreach (var (j, w) in adj[i])
            {
                if (j <= i) continue;
                int I = agg[i], J = agg[j];
                if (I != J) edges.Add((I, J, w));
            }
        return Adjacency(nc, edges);
    }

    /// <summary>
    /// Попарное сопоставление: каждая свободная вершина объединяется со свободным соседом с самой сильной связью,
    /// если эта связь не слабее половины самой сильной связи вершины; одиночка присоединяется к агрегату
    /// соседа с самой сильной связью. Вершины обходятся по номерам — результат детерминирован.
    /// </summary>
    private static int[] PairwiseAggregate(int n, (int Nb, double W)[][] adj, out int count)
    {
        var agg = new int[n]; Array.Fill(agg, -1);
        count = 0;
        for (int i = 0; i < n; i++)
        {
            if (agg[i] >= 0) continue;
            double wMax = 0; foreach (var (_, w) in adj[i]) wMax = Math.Max(wMax, w);
            int best = -1; double bw = 0;
            foreach (var (j, w) in adj[i])
                if (agg[j] < 0 && j != i && w > bw) { bw = w; best = j; }
            if (best >= 0 && bw >= 0.5 * wMax) { agg[i] = agg[best] = count++; continue; }
            agg[i] = -2; // решается во втором проходе
        }
        for (int i = 0; i < n; i++)
        {
            if (agg[i] != -2) continue;
            int best = -1; double bw = 0;
            foreach (var (j, w) in adj[i])
                if (agg[j] >= 0 && w > bw) { bw = w; best = j; }
            agg[i] = best >= 0 ? agg[best] : count++;
        }
        return agg;
    }

    /// <summary>Пересчитать матрицы грубых уровней по текущей матрице сетки и разложить все уровни ILU(0).</summary>
    public void Update()
    {
        int bb = _b * _b;
        foreach (var A in _A) A.Threads = _A[0].Threads;
        for (int l = 0; l + 1 < _A.Length; l++)
        {
            var A = _A[l]; var C = _A[l + 1]; var map = _blockMap[l];
            C.Clear();
            var src = A.Val; var dst = C.Val;
            int nnz = A.RowPtr[A.N];
            for (int p = 0; p < nnz; p++)
            {
                int so = p * bb, d = map[p] * bb;
                for (int k = 0; k < bb; k++) dst[d + k] += src[so + k];
            }
        }
        foreach (var A in _A) A.FactorIlu0();
    }

    /// <summary>z = M⁻¹·r — один V-цикл.</summary>
    public void Apply(double[] r, double[] z)
    {
        Array.Copy(r, _r[0], r.Length);
        Cycle(0);
        Array.Copy(_x[0], z, z.Length);
    }

    private void Cycle(int l)
    {
        var A = _A[l]; var r = _r[l]; var x = _x[l]; var t = _t[l];
        int n = r.Length, th = A.Threads;
        A.ApplyIlu(r, x);
        if (l == _A.Length - 1)
        {
            for (int s = 1; s < CoarsestSweeps; s++) Smooth(A, r, x, t);
            return;
        }
        // невязка и её ограничение: сумма по агрегату
        A.Multiply(x, t);
        Par.For(n, th, (a, e) => { for (int i = a; i < e; i++) t[i] = r[i] - t[i]; }, 8192);
        var rc = _r[l + 1]; Array.Clear(rc);
        var agg = _agg[l]; int b = _b;
        for (int i = 0; i < A.N; i++)
        {
            int I = agg[i] * b, o = i * b;
            for (int k = 0; k < b; k++) rc[I + k] += t[o + k];
        }
        Cycle(l + 1);
        var xc = _x[l + 1];
        Par.For(A.N, th, (a, en) =>
        {
            for (int i = a; i < en; i++)
            {
                int I = agg[i] * b, o = i * b;
                for (int k = 0; k < b; k++) x[o + k] += xc[I + k];
            }
        }, 1024);
        Smooth(A, r, x, t);
    }

    /// <summary>x += ILU⁻¹(r − A·x).</summary>
    private void Smooth(BlockSparse A, double[] r, double[] x, double[] t)
    {
        int n = r.Length, th = A.Threads;
        A.Multiply(x, t);
        Par.For(n, th, (a, e) => { for (int i = a; i < e; i++) t[i] = r[i] - t[i]; }, 8192);
        var dx = _dx[Array.IndexOf(_A, A)];
        A.ApplyIlu(t, dx);
        Par.For(n, th, (a, e) => { for (int i = a; i < e; i++) x[i] += dx[i]; }, 8192);
    }
}
