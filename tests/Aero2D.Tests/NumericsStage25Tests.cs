using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Этап 25: числовые алгоритмы — ILU(k), ключи рёбер, линейная сборка граней, BVH расстояния до стенки,
/// поиск ячейки обходом по соседям, слитая ортогонализация GMRES. Каждый ускоренный алгоритм сверяется
/// с простой эталонной реализацией.
/// </summary>
public class NumericsStage25Tests(ITestOutputHelper output)
{
    private static int[][] Neighbours(Mesh2D m)
    {
        var nb = new int[m.CellCount][];
        for (int c = 0; c < m.CellCount; c++)
            nb[c] = m.CellFaces[c].Select(f => m.Owner[f] == c ? m.Neighbour[f] : m.Owner[f]).Where(x => x >= 0).Distinct().ToArray();
        return nb;
    }

    private static Mesh2D Grid(int nx, int ny) =>
        StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(1, 1), nx, ny, 1, "left", "right", "bottom", "top", null);

    /// <summary>Несимметричная блочная матрица со слабым диагональным преобладанием на графе сетки.</summary>
    private static (BlockSparse J, double[][,] dense) RandomMatrix(Mesh2D m, int b, int[]? part, int seed)
    {
        var nb = Neighbours(m);
        int n = m.CellCount;
        var J = new BlockSparse(n, b, nb, part);
        var dense = new double[n * n][,];
        var rnd = new Random(seed);
        var blk = new double[b * b];
        void Put(int i, int j)
        {
            J.Add(i, j, blk, 1);
            var d = new double[b, b];
            for (int r = 0; r < b; r++) for (int c = 0; c < b; c++) d[r, c] = blk[r * b + c];
            dense[i * n + j] = d;
        }
        for (int i = 0; i < n; i++)
        {
            foreach (int j in nb[i]) { for (int k = 0; k < blk.Length; k++) blk[k] = rnd.NextDouble() - 0.6; Put(i, j); }
            for (int k = 0; k < blk.Length; k++) blk[k] = 0.5 * (rnd.NextDouble() - 0.5);
            for (int k = 0; k < b; k++) blk[k * b + k] = 1.5 + 0.6 * nb[i].Length;
            Put(i, i);
        }
        return (J, dense);
    }

    private static double[,] Mul(double[,] a, double[,] c)
    {
        int b = a.GetLength(0);
        var r = new double[b, b];
        for (int i = 0; i < b; i++) for (int j = 0; j < b; j++) { double s = 0; for (int k = 0; k < b; k++) s += a[i, k] * c[k, j]; r[i, j] = s; }
        return r;
    }

    private static double[,] Inverse(double[,] a)
    {
        int b = a.GetLength(0);
        var m = (double[,])a.Clone();
        var inv = new double[b, b];
        for (int i = 0; i < b; i++) inv[i, i] = 1;
        for (int c = 0; c < b; c++)
        {
            int p = c;
            for (int r = c + 1; r < b; r++) if (Math.Abs(m[r, c]) > Math.Abs(m[p, c])) p = r;
            for (int k = 0; k < b; k++) { (m[c, k], m[p, k]) = (m[p, k], m[c, k]); (inv[c, k], inv[p, k]) = (inv[p, k], inv[c, k]); }
            double d = m[c, c];
            for (int k = 0; k < b; k++) { m[c, k] /= d; inv[c, k] /= d; }
            for (int r = 0; r < b; r++)
            {
                if (r == c) continue;
                double f = m[r, c];
                for (int k = 0; k < b; k++) { m[r, k] -= f * m[c, k]; inv[r, k] -= f * inv[c, k]; }
            }
        }
        return inv;
    }

    /// <summary>
    /// Эталон: блочное ILU(p) по Сааду (алгоритм 10.5) на плотном массиве блоков — уровень заполнения
    /// lev(i,j) = min(lev(i,k) + lev(k,j) + 1), блоки уровня выше p отбрасываются по завершении строки.
    /// Возвращает решение L·U·x = r.
    /// </summary>
    private static double[] ReferenceIluSolve(double[][,] a0, int n, int b, int p, double[] r)
    {
        const int Inf = int.MaxValue / 4;
        var a = a0.Select(x => x == null ? null : (double[,])x.Clone()).ToArray();
        var lev = new int[n * n];
        for (int q = 0; q < n * n; q++) lev[q] = a[q] != null ? 0 : Inf;
        for (int i = 0; i < n; i++)
        {
            for (int k = 0; k < i; k++)
            {
                if (lev[i * n + k] > p) continue;
                var lik = a[i * n + k] = Mul(a[i * n + k]!, Inverse(a[k * n + k]!));
                for (int j = k + 1; j < n; j++)
                {
                    if (lev[k * n + j] > p) continue;
                    int nl = lev[i * n + k] + lev[k * n + j] + 1;
                    if (nl < lev[i * n + j]) lev[i * n + j] = nl;
                    var upd = Mul(lik, a[k * n + j]!);
                    var t = a[i * n + j] ??= new double[b, b];
                    for (int x = 0; x < b; x++) for (int y = 0; y < b; y++) t[x, y] -= upd[x, y];
                }
            }
            for (int j = 0; j < n; j++) if (lev[i * n + j] > p) { a[i * n + j] = null; lev[i * n + j] = Inf; }
        }
        // прямой ход L (единичные диагональные блоки), обратный ход U
        var fw = (double[])r.Clone();
        for (int i = 0; i < n; i++)
            for (int k = 0; k < i; k++)
                if (a[i * n + k] is { } l)
                    for (int x = 0; x < b; x++) { double s = 0; for (int q = 0; q < b; q++) s += l[x, q] * fw[k * b + q]; fw[i * b + x] -= s; }
        var sol = new double[n * b];
        for (int i = n - 1; i >= 0; i--)
        {
            var t = new double[b];
            for (int x = 0; x < b; x++) t[x] = fw[i * b + x];
            for (int j = i + 1; j < n; j++)
                if (a[i * n + j] is { } u)
                    for (int x = 0; x < b; x++) { double s = 0; for (int q = 0; q < b; q++) s += u[x, q] * sol[j * b + q]; t[x] -= s; }
            var dinv = Inverse(a[i * n + i]!);
            for (int x = 0; x < b; x++) { double s = 0; for (int q = 0; q < b; q++) s += dinv[x, q] * t[q]; sol[i * b + x] = s; }
        }
        return sol;
    }

    /// <summary>
    /// ILU(k) решателя совпадает с эталонным плотным ILU(k) для блоков 1…6 и уровней 0…3 (с точностью
    /// хранения множителей в одинарной точности), а с ростом уровня решение приближается к точному.
    /// </summary>
    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(6)]
    public void IluK_MatchesReferenceAndImprovesWithLevel(int b)
    {
        var m = Grid(7, 6);
        int n = m.CellCount;
        var (J, dense) = RandomMatrix(m, b, null, 17 + b);
        var r = Enumerable.Range(0, n * b).Select(i => Math.Sin(0.37 * i + 1)).ToArray();
        var ax = new double[n * b];
        double prevRes = double.MaxValue;
        for (int p = 0; p <= 3; p++)
        {
            J.FillLevel = p; J.FactorIlu();
            var x = new double[n * b];
            J.SolveIlu(r, x);
            var xr = ReferenceIluSolve(dense, n, b, p, r);
            double err = 0, nrm = 0;
            for (int i = 0; i < x.Length; i++) { err = Math.Max(err, Math.Abs(x[i] - xr[i])); nrm = Math.Max(nrm, Math.Abs(xr[i])); }
            J.Multiply(x, ax);
            double res = Math.Sqrt(ax.Zip(r, (u, v) => (u - v) * (u - v)).Sum() / r.Sum(v => v * v));
            output.WriteLine($"b={b} ILU({p}): блоков {J.FactorBlocks}, расхождение с эталоном {err / nrm:E1}, невязка |A·M⁻¹r − r|/|r| {res:E2}");
            Assert.True(err <= 2e-5 * nrm, $"ILU({p}) расходится с эталоном: {err / nrm:E2}");
            Assert.True(res < prevRes, "с ростом уровня заполнения предобуславливатель должен становиться точнее");
            prevRes = res;
        }
        Assert.Throws<ArgumentOutOfRangeException>(() => J.FillLevel = 4);
    }

    /// <summary>
    /// ILU(k) по подобластям: результат не зависит от числа потоков (побитово), а уровень 0 совпадает
    /// с прежним ILU(0) — FactorIlu0 сбрасывает заполнение.
    /// </summary>
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void PartitionedIluK_IsThreadIndependent(int fill)
    {
        var m = Grid(40, 30);
        var part = Partition.Rcb(m.CellCenter, 6);
        int b = 5, n = m.CellCount;
        var r = Enumerable.Range(0, n * b).Select(i => Math.Cos(0.11 * i)).ToArray();
        double[] Solve(int threads, int level)
        {
            var (J, _) = RandomMatrix(m, b, part, 5);
            J.Threads = threads; J.FillLevel = level; J.FactorIlu();
            var x = new double[n * b];
            J.SolveIlu(r, x);
            return x;
        }
        var x1 = Solve(1, fill);
        var x4 = Solve(4, fill);
        Assert.Equal(x1, x4);
        var (J0, _) = RandomMatrix(m, b, part, 5);
        J0.FillLevel = fill; J0.FactorIlu0();
        Assert.Equal(0, J0.FillLevel);
        var x0 = new double[n * b]; J0.SolveIlu(r, x0);
        Assert.Equal(Solve(3, 0), x0);
        Assert.NotEqual(x0, x1);
    }

    /// <summary>
    /// ILU(1) на подобластях: интерфейсные строки, связанные только через заполнение, попадают в одну группу
    /// второго этапа, поэтому разложение равно ILU(1) переставленной матрицы в естественном порядке.
    /// </summary>
    [Fact]
    public void PartitionedIlu1_EqualsIlu1OfPermutedMatrix()
    {
        var m = Grid(24, 24);
        var part = Partition.Rcb(m.CellCenter, 4);
        int b = 2, nc = m.CellCount;
        var (Jp, _) = RandomMatrix(m, b, part, 3);
        Jp.Threads = 4; Jp.FillLevel = 1; Jp.FactorIlu();
        var nb = Neighbours(m);
        var iface = Enumerable.Range(0, nc).Select(i => nb[i].Any(j => part[j] != part[i])).ToArray();
        var order = Enumerable.Range(0, 4).SelectMany(p => Enumerable.Range(0, nc).Where(i => !iface[i] && part[i] == p)).ToList();
        var seen = new bool[nc];
        for (int i = 0; i < nc; i++)
        {
            if (!iface[i] || seen[i]) continue;
            var comp = new List<int>(); var q = new Queue<int>(); q.Enqueue(i); seen[i] = true;
            while (q.Count > 0) { int rr = q.Dequeue(); comp.Add(rr); foreach (int j in nb[rr]) if (iface[j] && !seen[j]) { seen[j] = true; q.Enqueue(j); } }
            comp.Sort(); order.AddRange(comp);
        }
        var newOf = new int[nc];
        for (int k = 0; k < nc; k++) newOf[order[k]] = k;
        var (src, _) = RandomMatrix(m, b, null, 3);
        var nbP = new int[nc][];
        for (int k = 0; k < nc; k++) nbP[k] = nb[order[k]].Select(j => newOf[j]).ToArray();
        var Jn = new BlockSparse(nc, b, nbP);
        var blk = new double[b * b];
        for (int i = 0; i < nc; i++)
            foreach (int j in nb[i].Append(i))
            {
                Array.Copy(src.Val, src.Find(i, j) * b * b, blk, 0, b * b);
                Jn.Add(newOf[i], newOf[j], blk, 1);
            }
        Jn.FillLevel = 1; Jn.FactorIlu();
        Assert.Equal(Jn.FactorBlocks, Jp.FactorBlocks);
        var r = Enumerable.Range(0, nc * b).Select(i => Math.Cos(0.11 * i)).ToArray();
        var rp = new double[nc * b];
        for (int i = 0; i < nc; i++) for (int k = 0; k < b; k++) rp[newOf[i] * b + k] = r[i * b + k];
        var x = new double[nc * b]; var xp = new double[nc * b];
        Jp.SolveIlu(r, x); Jn.SolveIlu(rp, xp);
        for (int i = 0; i < nc; i++) for (int k = 0; k < b; k++) Assert.Equal(xp[newOf[i] * b + k], x[i * b + k], 12);
    }

    /// <summary>
    /// GMRES со слитым шагом ортогонализации (вычитание проекций и норма за один проход, повторная
    /// ортогонализация только при потере более половины нормы) решает систему так же точно, как прямой метод,
    /// и не зависит от числа потоков.
    /// </summary>
    [Fact]
    public void FusedGmres_ConvergesAndIsThreadIndependent()
    {
        var m = Grid(30, 30);
        int b = 4, n = m.CellCount * b;
        var part = Partition.Rcb(m.CellCenter, 4);
        var rnd = new Random(2);
        var x0 = Enumerable.Range(0, n).Select(_ => rnd.NextDouble() - 0.5).ToArray();
        double[] Run(int threads, out int its)
        {
            var (A, _) = RandomMatrix(m, b, part, 9);
            A.Threads = threads;
            var rhs = new double[n]; A.Multiply(x0, rhs);
            A.FactorIlu0();
            var x = new double[n];
            its = A.Gmres(rhs, x, 30, 300, 1e-10, (v, y) => A.Multiply(v, y));
            return x;
        }
        var x1 = Run(1, out int it1);
        var x4 = Run(4, out int it4);
        double err = Math.Sqrt(x1.Zip(x0, (u, v) => (u - v) * (u - v)).Sum() / x0.Sum(v => v * v));
        output.WriteLine($"итераций {it1}, относительная ошибка {err:E2}");
        Assert.True(err < 1e-8);
        Assert.Equal(it1, it4);
        Assert.Equal(x1, x4);
    }

    /// <summary>Ключ ребра не зависит от направления, обратим и хорошо перемешивается для соседних номеров узлов.</summary>
    [Fact]
    public void EdgeKey_IsSymmetricInvertibleAndWellMixed()
    {
        Assert.Equal(EdgeKey.Of(3, 7), EdgeKey.Of(7, 3));
        Assert.Equal((3, 7), EdgeKey.Nodes(EdgeKey.Of(7, 3)));
        Assert.Equal((0, int.MaxValue), EdgeKey.Nodes(EdgeKey.Of(int.MaxValue, 0)));
        // встроенный long.GetHashCode даёт a^b: рёбра (a, a+1) попадают в считанные корзины
        var hashes = new HashSet<int>();
        var builtin = new HashSet<int>();
        for (int a = 0; a < 20000; a++)
        {
            long k = EdgeKey.Of(a, a + 1);
            hashes.Add(EdgeKey.Comparer.GetHashCode(k) & 0xffff);
            builtin.Add(k.GetHashCode() & 0xffff);
        }
        output.WriteLine($"различных младших 16 бит хэша: свой {hashes.Count}, встроенный {builtin.Count}");
        Assert.True(hashes.Count > 10000);
        var map = EdgeKey.Map<int>();
        for (int a = 0; a < 1000; a++) map[EdgeKey.Of(a + 1, a)] = a;
        Assert.Equal(500, map[EdgeKey.Of(500, 501)]);
        var set = EdgeKey.Set();
        Assert.True(set.Add(EdgeKey.Of(1, 2)) && !set.Add(EdgeKey.Of(2, 1)));
    }

    /// <summary>
    /// Линейная сборка граней без хэш-таблиц совпадает с эталоном на словаре: та же нумерация (внутренние по порядку
    /// появления, затем граничные по зонам), те же владельцы, соседи и списки граней ячеек.
    /// </summary>
    [Theory]
    [InlineData("subsonic")]
    [InlineData("multi")]
    public void BuildFaces_MatchesDictionaryReference(string template)
    {
        var m = CaseTemplates.Find(template)!.Create().PrepareMesh();
        var key = new Dictionary<(int, int), int>();
        var fa = new List<(int A, int B, int Own, int Nei)>();
        for (int c = 0; c < m.CellCount; c++)
        {
            var cell = m.Cells[c];
            for (int k = 0; k < cell.Length; k++)
            {
                int a = cell[k], b = cell[(k + 1) % cell.Length];
                var kk = (Math.Min(a, b), Math.Max(a, b));
                if (key.TryGetValue(kk, out int f)) fa[f] = fa[f] with { Nei = c };
                else { key[kk] = fa.Count; fa.Add((a, b, c, -1)); }
            }
        }
        var tags = m.BoundaryTags();
        var zoneOrder = new List<string>();
        var zoneOfFace = new string?[fa.Count];
        for (int f = 0; f < fa.Count; f++)
        {
            if (fa[f].Nei >= 0) continue;
            string z = tags.TryGetValue(EdgeKey.Of(fa[f].A, fa[f].B), out var t) ? t : Mesh2D.DefaultZone;
            zoneOfFace[f] = z;
            if (!zoneOrder.Contains(z)) zoneOrder.Add(z);
        }
        var order = Enumerable.Range(0, fa.Count).Where(f => fa[f].Nei >= 0)
            .Concat(zoneOrder.SelectMany(z => Enumerable.Range(0, fa.Count).Where(f => zoneOfFace[f] == z))).ToArray();
        Assert.Equal(order.Length, m.FaceCount);
        for (int i = 0; i < order.Length; i++)
        {
            var e = fa[order[i]];
            Assert.Equal((e.A, e.B, e.Own, e.Nei), (m.FaceN0[i], m.FaceN1[i], m.Owner[i], m.Neighbour[i]));
        }
        Assert.Equal(zoneOrder, m.Zones.Select(z => z.Name).ToList());
        for (int c = 0; c < m.CellCount; c++)
            foreach (int f in m.CellFaces[c]) Assert.True(m.Owner[f] == c || m.Neighbour[f] == c);
        Assert.Equal(2 * m.InternalFaceCount + (m.FaceCount - m.InternalFaceCount), m.CellFaces.Sum(x => x.Length));
    }

    /// <summary>Дерево отрезков даёт ровно то же расстояние до стенки, что и перебор всех отрезков.</summary>
    [Fact]
    public void SegmentTree_EqualsBruteForce()
    {
        var rnd = new Random(4);
        var segs = new List<(Vec2, Vec2)>();
        // контур профиля и случайные отрезки, в том числе вырожденные (точки)
        for (int i = 0; i < 200; i++)
        {
            double t0 = 2 * Math.PI * i / 200, t1 = 2 * Math.PI * (i + 1) / 200;
            segs.Add((new Vec2(0.5 + 0.5 * Math.Cos(t0), 0.06 * Math.Sin(t0)), new Vec2(0.5 + 0.5 * Math.Cos(t1), 0.06 * Math.Sin(t1))));
        }
        for (int i = 0; i < 50; i++)
        {
            var a = new Vec2(rnd.NextDouble() * 3 - 1, rnd.NextDouble() * 2 - 1);
            segs.Add((a, i % 10 == 0 ? a : a + new Vec2(rnd.NextDouble() * 0.2, rnd.NextDouble() * 0.2)));
        }
        var tree = new SegmentTree(segs);
        Assert.Equal(segs.Count, tree.Count);
        for (int q = 0; q < 3000; q++)
        {
            var p = new Vec2(rnd.NextDouble() * 6 - 2.5, rnd.NextDouble() * 4 - 2);
            double best = double.MaxValue;
            foreach (var (a, b) in segs) best = Math.Min(best, SegmentTree.DistanceSq(p, a, b));
            Assert.Equal(best, tree.NearestDistanceSq(p));
        }
        Assert.Equal(double.MaxValue, new SegmentTree(Array.Empty<(Vec2, Vec2)>()).NearestDistanceSq(new Vec2(0, 0)));
    }

    /// <summary>
    /// Поиск ячейки обходом по граням (с подсказкой и без) находит ту же ячейку, что и перебор всех ячеек,
    /// а точки вне области — не находит.
    /// </summary>
    [Theory]
    [InlineData("subsonic")]
    [InlineData("multi")]
    public void SamplerWalk_EqualsBruteForce(string template)
    {
        var m = CaseTemplates.Find(template)!.Create().PrepareMesh();
        var s = new FieldSampler(m);
        double x0 = m.Nodes.Min(p => p.X), x1 = m.Nodes.Max(p => p.X), y0 = m.Nodes.Min(p => p.Y), y1 = m.Nodes.Max(p => p.Y);
        var rnd = new Random(8);
        int hint = -1, found = 0;
        for (int q = 0; q < 1500; q++)
        {
            // половина точек — у тела, где ячейки мелкие
            var p = q % 2 == 0
                ? new Vec2(x0 + (x1 - x0) * rnd.NextDouble(), y0 + (y1 - y0) * rnd.NextDouble())
                : new Vec2(-0.1 + 1.4 * rnd.NextDouble(), -0.3 + 0.6 * rnd.NextDouble());
            int c = s.Locate(p, hint);
            int brute = -1;
            for (int k = 0; k < m.CellCount && brute < 0; k++) if (s.Inside(k, p)) brute = k;
            if (brute < 0) Assert.Equal(-1, c);
            else { Assert.True(c >= 0 && s.Inside(c, p), $"точка {p}: найдена {c}, перебор {brute}"); found++; }
            Assert.Equal(c, s.Locate(p));
            if (c >= 0) hint = c;
        }
        output.WriteLine($"{template}: найдено {found} из 1500");
        Assert.True(found > 500);
    }

    /// <summary>
    /// «Авто» выбирает ILU(1) без модели турбулентности и ILU(0) с ней (с ILU(1) RANS устанавливается хуже);
    /// явный уровень соблюдается, недопустимое значение не проходит проверку, настройка сохраняется в проекте.
    /// </summary>
    [Fact]
    public void PreconditionerFill_AutoDependsOnTurbulenceAndPersists()
    {
        var c = new SolutionControls();
        Assert.Equal(IluFillLevel.Auto, c.PreconditionerFill);
        Assert.Equal((1, 0), (c.IluFillFor(false), c.IluFillFor(true)));
        c.PreconditionerFill = IluFillLevel.Ilu2;
        Assert.Equal((2, 2), (c.IluFillFor(false), c.IluFillFor(true)));
        c.PreconditionerFill = IluFillLevel.Ilu0;
        Assert.Equal(0, c.IluFillFor(false));
        int Fill(string id, IluFillLevel level)
        {
            var p = Cases.Structured(id, 40, 16, 8);
            p.Setup.Controls.PreconditionerFill = level;
            var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize(); s.Run(3);
            var nk = Assert.IsType<NewtonKrylovIntegrator>(s.Integrator);
            Assert.False(nk.FillReduced);
            return nk.Jacobian!.FillLevel;
        }
        Assert.Equal(1, Fill("subsonic", IluFillLevel.Auto));
        Assert.Equal(0, Fill("rans-sa", IluFillLevel.Auto));
        Assert.Equal(1, Fill("rans-sa", IluFillLevel.Ilu1));
        var pr = Cases.Structured("subsonic", 40, 16, 8);
        Assert.Empty(pr.Setup.Validate());
        pr.Setup.Controls.PreconditionerFill = (IluFillLevel)9;
        Assert.Contains(pr.Setup.Validate(), e => e.Contains("ILU"));
        pr.Setup.Controls.PreconditionerFill = IluFillLevel.Ilu2;
        string path = Path.Combine(Path.GetTempPath(), $"a2d-fill-{Guid.NewGuid():N}.a2d");
        try
        {
            Aero2D.Core.Case.CaseIO.Save(path, pr);
            Assert.Contains("\"Ilu2\"", File.ReadAllText(path));
            Assert.Equal(IluFillLevel.Ilu2, Aero2D.Core.Case.CaseIO.Load(path).Setup.Controls.PreconditionerFill);
        }
        finally { File.Delete(path); }
    }
}
