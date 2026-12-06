using System.Diagnostics;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Параллельный решатель: разбиение, ILU(0) по подобластям, GMRES, воспроизводимость при любом числе потоков.</summary>
public class ParallelTests(ITestOutputHelper output)
{
    private static int[][] Neighbours(Mesh2D m)
    {
        var nb = new int[m.CellCount][];
        for (int c = 0; c < m.CellCount; c++)
            nb[c] = m.CellFaces[c].Select(f => m.Owner[f] == c ? m.Neighbour[f] : m.Owner[f]).Where(x => x >= 0).Distinct().ToArray();
        return nb;
    }

    /// <summary>Несимметричная матрица с диагональным преобладанием на графе сетки.</summary>
    private static BlockSparse RandomMatrix(Mesh2D m, int b, int[]? part, int seed)
    {
        var nb = Neighbours(m);
        var J = new BlockSparse(m.CellCount, b, nb, part);
        var rnd = new Random(seed);
        var blk = new double[b * b];
        for (int i = 0; i < m.CellCount; i++)
        {
            foreach (int j in nb[i])
            {
                for (int k = 0; k < blk.Length; k++) blk[k] = rnd.NextDouble() - 0.7;
                J.Add(i, j, blk, 1);
            }
            for (int k = 0; k < blk.Length; k++) blk[k] = 0.3 * (rnd.NextDouble() - 0.5);
            for (int k = 0; k < b; k++) blk[k * b + k] = 3 + nb[i].Length;
            J.Add(i, i, blk, 1);
        }
        return J;
    }

    private static Mesh2D Grid(int n) =>
        StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(1, 1), n, n, 1, "left", "right", "bottom", "top", null);

    [Fact]
    public void Rcb_GivesBalancedCompactParts()
    {
        var m = Grid(60);
        var part = Partition.Rcb(m.CellCenter, 6);
        var sizes = Enumerable.Range(0, 6).Select(p => part.Count(x => x == p)).ToArray();
        output.WriteLine("размеры подобластей: " + string.Join(", ", sizes));
        Assert.True(sizes.Max() - sizes.Min() <= 1);
        var J = new BlockSparse(m.CellCount, 1, Neighbours(m), part);
        output.WriteLine($"доля интерфейсных строк {J.InterfaceFraction:P1}");
        Assert.Equal(6, J.Parts);
        Assert.InRange(J.InterfaceFraction, 0.01, 0.2);
        Assert.Null(Partition.ForPreconditioner(Grid(20)));
    }

    /// <summary>ILU(0) и GMRES: результат при 1 и 4 потоках совпадает побитово, с разбиением и без; GMRES решает систему.</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void IluAndGmres_AreIdenticalForAnyThreadCount(bool partitioned)
    {
        var m = Grid(70);
        int b = 4, n = m.CellCount * b;
        var part = partitioned ? Partition.Rcb(m.CellCenter, 8) : null;
        var rhs = Enumerable.Range(0, n).Select(i => Math.Sin(0.37 * i) + 0.1).ToArray();
        double[] Solve(int threads, out int its)
        {
            var J = RandomMatrix(m, b, part, 7);
            J.Threads = threads;
            J.FactorIlu0();
            var x = new double[n];
            its = J.Gmres(rhs, x, 30, 200, 1e-10);
            return x;
        }
        var x1 = Solve(1, out int i1);
        var x4 = Solve(4, out int i4);
        Assert.Equal(i1, i4);
        Assert.Equal(x1, x4);
        // проверка решения: |b − A x| мала
        var A = RandomMatrix(m, b, part, 7);
        var ax = new double[n];
        A.Multiply(x1, ax);
        double res = Math.Sqrt(rhs.Zip(ax, (p, q) => (p - q) * (p - q)).Sum()), b0 = Math.Sqrt(rhs.Sum(v => v * v));
        output.WriteLine($"разбиение {partitioned}: итераций GMRES {i1}, относительная невязка {res / b0:E2}");
        Assert.True(res < 1e-9 * b0);
    }

    /// <summary>
    /// GMRES с масштабированием строк (D·A·x = D·b, предобуславливатель M⁻¹·D⁻¹ без новой факторизации) решает
    /// исходную систему с уравнениями очень разного масштаба (как энергия и импульс) — все уравнения с одинаковой точностью.
    /// </summary>
    [Fact]
    public void Gmres_RowScaling_SolvesAllEquations()
    {
        var m = Grid(30);
        int b = 3, n = m.CellCount * b;
        // матрица с диагональным преобладанием, строки уравнения 2 умножены на 1e5 (как энергия против импульса)
        var D = new[] { 1.0, 1.0, 1e5 };
        var nb = Neighbours(m);
        var A = new BlockSparse(m.CellCount, b, nb);
        var rnd = new Random(11);
        var blk = new double[b * b];
        void Scale() { for (int r = 0; r < b; r++) for (int c = 0; c < b; c++) blk[r * b + c] *= D[r]; }
        for (int i = 0; i < m.CellCount; i++)
        {
            foreach (int j in nb[i]) { for (int k = 0; k < blk.Length; k++) blk[k] = rnd.NextDouble() - 0.7; Scale(); A.Add(i, j, blk, 1); }
            for (int k = 0; k < blk.Length; k++) blk[k] = 0.3 * (rnd.NextDouble() - 0.5);
            for (int k = 0; k < b; k++) blk[k * b + k] = 3 + nb[i].Length;
            Scale(); A.Add(i, i, blk, 1);
        }
        var x0 = Enumerable.Range(0, n).Select(_ => rnd.NextDouble() - 0.5).ToArray();
        var rhs = new double[n];
        A.Multiply(x0, rhs);
        A.FactorIlu0();
        // допуск 1e-2 по общей норме: без масштабирования его обеспечивает уравнение 2
        var xu = new double[n];
        A.Gmres(rhs, xu, 40, 40, 1e-2, (v, y) => A.Multiply(v, y));
        var xs = new double[n];
        A.Gmres(rhs, xs, 40, 40, 1e-2, (v, y) => A.Multiply(v, y), D.Select(d => 1 / d).ToArray());
        double Err(double[] x, int k)
        {
            double e = 0, r = 0;
            for (int i = k; i < n; i += b) { e += (x[i] - x0[i]) * (x[i] - x0[i]); r += x0[i] * x0[i]; }
            return Math.Sqrt(e / r);
        }
        output.WriteLine($"ошибка уравнения 0: без масштаба {Err(xu, 0):E2}, с масштабом {Err(xs, 0):E2}; уравнения 2: {Err(xu, 2):E2} / {Err(xs, 2):E2}");
        Assert.True(Err(xs, 0) < 1e-3 && Err(xs, 2) < 1e-3);
        Assert.InRange(Err(xs, 0) / Err(xs, 2), 0.1, 10);
    }

    /// <summary>ILU(0) с порядком «внутренние, затем интерфейсные строки» — точное ILU(0) переставленной матрицы.</summary>
    [Fact]
    public void PartitionedIlu_EqualsIluOfPermutedMatrix()
    {
        var m = Grid(24);
        var part = Partition.Rcb(m.CellCenter, 4);
        int b = 2, nc = m.CellCount;
        var Jp = RandomMatrix(m, b, part, 3); Jp.Threads = 4; Jp.FactorIlu0();
        // Тот же порядок исключения через явную перенумерацию строк и естественный порядок
        var nb = Neighbours(m);
        var iface = Enumerable.Range(0, nc).Select(i => nb[i].Any(j => part[j] != part[i])).ToArray();
        var order = Enumerable.Range(0, 4).SelectMany(p => Enumerable.Range(0, nc).Where(i => !iface[i] && part[i] == p)).ToList();
        // интерфейсные строки — по компонентам связности, внутри компоненты по возрастанию (как в BlockSparse)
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
        var src = RandomMatrix(m, b, null, 3);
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
        Jn.FactorIlu0();
        var r = Enumerable.Range(0, nc * b).Select(i => Math.Cos(0.11 * i)).ToArray();
        var rp = new double[nc * b];
        for (int i = 0; i < nc; i++) for (int k = 0; k < b; k++) rp[newOf[i] * b + k] = r[i * b + k];
        var x = new double[nc * b]; var xp = new double[nc * b];
        Jp.SolveIlu(r, x); Jn.SolveIlu(rp, xp);
        for (int i = 0; i < nc; i++) for (int k = 0; k < b; k++) Assert.Equal(xp[newOf[i] * b + k], x[i * b + k], 12);
    }

    /// <summary>
    /// Полный расчёт (сборка якобиана, ILU(0) по подобластям, безматричный GMRES, невязка, k-ω SST)
    /// при 1 и 4 потоках даёт побитово одинаковое поле.
    /// </summary>
    [Theory]
    [InlineData("subsonic")]
    [InlineData("rans-sa")]
    [InlineData("multi")]
    public void Solver_IsBitwiseReproducibleForAnyThreadCount(string template)
    {
        double[] Run(int threads, out double ms, out int cells)
        {
            var p = CaseTemplates.Find(template)!.Create();
            if (template == "rans-sa") p.Setup.Viscous = ViscousModel.KOmegaSst;
            p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
            p.Setup.Controls.Threads = threads;
            var s = new FvSolver(p.Mesh, p.Setup); s.Initialize();
            var sw = Stopwatch.StartNew();
            for (int i = 0; i < 12; i++) s.Iterate();
            ms = sw.Elapsed.TotalMilliseconds; cells = p.Mesh.CellCount;
            return s.W.ToArray();
        }
        var a = Run(1, out double t1, out int nc);
        var b = Run(4, out double t4, out _);
        output.WriteLine($"{template}: {nc} ячеек, 1 поток {t1:F0} мс, 4 потока {t4:F0} мс ({t1 / t4:F2}×; ядер {Environment.ProcessorCount})");
        Assert.True(nc >= 2 * Partition.CellsPerPart, "Сетка должна быть разбита на подобласти");
        Assert.Equal(a, b);
    }

    /// <summary>Отчёт о параллельном ускорении на сетке 46 тыс. ячеек (C-сетка, Эйлер, безматричный GMRES).</summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [SlowFact]
    public void Speedup_Report()
    {
        foreach (int threads in new[] { 1, 2, 4, 0 }.Distinct())
        {
            var p = CaseTemplates.Find("subsonic")!.Create();
            p.Structured.SurfacePoints *= 2; p.Structured.NormalLayers *= 2; p.Structured.WakePoints *= 2;
            p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
            p.Setup.Controls.Threads = threads;
            var s = new FvSolver(p.Mesh, p.Setup); s.Initialize();
            var sw = Stopwatch.StartNew();
            for (int i = 0; i < 30; i++) s.Iterate();
            output.WriteLine($"потоков {Par.Resolve(threads)}: {sw.Elapsed.TotalSeconds:F1} с на 30 итераций ({p.Mesh.CellCount} ячеек); " +
                $"якобиан {s.Timing[0] / 1000:F1} с, ILU {s.Timing[1] / 1000:F1} с, GMRES {s.Timing[2] / 1000:F1} с, невязка {s.Timing[3] / 1000:F1} с");
        }
    }
}
