using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Ускорение неявного решателя: порядок исключения по линиям и по потоку, ILU(0) с заданным порядком,
/// агломерационный многосеточный предобуславливатель, предобусловливание по малым числам Маха.
/// </summary>
public class AccelerationTests(ITestOutputHelper output)
{
    /// <summary>Сетка со сгущением к нижней стенке: у стенки ячейки вытянуты по x (как в пограничном слое).</summary>
    private static Mesh2D Stretched(int nx = 10, int ny = 20, double growth = 1.2) =>
        StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(1, 1), nx, ny, growth, "left", "right", "bottom", "top", null);

    private static int[][] Neighbours(Mesh2D m)
    {
        var nb = new int[m.CellCount][];
        for (int c = 0; c < m.CellCount; c++)
            nb[c] = m.CellFaces[c].Select(f => m.Owner[f] == c ? m.Neighbour[f] : m.Owner[f]).Where(x => x >= 0).Distinct().ToArray();
        return nb;
    }

    private static bool AreNeighbours(Mesh2D m, int a, int b) =>
        m.CellFaces[a].Any(f => m.Owner[f] == b || m.Neighbour[f] == b);

    /// <summary>Анизотропный оператор диффузии (связь = длина грани / расстояние) с малым сдвигом диагонали и конвекцией по x.</summary>
    private static BlockSparse Diffusion(Mesh2D m, int[]? order = null, int[]? part = null)
    {
        var A = new BlockSparse(m.CellCount, 1, Neighbours(m), part, order);
        Span<double> one = stackalloc double[] { 1 };
        for (int f = 0; f < m.FaceCount; f++)
        {
            int a = m.Owner[f], b = m.Neighbour[f];
            if (b < 0) { A.Add(a, a, one, 2 * m.FaceLength[f] / Math.Max((m.FaceCenter[f] - m.CellCenter[a]).Length, 1e-300)); continue; }
            double w = m.FaceLength[f] / (m.CellCenter[b] - m.CellCenter[a]).Length;
            // конвекция по x со схемой против потока: поток через грань из a в b
            double un = m.FaceNormal[f].X * m.FaceLength[f];
            A.Add(a, a, one, w + Math.Max(un, 0)); A.Add(a, b, one, -w + Math.Min(un, 0));
            A.Add(b, b, one, w + Math.Max(-un, 0)); A.Add(b, a, one, -w + Math.Min(-un, 0));
        }
        for (int c = 0; c < m.CellCount; c++) A.Add(c, c, one, 1e-3 * m.CellArea[c]);
        return A;
    }

    [Fact]
    public void Lines_FollowStrongCouplingAcrossThinCells()
    {
        var m = Stretched();
        var lines = CellOrdering.Lines(m);
        output.WriteLine($"линий {lines.Count}, ячеек в линиях {lines.Sum(l => l.Length)} из {m.CellCount}");
        Assert.NotEmpty(lines);
        var used = new HashSet<int>();
        foreach (var line in lines)
        {
            Assert.True(line.Length >= 2);
            for (int k = 0; k < line.Length; k++)
            {
                Assert.True(used.Add(line[k]), "ячейка входит в две линии");
                if (k == 0) continue;
                Assert.True(AreNeighbours(m, line[k - 1], line[k]));
                // у стенки ячейки тонкие по y — линия идёт поперёк стенки, по одному столбцу
                Assert.Equal(m.CellCenter[line[k - 1]].X, m.CellCenter[line[k]].X, 9);
            }
        }
        // на равномерной сетке вытянутых ячеек нет
        Assert.Empty(CellOrdering.Lines(Stretched(20, 20, 1.0)));
        Assert.Null(CellOrdering.ForPreconditioner(Stretched(20, 20, 1.0), new Vec2(1, 0)));
    }

    [Fact]
    public void Ordering_IsPermutationAlongFlowAndKeepsLinesTogether()
    {
        var m = Stretched();
        foreach (Vec2? dir in new Vec2?[] { null, new Vec2(1, 0), new Vec2(-1, 0.3) })
        {
            var seq = CellOrdering.ForPreconditioner(m, dir)!;
            Assert.Equal(Enumerable.Range(0, m.CellCount), seq.OrderBy(c => c));
            Assert.Equal(seq, CellOrdering.ForPreconditioner(m, dir)); // детерминирован
        }
        // при потоке вдоль x ячейки идут от входа к выходу: x центра не убывает (линии здесь вертикальны)
        var s = CellOrdering.ForPreconditioner(m, new Vec2(1, 0))!;
        for (int k = 1; k < s.Length; k++) Assert.True(m.CellCenter[s[k]].X >= m.CellCenter[s[k - 1]].X - 1e-12);
        // ячейки каждой линии стоят подряд
        var pos = new int[m.CellCount];
        for (int k = 0; k < s.Length; k++) pos[s[k]] = k;
        foreach (var line in CellOrdering.Lines(m))
            Assert.Equal(line.Length - 1, line.Max(c => pos[c]) - line.Min(c => pos[c]));
    }

    /// <summary>ILU(0) с заданным порядком исключения равен ILU(0) явно переставленной матрицы.</summary>
    [Fact]
    public void IluWithOrder_EqualsIluOfPermutedMatrix()
    {
        var m = Stretched(16, 12);
        int nc = m.CellCount;
        var order = CellOrdering.ForPreconditioner(m, new Vec2(1, 0.2))!;
        var A = Diffusion(m, order); A.FactorIlu0();
        Assert.Equal(order, A.Sequence);
        var newOf = new int[nc];
        for (int k = 0; k < nc; k++) newOf[order[k]] = k;
        var nb = Neighbours(m);
        var P = new BlockSparse(nc, 1, Enumerable.Range(0, nc).Select(k => nb[order[k]].Select(j => newOf[j]).ToArray()).ToArray());
        var src = Diffusion(m);
        var blk = new double[1];
        for (int i = 0; i < nc; i++)
            foreach (int j in nb[i].Append(i)) { blk[0] = src.Val[src.Find(i, j)]; P.Add(newOf[i], newOf[j], blk, 1); }
        P.FactorIlu0();
        var r = Enumerable.Range(0, nc).Select(i => Math.Sin(0.37 * i)).ToArray();
        var rp = new double[nc];
        for (int i = 0; i < nc; i++) rp[newOf[i]] = r[i];
        var x = new double[nc]; var xp = new double[nc];
        A.SolveIlu(r, x); P.SolveIlu(rp, xp);
        for (int i = 0; i < nc; i++) Assert.Equal(xp[newOf[i]], x[i], 12);
        Assert.Throws<ArgumentException>(() => new BlockSparse(3, 1, new[] { new[] { 1 }, new[] { 0 }, Array.Empty<int>() }, null, new[] { 0, 0, 1 }));
    }

    /// <summary>Многосеточный V-цикл как предобуславливатель: GMRES сходится за меньшее число итераций, чем с ILU(0).</summary>
    [Fact]
    public void Multigrid_ReducesGmresIterations()
    {
        var m = Stretched(64, 48, 1.12);
        var order = CellOrdering.ForPreconditioner(m, new Vec2(1, 0))!;
        var part = Partition.Rcb(m.CellCenter, 4);
        var A = Diffusion(m, order, part); A.Threads = 4;
        var rhs = Enumerable.Range(0, m.CellCount).Select(i => m.CellArea[i] * (1 + Math.Cos(0.01 * i))).ToArray();

        A.FactorIlu0();
        var x0 = new double[rhs.Length];
        int itIlu = A.Gmres(rhs, x0, 30, 400, 1e-8);

        var mg = new AggregationMultigrid(m, A);
        mg.Update();
        A.Preconditioner = mg.Apply;
        output.WriteLine($"уровни: {string.Join(", ", mg.Sizes)}");
        Assert.True(mg.Levels >= 3);
        Assert.True(mg.Sizes.Zip(mg.Sizes.Skip(1)).All(p => p.Second < p.First));
        var x1 = new double[rhs.Length];
        int itMg = A.Gmres(rhs, x1, 30, 400, 1e-8);
        output.WriteLine($"итераций GMRES: ILU(0) {itIlu}, многосеточный {itMg}");
        Assert.True(itMg < itIlu);
        var ax = new double[rhs.Length];
        A.Multiply(x1, ax);
        double res = Math.Sqrt(ax.Zip(rhs, (a, b) => (a - b) * (a - b)).Sum()), nr = Math.Sqrt(rhs.Sum(v => v * v));
        Assert.True(res < 1e-6 * nr);

        // результат V-цикла не зависит от числа потоков
        var r = Enumerable.Range(0, rhs.Length).Select(i => Math.Cos(0.3 * i)).ToArray();
        var z4 = new double[r.Length]; mg.Apply(r, z4);
        A.Threads = 1; mg.Update();
        var z1 = new double[r.Length]; mg.Apply(r, z1);
        Assert.Equal(z4, z1);
    }

    [Fact]
    public void LowMachMatrix_ScalesOnlyAcousticPart()
    {
        var model = new CompressibleFlowModel(new Material());
        double r = 1.2, u = 30, v = -5, p = 101325, g = 1.4;
        var q = new[] { r, u, v, p };
        double c2 = g * p / r, c = Math.Sqrt(c2), ur = 40;
        var mm = new double[16];
        Assert.True(model.PseudoTimeMatrix(q, ur, mm));
        double[] Mul(double[] x) => Enumerable.Range(0, 4).Select(i => Enumerable.Range(0, 4).Sum(j => mm[i * 4 + j] * x[j])).ToArray();
        // энтропийная волна (изменение плотности при постоянном давлении) не меняется
        var ent = new[] { 1, u, v, 0.5 * (u * u + v * v) };
        var ment = Mul(ent);
        for (int i = 0; i < 4; i++) Assert.Equal(ent[i], ment[i], 6);
        // вектор e = (1, u, v, H) масштабируется в c²/U_r² раз
        double H = c2 / (g - 1) + 0.5 * (u * u + v * v);
        var e = new[] { 1, u, v, H };
        var me = Mul(e);
        for (int i = 0; i < 4; i++) Assert.Equal(c2 / (ur * ur) * e[i], me[i], 1e-6 * Math.Abs(me[i]) + 1e-9);
        // при U_r ≥ c предобусловливания нет
        model.PseudoTimeMatrix(q, 2 * c, mm);
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) Assert.Equal(i == j ? 1 : 0, mm[i * 4 + j], 12);
        // спектральный радиус: при U_r = c — обычный |vₙ| + c, при малом U_r — порядка скорости потока
        Assert.Equal(model.SpectralRadius(q, 1, 0), model.PreconditionedSpectralRadius(q, 1, 0, c), 9);
        double lam = model.PreconditionedSpectralRadius(q, 1, 0, ur);
        Assert.InRange(lam, u, 3 * ur);
    }

    /// <summary>Предобусловливание малых M включается только для стационарного сжимаемого расчёта при M∞ &lt; 0.5.</summary>
    [Theory]
    [InlineData("rans-sa", true)]
    [InlineData("subsonic", false)]  // M∞ = 0.5
    [InlineData("transonic", false)]
    [InlineData("cylinder", false)]  // несжимаемый решатель
    public void LowMachPreconditioning_OnlyAtLowFreestreamMach(string template, bool expected)
    {
        var p = Aero2D.Core.Case.CaseTemplates.Find(template)!.Create();
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var s = new FvSolver(p.Mesh, p.Setup);
        output.WriteLine($"{template}: M∞ = {s.FreestreamMach:F3}");
        Assert.Equal(expected, s.LowMachActive);
        Assert.Equal(s.FreestreamMach < FvSolver.LowMachLimit, s.LineOrderingActive);
        p.Setup.Controls.LowMachPreconditioning = false;
        Assert.False(new FvSolver(p.Mesh, p.Setup).LowMachActive);
    }

    private static Aero2D.Core.Case.Project CoarseCase(string template)
    {
        var p = Aero2D.Core.Case.CaseTemplates.Find(template)!.Create();
        p.Structured.SurfacePoints = 60; p.Structured.NormalLayers = 24; p.Structured.WakePoints = 10;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        return p;
    }

    /// <summary>
    /// Безматричное умножение считает невязку в теневых массивах: состояние решателя не меняется,
    /// а результат совпадает с невязкой, посчитанной для возмущённого поля обычным путём.
    /// </summary>
    [Fact]
    public void PerturbedResidual_LeavesStateAndMatchesDirectEvaluation()
    {
        var p = CoarseCase("rans-sa");
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize(); s.Run(30);
        int n = s.W.Length;
        var v = Enumerable.Range(0, n).Select(i => Math.Sin(0.37 * i) * Math.Abs(s.W[i])).ToArray();
        var (w0, q0, r0, g0) = ((double[])s.W.Clone(), (double[])s.Q.Clone(), (double[])s.Residual.Clone(), (double[])s.Gradients.Clone());
        var y = new double[n];
        s.PerturbedResidual(v, 1e-3, true, y);
        Assert.Equal(w0, s.W); Assert.Equal(q0, s.Q); Assert.Equal(r0, s.Residual); Assert.Equal(g0, s.Gradients);
        Assert.Throws<ArgumentException>(() => s.PerturbedResidual(v, 1e-3, true, s.Residual));
        // то же поле напрямую
        s.ImportState(w0.Zip(v, (a, b) => a + 1e-3 * b).ToArray());
        s.ComputeResidual(true, freezeLimiter: true);
        double scale = s.Residual.Max(Math.Abs);
        for (int i = 0; i < n; i++) Assert.True(Math.Abs(y[i] - s.Residual[i]) <= 1e-9 * scale, $"элемент {i}: {y[i]} ≠ {s.Residual[i]}");
    }

    /// <summary>
    /// Отклонение шагов: при заведомо слишком быстром росте CFL шаги с резким ростом невязки отклоняются,
    /// решение остаётся конечным и сходится.
    /// </summary>
    [Fact]
    public void StepRejection_KeepsAggressiveCflRunStable()
    {
        var p = CoarseCase("rans-sa");
        p.Setup.Controls.Cfl = 50; p.Setup.Controls.CflRamp = 3; p.Setup.Controls.CflMax = 1e7;
        p.Setup.Controls.FirstOrderIterations = 5;
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        s.Run(150);
        var r = s.ResidualHistory[^1];
        output.WriteLine($"отклонено шагов {s.RejectedSteps}, итераций {s.Iteration}, невязки {string.Join(" ", r.Select(x => x.ToString("E1")))}, Cd = {s.Forces().Cd:F5}");
        Assert.True(s.RejectedSteps > 0);
        Assert.All(s.W, x => Assert.True(double.IsFinite(x)));
        Assert.True(r.Take(4).Max() < 1e-2); // уравнения течения
        Assert.InRange(s.Forces().Cd, 0.005, 0.05); // сетка 60×24 — трение завышено
    }
}
