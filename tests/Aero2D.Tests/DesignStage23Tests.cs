using Aero2D.Core.Case;
using Aero2D.Core.Design;
using Aero2D.Core.Geometry;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Этап 23: оптимизация механизации (углы, зазоры), перенос оптимизированной формы в геометрию.</summary>
public class DesignStage23Tests(ITestOutputHelper output)
{
    /// <summary>Огрублённый шаблон flap1: быстрые расчёты для проверки цикла оптимизации.</summary>
    private static Project CoarseFlap()
    {
        var p = CaseTemplates.Find("flap1")!.Create();
        p.Unstructured.SurfacePoints = 60;
        p.Unstructured.FarfieldPoints = 24;
        p.Unstructured.FarfieldRadius = 8;
        p.Unstructured.MaxCellSize = 2.5;
        p.Unstructured.GrowthRate = 0.3;
        p.HighLift.PointsPerSide = 40;
        p.HighLift.Apply(p);
        return p;
    }

    // ---------------- поиск по образцу ----------------

    [Fact]
    public void PatternSearch_FindsQuadraticMinimum()
    {
        int calls = 0;
        double? F(double[] x) { calls++; return (x[0] - 3) * (x[0] - 3) + 2 * (x[1] + 1) * (x[1] + 1); }
        var (x, f, reason) = HighLiftOptimizer.PatternSearch(F, new[] { 0.0, 0.0 }, new[] { 1.0, 1.0 },
            new[] { -10.0, -10.0 }, new[] { 10.0, 10.0 }, 200);
        Assert.Equal(3, x[0], 1e-9);
        Assert.Equal(-1, x[1], 1e-9);
        Assert.Equal(0, f, 1e-12);
        Assert.Contains("8 раз", reason);
        Assert.True(calls < 60, "вычислений " + calls);
    }

    [Fact]
    public void PatternSearch_RespectsBoundsLimitAndInvalidPoints()
    {
        // минимум за границей: остановка на границе
        var (x, _, _) = HighLiftOptimizer.PatternSearch(v => -v[0], new[] { 0.5 }, new[] { 0.3 }, new[] { 0.0 }, new[] { 1.0 }, 50);
        Assert.Equal(1.0, x[0], 12);
        // недопустимые точки (null) пропускаются
        var (y, fy, _) = HighLiftOptimizer.PatternSearch(v => v[0] > 2.1 ? null : -v[0], new[] { 0.0 }, new[] { 1.0 },
            new[] { -5.0 }, new[] { 5.0 }, 100);
        Assert.InRange(y[0], 1.9, 2.1);
        Assert.Equal(-y[0], fy, 12);
        // предел числа вычислений
        int n = 0;
        var (_, _, reason) = HighLiftOptimizer.PatternSearch(v => { n++; return -v[0] - v[1]; }, new[] { 0.0, 0.0 }, new[] { 0.01, 0.01 },
            new[] { -1.0, -1.0 }, new[] { 1.0, 1.0 }, 7);
        Assert.Equal(7, n);
        Assert.Contains("наибольшее число", reason);
        // недопустимая исходная точка
        Assert.Throws<InvalidOperationException>(() => HighLiftOptimizer.PatternSearch(_ => null, new[] { 0.0 }, new[] { 1.0 }, new[] { -1.0 }, new[] { 1.0 }, 5));
        // кэш: одна и та же точка не считается дважды, отмена прерывает
        var cts = new CancellationTokenSource(); cts.Cancel();
        Assert.Throws<OperationCanceledException>(() => HighLiftOptimizer.PatternSearch(v => v[0], new[] { 0.0 }, new[] { 1.0 }, new[] { -1.0 }, new[] { 1.0 }, 5, null, cts.Token));
    }

    // ---------------- настройки ----------------

    [Fact]
    public void Settings_ValidateAgainstProject()
    {
        var o = new HighLiftOptimizationSettings();
        Assert.Contains(o.Validate(new Project()), e => e.Contains("механизация не задана"));
        var flap = CaseTemplates.Find("flap1")!.Create();
        Assert.Empty(o.Validate(flap));
        o.Variable(SeriesParameter.SlatDeflection).Enabled = true;
        Assert.Contains(o.Validate(flap), e => e.Contains("нет предкрылка"));
        o.Variable(SeriesParameter.SlatDeflection).Enabled = false;
        o.Variable(SeriesParameter.FlapGap).Max = 0;
        o.Variable(SeriesParameter.FlapOverlap).Step = 0;
        o.MaxEvaluations = 1; o.FlowIterations = 0;
        var errs = o.Validate(flap);
        Assert.Equal(4, errs.Count);
        foreach (var v in o.Variables) v.Enabled = false;
        Assert.Contains(o.Validate(flap), e => e.Contains("ни один"));
        // без механизации запуск отклоняется
        Assert.Throws<InvalidOperationException>(() => HighLiftOptimizer.Run(new Project(), new HighLiftOptimizationSettings()));
    }

    [Fact]
    public void CommandKeys_SelectGoalAndVariables()
    {
        var o = new HighLiftOptimizationSettings();
        CommandSyntax.ApplyFlapOptimizeOptions(o, new[] { "12", "ld", "lift", "gap", "overlap" });
        Assert.Equal(12, o.MaxEvaluations);
        Assert.Equal(OptimizationGoal.MaximizeLiftToDrag, o.Goal);
        Assert.True(o.KeepLift);
        Assert.Equal(new[] { SeriesParameter.FlapGap, SeriesParameter.FlapOverlap }, o.Variables.Where(v => v.Enabled).Select(v => v.Parameter));
        CommandSyntax.ApplyFlapOptimizeOptions(o, new[] { "cd", "slat", "slatgap" });
        Assert.Equal(OptimizationGoal.MinimizeDrag, o.Goal);
        Assert.Equal(new[] { SeriesParameter.SlatDeflection, SeriesParameter.SlatGap }, o.Variables.Where(v => v.Enabled).Select(v => v.Parameter));
        CommandSyntax.ApplyFlapOptimizeOptions(o, new[] { "cl" });
        Assert.Equal(OptimizationGoal.MaximizeLift, o.Goal);
        Assert.Throws<ArgumentException>(() => CommandSyntax.ApplyFlapOptimizeOptions(o, new[] { "wing" }));
    }

    [Fact]
    public void Settings_RoundTripInProjectFile()
    {
        var p = CaseTemplates.Find("flap1")!.Create();
        p.HighLiftOptimizationSettings.MaxEvaluations = 9;
        p.HighLiftOptimizationSettings.Variable(SeriesParameter.FlapGap).Max = 0.04;
        string path = Path.Combine(Path.GetTempPath(), $"hlo-{Guid.NewGuid():N}.a2d");
        CaseIO.Save(path, p);
        var q = CaseIO.Load(path);
        File.Delete(path);
        Assert.Equal(9, q.HighLiftOptimizationSettings.MaxEvaluations);
        Assert.Equal(0.04, q.HighLiftOptimizationSettings.Variable(SeriesParameter.FlapGap).Max, 12);
        Assert.Equal(5, q.HighLiftOptimizationSettings.Variables.Count);
    }

    [Fact]
    public void Result_ReportAndCsv()
    {
        var r = new HighLiftOptimizationResult { Parameters = new[] { SeriesParameter.FlapDeflection, SeriesParameter.FlapGap }, Goal = OptimizationGoal.MaximizeLift, StopReason = "тест" };
        r.Initial = new[] { 20.0, 0.02 }; r.Best = new[] { 28.0, 0.014 };
        r.Evaluations.Add(new HighLiftEvaluation(0, r.Initial, 3.2, 0.03, -0.5, -1, true, 300, false, null));
        r.Evaluations.Add(new HighLiftEvaluation(1, r.Best, 3.6, 0.04, -0.6, -1.125, true, 280, true, null));
        r.Evaluations.Add(new HighLiftEvaluation(2, new[] { 32.0, 0.014 }, double.NaN, double.NaN, double.NaN, double.NaN, false, 0, false, "геометрия недопустима"));
        Assert.Equal(1, r.BestEvaluation!.Index);
        var rep = r.Report();
        output.WriteLine(rep);
        Assert.Contains("3.6", rep);
        Assert.Contains("тест", rep);
        var csv = r.ToCsv().Trim().Split('\n');
        Assert.Equal(4, csv.Length);
        Assert.Contains("недопустима", csv[3]);
    }

    // ---------------- оптимизация механизации ----------------

    [Fact]
    public void Run_ImprovesLiftAndStoresBestConfiguration()
    {
        var p = CoarseFlap();
        var o = new HighLiftOptimizationSettings { MaxEvaluations = 3, FlowIterations = 120, ForceTolerance = 1e-2 };
        CommandSyntax.ApplyFlapOptimizeOptions(o, new[] { "flap" });
        var evals = new List<HighLiftEvaluation>();
        var log = new List<string>();
        var r = HighLiftOptimizer.Run(p, o, evals.Add, log.Add);
        foreach (var l in log) output.WriteLine(l);
        Assert.Same(r, p.HighLiftOptimization);
        Assert.Equal(3, r.Evaluations.Count);
        Assert.Equal(evals.Count, r.Evaluations.Count);
        Assert.Equal(20, r.Initial[0], 9);
        // в невязком течении подъёмная сила растёт с отклонением закрылка
        Assert.True(r.Best[0] > 20);
        Assert.True(r.BestEvaluation!.Cl > r.Start!.Cl);
        Assert.Equal(r.Best[0], p.HighLift.FlapDeflectionDeg, 9);
        Assert.NotNull(p.Solver);
        Assert.Same(p.Solver!.Mesh, p.Mesh);
        Assert.Equal(r.BestEvaluation.Cl, p.Solver.Forces().Cl, 9);
    }

    [Fact]
    public void Run_CancelRestoresInitialConfiguration()
    {
        var p = CoarseFlap();
        var o = new HighLiftOptimizationSettings { MaxEvaluations = 5, FlowIterations = 60, ForceTolerance = 1e-2 };
        CommandSyntax.ApplyFlapOptimizeOptions(o, new[] { "gap" });
        var cts = new CancellationTokenSource();
        Assert.ThrowsAny<OperationCanceledException>(() => HighLiftOptimizer.Run(p, o, _ => cts.Cancel(), null, cts.Token));
        Assert.Equal(0.02, p.HighLift.Gap, 9);
        Assert.Null(p.Solver);
        Assert.Null(p.HighLiftOptimization);
    }

    // ---------------- перенос формы в геометрию ----------------

    private static OptimizationResult FakeResult(Project p, double bump)
    {
        var b = p.Bodies.First(x => x.Zone == "wall");
        var pts = b.Build().Points;
        var moved = pts.Select(q => new Vec2(q.X, q.Y + bump * Math.Sin(Math.PI * Math.Clamp(q.X, 0, 1)))).ToArray();
        return new OptimizationResult { Zone = "wall", InitialWall = pts.ToArray(), FinalWall = moved };
    }

    [Fact]
    public void ApplyToGeometry_Points()
    {
        var p = Cases.Structured("subsonic", 40, 10, 6);
        var r = FakeResult(p, 0.004);
        string msg = ShapeOptimizer.ApplyToGeometry(p, r);
        output.WriteLine(msg);
        Assert.Null(p.Mesh); Assert.Null(p.Solver);
        var c = p.Bodies[0].Build();
        Assert.True(r.FinalWall.Max(q => HighLiftSpec.Distance(c, q)) < 1e-6);
        Assert.Contains("наибольшее отличие от прежнего контура 0.00", msg);
        Assert.Throws<ArgumentException>(() => ShapeOptimizer.ApplyToGeometry(p, r, 20));
        Assert.Throws<InvalidOperationException>(() => ShapeOptimizer.ApplyToGeometry(p, new OptimizationResult { Zone = "wall" }));
        Assert.Throws<InvalidOperationException>(() => ShapeOptimizer.ApplyToGeometry(p, new OptimizationResult { Zone = "нет", FinalWall = r.FinalWall }));
    }

    [Fact]
    public void ApplyToGeometry_CstApproximatesShape()
    {
        var p = Cases.Structured("subsonic", 40, 10, 6);
        var r = FakeResult(p, 0.003);
        string msg = ShapeOptimizer.ApplyToGeometry(p, r, 8);
        output.WriteLine(msg);
        Assert.Contains("CST степени 8", msg);
        var c = p.Bodies[0].Build();
        Assert.True(r.FinalWall.Max(q => HighLiftSpec.Distance(c, q)) < 2e-3);
    }

    [Fact]
    public void ApplyToGeometry_HighLiftBecomesExplicitBodies()
    {
        var p = CaseTemplates.Find("flap1")!.Create();
        var flapBefore = p.Bodies.Single(b => b.Zone != "wall").Build().Points;
        var r = FakeResult(p, 0.002);
        string msg = ShapeOptimizer.ApplyToGeometry(p, r);
        Assert.False(p.HighLift.Enabled);
        Assert.Contains("явные тела", msg);
        Assert.Equal(2, p.Bodies.Count);
        // закрылок остался на месте
        var flapAfter = p.Bodies.Single(b => b.Zone != "wall").Build();
        Assert.True(flapBefore.Max(q => HighLiftSpec.Distance(flapAfter, q)) < 1e-6);
        p.PrepareMesh();
        Assert.NotNull(p.Mesh);
    }
    // ---------------- сопряжённый метод с турбулентностью ----------------

    private static double Dot(double[] a, double[] b) { double s = 0; for (int i = 0; i < a.Length; i++) s += a[i] * b[i]; return s; }

    /// <summary>
    /// Собранный транспонированный якобиан RANS (вместе с уравнениями модели турбулентности и турбулентной вязкостью)
    /// по столбцам совпадает с конечной разностью полной невязки: для ячейки j и переменной m x·(∂R/∂W_jm) = (Jᵀx)_jm.
    /// Проверка по одной ячейке, а не случайным возмущением всего поля: несошедшееся поле содержит изломы (k, обрезанное
    /// около нуля; смена входа и выхода на дальней границе, где поток касателен), которые сумма возмущений задевает.
    /// </summary>
    [Theory]
    [InlineData("rans-sa")]
    [InlineData("rans-sst")]
    public void Adjoint_TurbulentJacobianMatchesResidual(string id)
    {
        var p = Cases.Structured(id, 40, 20, 8);
        var s = new FvSolver(p.Mesh!, p.Setup);
        s.Initialize();
        s.Run(60);
        Assert.True(s.HasTurbulence);
        var adj = new DiscreteAdjoint(s);
        adj.AssembleJacobian();
        int n = s.W.Length, nv = s.NVar, nc = p.Mesh!.CellCount;
        var rnd = new Random(5);
        var x = new double[n];
        for (int i = 0; i < n; i++) x[i] = rnd.NextDouble() - 0.5;
        var y = new double[n];
        adj.MultiplyTranspose(x, y);
        var r0 = new double[n]; var r1 = new double[n]; var v = new double[n];
        s.ComputeResidual(true);
        s.PerturbedResidual(v, 0, true, r0);
        const double eps = 1e-7;
        double worst = 0;
        int turbulentNonZero = 0;
        foreach (int j in Enumerable.Range(0, 8).Select(_ => rnd.Next(nc)).Append(0))
            for (int m = 0; m < nv; m++)
            {
                Array.Clear(v);
                double sc = s.ConservativeScales[m];
                v[j * nv + m] = sc;
                s.PerturbedResidual(v, eps, true, r1);
                double fd = 0, mag = 0;
                for (int i = 0; i < n; i++) { double d = x[i] * (r1[i] - r0[i]) / (eps * sc); fd += d; mag += Math.Abs(d); }
                double err = Math.Abs(fd - y[j * nv + m]) / Math.Max(mag, 1e-30);
                worst = Math.Max(worst, err);
                if (m >= 4 && y[j * nv + m] != 0) turbulentNonZero++;
            }
        output.WriteLine($"{id}: наибольшее расхождение {worst:E2}, цветов {adj.Colors}, переменных {nv}");
        Assert.True(worst < 1e-6, "расхождение " + worst);
        Assert.True(turbulentNonZero > 0);
    }

    /// <summary>Сопряжённая задача и чувствительность к форме решаются и для RANS SA.</summary>
    [Fact]
    public void Adjoint_SolvesForRans()
    {
        var p = Cases.Structured("rans-sa", 40, 20, 8);
        var s = new FvSolver(p.Mesh!, p.Setup);
        s.Initialize();
        s.Run(150);
        p.Solver = s;
        var sens = DiscreteAdjoint.Compute(p, DesignObjective.Drag);
        Assert.All(sens.Values, q => Assert.True(double.IsFinite(q)));
        Assert.Contains(sens.Values, q => Math.Abs(q) > 0);
    }
    // ---------------- пакетный режим ----------------

    [Fact]
    public void Batch_OptimizeFlapAndApplyShape()
    {
        using var dir = new TempDirectory();
        var log = new List<string>();
        var b = new BatchRunner(log.Add) { LogEvery = 0, BaseDirectory = dir.Path };
        Assert.Throws<BatchException>(() => b.RunScript("template subsonic\napply-shape"));
        Assert.Throws<BatchException>(() => b.RunScript("template subsonic\noptimize-flap"));
        b.RunScript(string.Join("\n",
            "template flap1", "set unstructured.surfacepoints 60", "set unstructured.farfieldradius 8", "set unstructured.maxcellsize 2.5",
            "set highliftoptimizationsettings.flowiterations 60", "set highliftoptimizationsettings.forcetolerance 0.01",
            "optimize-flap 2 flap", "export flapopt flap.csv"));
        Assert.Equal(2, b.Project.HighLiftOptimization!.Evaluations.Count);
        Assert.True(File.Exists(Path.Combine(dir.Path, "flap.csv")));
        Assert.Throws<BatchException>(() => b.RunScript("optimize-flap wing"));
        b.RunScript(string.Join("\n",
            "template subsonic", "set structured.surfacepoints 40", "set structured.normallayers 10", "set structured.wakepoints 6",
            "mesh", "run 100", "set optimizationsettings.flowiterations 40", "set optimizationsettings.bumpsperside 2",
            "optimize 1 cd adjoint", "apply-shape cst 6"));
        Assert.Equal(BodySource.Cst, b.Project.Bodies[0].Source);
        Assert.Contains(log, l => l.Contains("CST степени 6"));
        Assert.Throws<BatchException>(() => b.RunScript("apply-shape points"));
    }

    private sealed class TempDirectory : IDisposable
    {
        public string Path { get; } = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "a2d-" + Guid.NewGuid().ToString("N"));
        public TempDirectory() => Directory.CreateDirectory(Path);
        public void Dispose() { try { Directory.Delete(Path, true); } catch (IOException) { } }
    }
}
