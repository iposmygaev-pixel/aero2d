using Aero2D.Core.Case;
using Aero2D.Core.Design;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

/// <summary>Этап 17: серии расчётов, сопряжённая чувствительность, оптимизация формы, пакетный режим.</summary>
public class DesignStage17Tests
{
    /// <summary>Огрублённый дозвуковой профиль с решением (невязкое, второй порядок).</summary>
    private static Project Solved(int iterations = 150, string id = "subsonic")
    {
        var p = Cases.Structured(id, 48, 14, 6);
        var s = new FvSolver(p.Mesh!, p.Setup);
        s.Initialize();
        s.Run(iterations);
        p.Solver = s;
        return p;
    }

    private static double Dot(double[] a, double[] b) { double s = 0; for (int i = 0; i < a.Length; i++) s += a[i] * b[i]; return s; }

    // ---------------- сетка ----------------

    [Fact]
    public void WithNodes_SharesTopologyAndRecomputesGeometry()
    {
        var p = Cases.Structured("subsonic", 40, 10, 6);
        var m = p.Mesh!;
        var moved = m.Nodes.Select(v => new Vec2(2 * v.X, 2 * v.Y)).ToArray();
        var m2 = m.WithNodes(moved);
        Assert.Equal(m.CellCount, m2.CellCount);
        Assert.Equal(m.Zones.Select(z => z.Name), m2.Zones.Select(z => z.Name));
        double a1 = Enumerable.Range(0, m.CellCount).Sum(c => m.CellArea[c]);
        double a2 = Enumerable.Range(0, m2.CellCount).Sum(c => m2.CellArea[c]);
        Assert.Equal(4 * a1, a2, 1e-6 * a2);
        // исходная сетка не изменилась
        Assert.Equal(a1, Enumerable.Range(0, m.CellCount).Sum(c => m.CellArea[c]), 1e-9 * a1);
        Assert.Throws<ArgumentException>(() => m.WithNodes(moved.Take(3).ToArray()));
        m.UpdateGeometry();
    }

    // ---------------- граф и раскраска ----------------

    [Fact]
    public void Coloring_SeparatesDependencyBalls()
    {
        var p = Cases.Structured("subsonic", 40, 10, 6);
        var g = DiscreteAdjoint.NodeGraph(p.Mesh!);
        Assert.All(g, (nb, i) => Assert.DoesNotContain(i, nb));
        var balls = DiscreteAdjoint.Balls(g, 2);
        var (color, count) = DiscreteAdjoint.Coloring(g, 4);
        Assert.True(count > 1 && count < 80, "цветов " + count);
        // ячейки одного цвета: их зоны влияния (шары радиуса 2) не пересекаются
        var owner = new Dictionary<(int, int), int>();
        for (int c = 0; c < g.Length; c++)
            foreach (int j in balls[c])
            {
                Assert.False(owner.TryGetValue((color[c], j), out int other), $"ячейки {c} и {other} одного цвета влияют на {j}");
                owner[(color[c], j)] = c;
            }
    }

    // ---------------- сопряжённая задача ----------------

    [Fact]
    public void Jacobian_TransposeMatchesDirectionalDerivative()
    {
        var p = Solved();
        var s = p.Solver!;
        var adj = new DiscreteAdjoint(s);
        adj.AssembleJacobian();
        Assert.True(adj.ResidualEvaluations == adj.Colors * s.NVar + 1);
        int n = s.W.Length;
        var rnd = new Random(3);
        var v = new double[n]; var x = new double[n];
        for (int i = 0; i < n; i++) { v[i] = s.ConservativeScales[i % s.NVar] * (rnd.NextDouble() - 0.5); x[i] = rnd.NextDouble() - 0.5; }
        // x·(J v) по разности невязок, v·(Jᵀ x) по собранной матрице
        var r0 = new double[n]; var r1 = new double[n];
        s.ComputeResidual(true);
        s.PerturbedResidual(v, 0, true, r0);
        const double eps = 1e-7;
        s.PerturbedResidual(v, eps, true, r1);
        double jv = 0; for (int i = 0; i < n; i++) jv += x[i] * (r1[i] - r0[i]) / eps;
        var y = new double[n];
        adj.MultiplyTranspose(x, y);
        double jtx = Dot(v, y);
        Assert.Equal(jv, jtx, 2e-3 * Math.Abs(jv));
    }

    [Fact]
    public void Adjoint_SolvesTransposedSystem()
    {
        var p = Solved();
        var adj = new DiscreteAdjoint(p.Solver!);
        var g = adj.ObjectiveGradient(DesignObjective.Lift);
        Assert.Contains(g, v => v != 0);
        var psi = adj.Solve(g, 1e-9);
        var y = new double[psi.Length];
        adj.MultiplyTranspose(psi, y);
        double res = Math.Sqrt(y.Select((v, i) => (v + g[i]) * (v + g[i])).Sum()) / Math.Sqrt(Dot(g, g));
        Assert.True(res < 1e-6, "невязка " + res);
        Assert.True(adj.LastLinearIterations > 0);
        Assert.True(double.IsFinite(adj.LastLinearResidual));
        Assert.Equal(new double[g.Length], adj.Solve(new double[g.Length]));
        Assert.Equal(adj.Objective(DesignObjective.Lift), p.Solver!.Forces().Cl, 12);
    }

    [Fact]
    public void ObjectiveValues()
    {
        var f = new ForceCoefficients(0.5, 0.01, -0.1, 0.01, 0, 0, 0);
        Assert.Equal(0.5, DiscreteAdjoint.Value(DesignObjective.Lift, f));
        Assert.Equal(0.01, DiscreteAdjoint.Value(DesignObjective.Drag, f));
        Assert.Equal(-0.1, DiscreteAdjoint.Value(DesignObjective.Moment, f));
        Assert.Equal(50, DiscreteAdjoint.Value(DesignObjective.LiftToDrag, f), 9);
        Assert.Equal(0.01, ShapeOptimizer.Goal(OptimizationGoal.MinimizeDrag, f));
        Assert.Equal(-50, ShapeOptimizer.Goal(OptimizationGoal.MaximizeLiftToDrag, f), 9);
        Assert.Equal(-0.5, ShapeOptimizer.Goal(OptimizationGoal.MaximizeLift, f));
    }

    [Fact]
    public void Adjoint_RejectsUnsteady()
    {
        var p = Cases.Structured("subsonic", 40, 10, 6);
        p.Setup.Unsteady.Enabled = true;
        var s = new FvSolver(p.Mesh!, p.Setup);
        Assert.Throws<InvalidOperationException>(() => new DiscreteAdjoint(s));
        Assert.Throws<InvalidOperationException>(() => DiscreteAdjoint.Compute(new Project(), DesignObjective.Drag));
    }

    [Fact]
    public void SurfaceSensitivity_ComputeAndCsv()
    {
        var p = Solved();
        var logs = new List<string>();
        int progress = 0;
        var sens = DiscreteAdjoint.Compute(p, DesignObjective.Drag, null, logs.Add, (_, _) => progress++);
        Assert.Same(sens, p.Sensitivity);
        Assert.Equal("wall", sens.Zone);
        Assert.Equal(sens.Points.Length, sens.Values.Length);
        Assert.All(sens.Values, v => Assert.True(double.IsFinite(v)));
        Assert.Contains(sens.Values, v => Math.Abs(v) > 1e-6);
        Assert.Contains(sens.Upper, u => u); Assert.Contains(sens.Upper, u => !u);
        Assert.All(sens.ChordPosition, x => Assert.InRange(x, -1e-9, 1 + 1e-9));
        Assert.True(progress > 0);
        Assert.NotEmpty(logs);
        var csv = sens.ToCsv();
        Assert.StartsWith("x;y;nx;ny;x_c;side;dI_dn", csv);
        Assert.Equal(sens.Points.Length + 1, csv.Trim().Split('\n').Length);
        // симметричный профиль под углом: чувствительность сопротивления различна на сторонах
        Assert.ThrowsAny<Exception>(() => DiscreteAdjoint.Compute(p, DesignObjective.Drag, "нет-такой-зоны"));
    }

    [Fact]
    [Trait("Category", "Heavy")]
    public void ShapeGradient_MatchesFiniteDifferenceOfFlow()
    {
        // производная Cl по амплитуде одного горба: сопряжённый метод против двух пересчётов течения
        var p = Cases.Structured("subsonic", 64, 20, 8);
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize(); s.Run(2000);
        var shape = new ShapeParameterization(p.Mesh!, "wall", 3);
        var adj = new DiscreteAdjoint(s);
        var psi = adj.Adjoint(DesignObjective.Lift);
        var grad = adj.ShapeGradient(DesignObjective.Lift, psi, shape.Count, (k, h) =>
        {
            var a = new double[shape.Count]; a[k] = h; return shape.Nodes(a);
        }, 1e-5);
        int kk = 1;
        double Cl(double h)
        {
            var a = new double[shape.Count]; a[kk] = h;
            var fs = new FvSolver(shape.MeshAt(a), p.Setup);
            fs.ImportState(s.ExportState()); fs.Run(2000);
            return fs.Forces().Cl;
        }
        double fd = (Cl(1e-3) - Cl(-1e-3)) / 2e-3;
        Assert.Equal(fd, grad[kk], 0.05 * Math.Abs(fd));
    }

    // ---------------- параметризация ----------------

    [Fact]
    public void Parameterization_BumpsAndDeformation()
    {
        var p = Cases.Structured("subsonic", 48, 12, 6);
        var shape = new ShapeParameterization(p.Mesh!, "wall", 4);
        Assert.Equal(8, shape.Count);
        Assert.Equal(1, shape.Chord, 0.02);
        for (int k = 0; k < 4; k++)
        {
            Assert.Equal(0, shape.Bump(k, 0), 12);
            Assert.Equal(0, shape.Bump(k, 1), 12);
            double max = Enumerable.Range(1, 199).Max(i => shape.Bump(k, i / 200.0));
            Assert.Equal(1, max, 0.02);
        }
        var zero = new double[shape.Count];
        Assert.All(shape.WallDisplacement(zero), d => Assert.Equal(0, d.Length, 15));
        var n0 = shape.Nodes(zero);
        for (int i = 0; i < n0.Length; i++) Assert.Equal(0, (n0[i] - p.Mesh!.Nodes[i]).Length, 12);
        double t0 = shape.MaxThickness(zero);
        Assert.Equal(0.12, t0, 0.01);
        // горб вверх на верхней стороне и вниз на нижней — профиль толще
        var a = new double[shape.Count]; a[1] = 0.01; a[5] = 0.01;
        Assert.True(shape.MaxThickness(a) > t0 + 0.01);
        var nodes = shape.Nodes(a);
        // внешняя граница неподвижна
        var mesh = p.Mesh!;
        for (int f = mesh.InternalFaceCount; f < mesh.FaceCount; f++)
        {
            if (mesh.Zones[mesh.FaceZoneId[f]].Name == "wall") continue;
            Assert.Equal(0, (nodes[mesh.FaceN0[f]] - mesh.Nodes[mesh.FaceN0[f]]).Length, 12);
            Assert.Equal(0, (nodes[mesh.FaceN1[f]] - mesh.Nodes[mesh.FaceN1[f]]).Length, 12);
        }
        var m = shape.MeshAt(a);
        Assert.All(Enumerable.Range(0, m.CellCount), c => Assert.True(m.CellArea[c] > 0));
        // обход контура: все узлы стенки по одному разу, начиная у передней кромки
        var order = shape.ContourOrder();
        Assert.Equal(shape.WallNodes.Length, order.Distinct().Count());
        Assert.True(shape.ChordPosition[order[0]] < 0.05);
        Assert.Equal(order.Length, shape.WallPoints(a).Length);
        Assert.ThrowsAny<Exception>(() => new ShapeParameterization(p.Mesh!, "нет-зоны"));
    }

    // ---------------- шаг доверительной области ----------------

    [Fact]
    public void TrustStep_UnconstrainedAndConstrained()
    {
        var g = new[] { 2.0, -1.0 };
        var d = ShapeOptimizer.TrustStep(g, Array.Empty<(double[], double)>(), 0.1);
        Assert.Equal(-0.1, d[0], 12); Assert.Equal(0.05, d[1], 12);
        // ограничение d0 ≥ 0: компонента прижата к границе, вторая — свободна
        d = ShapeOptimizer.TrustStep(g, new[] { (new[] { 1.0, 0.0 }, 0.0) }, 0.1);
        Assert.Equal(0, d[0], 12); Assert.True(d[1] > 0);
        // неактивное ограничение не меняет шаг
        d = ShapeOptimizer.TrustStep(g, new[] { (new[] { -1.0, 0.0 }, -1.0) }, 0.1);
        Assert.Equal(-0.1, d[0], 12);
        // несовместные ограничения: шаг восстановления в сторону допустимой области, не длиннее r
        d = ShapeOptimizer.TrustStep(g, new[] { (new[] { 1.0, 0.0 }, 1.0), (new[] { -1.0, 0.0 }, 1.0) }, 0.1);
        Assert.True(d.Max(Math.Abs) <= 0.1 + 1e-12);
        Assert.Equal(new double[2], ShapeOptimizer.TrustStep(new double[2], Array.Empty<(double[], double)>(), 0.1));
    }

    [Fact]
    public void OptimizationSettings_ValidateAndResultText()
    {
        Assert.Empty(new OptimizationSettings().Validate());
        var bad = new OptimizationSettings { BumpsPerSide = 0, DesignIterations = 0, FlowIterations = 0, TrustRadius = 0, MaxAmplitude = -1 };
        Assert.True(bad.Validate().Count >= 4);
        var r = new OptimizationResult { Zone = "wall" };
        r.History.Add(new DesignStep(0, 0.3, 0.02, -0.05, 0.12, 0.02, new double[2], true, 0.003, 100, "исходная форма"));
        r.History.Add(new DesignStep(1, 0.3, 0.015, -0.05, 0.12, 0.015, new double[2], true, 0.003, 100, ""));
        r.History.Add(new DesignStep(2, 0.3, 0.016, -0.05, 0.12, 0.016, new double[2], false, 0.0015, 100, ""));
        var rep = r.Report();
        Assert.Contains("0.015", rep);
        var csv = r.ToCsv();
        Assert.Equal(4, csv.Trim().Split('\n').Length);
    }

    [Fact]
    public void Optimizer_OneStepRunsAndUpdatesProject()
    {
        var p = Solved(200, "transonic");
        var o = new OptimizationSettings { DesignIterations = 1, FlowIterations = 80, BumpsPerSide = 3 };
        var steps = new List<DesignStep>();
        var r = ShapeOptimizer.Run(p, o, steps.Add);
        Assert.Same(r, p.Optimization);
        Assert.True(steps.Count >= 2);
        Assert.Equal(6, r.Variables.Length);
        Assert.NotNull(p.Solver);
        Assert.Same(r.Mesh, p.Mesh);
        Assert.Equal(r.InitialWall.Length, r.FinalWall.Length);
        Assert.True(r.History[^1].Objective <= r.History[0].Objective * 1.05);
        Assert.Contains("Cd", r.Report());
        // без решения — ошибка
        Assert.Throws<InvalidOperationException>(() => ShapeOptimizer.Run(new Project(), o));
        Assert.ThrowsAny<Exception>(() => ShapeOptimizer.Run(p, new OptimizationSettings { DesignIterations = 0 }));
    }

    [Fact]
    public void Optimizer_FiniteDifferenceGradient()
    {
        var p = Solved(200);
        var o = new OptimizationSettings { DesignIterations = 1, FlowIterations = 40, BumpsPerSide = 2, Gradient = GradientMethod.FiniteDifferences, Goal = OptimizationGoal.MaximizeLiftToDrag, KeepLift = false };
        var r = ShapeOptimizer.Run(p, o);
        Assert.Equal(4, r.Variables.Length);
        Assert.True(r.History.Count >= 2);
    }

    [Fact]
    [Trait("Category", "Heavy")]
    public void Optimizer_ReducesTransonicDrag()
    {
        var p = Cases.Structured("transonic", 96, 24, 12);
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize(); s.Run(1500); p.Solver = s;
        var f0 = s.Forces();
        var r = ShapeOptimizer.Run(p, new OptimizationSettings { DesignIterations = 10, FlowIterations = 400 });
        var last = r.History.Last(h => h.Accepted);
        Assert.True(last.Cd < 0.7 * f0.Cd, $"Cd {f0.Cd} → {last.Cd}");
        Assert.True(last.Cl > f0.Cl - 0.01);
        Assert.True(last.Thickness > 0.12 - 0.002);
    }

    // ---------------- серии ----------------

    [Fact]
    public void SeriesSettings_PointsAndValidation()
    {
        var ss = new SeriesSettings { Start = 0.3, End = 0.5, Step = 0.1 };
        Assert.Equal(new[] { 0.3, 0.4, 0.5 }, ss.Points());
        ss.Start = 0.5; ss.End = 0.3;
        Assert.Equal(new[] { 0.5, 0.4, 0.3 }, ss.Points());
        ss.Values = "0.2; 0,25 0.3";
        Assert.Equal(new[] { 0.2, 0.25, 0.3 }, ss.Points());
        var p = CaseTemplates.Find("subsonic")!.Create();
        Assert.Empty(ss.Validate(p));
        ss.Values = "abc";
        Assert.NotEmpty(ss.Validate(p));
        ss.Values = "0 0.3";
        Assert.NotEmpty(ss.Validate(p)); // M = 0 недопустимо
        ss.Values = "1e6"; ss.Parameter = SeriesParameter.Reynolds;
        Assert.NotEmpty(ss.Validate(p)); // невязкое течение
        ss.Parameter = SeriesParameter.FlapDeflection; ss.Values = "10";
        Assert.NotEmpty(ss.Validate(p)); // нет закрылка
        ss.IterationsPerPoint = 0; ss.Parameter = SeriesParameter.AngleOfAttack;
        Assert.NotEmpty(ss.Validate(p));
    }

    [Fact]
    public void Series_ApplyAndCurrent()
    {
        var p = CaseTemplates.Find("rans-sa")!.Create();
        p.UpdateReference();
        foreach (SeriesParameter par in Enum.GetValues<SeriesParameter>()) Assert.False(string.IsNullOrEmpty(ParameterSeries.Title(par)));
        ParameterSeries.Apply(p, SeriesParameter.Mach, 0.3);
        Assert.Equal(0.3, ParameterSeries.Current(p, SeriesParameter.Mach), 9);
        ParameterSeries.Apply(p, SeriesParameter.AngleOfAttack, 3);
        Assert.Equal(3, ParameterSeries.Current(p, SeriesParameter.AngleOfAttack), 9);
        double re = ParameterSeries.Reynolds(p);
        Assert.True(re > 1e5);
        ParameterSeries.Apply(p, SeriesParameter.Reynolds, 2 * re);
        Assert.Equal(2 * re, ParameterSeries.Reynolds(p), 1e-6 * re);
        Assert.Equal(0.3, ParameterSeries.Current(p, SeriesParameter.Mach), 9); // Мах не изменился
        Assert.False(ParameterSeries.IsGeometric(SeriesParameter.Reynolds));
        Assert.True(ParameterSeries.IsGeometric(SeriesParameter.FlapGap));
        // механизация: значение попадает в параметры закрылка
        var f = CaseTemplates.Find("flap1")!.Create();
        ParameterSeries.Apply(f, SeriesParameter.FlapDeflection, 25);
        Assert.Equal(25, ParameterSeries.Current(f, SeriesParameter.FlapDeflection), 9);
        ParameterSeries.Apply(f, SeriesParameter.FlapGap, 0.015);
        Assert.Equal(0.015, ParameterSeries.Current(f, SeriesParameter.FlapGap), 9);
        ParameterSeries.Apply(f, SeriesParameter.FlapOverlap, 0.01);
        Assert.Equal(0.01, ParameterSeries.Current(f, SeriesParameter.FlapOverlap), 9);
    }

    [Fact]
    public void Series_ShortMachRun()
    {
        var p = Cases.Structured("subsonic", 40, 10, 6);
        var ss = new SeriesSettings { Parameter = SeriesParameter.Mach, Values = "0.3 0.5", IterationsPerPoint = 60 };
        int its = 0;
        var pts = ParameterSeries.Run(p, ss, (_, _, _) => its++);
        Assert.Equal(2, pts.Count);
        Assert.Equal(pts, p.SeriesResult);
        Assert.Equal(SeriesParameter.Mach, p.SeriesResultParameter);
        Assert.True(its > 0);
        Assert.True(pts[1].Cl > pts[0].Cl); // Прандтль–Глауэрт
        var csv = ParameterSeries.ToCsv(SeriesParameter.Mach, pts);
        Assert.Equal(3, csv.Trim().Split('\n').Length);
        Assert.Contains("Маха", ParameterSeries.Report(SeriesParameter.Mach, pts));
        Assert.Throws<InvalidOperationException>(() => ParameterSeries.Run(p, new SeriesSettings { Values = "abc" }));
    }

    // ---------------- пакетный режим ----------------

    [Fact]
    public void Batch_Tokenize()
    {
        Assert.Equal(new[] { "export", "vtk", "a b.vtk" }, BatchRunner.Tokenize("export vtk \"a b.vtk\"  # комментарий"));
        Assert.Empty(BatchRunner.Tokenize("   # только комментарий"));
        Assert.Equal(new[] { "x", "" }, BatchRunner.Tokenize("x \"\""));
        Assert.Equal(SeriesParameter.SlatGap, BatchRunner.ParseParameter("SlatGap"));
        Assert.Equal(DesignObjective.LiftToDrag, BatchRunner.ParseObjective("LD"));
        Assert.Throws<ArgumentException>(() => BatchRunner.ParseParameter("q"));
        Assert.Throws<ArgumentException>(() => BatchRunner.ParseObjective("q"));
    }

    [Fact]
    public void Batch_SetAndGetProperties()
    {
        var p = new Project();
        Assert.Equal("80", BatchRunner.SetProperty(p, "structured.surfacepoints", "80"));
        Assert.Equal(80, p.Structured.SurfacePoints);
        BatchRunner.SetProperty(p, "Bodies.0.NacaCode", "2412");
        Assert.Equal("2412", p.Bodies[0].NacaCode);
        BatchRunner.SetProperty(p, "setup.viscous", "laminar");
        Assert.Equal(ViscousModel.Laminar, p.Setup.Viscous);
        BatchRunner.SetProperty(p, "setup.axisymmetric", "on");
        Assert.True(p.Setup.Axisymmetric);
        BatchRunner.SetProperty(p, "setup.controls.cflmax", "1e3");
        Assert.Equal("1000", BatchRunner.GetProperty(p, "setup.controls.cflmax"));
        Assert.Throws<ArgumentException>(() => BatchRunner.SetProperty(p, "nope", "1"));
        Assert.Throws<ArgumentException>(() => BatchRunner.SetProperty(p, "bodies.5.nacacode", "1"));
        Assert.Throws<ArgumentException>(() => BatchRunner.SetProperty(p, "setup.viscous", "magic"));
        Assert.Throws<ArgumentException>(() => BatchRunner.SetProperty(p, "structured", "1"));
        Assert.Throws<ArgumentException>(() => BatchRunner.SetProperty(p, "", "1"));
        Assert.Throws<FormatException>(() => BatchRunner.SetProperty(p, "iterationstorun", "много"));
    }

    [Fact]
    public void Batch_ScriptRunsEndToEnd()
    {
        var dir = Path.Combine(Path.GetTempPath(), "aero2d-batch-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        try
        {
            var log = new List<string>();
            var b = new BatchRunner(log.Add) { LogEvery = 20 };
            File.WriteAllText(Path.Combine(dir, "s.txt"), """
                # сценарий
                template subsonic
                set structured.surfacepoints 40
                set structured.normallayers 10
                set structured.wakepoints 6
                get structured.surfacepoints
                naca 2412
                mesh
                mach 0.4
                aoa 1
                re 1e6
                threads 2
                cfl 5 100
                iterations 40
                run
                run 20
                forces
                polar 0 2 2
                series mach 0.3 0.4 0.1
                export polar polar.csv
                export series series.csv
                export vtk f.vtk
                export csv f.csv
                export hist h.csv
                export wall w.csv
                export msh m.msh
                export su2 m.su2
                save r.a2d
                echo готово
                help
                """);
            b.RunFile(Path.Combine(dir, "s.txt"));
            foreach (var f in new[] { "polar.csv", "series.csv", "f.vtk", "f.csv", "h.csv", "w.csv", "m.msh", "m.su2", "r.a2d" })
                Assert.True(File.Exists(Path.Combine(dir, f)), f);
            Assert.Contains(log, l => l.Contains("готово"));
            Assert.Contains(log, l => l.Contains("Cl"));
            Assert.Equal("2412", b.Project.Bodies[0].NacaCode);
            Assert.Equal(2, b.Project.Polar.Count);
            // открыть сохранённый и продолжить
            var b2 = new BatchRunner(_ => { }) { BaseDirectory = dir, LogEvery = 0 };
            b2.RunScript("open r.a2d\nviscous laminar\nviscous inviscid\nrun 5");
            Assert.NotNull(b2.Project.Solver);
            // ошибки с номером строки
            var e = Assert.Throws<BatchException>(() => b2.RunScript("echo 1\n\nfoo"));
            Assert.Equal(3, e.Line);
            e = Assert.Throws<BatchException>(() => b2.RunScript("mach x"));
            Assert.Equal(1, e.Line);
            Assert.Throws<BatchException>(() => b2.RunScript("export nope x.txt"));
            Assert.Throws<BatchException>(() => b2.RunScript("export sensitivity x.txt"));
            Assert.Throws<BatchException>(() => b2.RunScript("export optimization x.txt"));
            Assert.Throws<BatchException>(() => b2.RunScript("template nope"));
            Assert.Throws<BatchException>(() => b2.RunScript("viscous magic"));
            Assert.Throws<BatchException>(() => b2.RunScript("optimize 1 magic"));
            Assert.Throws<BatchException>(() => new BatchRunner(_ => { }).RunScript("run"));
            Assert.Throws<BatchException>(() => new BatchRunner(_ => { }).RunScript("forces"));
            Assert.Throws<BatchException>(() => new BatchRunner(_ => { }).RunScript("series alpha 0 1 1"));
            b2.Execute("template");
            Assert.Contains("set", b2.Help());
        }
        finally { Directory.Delete(dir, true); }
    }

    [Fact]
    public void Batch_ExampleSensitivityAndOptimize()
    {
        var dir = Path.Combine(Path.GetTempPath(), "aero2d-batch-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        try
        {
            File.Copy(Path.Combine(RepoRoot(), "examples", "flap2.a2d"), Path.Combine(dir, "flap2.a2d"));
            var b = new BatchRunner(_ => { }) { BaseDirectory = dir, ExamplesDirectory = dir, LogEvery = 0 };
            b.RunScript("example\nexample flap2");
            Assert.Contains("закрыл", b.Project.Name, StringComparison.OrdinalIgnoreCase);
            Assert.Throws<BatchException>(() => b.RunScript("example nope"));
            b.RunScript("""
                template subsonic
                set structured.surfacepoints 48
                set structured.normallayers 14
                set structured.wakepoints 6
                mesh
                run 150
                sensitivity cl
                export sensitivity s.csv
                optimize 1 cd adjoint lift thickness
                export optimization o.csv
                """);
            Assert.True(File.Exists(Path.Combine(dir, "s.csv")));
            Assert.True(File.Exists(Path.Combine(dir, "o.csv")));
            Assert.Equal(DesignObjective.Lift, b.Project.SensitivityObjective);
        }
        finally { Directory.Delete(dir, true); }
    }

    private static string RepoRoot()
    {
        var d = new DirectoryInfo(AppContext.BaseDirectory);
        while (d != null && !File.Exists(Path.Combine(d.FullName, "Aero2D.sln"))) d = d.Parent;
        return d?.FullName ?? throw new DirectoryNotFoundException("Aero2D.sln");
    }
}
