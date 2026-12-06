using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Свойства дискретизации, не зависящие от конкретной задачи (этап 11): однородный поток — точное решение
/// при любой схеме, сетке и модели; симметричная задача даёт симметричный ответ; результат не зависит от числа потоков.
/// </summary>
public class InvarianceTests(ITestOutputHelper output)
{
    private static Mesh2D Box(bool skew)
    {
        // прямоугольник со всеми зонами-«дальним полем»; при skew — с неортогональными ячейками (нижняя граница волнистая)
        Func<double, double>? shape = skew ? x => 0.2 * Math.Sin(x) : null;
        return StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(6, 3), 18, 10, 1.1,
            "farfield", "farfield", "farfield", "farfield", shape);
    }

    private static Mesh2D Disk() =>
        UnstructuredGenerator.Generate(Array.Empty<BodyDef>(), new UnstructuredMeshSettings { FarfieldRadius = 5, FarfieldPoints = 40, MaxCellSize = 1 });

    private static FlowSetup Farfield(ViscousModel visc = ViscousModel.Inviscid, double mach = 0.7, double angle = 10)
    {
        var s = new FlowSetup { Viscous = visc };
        s.Boundaries.Add(new BoundaryCondition { Zone = "farfield", Type = BcType.PressureFarfield, Mach = mach, FlowAngleDeg = angle });
        return s;
    }

    private static double MaxDeviation(FvSolver s)
    {
        int nv = s.NVar, nc = s.Mesh.CellCount;
        double dev = 0;
        for (int c = 0; c < nc; c++)
            for (int k = 0; k < nv; k++)
            {
                double q0 = s.Q[k], q = s.Q[c * nv + k];
                dev = Math.Max(dev, Math.Abs(q - q0) / Math.Max(1, Math.Abs(q0)));
            }
        return dev;
    }

    public static IEnumerable<object[]> Schemes()
    {
        foreach (var f in Enum.GetValues<FluxScheme>())
            foreach (var t in Enum.GetValues<TimeScheme>())
                yield return new object[] { f, t };
    }

    /// <summary>Однородный поток сохраняется точно при любой схеме потока и любом интеграторе (неортогональная сетка).</summary>
    [Theory]
    [MemberData(nameof(Schemes))]
    public void UniformFlow_AllFluxAndTimeSchemes(FluxScheme flux, TimeScheme time)
    {
        var s = Farfield();
        s.Methods.Flux = flux; s.Controls.TimeScheme = time;
        var solver = new FvSolver(Box(skew: true), s);
        solver.Initialize();
        solver.Run(4);
        Assert.True(MaxDeviation(solver) < 1e-10, $"отклонение {MaxDeviation(solver):E1}");
        Assert.All(solver.ResidualHistory[^1], r => Assert.True(r < 1e-5, $"невязка {r:E1}"));
    }

    /// <summary>Однородный поток сохраняется для вязких моделей (градиенты нулевые) и для несжимаемого решателя.</summary>
    [Theory]
    [InlineData(SolverKind.DensityBased, ViscousModel.Laminar)]
    [InlineData(SolverKind.DensityBased, ViscousModel.SpalartAllmaras)]
    [InlineData(SolverKind.DensityBased, ViscousModel.KOmegaSst)]
    [InlineData(SolverKind.PressureBasedIncompressible, ViscousModel.Inviscid)]
    [InlineData(SolverKind.PressureBasedIncompressible, ViscousModel.Laminar)]
    public void UniformFlow_ViscousModelsAndIncompressible(SolverKind kind, ViscousModel visc)
    {
        var s = Farfield(visc, mach: 0.3, angle: -25);
        s.Solver = kind;
        s.Methods.SstSustainingTerms = true; // стандартный SST: k и ω набегающего потока затухают (это свойство модели)
        if (kind == SolverKind.PressureBasedIncompressible)
        {
            s.Boundaries[0].Velocity = 12;
        }
        foreach (var mesh in new[] { Box(skew: true), Disk() })
        {
            var solver = new FvSolver(mesh, s);
            solver.Initialize();
            solver.Run(4);
            double dev = MaxDeviation(solver);
            output.WriteLine($"{kind} {visc} ячеек {mesh.CellCount}: отклонение {dev:E1}");
            Assert.True(dev < 1e-9, $"отклонение {dev:E1}");
        }
    }

    /// <summary>Невязка однородного потока равна нулю уже на нулевой итерации (суммарный поток через каждую ячейку).</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void UniformFlow_ZeroResidual(bool second)
    {
        var solver = new FvSolver(Disk(), Farfield());
        solver.Initialize();
        solver.ComputeResidual(second);
        double scale = solver.Q[0] * 300 * 300;
        Assert.All(solver.Residual, r => Assert.True(Math.Abs(r) < 1e-9 * scale, $"{r:E2}"));
    }

    /// <summary>Симметричный профиль под нулевым углом: подъёмная сила и момент нулевые, поле зеркально.</summary>
    [Theory]
    [InlineData("subsonic")]
    [InlineData("rans-sa")]
    public void SymmetricAirfoil_ZeroLift(string template)
    {
        var p = CaseTemplates.Find(template)!.Create();
        p.Structured.SurfacePoints = 60; p.Structured.NormalLayers = 20; p.Structured.WakePoints = 10;
        foreach (var bc in p.Setup.Boundaries) bc.FlowAngleDeg = 0;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
        s.Run(60);
        var f = s.Forces();
        output.WriteLine($"Cl = {f.Cl:E2}, Cm = {f.Cm:E2}, Cd = {f.Cd:F5}");
        Assert.True(Math.Abs(f.Cl) < 5e-5, $"Cl = {f.Cl:E2}"); // сетка симметрична с точностью округления генератора
        Assert.True(Math.Abs(f.Cm) < 5e-5, $"Cm = {f.Cm:E2}");
        Assert.True(f.Cd > 0);
    }

    /// <summary>Знак угла атаки меняет знак Cl и Cm, но не Cd.</summary>
    [Fact]
    public void AngleOfAttack_MirrorAntisymmetry()
    {
        double[] Solve(double alpha)
        {
            var p = CaseTemplates.Find("subsonic")!.Create();
            p.Structured.SurfacePoints = 60; p.Structured.NormalLayers = 20; p.Structured.WakePoints = 10;
            foreach (var bc in p.Setup.Boundaries) bc.FlowAngleDeg = alpha;
            p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
            var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
            s.Run(60);
            var f = s.Forces();
            return new[] { f.Cl, f.Cd, f.Cm };
        }
        var a = Solve(2); var b = Solve(-2);
        output.WriteLine($"+2°: {string.Join(" ", a)}; −2°: {string.Join(" ", b)}");
        Assert.True(a[0] > 0.05);
        Assert.Equal(a[0], -b[0], 1e-6);
        Assert.Equal(a[1], b[1], 1e-6);
        Assert.Equal(a[2], -b[2], 1e-6);
    }

    /// <summary>Результат не зависит от числа потоков (параллельные циклы не вносят гонок).</summary>
    [Theory]
    [InlineData(TimeScheme.ImplicitGmres, ViscousModel.SpalartAllmaras)]
    [InlineData(TimeScheme.ImplicitLuSgs, ViscousModel.KOmegaSst)]
    [InlineData(TimeScheme.ExplicitRungeKutta, ViscousModel.Laminar)]
    public void Result_IndependentOfThreadCount(TimeScheme time, ViscousModel visc)
    {
        double[] Solve(int threads)
        {
            var p = CaseTemplates.Find("rans-sa")!.Create();
            p.Structured.SurfacePoints = 40; p.Structured.NormalLayers = 16; p.Structured.WakePoints = 8;
            p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
            p.Setup.Viscous = visc; p.Setup.Controls.TimeScheme = time; p.Setup.Controls.Threads = threads;
            var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize();
            s.Run(15);
            return s.ExportState();
        }
        var w1 = Solve(1); var w4 = Solve(4);
        double diff = w1.Zip(w4, (x, y) => Math.Abs(x - y) / Math.Max(1, Math.Abs(x))).Max();
        output.WriteLine($"макс. различие {diff:E1}");
        Assert.True(diff < 1e-10, $"различие {diff:E1}");
    }

    /// <summary>
    /// Ошибка этапа 11: невязка точного начального поля нормировалась на шум округления и оставалась ≈ 1,
    /// поэтому расчёт не останавливался по критерию сходимости. Теперь норма ограничена снизу характерным потоком.
    /// </summary>
    [Fact]
    public void ExactInitialField_ConvergesImmediately()
    {
        var s = Farfield();
        s.ConvergenceCriterion = 1e-5;
        var solver = new FvSolver(Box(skew: true), s);
        solver.Initialize();
        Assert.True(solver.Run(50));
        Assert.Equal(11, solver.Iteration); // критерий проверяется после 10 итераций
    }

    /// <summary>
    /// В стандартном SST k и ω набегающего потока убывают по пути к телу (свойство модели, по умолчанию так и считается).
    /// С членами SST-sust однородный поток точен; без них — заметно затухает.
    /// </summary>
    [Fact]
    public void Sst_SustainingTermsPreserveFreestreamTurbulence()
    {
        double Decay(bool sustaining)
        {
            var s = Farfield(ViscousModel.KOmegaSst, mach: 0.3, angle: 0);
            s.Methods.SstSustainingTerms = sustaining;
            var solver = new FvSolver(Box(skew: false), s);
            solver.Initialize();
            solver.Run(20);
            int kk = solver.NVar - 2;
            double k0 = solver.FreestreamValue(kk);
            return Enumerable.Range(0, solver.Mesh.CellCount).Min(c => solver.Q[c * solver.NVar + kk]) / k0;
        }
        Assert.False(new FlowSetup().Methods.SstSustainingTerms);
        double with = Decay(true), without = Decay(false);
        output.WriteLine($"min k/k∞: с поддержкой {with:F6}, без {without:F6}");
        Assert.Equal(1, with, 1e-9);
        Assert.True(without < 0.99);
    }
}
