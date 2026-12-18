using System.Numerics;
using Aero2D.Core.Aeroelastic;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Этап 34: аэроупругость — теория флаттера (Теодорсен, p-k, Вагнер–Джонс) и конструкция с двумя степенями свободы.</summary>
public class AeroelasticTheoryStage34Tests(ITestOutputHelper output)
{
    /// <summary>Учебный пример: μ = 20, a = −0.2, x_α = 0.1, r_α² = 0.24, ω_h/ω_α = 0.4.</summary>
    internal static AeroelasticSettings Textbook(double vStar = 0.4) => new()
    {
        MassRatio = 20, ElasticAxis = -0.2, StaticImbalance = 0.1, GyrationRadiusSq = 0.24, FrequencyRatio = 0.4, SpeedIndex = vStar,
    };

    internal static AeroelasticSettings IsogaiA() => new()
    {
        MassRatio = 60, ElasticAxis = -2, StaticImbalance = 1.8, GyrationRadiusSq = 3.48, FrequencyRatio = 1, SpeedIndex = 0.6,
    };

    [Fact]
    public void Bessel_AndTheodorsenFunction_MatchTables()
    {
        Assert.Equal(0.7651976866, Bessel.J0(1), 7); Assert.Equal(0.4400505857, Bessel.J1(1), 8);
        Assert.Equal(0.0882569642, Bessel.Y0(1), 7); Assert.Equal(-0.7812128213, Bessel.Y1(1), 7);
        Assert.Equal(-0.2459357645, Bessel.J0(10), 8); Assert.Equal(0.0434727462, Bessel.J1(10), 8);
        Assert.Equal(0.0556711673, Bessel.Y0(10), 8); Assert.Equal(0.2490154242, Bessel.Y1(10), 8);
        Assert.Equal(-Bessel.J1(2.5), Bessel.J1(-2.5), 14);
        Assert.Throws<ArgumentOutOfRangeException>(() => Bessel.Y0(0));
        // таблица F(k) + iG(k)
        foreach (var (k, f, g) in new[] { (0.1, 0.8319, -0.1723), (0.2, 0.7276, -0.1886), (0.5, 0.5979, -0.1507), (1.0, 0.5394, -0.1003) })
        {
            var c = Theodorsen.C(k);
            Assert.Equal(f, c.Real, 4); Assert.Equal(g, c.Imaginary, 4);
            // независимый расчёт функций Бесселя интегралами (тест качания этапа 13)
            var ci = MotionTests.Theodorsen(k).Circ / (2 * Math.PI * (1 + Complex.ImaginaryOne * k));
            Assert.True(Complex.Abs(c - ci) < 2e-6);
        }
        Assert.Equal(Complex.One, Theodorsen.C(0));
        Assert.Equal(0.5, Theodorsen.C(1e3).Real, 3);
        Assert.Equal(Theodorsen.C(0.3), Theodorsen.C(-0.3));
        // приближение Джонса — в пределах 0.015 во всём диапазоне
        for (double k = 0.01; k < 3; k *= 1.2)
            Assert.True(Complex.Abs(Theodorsen.Jones(new Complex(0, k)) - Theodorsen.C(k)) < 0.015, $"k = {k}");
        Assert.Equal(0.5, Theodorsen.Wagner(0), 12);
        Assert.Equal(1, Theodorsen.Wagner(1e4), 12);
        Assert.Equal(0, Theodorsen.Wagner(-1));
    }

    [Fact]
    public void Polynomial_RootsOfKnownPolynomials()
    {
        // (z − 1)(z + 2)(z − 3i)(z + 0.5 + 0.5i)(z − 4)(z + 1e-3)
        Complex[] r = { 1, -2, new(0, 3), new(-0.5, -0.5), 4, -1e-3 };
        var p = new Polynomial(Complex.One);
        foreach (var x in r) p *= new Polynomial(-x, 1);
        var found = p.Roots();
        Assert.Equal(6, found.Length);
        foreach (var x in r) Assert.Contains(found, z => Complex.Abs(z - x) < 1e-10 * Math.Max(1, Complex.Abs(x)));
        // кратный корень и квадратное уравнение с отменой разрядов
        var q = Polynomial.Real(1, -2, 1);
        Assert.All(q.Roots(), z => Assert.True(Complex.Abs(z - 1) < 1e-7));
        var big = Polynomial.Real(1, 1e8, 1).Roots().OrderBy(z => Complex.Abs(z)).ToArray();
        Assert.Equal(-1e-8, big[0].Real, 1e-20);
        Assert.Equal(-1e8, big[1].Real, 6);
        Assert.Equal(1, new Polynomial(1, 2, 0, 0).Degree);
        Assert.Equal(new Complex(3, 0), (Polynomial.Real(1, 1) * Polynomial.Real(-1, 1) + Polynomial.Real(4)).At(new Complex(0, 0)) + 0);
    }

    [Fact]
    public void TextbookSection_KMethodPkAndJonesAgree()
    {
        var s = Textbook();
        var (branches, fl) = FlutterAnalysis.KMethod(s);
        var pk = FlutterAnalysis.PkFlutter(s);
        var jo = FlutterAnalysis.JonesFlutter(s);
        Assert.NotNull(fl); Assert.NotNull(pk); Assert.NotNull(jo);
        double sm = Math.Sqrt(s.MassRatio);
        output.WriteLine($"k-метод U/(bω_α) = {fl!.VStar * sm:F5}, ω/ω_α = {fl.FrequencyRatio:F5}, k = {fl.K:F5}; p-k {pk!.VStar * sm:F5}; Джонс {jo!.VStar * sm:F5}, {jo.FrequencyRatio:F5}");
        // точная теория: U_F = 2.184 bω_α, ω = 0.649 ω_α (в литературе — 2.17…2.18 в зависимости от модели аэродинамики)
        Assert.Equal(2.1839, fl.VStar * sm, 3);
        Assert.Equal(0.6490, fl.FrequencyRatio, 3);
        Assert.False(fl.IsDivergence);
        // k-метод и p-k-метод при g = 0 решают одно уравнение
        Assert.Equal(fl.VStar, pk.VStar, 6);
        Assert.Equal(fl.FrequencyRatio, pk.FrequencyRatio, 5);
        var modes = FlutterAnalysis.PK(s, fl.VStar);
        Assert.True(modes.Min(m => Math.Abs(m.Damping)) < 1e-8);
        Assert.All(modes, m => Assert.True(m.Converged));
        // модель Джонса (U_F = 2.170 bω_α, ω = 0.644 ω_α): в пределах 1 %
        Assert.Equal(fl.VStar, jo.VStar, 0.01 * fl.VStar);
        Assert.Equal(fl.FrequencyRatio, jo.FrequencyRatio, 0.01);
        // кривые V–g: ниже флаттера обе ветви требуют отрицательного демпфирования (устойчиво)
        Assert.Equal(2, branches.Length);
        Assert.All(branches, b => Assert.True(b.Count == 600));
        foreach (var b in branches)
            foreach (var pt in b.Where(x => x.VStar < 0.9 * fl.VStar && !double.IsNaN(x.G)))
                Assert.True(pt.G < 0, $"V* = {pt.VStar}, g = {pt.G}");
        // демпфирование по p-k-методу: выше нуля до флаттера и ниже после
        Assert.True(FlutterAnalysis.PK(s, 0.9 * fl.VStar).Min(m => m.Damping) > 0);
        Assert.True(FlutterAnalysis.PK(s, 1.1 * fl.VStar).Min(m => m.Damping) < 0);
        // частоты в пустоте: (r² − x²)λ² − r²(σ² + 1)λ + σ²r² = 0
        var (w1, w2) = FlutterAnalysis.VacuumFrequencies(s);
        foreach (double w in new[] { w1, w2 })
        {
            double l = w * w;
            Assert.Equal(0, (0.24 - 0.01) * l * l - 0.24 * (0.16 + 1) * l + 0.16 * 0.24, 12);
        }
    }

    [Fact]
    public void IsogaiSection_MethodsAgree_AndDampingAddsMargin()
    {
        var s = IsogaiA();
        var (_, fl) = FlutterAnalysis.KMethod(s);
        var pk = FlutterAnalysis.PkFlutter(s);
        Assert.NotNull(fl); Assert.NotNull(pk);
        output.WriteLine($"Изоги A (несжимаемо): V*_F = {fl!.VStar:F4}, ω/ω_α = {fl.FrequencyRatio:F4}");
        Assert.Equal(fl.VStar, pk!.VStar, 5);
        Assert.True(double.IsInfinity(FlutterAnalysis.DivergenceSpeedIndex(s)));
        // демпфирование 2 % у сечения Изоги (близкие частоты, ω_h/ω_α = 1) границу снижает (2.373 → 2.277):
        // дестабилизирующее демпфирование при связанном флаттере; у учебного сечения — повышает (0.4883 → 0.4990)
        s.DampingPitch = 0.02; s.DampingPlunge = 0.02;
        Assert.Equal(2.2767, FlutterAnalysis.PkFlutter(s)!.VStar, 3);
        var t = Textbook(); t.DampingPitch = 0.02; t.DampingPlunge = 0.02;
        Assert.Equal(0.4990, FlutterAnalysis.PkFlutter(t)!.VStar, 3);
    }

    [Fact]
    public void Jones_DivergenceMatchesQuasiSteadyTheory()
    {
        // упругая ось далеко за четвертью хорды, центр масс впереди оси: раньше флаттера теряется статическая устойчивость
        var s = new AeroelasticSettings { MassRatio = 50, ElasticAxis = 0.4, StaticImbalance = -0.1, GyrationRadiusSq = 0.25, FrequencyRatio = 0.5 };
        double vd = FlutterAnalysis.DivergenceSpeedIndex(s);
        Assert.Equal(Math.Sqrt(0.25 / 1.8), vd, 12);
        var jo = FlutterAnalysis.JonesFlutter(s);
        Assert.NotNull(jo);
        output.WriteLine($"V*_D = {vd:F6}, модель Джонса: {jo!.VStar:F6}, дивергенция {jo.IsDivergence}");
        Assert.True(jo.IsDivergence);
        Assert.Equal(vd, jo.VStar, 4);
        // с центром масс на оси аэродинамическая связь даёт флаттер раньше дивергенции (k-метод и модель Джонса)
        s.StaticImbalance = 0;
        var f0 = FlutterAnalysis.KMethod(s).Flutter!;
        Assert.InRange(f0.VStar, 0.33, 0.35);
        Assert.Equal(f0.VStar, FlutterAnalysis.JonesFlutter(s)!.VStar, 0.01 * f0.VStar);
    }

    [Theory]
    [InlineData(0.4)]
    [InlineData(0.52)]
    public void TheorySimulation_GrowthMatchesJonesEigenvalues(double vStar)
    {
        var s = Textbook(vStar);
        var roots = FlutterAnalysis.JonesRoots(s, vStar);
        var lead = roots.Where(r => Math.Abs(r.Imaginary) > 1e-6).OrderByDescending(r => r.Real).First();
        var r = TheorySimulation.Run(s, vStar, 600, 0.05);
        var e = ResponseEstimate.From(r.Tau, r.Alpha, 0.5);
        Assert.NotNull(e);
        output.WriteLine($"V* = {vStar}: корень {lead.Real:F5} ± {lead.Imaginary:F5}i; отклик: рост {e!.Value.Growth:F5}, частота {2 * Math.PI * e.Value.Frequency:F5}");
        Assert.Equal(lead.Real, e.Value.Growth, 0.03 * Math.Abs(lead.Real) + 2e-4);
        Assert.Equal(Math.Abs(lead.Imaginary), 2 * Math.PI * e.Value.Frequency, 0.01 * Math.Abs(lead.Imaginary));
        Assert.Equal(vStar > 0.4883, e.Value.Growth > 0);
    }

    [Fact]
    public void ResponseEstimate_DampedSineWithOffset()
    {
        var t = Enumerable.Range(0, 4000).Select(i => i * 0.001).ToList();
        double w = 2 * Math.PI * 3, z = 0.04, wd = w * Math.Sqrt(1 - z * z);
        var y = t.Select(x => 0.7 + 2 * Math.Exp(-z * w * x) * Math.Sin(wd * x + 0.3)).ToList();
        var e = ResponseEstimate.From(t, y, 0.1);
        Assert.NotNull(e);
        Assert.Equal(wd / (2 * Math.PI), e!.Value.Frequency, 3);
        Assert.Equal(z, e.Value.Damping, 3);
        Assert.Equal(-z * w, e.Value.Growth, 2);
        Assert.True(e.Value.HalfCycles > 15);
        Assert.Null(ResponseEstimate.From(t.Take(5).ToList(), y.Take(5).ToList()));
        Assert.Null(ResponseEstimate.From(t, t.Select(x => 2 * x).ToList())); // нет колебаний
    }

    [Fact]
    public void StructuralModel_FreeVibrationAndDamping()
    {
        // без дисбаланса изгиб и кручение не связаны: частоты ω_h, ω_α и заданное демпфирование
        var a = new AeroelasticSettings { MassRatio = 20, StaticImbalance = 0, GyrationRadiusSq = 0.25, FrequencyRatio = 0.5, SpeedIndex = 0.5, DampingPitch = 0.02 };
        var sec = a.Dimensional(1.225, 30, 1);
        Assert.Equal(20 * Math.PI * 1.225 * 0.25, sec.Mass, 12);
        Assert.Equal(sec.Mass * 0.25 * 0.25, sec.Inertia, 12);
        Assert.Equal(30 / (0.5 * 0.5 * Math.Sqrt(20)), sec.OmegaA, 10);
        Assert.Equal(0.5 * sec.OmegaA, sec.OmegaH, 12);
        Assert.Equal(sec.Inertia * sec.OmegaA * sec.OmegaA, sec.Ka, 6);
        foreach (int per in new[] { 32, 64 })
        {
            var m = new StructuralModel(sec, 0, 0, 0.01 * sec.OmegaH, 0.02 * sec.OmegaA);
            double dt = 2 * Math.PI / sec.OmegaA / per;
            var t = new List<double>(); var al = new List<double>(); var h = new List<double>();
            for (int n = 0; n < 12 * per; n++)
            {
                m.Begin(dt, true); m.Solve(0, 0); m.Accept();
                t.Add((n + 1) * dt); al.Add(m.Alpha); h.Add(m.H);
            }
            var ea = ResponseEstimate.From(t, al, 0.1)!.Value;
            var eh = ResponseEstimate.From(t, h, 0.1)!.Value;
            output.WriteLine($"{per} шагов на период: f_α {ea.Frequency * 2 * Math.PI / sec.OmegaA:F5}, ζ_α {ea.Damping:F5}; f_h {eh.Frequency * 2 * Math.PI / sec.OmegaH:F5}, ζ_h {eh.Damping:F5}");
            // схема второго порядка: ошибка частоты ~ (ωΔt)², численное демпфирование BDF2 ~ (ωΔt)³
            double tol = per == 32 ? 0.015 : 0.004;
            Assert.Equal(1, ea.Frequency * 2 * Math.PI / sec.OmegaA, tol);
            Assert.Equal(0.02, ea.Damping, per == 32 ? 0.006 : 0.0015);
            Assert.Equal(0, eh.Damping, per == 32 ? 0.006 : 0.0015);
        }
        // статическая нагрузка: прогиб K⁻¹F
        var st = new StructuralModel(sec, 0, 0, 0, 0);
        for (int n = 0; n < 4000; n++) { st.Begin(0.05, true); st.Solve(100, 2); st.Accept(); }
        Assert.Equal(100 / sec.Kh, st.H, 6);
        Assert.Equal(2 / sec.Ka, st.Alpha, 6);
    }

    [Fact]
    public void Settings_ValidationAxisAndProjectFile()
    {
        var a = new AeroelasticSettings();
        Assert.Empty(a.Validate());
        Assert.Equal(0.4, a.AxisChordFraction, 12);
        Assert.Equal(new Vec2(0.4, 0), a.AxisPoint(new Vec2(0.25, 0), 1));
        Assert.Equal(-0.5, IsogaiA().AxisChordFraction, 12);
        foreach (var (bad, word) in new (Action<AeroelasticSettings>, string)[]
                 {
                     (x => x.MassRatio = 0, "μ"), (x => x.GyrationRadiusSq = 0.005, "x_α²"), (x => x.FrequencyRatio = -1, "ω_h/ω_α"),
                     (x => x.SpeedIndex = double.NaN, "V*"), (x => x.DampingPitch = 1.5, "Демпфирование"), (x => x.MaxPitchDeg = -1, "Предельный"),
                     (x => x.InitialPitchDeg = double.PositiveInfinity, "возмущение"),
                 })
        {
            var c = new AeroelasticSettings(); bad(c);
            Assert.Contains(c.Validate(), e => e.Contains(word));
        }
        var setup = new FlowSetup();
        setup.Boundaries.Add(new BoundaryCondition { Zone = "farfield", Type = BcType.PressureFarfield });
        setup.Aeroelastic.Enabled = true;
        Assert.Contains(setup.Validate(), e => e.Contains("нестационарный"));
        setup.Unsteady.Enabled = true; setup.Motion.Enabled = true;
        Assert.Contains(setup.Validate(), e => e.Contains("одновременно"));
        setup.Motion.Enabled = false; setup.Aeroelastic.MassRatio = -1;
        Assert.Contains(setup.Validate(), e => e.Contains('μ', StringComparison.Ordinal));
        Assert.True(setup.BodyMoves);

        var p = CaseTemplates.Find("flutter")!.Create();
        Assert.True(p.Setup.Aeroelastic.Enabled && p.Setup.Unsteady.Enabled && !p.Setup.Motion.Enabled);
        Assert.Empty(p.Setup.Validate());
        var path = Path.Combine(Path.GetTempPath(), $"a2d-ae-{Guid.NewGuid():N}.a2d");
        try
        {
            p.Setup.Aeroelastic.SpeedIndex = 0.45; p.Setup.Aeroelastic.DampingPitch = 0.01;
            CaseIO.Save(path, p);
            var q = CaseIO.Load(path);
            Assert.True(q.Setup.Aeroelastic.Enabled);
            Assert.Equal(0.45, q.Setup.Aeroelastic.SpeedIndex);
            Assert.Equal(0.01, q.Setup.Aeroelastic.DampingPitch);
            Assert.Equal(-0.2, q.Setup.Aeroelastic.ElasticAxis);
        }
        finally { File.Delete(path); }
    }
}

/// <summary>Этап 34: связанный расчёт — решатель МКО и профиль на пружинах.</summary>
public class AeroelasticFlowStage34Tests(ITestOutputHelper output)
{
    [Theory]
    [InlineData(SolverKind.PressureBasedIncompressible)]
    [InlineData(SolverKind.DensityBased)]
    public void UniformFlow_IsPreservedInMovingFrame_BothSolvers(SolverKind kind)
    {
        // движение тела теперь доступно и несжимаемому решателю (поправка Галилея — по объёмному потоку)
        var mesh = StructuredGenerator.Rectangle(new Vec2(-3, -3), new Vec2(3, 3), 24, 24, 1, "farfield", "farfield", "farfield", "farfield", null);
        bool comp = kind == SolverKind.DensityBased;
        var s = new FlowSetup { Solver = kind };
        if (!comp) s.Material.Density = 1.225;
        s.Boundaries.Add(new BoundaryCondition { Zone = "farfield", Type = BcType.PressureFarfield, Velocity = 30, Mach = 0.3, FlowAngleDeg = 0 });
        s.ComputeReferenceFrom(s.Boundaries[0]);
        double u0 = s.Reference.Velocity;
        s.Unsteady.Enabled = true; s.Unsteady.TimeStep = 0.06 / u0; s.Unsteady.InnerIterations = 30; s.Unsteady.InnerTolerance = 1e-6;
        s.Motion.Enabled = true; s.Motion.PitchAmplitudeDeg = 6; s.Motion.Frequency = 0.25 * u0; s.Motion.Pivot = new Vec2(0.4, -0.2);
        s.Motion.PlungeAmplitude = 0.05;
        var f = new FvSolver(mesh, s);
        double worst = 0;
        for (int n = 0; n < 20; n++)
        {
            f.AdvanceTime();
            var u = f.Frame.ToBody(new Vec2(u0, 0));
            for (int c = 0; c < mesh.CellCount; c++) worst = Math.Max(worst, (f.Velocity(c) - u).Length / u0);
        }
        output.WriteLine($"{kind}: наибольшее отклонение {worst:E2}");
        Assert.InRange(Math.Abs(f.MotionHistory[^1].AlphaDeg), 1, 6);
        Assert.True(worst < 2e-3, $"{worst:E2}");
    }

    private static Project Coarse(double vStar)
    {
        var p = CaseTemplates.Find("flutter")!.Create();
        p.Structured.SurfacePoints = 48; p.Structured.NormalLayers = 16; p.Structured.WakePoints = 10;
        p.Setup.Aeroelastic.SpeedIndex = vStar;
        AeroelasticCommands.SetTimeStep(p, 24);
        p.PrepareMesh();
        return p;
    }

    [Fact]
    public void CoarseCoupledRun_FollowsTheoryAndRecordsHistory()
    {
        var p = Coarse(0.4);
        var f = new FvSolver(p.Mesh!, p.Setup);
        f.Run(60);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        Assert.True(f.RunUnsteady(3 * 24));
        Assert.Equal(72, f.AeroelasticHistory.Count);
        Assert.Equal(72, f.MotionHistory.Count);
        Assert.NotNull(f.Structure);
        Assert.Equal(0.4, f.ElasticAxisPoint.X, 12);
        var h = f.AeroelasticHistory;
        var e = ResponseEstimate.From(h.Select(x => x.Time).ToList(), h.Select(x => x.Alpha).ToList(), 0.2);
        var modes = FlutterAnalysis.PK(p.Setup.Aeroelastic, 0.4);
        var rf = p.Setup.Reference;
        double fa = p.Setup.Aeroelastic.Dimensional(rf.Density, rf.Velocity, rf.Length).OmegaA / (2 * Math.PI);
        double fth = modes.OrderBy(m => m.Damping).First().FrequencyRatio * fa;
        output.WriteLine($"{p.Mesh!.CellCount} ячеек, {sw.Elapsed.TotalSeconds:F1} с; f = {e?.Frequency:F3} Гц (теория {fth:F3}), ζ = {e?.Damping:F4}; α max {h.Max(x => x.Alpha) * 180 / Math.PI:F3}°");
        Assert.NotNull(e);
        Assert.Equal(fth, e!.Value.Frequency, 0.05 * fth);
        Assert.True(e.Value.Growth < 0, "ниже границы флаттера колебания должны затухать");
        Assert.InRange(h.Max(x => x.Alpha) * 180 / Math.PI, 0.5, 1.2);
        // ось вращения сетки — упругая ось; положение — по истории
        Assert.Equal(h[^1].Alpha * 180 / Math.PI, f.MotionHistory[^1].AlphaDeg, 9);
        Assert.Equal(h[^1].H, f.MotionHistory[^1].Plunge, 12);
        Assert.Contains("кручение", AeroelasticReports.Response(f, p.Setup));
        // сброс времени забывает конструкцию
        f.ResetTime();
        Assert.Null(f.Structure); Assert.Empty(f.AeroelasticHistory);
    }

    [Fact]
    public void Flutter_GrowsAndStopsAtPitchLimit()
    {
        var p = Coarse(0.75);
        p.Setup.Aeroelastic.MaxPitchDeg = 3;
        var f = new FvSolver(p.Mesh!, p.Setup);
        f.Run(60);
        bool done = f.RunUnsteady(10 * 24);
        var h = f.AeroelasticHistory;
        output.WriteLine($"шагов {h.Count}; {f.AeroelasticStop}");
        Assert.False(done);
        Assert.NotNull(f.AeroelasticStop);
        Assert.Contains("флаттер", f.AeroelasticStop);
        Assert.True(h.Count < 10 * 24);
        Assert.True(Math.Abs(h[^1].Alpha) * 180 / Math.PI > 3);
    }

    [Fact]
    public void CompressibleSolver_AeroelasticSmokeRun()
    {
        var p = CaseTemplates.Find("isogai")!.Create();
        Assert.Equal("64A010", p.Bodies[0].NacaCode);
        Assert.Equal(-2, p.Setup.Aeroelastic.ElasticAxis);
        Assert.Empty(p.Setup.Validate());
        p.Structured.SurfacePoints = 48; p.Structured.NormalLayers = 16; p.Structured.WakePoints = 10;
        p.PrepareMesh();
        var f = new FvSolver(p.Mesh!, p.Setup);
        f.Run(30);
        f.RunUnsteady(5);
        Assert.Equal(5, f.AeroelasticHistory.Count);
        Assert.All(f.AeroelasticHistory, x => Assert.True(double.IsFinite(x.Alpha) && double.IsFinite(x.H)));
        // кручение началось с заданной скорости α̇₀ = θ₀ω_α (нос вверх)
        Assert.True(f.AeroelasticHistory[^1].Alpha > 0);
        // упругая ось — на полхорды впереди носка
        Assert.Equal(-0.5, f.ElasticAxisPoint.X, 9);
    }

    [Fact]
    public void Batch_AeroelasticAndFlutterCommands()
    {
        var p = CaseTemplates.Find("flutter")!.Create();
        Assert.Contains("V* = 0.4", AeroelasticCommands.Status(p));
        string fl = AeroelasticCommands.Flutter(p);
        output.WriteLine(fl);
        Assert.Contains("V*_F = 0.4883", fl);
        Assert.Contains("устойчиво", fl);
        Assert.Contains("V* = 0.55", AeroelasticCommands.Run(p, new[] { "aeroelastic", "vstar", "0.55" }, out bool ch));
        Assert.True(ch);
        Assert.Contains("неустойчиво", AeroelasticCommands.Flutter(p));
        Assert.Throws<ArgumentException>(() => AeroelasticCommands.Run(p, new[] { "aeroelastic", "mu", "-1" }, out _));
        Assert.Equal(20, p.Setup.Aeroelastic.MassRatio); // недопустимое значение не применяется
        Assert.Throws<ArgumentException>(() => AeroelasticCommands.Run(p, new[] { "aeroelastic", "foo", "1" }, out _));
        Assert.Throws<ArgumentException>(() => AeroelasticCommands.Run(p, new[] { "aeroelastic", "mu" }, out _));
        Assert.Throws<ArgumentException>(() => AeroelasticCommands.Run(p, new[] { "aeroelastic", "report" }, out _));
        AeroelasticCommands.Run(p, new[] { "aeroelastic", "off" }, out ch);
        Assert.True(ch); Assert.False(p.Setup.Aeroelastic.Enabled);
        Assert.Contains("выключена", AeroelasticCommands.Status(p));
        AeroelasticCommands.Run(p, new[] { "aeroelastic", "on", "mu", "30", "a", "-0.3", "xa", "0.2", "r2", "0.3", "sigma", "0.5", "vstar", "0.3", "zh", "0.01", "za", "0.02", "pitch0", "2", "plunge0", "0.1", "max", "20" }, out _);
        var a = p.Setup.Aeroelastic;
        Assert.True(a.Enabled);
        Assert.Equal((30.0, -0.3, 0.2, 0.3, 0.5, 0.3, 0.01, 0.02, 2.0, 0.1, 20.0),
            (a.MassRatio, a.ElasticAxis, a.StaticImbalance, a.GyrationRadiusSq, a.FrequencyRatio, a.SpeedIndex, a.DampingPlunge, a.DampingPitch, a.InitialPitchDeg, a.InitialPlunge, a.MaxPitchDeg));

        // пакетный сценарий
        var log = new List<string>();
        var r = new BatchRunner(log.Add) { LogEvery = 0 };
        r.RunScript(string.Join("\n",
            "template flutter", "set structured.surfacepoints 48", "set structured.normallayers 16", "set structured.wakepoints 10",
            "mesh", "flutter", "aeroelastic vstar 0.4", "run 30", "aeroelastic report"));
        output.WriteLine(string.Join("\n", log));
        Assert.Contains(log, l => l.Contains("V*_F = 0.4883"));
        Assert.Contains(log, l => l.Contains("Аэроупругий отклик"));
    }

    /// <summary>
    /// Связанный расчёт на сетке 2688 ячеек: ниже границы флаттера (V* = 0.4) частота и демпфирование отклика
    /// совпадают с p-k-методом (Теодорсен), выше (V* = 0.52) колебания растут.
    /// </summary>
    [SlowFact]
    public void CoupledRun_DampingMatchesPkMethod_AndFlutterAboveBoundary()
    {
        foreach (double v in new[] { 0.4, 0.52 })
        {
            var p = CaseTemplates.Find("flutter")!.Create();
            p.Setup.Aeroelastic.SpeedIndex = v;
            AeroelasticCommands.SetTimeStep(p, 40);
            p.PrepareMesh();
            var f = new FvSolver(p.Mesh!, p.Setup);
            f.Run(200);
            f.RunUnsteady(6 * 40);
            var h = f.AeroelasticHistory;
            var e = ResponseEstimate.From(h.Select(x => x.Time).ToList(), h.Select(x => x.Alpha).ToList(), 0.3)!.Value;
            var rf = p.Setup.Reference;
            double fa = p.Setup.Aeroelastic.Dimensional(rf.Density, rf.Velocity, rf.Length).OmegaA / (2 * Math.PI);
            var m = FlutterAnalysis.PK(p.Setup.Aeroelastic, v).OrderBy(x => x.Damping).First();
            output.WriteLine($"V* = {v}: f = {e.Frequency:F4} Гц (p-k {m.FrequencyRatio * fa:F4}), ζ = {e.Damping:F4} (p-k {m.Damping:F4})");
            Assert.Equal(m.FrequencyRatio * fa, e.Frequency, 0.03 * e.Frequency);
            if (v < 0.45) Assert.Equal(m.Damping, e.Damping, 0.015);
            else Assert.True(e.Damping < 0);
        }
    }

    /// <summary>Качание NACA 0012 в несжимаемом потоке: амплитуда и фаза Cl по сравнению с точной теорией Теодорсена.</summary>
    [SlowFact]
    public void IncompressiblePitching_MatchesTheodorsen()
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Structured.SurfacePoints = 120; p.Structured.NormalLayers = 40; p.Structured.WakePoints = 24;
        p.Setup.Solver = SolverKind.PressureBasedIncompressible; p.Setup.Material.Density = 1.225;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        foreach (var bc in p.Setup.Boundaries.Where(b => b.Type == BcType.PressureFarfield)) { bc.Velocity = 30; bc.FlowAngleDeg = 0; }
        p.UpdateReference();
        p.Setup.Controls.CflMax = 1e4;
        var s0 = new FvSolver(p.Mesh!, p.Setup); s0.Run(200);
        foreach (double k in new[] { 0.1, 0.3 })
        {
            var m = p.Setup.Motion;
            m.Enabled = true; m.PitchAmplitudeDeg = 1; m.Pivot = new Vec2(0.25, 0);
            m.Frequency = MotionSettings.FrequencyFor(k, 1, p.Setup.Reference.Velocity);
            int perPeriod = 48;
            p.Setup.Unsteady.Enabled = true; p.Setup.Unsteady.TimeStep = 1 / (m.Frequency * perPeriod);
            p.Setup.Unsteady.InnerIterations = 25; p.Setup.Unsteady.InnerTolerance = 1e-4;
            var f = new FvSolver(p.Mesh!, p.Setup);
            f.ImportState(s0.ExportState());
            f.RunUnsteady(3 * perPeriod);
            var cl = f.TimeHistory.Skip(2 * perPeriod).Select(x => x.Forces.Cl).ToList();
            var (amp, ph) = MotionTests.Harmonic(cl, perPeriod);
            var th = MotionTests.Theodorsen(k);
            var ratio = th.Circ + th.NonCirc;
            double ampTh = ratio.Magnitude * Math.PI / 180;
            output.WriteLine($"k = {k}: амплитуда Cl {amp:F5} (теория {ampTh:F5}), фаза {ph * 180 / Math.PI:F2}° (теория {ratio.Phase * 180 / Math.PI:F2}°)");
            // толщина 12 % увеличивает наклон dCl/dα на ~9 %: амплитуда в пределах 6 %, фаза — 7°
            Assert.InRange(amp / ampTh, 0.96, 1.08);
            Assert.InRange((ph - ratio.Phase) * 180 / Math.PI, -7, 7);
        }
    }
}
