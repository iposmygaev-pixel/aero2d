using Aero2D.Core.Case;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Этап 26: модель k-ε, уравнение энергии в несжимаемом решателе, сведения о моделях.</summary>
public class PhysicsStage26Tests(ITestOutputHelper output)
{
    // ================= уравнение энергии (несжимаемый решатель) =================

    /// <summary>Ламинарная пластина, несжимаемый решатель, Re_L = 10⁵; стенка — по <paramref name="wall"/>.</summary>
    private static (Mesh2D Mesh, FlowSetup Setup) HeatedPlate(double pr, Action<BoundaryCondition> wall, bool energy = true)
    {
        var m = SolverTests.FlatPlateMesh(80, 50, 0.5, 1.14, out _);
        double Re = 1e5, U = 1;
        var s = new FlowSetup { Solver = SolverKind.PressureBasedIncompressible, Viscous = ViscousModel.Laminar, EnergyEquation = energy };
        s.Material.ViscosityLaw = ViscosityLaw.Constant;
        s.Material.Density = 1; s.Material.Viscosity = U / Re; s.Material.Prandtl = pr; s.Material.SpecificHeat = 1000;
        var inl = new BoundaryCondition { Zone = "inlet", Type = BcType.VelocityInlet, Velocity = U, Temperature = 300 };
        s.Boundaries.Add(inl);
        s.Boundaries.Add(new BoundaryCondition { Zone = "outlet", Type = BcType.PressureOutlet, Pressure = 0, Temperature = 300 });
        s.Boundaries.Add(new BoundaryCondition { Zone = "top", Type = BcType.PressureOutlet, Pressure = 0, Temperature = 300 });
        s.Boundaries.Add(new BoundaryCondition { Zone = "sym", Type = BcType.Symmetry });
        var plate = new BoundaryCondition { Zone = "plate", Type = BcType.Wall };
        wall(plate);
        s.Boundaries.Add(plate);
        s.ComputeReferenceFrom(inl);
        s.Reference.Temperature = 300;
        s.Controls.CflMax = 1e4; s.Controls.CflRamp = 1.25; s.Controls.FirstOrderIterations = 20;
        s.Methods.VenkatK = 20;
        return (m, s);
    }

    /// <summary>
    /// Изотермическая пластина (Польгаузен): Nu_x = 0.332·Re_x^½·Pr^⅓ при Pr ≥ 0.6; поле температуры — четвёртая
    /// переменная, теплообмен (q, Nu) считается и для несжимаемого решателя.
    /// </summary>
    [Theory]
    [InlineData(0.72)]
    [InlineData(7.0)]
    public void IncompressibleEnergy_IsothermalPlate_Pohlhausen(double pr)
    {
        var (m, s) = HeatedPlate(pr, b => { b.Thermal = WallThermal.Temperature; b.WallTemperature = 310; });
        var solver = new FvSolver(m, s);
        Assert.Equal(4, solver.Flow.NFlow);
        Assert.Equal("energy", solver.Flow.EquationNames[3]);
        Assert.True(solver.SolvesEnergy);
        solver.Run(150);
        double lam = solver.HeatCapacity * s.Material.Viscosity / pr;
        double worst = 0;
        foreach (var f in m.ZoneFaces(m.FindZone("plate")!.Id))
        {
            double x = m.FaceCenter[f].X;
            if (x < 0.2 || x > 0.9) continue;
            var (q, tw) = solver.WallHeatFlux(f);
            Assert.Equal(310, tw, 9);
            double nu = q * x / (lam * 10), exact = 0.332 * Math.Sqrt(1e5 * x) * Math.Cbrt(pr);
            worst = Math.Max(worst, Math.Abs(nu / exact - 1));
        }
        output.WriteLine($"Pr = {pr}: наибольшее отклонение Nu_x от Польгаузена {worst:P2}, итераций {solver.Iteration}");
        Assert.True(worst < 0.05, $"Nu_x отличается от решения Польгаузена на {worst:P1}");
        // температура в потоке — между температурами входа и стенки
        for (int c = 0; c < m.CellCount; c++) Assert.InRange(solver.TemperatureAt(c), 299.99, 310.01);
        Assert.True(solver.ZoneHeatFlow("plate") > 0);
    }

    /// <summary>
    /// Заданный тепловой поток (Nu_x = 0.453·Re_x^½·Pr^⅓) и теплоизолированная стенка (T всюду равна температуре входа);
    /// без уравнения энергии переменных три и температура постоянна.
    /// </summary>
    [Fact]
    public void IncompressibleEnergy_HeatFluxAdiabaticAndOff()
    {
        var (m, s) = HeatedPlate(0.72, b => { b.Thermal = WallThermal.HeatFlux; b.WallHeatFlux = 50; });
        var solver = new FvSolver(m, s);
        solver.Run(150);
        double lam = solver.HeatCapacity * s.Material.Viscosity / 0.72, worst = 0;
        foreach (var f in m.ZoneFaces(m.FindZone("plate")!.Id))
        {
            double x = m.FaceCenter[f].X;
            if (x < 0.2 || x > 0.9) continue;
            var (q, tw) = solver.WallHeatFlux(f);
            Assert.Equal(50, q, 9);
            double nu = q * x / (lam * (tw - 300)), exact = 0.453 * Math.Sqrt(1e5 * x) * Math.Cbrt(0.72);
            worst = Math.Max(worst, Math.Abs(nu / exact - 1));
        }
        output.WriteLine($"поток: отклонение Nu_x {worst:P2}");
        Assert.True(worst < 0.06, $"Nu_x при заданном потоке отличается на {worst:P1}");
        var csv = PlotData.WallCsv(solver, "plate");
        Assert.StartsWith("x;y;Cp;Cf;q;Tw", csv);

        var (m2, s2) = HeatedPlate(0.72, b => b.Thermal = WallThermal.Adiabatic);
        var adi = new FvSolver(m2, s2);
        adi.Run(60);
        for (int c = 0; c < m2.CellCount; c++) Assert.Equal(300, adi.TemperatureAt(c), 4);

        var (m3, s3) = HeatedPlate(0.72, b => { b.Thermal = WallThermal.Temperature; b.WallTemperature = 310; }, energy: false);
        var off = new FvSolver(m3, s3);
        Assert.Equal(3, off.Flow.NFlow);
        Assert.False(off.SolvesEnergy);
        off.Run(5);
        Assert.Equal(288.15, off.TemperatureAt(0));
        Assert.Equal(0, off.WallHeatFlux(m3.ZoneFaces(m3.FindZone("plate")!.Id).First()).Q);
    }

    /// <summary>
    /// Шаблон «cylinder-heat-inc»: среднее Nu нагретого цилиндра при Re = 40 в несжимаемой постановке совпадает с
    /// эталоном сжимаемого шаблона (3.05…3.45); опорная температура для St и Nu — температура набегающего потока.
    /// </summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void IncompressibleEnergy_HeatedCylinderTemplate()
    {
        var p = CaseTemplates.Find("cylinder-heat-inc")!.Create();
        Assert.True(p.Setup.EnergyEquation);
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        Assert.Equal(300, p.Setup.Reference.Temperature, 9);
        Assert.Empty(p.Setup.Validate());
        var s = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(s.Run(p.IterationsToRun));
        double lam = s.ReferenceConductivity;
        Assert.Equal(1004.675 * (1.0 / 40) / 0.72, lam, 9);
        double nu = s.ZoneHeatFlow(p.Bodies[0].Zone) / (Math.PI * lam * 30);
        // локальные St, Nu в точке торможения — через опорные величины
        var zf = p.Mesh!.ZoneFaces(p.Mesh.FindZone(p.Bodies[0].Zone)!.Id).OrderBy(f => p.Mesh.FaceCenter[f].X).First();
        var (q, tw) = s.WallHeatFlux(zf);
        var (st, nuLoc) = s.HeatTransferNumbers(q, tw);
        Assert.Equal(q / (lam * 30), nuLoc, 9);
        Assert.True(st > 0);
        output.WriteLine($"Nu = {nu:F3}, Nu в точке торможения {nuLoc:F3}, Cd = {s.Forces().Cd:F3}, итераций {s.Iteration}");
        Assert.InRange(nu, 3.05, 3.45);
        Assert.InRange(s.Forces().Cd, 1.45, 1.7);
    }

    [Fact]
    public void EnergyEquation_ValidationAndPersistence()
    {
        var s = new FlowSetup { Solver = SolverKind.PressureBasedIncompressible, Viscous = ViscousModel.Laminar, EnergyEquation = true };
        s.Boundaries.Add(new BoundaryCondition { Zone = "inlet", Type = BcType.VelocityInlet, Velocity = 1, Temperature = -5 });
        s.Material.SpecificHeat = 0;
        var err = s.Validate();
        Assert.Contains(err, e => e.Contains("теплоёмкость"));
        Assert.Contains(err, e => e.Contains("температура должна быть положительной"));
        Assert.True(s.SolvesEnergy);
        s.ComputeReferenceFrom(new BoundaryCondition { Type = BcType.PressureInlet, TotalTemperature = 320, Temperature = 1 });
        Assert.Equal(320, s.Reference.Temperature);
        s.EnergyEquation = false;
        Assert.DoesNotContain(s.Validate(), e => e.Contains("теплоёмкость"));
        Assert.False(s.SolvesEnergy);
        Assert.True(new FlowSetup { Solver = SolverKind.DensityBased }.SolvesEnergy);

        var p = new Project();
        p.Setup.Solver = SolverKind.PressureBasedIncompressible; p.Setup.EnergyEquation = true; p.Setup.Material.SpecificHeat = 4182;
        p.Setup.Viscous = ViscousModel.KEpsilon; p.Setup.Methods.KEpsilonSustainingTerms = false;
        string f = Path.Combine(Path.GetTempPath(), $"aero2d_s26_{Guid.NewGuid():N}.a2d");
        Project back;
        try { CaseIO.Save(f, p); back = CaseIO.Load(f); }
        finally { File.Delete(f); }
        Assert.True(back.Setup.EnergyEquation);
        Assert.Equal(4182, back.Setup.Material.SpecificHeat);
        Assert.Equal(ViscousModel.KEpsilon, back.Setup.Viscous);
        Assert.False(back.Setup.Methods.KEpsilonSustainingTerms);
        Assert.True(new SolutionMethods().KEpsilonSustainingTerms);
    }

    // ================= модель k-ε =================

    [Fact]
    public void KEpsilon_DampingFunctionsAndFreestream()
    {
        // вдали от стенки и при больших Re_t f_μ → 1, f_ε → 1; у стенки обе → 0
        Assert.Equal(1, KEpsilonModel.FMu(double.PositiveInfinity, 1e6), 6);
        Assert.Equal(1, KEpsilonModel.FEps(double.PositiveInfinity, 1e6), 6);
        Assert.True(KEpsilonModel.FMu(1e-3, 100) < 1e-6);
        Assert.True(KEpsilonModel.FEps(1e-3, 100) < 1e-6);
        Assert.Equal(0.7, KEpsilonModel.FEps(double.PositiveInfinity, 0), 6);
        // масштаб времени: k/ε, снизу — колмогоровский √(ν/ε)
        Assert.Equal(2.0, KEpsilonModel.TimeScaleK(2, 1, 1e-5, 0), 12);
        Assert.Equal(Math.Sqrt(1e-5 * 4), KEpsilonModel.TimeScaleK(1e-9, 4, 1e-5, 0), 12);

        var model = new KEpsilonModel();
        Assert.Equal(new[] { "k", "epsilon" }, model.EquationNames);
        Assert.True(model.NeedsWallDistance);
        double nu = 1.5e-5, U = 50;
        foreach (var (tu, ratio) in new[] { (1.0, 10.0), (0.1, 3.0), (5.0, 100.0), (0.1, 0.01) })
        {
            var qt = new double[2];
            model.Freestream(new BoundaryCondition { TurbIntensity = tu, TurbViscosityRatio = ratio }, nu, U, qt);
            Assert.Equal(1.5 * Math.Pow(tu / 100 * U, 2), qt[0], 9);
            // восстановленное μt/μ = C_μ·f_μ·k²/(ν·ε) совпадает с заданным
            double rt = qt[0] * qt[0] / (nu * qt[1]);
            Assert.Equal(ratio, KEpsilonModel.Cmu * KEpsilonModel.FMu(double.PositiveInfinity, rt) * rt, ratio * 1e-6);
        }
        // стенка: k = 0, ε = 2ν·k₁/d²
        var w = new double[] { 5, 5 };
        ((ITurbulenceModel)model).WallValue(w, new double[] { 0.02, 1 }, nu, 1e-5);
        Assert.Equal(0, w[0]);
        Assert.Equal(2 * nu * 0.02 / 1e-10, w[1], 6);
    }

    [Fact]
    public void KEpsilon_RegistrySyntaxAndFields()
    {
        var s = new FlowSetup { Viscous = ViscousModel.KEpsilon };
        Assert.IsType<KEpsilonModel>(TurbulenceModels.Create(s));
        Assert.True(((KEpsilonModel)TurbulenceModels.Create(s)!).Sustaining);
        s.Methods.KEpsilonSustainingTerms = false;
        Assert.False(((KEpsilonModel)TurbulenceModels.Create(s)!).Sustaining);
        Assert.True(s.IsTurbulent);
        Assert.True(s.HasKineticEnergy);
        Assert.False(s.IsSst);
        foreach (var k in new[] { "ke", "kepsilon", "k-epsilon", "KE" }) Assert.Equal(ViscousModel.KEpsilon, CommandSyntax.ParseModel(k));
        s.Boundaries.Add(new BoundaryCondition { Zone = "ff", Type = BcType.PressureFarfield, TurbIntensity = 0 });
        Assert.Contains(s.Validate(), e => e.Contains("интенсивность турбулентности"));
        Assert.Equal("Скорость диссипации ε, м²/с³", Fields.Title(FieldKind.TurbulentDissipation));
        Assert.Equal("TurbulentDissipation", Fields.SidsName(FieldKind.TurbulentDissipation));
        Assert.True(Fields.NeedsSolution(FieldKind.TurbulentDissipation));
        var w = new WizardSettings { Model = ViscousModel.KEpsilon };
        var p = TaskWizard.Create(w);
        Assert.All(p.Setup.Boundaries.Where(b => ModelInfo.IsInflow(b.Type)), b => { Assert.Equal(1, b.TurbIntensity); Assert.Equal(10, b.TurbViscosityRatio); });
        Assert.Contains("k-ε", TaskWizard.Name(w));
    }

    /// <summary>Короткий расчёт k-ε на пластине: поля k и ε положительны, ε доступна в постобработке, результат не зависит от числа потоков.</summary>
    [Fact]
    public void KEpsilon_ShortRunFieldsAndThreads()
    {
        double[] Run(int threads, out FvSolver solver)
        {
            var p = CaseTemplates.FlatPlate(tu: 1, viscosityRatio: 10, model: ViscousModel.KEpsilon, nx: 30);
            p.Channel.Ny = 24;
            p.Setup.Controls.Threads = threads;
            solver = new FvSolver(p.PrepareMesh(), p.Setup);
            solver.Run(25);
            return solver.W;
        }
        var a = Run(1, out var s1);
        var b = Run(3, out _);
        Assert.Equal(a, b);
        Assert.True(Fields.Available(s1, FieldKind.TurbulentDissipation));
        Assert.False(Fields.Available(s1, FieldKind.SpecificDissipationRate));
        var eps = Fields.CellValues(s1.Mesh, s1, FieldKind.TurbulentDissipation);
        var k = Fields.CellValues(s1.Mesh, s1, FieldKind.TurbulentKineticEnergy);
        Assert.All(eps, e => Assert.True(e > 0 && double.IsFinite(e)));
        Assert.All(k, x => Assert.True(x >= 0 && double.IsFinite(x)));
        Assert.True(Enumerable.Range(0, s1.Mesh.CellCount).Max(c => s1.MuT[c] / s1.Mu[c]) > 1);
    }

    /// <summary>
    /// Турбулентная пластина Re_x = 5·10⁶ (Tu = 1 %, μt/μ = 10, поддерживающие члены): Cf в пределах 5 % от корреляции
    /// Уайта 0.455/ln²(0.06·Re_x), расчёт сходится по невязкам.
    /// </summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void KEpsilon_TurbulentFlatPlate_SkinFriction()
    {
        var p = new Project { MeshKind = MeshKind.Channel };
        var c = p.Channel;
        c.Length = 2; c.Height = 1; c.Nx = 80; c.Ny = 60; c.WallGrowth = 1.2; c.BumpHeight = 0;
        p.Mesh = p.BuildMesh();
        var s = p.Setup;
        s.Boundaries.Clear(); p.SyncBoundaries();
        s.Viscous = ViscousModel.KEpsilon;
        double T = 300, M = 0.2, V = M * Math.Sqrt(s.Material.Gamma * s.Material.R * T);
        double rho = 5e6 * s.Material.Mu(T) / V, pr = rho * s.Material.R * T;
        foreach (var b in s.Boundaries) { b.Velocity = V; b.Temperature = T; b.Pressure = pr; b.TurbViscosityRatio = 10; b.TurbIntensity = 1; }
        s.Bc("top-wall")!.Type = BcType.Symmetry;
        p.UpdateReference();
        s.Reference.Length = 1; s.Reference.Area = 1;
        s.ForceZones.Add("bottom-wall");
        s.ConvergenceCriterion = 1e-5;
        var f = new FvSolver(p.Mesh, s);
        f.Run(900);
        var m = p.Mesh;
        var zone = m.FindZone("bottom-wall")!;
        foreach (double x in new[] { 0.25, 0.5, 1.0, 1.5 })
        {
            int fa = m.ZoneFaces(zone.Id).OrderBy(i => Math.Abs(m.FaceCenter[i].X - x)).First();
            double cf = f.WallShear(fa).TauW / s.Reference.DynamicPressure, rex = 5e6 * m.FaceCenter[fa].X;
            double white = 0.455 / Math.Pow(Math.Log(0.06 * rex), 2);
            output.WriteLine($"x = {m.FaceCenter[fa].X:F3}: Cf = {cf:F5}, Уайт {white:F5}");
            Assert.InRange(cf / white, 0.95, 1.05);
        }
        output.WriteLine($"итераций {f.Iteration}, останов: {f.StopReason}");
        Assert.True(f.Iteration < 900, "расчёт не сошёлся по невязкам");
    }

    /// <summary>Шаблон «rans-ke»: NACA 0012, M = 0.15, Re = 6·10⁶ — Cd близок к SST на той же сетке (≈ 0.0090) и к эталону TMR 0.0081.</summary>
    [SlowFact]
    public void KEpsilon_Naca0012Template()
    {
        var p = CaseTemplates.Find("rans-ke")!.Create();
        Assert.Equal(ViscousModel.KEpsilon, p.Setup.Viscous);
        var f = new FvSolver(p.PrepareMesh(), p.Setup);
        f.Run(p.IterationsToRun);
        var fc = f.Forces();
        output.WriteLine($"Cd = {fc.Cd:F5} (давление {fc.CdPressure:F5}, трение {fc.CdViscous:F5}), Cl = {fc.Cl:F5}, итераций {f.Iteration}, останов: {f.StopReason}");
        Assert.InRange(fc.Cd, 0.0076, 0.0100);
        Assert.InRange(Math.Abs(fc.Cl), 0, 0.005);
        Assert.True(f.Iteration < p.IterationsToRun, "расчёт не сошёлся по силам");
    }

    // ================= сведения о моделях =================

    [Fact]
    public void ModelInfo_InflowTurbulenceAndDerivedValues()
    {
        var p = CaseTemplates.Find("rans-sa")!.Create();
        var s = p.Setup;
        Assert.Equal(5, ModelInfo.EquationCount(s));
        var it = ModelInfo.InflowTurbulence(s)!.Value;
        Assert.True(it.Uniform);
        s.Boundaries[0].TurbViscosityRatio = 7;
        if (s.Boundaries.Count(b => ModelInfo.IsInflow(b.Type)) > 1) Assert.False(ModelInfo.InflowTurbulence(s)!.Value.Uniform);
        int n = ModelInfo.SetInflowTurbulence(s, 2, 5);
        Assert.True(n >= 1);
        Assert.All(s.Boundaries.Where(b => ModelInfo.IsInflow(b.Type)), b => { Assert.Equal(2, b.TurbIntensity); Assert.Equal(5, b.TurbViscosityRatio); });
        Assert.True(ModelInfo.InflowTurbulence(s)!.Value.Uniform);

        // производные значения — те же, что задаёт решатель
        foreach (var m in new[] { ViscousModel.SpalartAllmaras, ViscousModel.KOmegaSst, ViscousModel.KEpsilon, ViscousModel.TransitionSst })
        {
            s.Viscous = m;
            var fv = ModelInfo.FreestreamTurbulence(s);
            Assert.Equal(ModelInfo.TurbulenceEquations(m), fv.Count);
            var solver = new FvSolver(p.PrepareMesh(), s);
            for (int i = 0; i < fv.Count; i++) Assert.Equal(solver.FreestreamValue(solver.Flow.NFlow + i), fv[i].Value, Math.Abs(fv[i].Value) * 1e-9);
            Assert.DoesNotContain(fv, v => ModelInfo.VariableLabel(v.Name) == v.Name);
            Assert.NotEmpty(ModelInfo.Constants(m));
        }
        Assert.Equal((1.0, 10.0), ModelInfo.Recommended(ViscousModel.KEpsilon));
        Assert.Null(ModelInfo.Recommended(ViscousModel.TransitionSst));
        s.Viscous = ViscousModel.Laminar;
        Assert.Empty(ModelInfo.FreestreamTurbulence(s));
        Assert.Empty(ModelInfo.Constants(ViscousModel.Laminar));
        Assert.Equal(4, ModelInfo.EquationCount(s));
        s.Solver = SolverKind.PressureBasedIncompressible;
        Assert.Equal(3, ModelInfo.EquationCount(s));
        s.EnergyEquation = true;
        Assert.Equal(4, ModelInfo.EquationCount(s));
        Assert.Equal(ModelInfo.Order.Length, Enum.GetValues<ViscousModel>().Length);
        Assert.All(ModelInfo.Order, m => Assert.False(string.IsNullOrEmpty(ModelInfo.Summary(m))));
    }

    [Fact]
    public void ModelInfo_WallYPlusEstimateAndSolution()
    {
        var p = CaseTemplates.Find("rans-sa")!.Create();
        var mesh = p.PrepareMesh();
        var est = ModelInfo.WallYPlus(p.Setup, mesh)!.Value;
        Assert.False(est.FromSolution);
        Assert.True(est.Faces > 50);
        // шаблон строит сетку под y⁺ ≈ 1 по высоте первой ячейки; центр ячейки — около половины
        Assert.InRange(est.Median, 0.05, 1.5);
        Assert.True(est.Max >= est.Median);
        var solver = new FvSolver(mesh, p.Setup);
        solver.Run(3);
        var sol = ModelInfo.WallYPlus(p.Setup, mesh, solver)!.Value;
        Assert.True(sol.FromSolution);
        Assert.Equal(est.Faces, sol.Faces);
        p.Setup.Viscous = ViscousModel.Inviscid;
        Assert.Null(ModelInfo.WallYPlus(p.Setup, mesh));
    }
}
