using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Этап 29: пристенные функции (закон стенки Сполдинга) для SA, k-ω SST и k-ε; стандартная и реализуемая k-ε.
/// Проверки: закон стенки, выбор обработки у стенки, трение турбулентной пластины по Уайту на сетке с y⁺ ≈ 80,
/// профиль NACA 0012 на сетке с y⁺ ≈ 50.
/// </summary>
public class WallFunctionStage29Tests(ITestOutputHelper output)
{
    // ================= закон стенки =================

    [Theory]
    [InlineData(0.5)]
    [InlineData(3)]
    [InlineData(11)]
    [InlineData(25)]
    [InlineData(40)]
    public void WallLaw_UPlusInvertsYPlus(double uPlus)
    {
        double yPlus = WallLaw.YPlus(uPlus);
        Assert.Equal(uPlus, WallLaw.UPlusOfYPlus(yPlus), 8);
        // R = u⁺·y⁺ — число Рейнольдса по скорости в центре ячейки
        Assert.Equal(uPlus, WallLaw.UPlus(uPlus * yPlus), 8);
        // производная — по конечной разности
        double h = 1e-5 * Math.Max(uPlus, 1);
        double fd = (WallLaw.YPlus(uPlus + h) - WallLaw.YPlus(uPlus - h)) / (2 * h);
        Assert.InRange(WallLaw.DyPlusDuPlus(uPlus) / fd, 1 - 1e-6, 1 + 1e-6);
    }

    [Fact]
    public void WallLaw_SublayerAndLogLayerAsymptotes()
    {
        // вязкий подслой: u⁺ = y⁺
        Assert.Equal(1.0, WallLaw.UPlusOfYPlus(1.0), 2);
        Assert.Equal(Math.Sqrt(2.0), WallLaw.UPlus(2.0), 2);
        // логарифмический слой: u⁺ = ln(y⁺)/κ + B
        foreach (double yp in new[] { 100.0, 300.0, 1000.0, 1e4 })
            Assert.InRange(WallLaw.UPlusOfYPlus(yp) / (Math.Log(yp) / WallLaw.Kappa + WallLaw.B), 0.98, 1.02);
        Assert.Equal(0, WallLaw.UPlus(0));
    }

    [Fact]
    public void WallLaw_EffectiveViscosityAndFrictionVelocity()
    {
        double mu = 1.8e-5, rho = 1.2, nu = mu / rho, y = 1e-3;
        // подслой: μ_w = μ
        Assert.Equal(mu, WallLaw.EffectiveViscosity(mu, rho, 1e-3, y), 10);
        // логарифмический слой: μ_w·u/y = ρu_τ², u_τ = u/u⁺
        double u = 30;
        double muW = WallLaw.EffectiveViscosity(mu, rho, u, y), ut = WallLaw.FrictionVelocity(nu, u, y);
        Assert.True(muW > 3 * mu);
        Assert.Equal(rho * ut * ut, muW * u / y, 6);
        double yPlus = ut * y / nu;
        Assert.InRange(yPlus, 30, 300);
        Assert.Equal(u / ut, WallLaw.UPlusOfYPlus(yPlus), 6);
    }

    // ================= выбор обработки у стенки =================

    [Fact]
    public void WallTreatment_ActiveForSaSstAndHighReKEpsilonOnly()
    {
        var s = new FlowSetup { WallTreatment = WallTreatment.WallFunctions };
        foreach (var m in Enum.GetValues<ViscousModel>())
        {
            s.Viscous = m;
            Assert.Equal(m is ViscousModel.SpalartAllmaras or ViscousModel.KOmegaSst, s.WallFunctionsActive);
        }
        // низкорейнольдсовая k-ε и переход — всегда до стенки; стандартная и реализуемая k-ε — всегда с пристенными функциями
        s.Viscous = ViscousModel.KEpsilon;
        s.WallTreatment = WallTreatment.Resolved;
        Assert.False(s.WallFunctionsActive);
        foreach (var v in new[] { KEpsilonVariant.Standard, KEpsilonVariant.Realizable })
        {
            s.KEpsilonVariant = v;
            Assert.True(s.WallFunctionsActive);
            Assert.True(s.HighReKEpsilon);
            Assert.False(s.WallTreatmentSelectable);
        }
        s.Viscous = ViscousModel.SpalartAllmaras;
        Assert.False(s.WallFunctionsActive);
        Assert.True(s.WallTreatmentSelectable);
    }

    [Fact]
    public void Solver_WallFunctionsFollowSetup()
    {
        var p = CaseTemplates.Find("rans-sa-wf")!.Create();
        p.Structured.SurfacePoints = 60; p.Structured.NormalLayers = 20; p.Structured.WakePoints = 12;
        p.PrepareMesh();
        Assert.True(new FvSolver(p.Mesh!, p.Setup).WallFunctions);
        p.Setup.WallTreatment = WallTreatment.Resolved;
        Assert.False(new FvSolver(p.Mesh!, p.Setup).WallFunctions);
        p.Setup.Viscous = ViscousModel.KEpsilon;
        Assert.False(new FvSolver(p.Mesh!, p.Setup).WallFunctions);
        p.Setup.KEpsilonVariant = KEpsilonVariant.Standard;
        Assert.True(new FvSolver(p.Mesh!, p.Setup).WallFunctions);
        p.Setup.Viscous = ViscousModel.Laminar;
        Assert.False(new FvSolver(p.Mesh!, p.Setup).WallFunctions);
    }

    [Fact]
    public void Project_SavesWallTreatmentAndVariant()
    {
        var p = CaseTemplates.Find("rans-ke-wf")!.Create();
        p.Setup.WallTreatment = WallTreatment.WallFunctions;
        string path = Path.Combine(Path.GetTempPath(), $"a2d-wf-{Guid.NewGuid():N}.a2d");
        try
        {
            CaseIO.Save(path, p);
            var q = CaseIO.Load(path);
            Assert.Equal(KEpsilonVariant.Realizable, q.Setup.KEpsilonVariant);
            Assert.Equal(WallTreatment.WallFunctions, q.Setup.WallTreatment);
            Assert.True(q.Setup.WallFunctionsActive);
        }
        finally { File.Delete(path); }
    }

    [Theory]
    [InlineData("sa", ViscousModel.SpalartAllmaras, WallTreatment.Resolved, KEpsilonVariant.LowReynolds)]
    [InlineData("sa-wf", ViscousModel.SpalartAllmaras, WallTreatment.WallFunctions, KEpsilonVariant.LowReynolds)]
    [InlineData("SST-WF", ViscousModel.KOmegaSst, WallTreatment.WallFunctions, KEpsilonVariant.LowReynolds)]
    [InlineData("ke", ViscousModel.KEpsilon, WallTreatment.Resolved, KEpsilonVariant.LowReynolds)]
    [InlineData("ke-std", ViscousModel.KEpsilon, WallTreatment.Resolved, KEpsilonVariant.Standard)]
    [InlineData("ke-realizable", ViscousModel.KEpsilon, WallTreatment.Resolved, KEpsilonVariant.Realizable)]
    public void Console_ViscousModelWithVariant(string text, ViscousModel model, WallTreatment wall, KEpsilonVariant variant)
    {
        var s = new FlowSetup();
        CommandSyntax.ApplyModel(s, text);
        Assert.Equal(model, s.Viscous);
        Assert.Equal(wall, s.WallTreatment);
        Assert.Equal(variant, s.KEpsilonVariant);
        Assert.Throws<ArgumentException>(() => CommandSyntax.ApplyModel(s, "ke-wf"));
        Assert.Throws<ArgumentException>(() => CommandSyntax.ApplyModel(s, "laminar-wf"));
    }

    [Fact]
    public void Batch_ViscousCommandSetsWallFunctions()
    {
        var b = new BatchRunner();
        b.Execute("template rans-sa");
        b.Execute("viscous sst-wf");
        Assert.Equal(ViscousModel.KOmegaSst, b.Project.Setup.Viscous);
        Assert.True(b.Project.Setup.WallFunctionsActive);
        b.Execute("viscous ke-rlz");
        Assert.Equal(KEpsilonVariant.Realizable, b.Project.Setup.KEpsilonVariant);
    }

    [Fact]
    public void Wizard_LargeYPlusTurnsOnWallFunctions()
    {
        var w = new WizardSettings { Model = ViscousModel.SpalartAllmaras, Reynolds = 6e6, Mach = 0.15, TargetYPlus = 50 };
        var p = TaskWizard.Create(w);
        Assert.True(p.Setup.WallFunctionsActive);
        Assert.InRange(p.Structured.FirstCellHeight, 1e-4, 1e-3);
        w.Model = ViscousModel.KEpsilon;
        Assert.Equal(KEpsilonVariant.Realizable, TaskWizard.Create(w).Setup.KEpsilonVariant);
        w.TargetYPlus = 1;
        Assert.False(TaskWizard.Create(w).Setup.WallFunctionsActive);
        w.Model = ViscousModel.TransitionSst; w.TargetYPlus = 50;
        Assert.False(TaskWizard.Create(w).Setup.WallFunctionsActive);
    }

    [Fact]
    public void ModelInfo_YPlusAdviceConstantsAndShortName()
    {
        var s = new FlowSetup { Viscous = ViscousModel.SpalartAllmaras };
        var fine = new ModelInfo.YPlusInfo(0.8, 0.5, false, 100);
        var log = new ModelInfo.YPlusInfo(80, 50, false, 100);
        var buffer = new ModelInfo.YPlusInfo(12, 8, false, 100);
        var tooBig = new ModelInfo.YPlusInfo(600, 400, false, 100);
        Assert.True(ModelInfo.YPlusAdvice(s, fine).Ok);
        var (text, ok) = ModelInfo.YPlusAdvice(s, log);
        Assert.False(ok);
        Assert.Contains("включите пристенные функции", text);
        Assert.Equal("SA", ModelInfo.ShortName(s));

        s.WallTreatment = WallTreatment.WallFunctions;
        Assert.True(ModelInfo.YPlusAdvice(s, fine).Ok);   // закон Сполдинга работает и в подслое
        Assert.True(ModelInfo.YPlusAdvice(s, buffer).Ok);
        Assert.True(ModelInfo.YPlusAdvice(s, log).Ok);
        Assert.False(ModelInfo.YPlusAdvice(s, tooBig).Ok);
        Assert.Equal("SA + закон стенки", ModelInfo.ShortName(s));
        Assert.Contains(ModelInfo.Constants(s), c => c.Symbol == "κ" && c.Value == 0.41);

        s.Viscous = ViscousModel.KEpsilon;
        Assert.Contains("Низкорейнольдсовая", ModelInfo.YPlusAdvice(s, log).Text);
        Assert.Equal("k-ε (АКН)", ModelInfo.ShortName(s));
        Assert.DoesNotContain(ModelInfo.Constants(s), c => c.Symbol == "κ");
        s.KEpsilonVariant = KEpsilonVariant.Standard;
        Assert.True(ModelInfo.YPlusAdvice(s, log).Ok);
        Assert.False(ModelInfo.YPlusAdvice(s, buffer).Ok); // без демпфирования — не в буферном слое
        Assert.Contains(ModelInfo.Constants(s), c => c.Symbol == "C_ε2" && c.Value == 1.92);
        Assert.Equal("k-ε стандартная", ModelInfo.ShortName(s));
        s.KEpsilonVariant = KEpsilonVariant.Realizable;
        Assert.Contains(ModelInfo.Constants(s), c => c.Symbol == "A₀");
        Assert.Equal("k-ε реализуемая", ModelInfo.ShortName(s));

        s.Viscous = ViscousModel.TransitionSst;
        Assert.Contains("перехода", ModelInfo.YPlusAdvice(s, log).Text);
    }

    // ================= турбулентная пластина =================

    /// <summary>Пластина длиной 2 м, Re = 5·10⁶ на метр, M = 0.2; 80×30 ячеек, сгущение 1.2 — y⁺ пристенных ячеек 70–95.</summary>
    private static (FvSolver Solver, Project Project) FlatPlate(string model, double tu, double ratio)
    {
        var p = new Project { MeshKind = MeshKind.Channel };
        var c = p.Channel;
        c.Length = 2; c.Height = 1; c.Nx = 80; c.Ny = 30; c.WallGrowth = 1.2; c.BumpHeight = 0;
        p.Mesh = p.BuildMesh();
        var s = p.Setup;
        s.Boundaries.Clear(); p.SyncBoundaries();
        CommandSyntax.ApplyModel(s, model);
        double T = 300, M = 0.2, V = M * Math.Sqrt(s.Material.Gamma * s.Material.R * T);
        double rho = 5e6 * s.Material.Mu(T) / V;
        foreach (var b in s.Boundaries)
        {
            b.Velocity = V; b.Temperature = T; b.Pressure = rho * s.Material.R * T;
            b.TurbViscosityRatio = ratio; b.TurbIntensity = tu;
        }
        s.Bc("top-wall")!.Type = BcType.Symmetry;
        p.UpdateReference();
        s.Reference.Length = 1; s.Reference.Area = 1;
        s.ForceZones.Add("bottom-wall");
        s.ConvergenceCriterion = 1e-5;
        return (new FvSolver(p.Mesh, s), p);
    }

    /// <summary>
    /// Трение турбулентной пластины с пристенными функциями на сетке с y⁺ ≈ 80 (до стенки нужно y⁺ ≈ 1 — сетка
    /// в 2.5 раза больше по высоте и в разы дольше расчёт) — в пределах 12 % от корреляции Уайта 0.455/ln²(0.06·Re_x).
    /// </summary>
    [Trait("Category", "Heavy")]
    [Theory]
    [InlineData("sa-wf", 0.1, 3)]
    [InlineData("sst-wf", 0.1, 0.1)]   // малая Tu набегающего потока: ω у стенки — по k, расчёт без откатов
    [InlineData("ke-std", 0.2, 1)]
    [InlineData("ke-rlz", 0.2, 1)]
    public void FlatPlate_WallFunctions_MatchWhite(string model, double tu, double ratio)
    {
        var (f, p) = FlatPlate(model, tu, ratio);
        Assert.True(f.WallFunctions);
        bool ok = f.Run(900);
        var m = p.Mesh!;
        var zone = m.FindZone("bottom-wall")!;
        foreach (double x in new[] { 0.25, 0.5, 1.0, 1.5 })
        {
            int fa = m.ZoneFaces(zone.Id).OrderBy(i => Math.Abs(m.FaceCenter[i].X - x)).First();
            var (tau, yp) = f.WallShear(fa);
            double cf = tau / p.Setup.Reference.DynamicPressure, rex = 5e6 * m.FaceCenter[fa].X;
            double white = 0.455 / Math.Pow(Math.Log(0.06 * rex), 2);
            output.WriteLine($"{model}: x = {m.FaceCenter[fa].X:F3}, Cf = {cf:F5}, Уайт {white:F5}, отношение {cf / white:F3}, y⁺ = {yp:F1}");
            Assert.InRange(yp, 30, 300);
            Assert.InRange(cf / white, 0.88, 1.12);
        }
        output.WriteLine($"итераций {f.Iteration}, откатов {f.RollBacks}, останов: {f.StopReason}");
        Assert.True(ok, "Расчёт не сошёлся");
        Assert.InRange(f.RollBacks, 0, 2);
    }

    /// <summary>
    /// NACA 0012, M = 0.15, Re = 6·10⁶ с пристенными функциями (шаблон rans-sa-wf, y⁺ ≈ 50, 9600 ячеек):
    /// сходится за ~100 итераций, Cd в пределах 15 % от эталона NASA TMR 0.0081 (до стенки).
    /// </summary>
    [Trait("Category", "Heavy")]
    [Theory]
    [InlineData("rans-sa-wf")]
    [InlineData("rans-ke-wf")]
    public void Naca0012_WallFunctionTemplates(string id)
    {
        var p = CaseTemplates.Find(id)!.Create();
        p.PrepareMesh();
        var f = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(f.WallFunctions);
        bool ok = f.Run(p.IterationsToRun);
        var fc = f.Forces();
        var yp = f.ForceFaces().Select(fa => f.WallShear(fa).YPlus).OrderBy(v => v).ToList();
        output.WriteLine($"{id}: ячеек {p.Mesh!.CellCount}, Cd = {fc.Cd:F5} (давление {fc.CdPressure:F5}, трение {fc.CdViscous:F5}), " +
                         $"итераций {f.Iteration}, y⁺ медиана {yp[yp.Count / 2]:F1}, останов: {f.StopReason}");
        Assert.True(ok, "Расчёт не сошёлся");
        Assert.InRange(yp[yp.Count / 2], 30, 100);
        Assert.InRange(fc.Cd, 0.0081 * 0.95, 0.0081 * 1.15);
        Assert.InRange(Math.Abs(fc.Cl), 0, 2e-3);
    }
}
