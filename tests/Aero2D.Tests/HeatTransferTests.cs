using Aero2D.Core.Case;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Теплообмен: тепловые условия на стенке, тепловой поток, числа Стантона и Нуссельта.</summary>
public class HeatTransferTests
{
    private readonly ITestOutputHelper _out;
    public HeatTransferTests(ITestOutputHelper o) => _out = o;

    private const double H = 0.01, Mu = 1.8e-5;

    /// <summary>
    /// Газ в закрытом квадрате H×H без движения: боковые стенки теплоизолированы, крышка 300 К, снизу — заданное
    /// тепловое условие. Установившееся решение — теплопроводность, T линейна по высоте.
    /// </summary>
    private static (Project P, FvSolver S, double K) Box(Action<BoundaryCondition> bottom, int iterations)
    {
        var p = CaseTemplates.Cavity(100, 8);
        p.Channel.Length = H; p.Channel.Height = H;
        var s = p.Setup;
        s.Solver = SolverKind.DensityBased; s.Viscous = ViscousModel.Laminar;
        s.Material.ViscosityLaw = ViscosityLaw.Constant; s.Material.Viscosity = Mu;
        s.Boundaries.Clear();
        var bot = new BoundaryCondition { Zone = "bottom-wall", Type = BcType.Wall, Pressure = 101325, Temperature = 300 };
        bottom(bot);
        s.Boundaries.Add(bot);
        foreach (var z in new[] { "left-wall", "right-wall" }) s.Boundaries.Add(new BoundaryCondition { Zone = z, Type = BcType.Wall, Pressure = 101325, Temperature = 300 });
        s.Boundaries.Add(new BoundaryCondition { Zone = "lid", Type = BcType.Wall, Thermal = WallThermal.Temperature, WallTemperature = 300, Pressure = 101325, Temperature = 300 });
        s.ForceZones.Clear();
        s.ConvergenceCriterion = 1e-12;
        s.Controls.Cfl = 10; s.Controls.CflMax = 1e6;
        s.Reference.Temperature = 300; s.Reference.Velocity = 1; s.Reference.Density = 1.18; s.Reference.Length = H;
        p.Mesh = p.BuildMesh();
        var fv = new FvSolver(p.Mesh!, s);
        fv.Run(iterations);
        p.Solver = fv;
        return (p, fv, s.Material.Cp * Mu / s.Material.Prandtl);
    }

    [Fact]
    public void Conduction_IsothermalWalls_LinearProfileFlux()
    {
        var (_, s, k) = Box(b => { b.Thermal = WallThermal.Temperature; b.WallTemperature = 400; }, 1500);
        double exact = k * 100 / H;
        double qb = s.ZoneHeatFlow("bottom-wall") / H, qt = s.ZoneHeatFlow("lid") / H;
        _out.WriteLine($"q снизу {qb:F2}, сверху {qt:F2}, точно {exact:F2}");
        Assert.Equal(exact, qb, exact * 0.005);
        Assert.Equal(-exact, qt, exact * 0.005);
        Assert.Equal(0, s.ZoneHeatFlow("left-wall"));
    }

    [Fact]
    public void Conduction_HeatFluxWall_SurfaceTemperature()
    {
        var (p, s, k) = Box(b => { b.Thermal = WallThermal.HeatFlux; b.WallHeatFlux = 500; }, 3000);
        int f = p.Mesh!.ZoneFaces(p.Mesh.FindZone("bottom-wall")!.Id).First();
        var (q, tw) = s.WallHeatFlux(f);
        Assert.Equal(500, q, 1e-9);
        double exact = 300 + 500 * H / k;
        _out.WriteLine($"T стенки {tw:F2}, точно {exact:F2}");
        Assert.Equal(exact, tw, 1.0);
        Assert.Equal(-500, s.ZoneHeatFlow("lid") / H, 5.0);
    }

    [Fact]
    public void Conduction_ConvectionThroughWall_SeriesResistances()
    {
        const double h = 50, delta = 0.002, lam = 0.5, tExt = 400;
        var (p, s, k) = Box(b =>
        {
            b.Thermal = WallThermal.Convection; b.HeatTransferCoefficient = h; b.ExternalTemperature = tExt;
            b.WallThickness = delta; b.WallConductivity = lam;
        }, 1500);
        // три сопротивления последовательно: теплоотдача снаружи, стенка, слой газа
        double exact = (tExt - 300) / (1 / h + delta / lam + H / k);
        double qb = s.ZoneHeatFlow("bottom-wall") / H;
        _out.WriteLine($"q {qb:F3}, точно {exact:F3}");
        Assert.Equal(exact, qb, exact * 0.005);
        var bc = p.Setup.Bc("bottom-wall")!;
        Assert.Equal(1 / (1 / h + delta / lam), bc.EffectiveHeatTransfer, 12);
        // температура поверхности: T_w = T_ext − q/h_eff
        int f = p.Mesh!.ZoneFaces(p.Mesh.FindZone("bottom-wall")!.Id).First();
        Assert.Equal(tExt - exact / bc.EffectiveHeatTransfer, s.WallHeatFlux(f).Tw, 0.5);
    }

    [Fact]
    public void WallHeat_Flux()
    {
        Assert.Equal(0, WallHeat.Zero.Flux(300, 10));
        Assert.True(double.IsNaN(WallHeat.Computed.Flux(300, 10)));
        Assert.Equal(123, new WallHeat(WallHeatMode.Fixed, 123).Flux(1, 1));
        // h = 10, kd = 10: последовательно 1/10 + 1/10 → 5 Вт/(м²К)
        Assert.Equal(5 * 50, new WallHeat(WallHeatMode.Robin, 0, 10, 350).Flux(300, 10), 12);
    }

    [Fact]
    public void Thermal_LegacyProjects_FollowWallTemperature()
    {
        var b = new BoundaryCondition();
        Assert.Equal(WallThermal.Adiabatic, b.Thermal);
        b.WallTemperature = 350;
        Assert.Equal(WallThermal.Temperature, b.Thermal);
        b.Thermal = WallThermal.HeatFlux;
        Assert.Equal(WallThermal.HeatFlux, b.Thermal);
        Assert.Equal(WallThermal.HeatFlux, b.Clone().Thermal);

        // проект прежней версии: поле Thermal отсутствует, задана температура стенки
        var json = System.Text.Json.JsonSerializer.Serialize(new BoundaryCondition { WallTemperature = 320 }, CaseIO.Options);
        json = System.Text.RegularExpressions.Regex.Replace(json, "\\s*\"Thermal\": \"[A-Za-z]+\",", "");
        Assert.DoesNotContain("Thermal\"", json);
        var back = System.Text.Json.JsonSerializer.Deserialize<BoundaryCondition>(json, CaseIO.Options)!;
        Assert.Equal(WallThermal.Temperature, back.Thermal);
        var adiabatic = System.Text.Json.JsonSerializer.Deserialize<BoundaryCondition>("{\"Zone\":\"w\"}", CaseIO.Options)!;
        Assert.Equal(WallThermal.Adiabatic, adiabatic.Thermal);
    }

    [Theory]
    [InlineData(WallThermal.Temperature, "температура стенки")]
    [InlineData(WallThermal.Convection, "коэффициент теплоотдачи")]
    public void Validation_ThermalParameters(WallThermal mode, string message)
    {
        var p = CaseTemplates.HeatedCylinder();
        var w = p.Setup.Boundaries.First(b => b.Type == BcType.Wall);
        w.Thermal = mode; w.WallTemperature = -1; w.HeatTransferCoefficient = 0;
        var errors = p.Setup.Validate();
        Assert.Contains(errors, e => e.Contains(message));
        w.Thermal = WallThermal.Convection; w.HeatTransferCoefficient = 10; w.WallThickness = 0.01; w.WallConductivity = 0;
        Assert.Contains(p.Setup.Validate(), e => e.Contains("теплопроводность стенки"));
        w.WallConductivity = 1; w.ExternalTemperature = 0;
        Assert.Contains(p.Setup.Validate(), e => e.Contains("внешняя температура"));
        w.ExternalTemperature = 300; w.WallThickness = -1;
        Assert.Contains(p.Setup.Validate(), e => e.Contains("толщина стенки"));
        w.Thermal = WallThermal.HeatFlux; w.WallHeatFlux = double.NaN;
        Assert.Contains(p.Setup.Validate(), e => e.Contains("тепловой поток"));
    }

    [Fact]
    public void PlotData_ThermalQuantitiesAndCsv()
    {
        var (p, s, _) = Box(b => { b.Thermal = WallThermal.Temperature; b.WallTemperature = 400; }, 300);
        p.Setup.Reference.Temperature = 300;
        var q = PlotData.Wall(p, "bottom-wall", WallQuantity.HeatFlux);
        Assert.All(q[0].Points, pt => Assert.True(pt.Y > 0));
        var tw = PlotData.Wall(p, "bottom-wall", WallQuantity.WallTemperature);
        Assert.All(tw[0].Points, pt => Assert.Equal(400, pt.Y, 9));
        Assert.NotEmpty(PlotData.Wall(p, "bottom-wall", WallQuantity.Stanton)[0].Points);
        Assert.NotEmpty(PlotData.Wall(p, "bottom-wall", WallQuantity.Nusselt)[0].Points);
        Assert.True(PlotData.IsThermal(WallQuantity.Nusselt));
        Assert.False(PlotData.IsThermal(WallQuantity.Cf));
        // теплоизолированная стенка: T_w = T_ref → St и Nu не определены, точки пропускаются
        var lid = PlotData.Wall(p, "lid", WallQuantity.Stanton);
        Assert.Empty(lid[0].Points);
        var csv = PlotData.WallCsv(s, "bottom-wall");
        Assert.StartsWith("x;y;Cp;Cf;q;Tw", csv);
        var (st, nu) = s.HeatTransferNumbers(100, 400);
        var m = p.Setup.Material; var r = p.Setup.Reference;
        Assert.Equal(nu, st * (r.Density * r.Velocity * r.Length / m.Mu(r.Temperature)) * m.Prandtl, 1e-9);
        Assert.True(double.IsNaN(s.HeatTransferNumbers(1, 300).St));
    }

    [Fact]
    public void InviscidOrIncompressible_NoHeatFlux()
    {
        var p = CaseTemplates.Find("cylinder")!.Create();
        p.Unstructured.SurfacePoints = 40; p.Unstructured.LayerCount = 3; p.Unstructured.MaxCellSize = 6;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        var s = new FvSolver(p.Mesh!, p.Setup);
        s.Initialize();
        int f = p.Mesh.ZoneFaces(p.Mesh.FindZone(p.Bodies[0].Zone)!.Id).First();
        Assert.Equal((0.0, double.NaN), s.WallHeatFlux(f));
        Assert.Equal(0, s.ZoneHeatFlow(p.Bodies[0].Zone));
        Assert.True(double.IsNaN(s.ZoneHeatFlow("нет")));
    }

    [Fact]
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    public void HeatedCylinder_NusseltNearReference()
    {
        var p = CaseTemplates.Find("cylinder-heat")!.Create();
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var s = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(s.Run(p.IterationsToRun));
        var m = p.Setup.Material;
        double k = m.Cp * m.Viscosity / m.Prandtl;
        double nu = s.ZoneHeatFlow(p.Bodies[0].Zone) / (Math.PI * k * 30);
        _out.WriteLine($"Nu = {nu:F3}, Cd = {s.Forces().Cd:F3}");
        Assert.InRange(nu, 3.05, 3.45);
        Assert.InRange(s.Forces().Cd, 1.45, 1.7);
        Assert.Equal(300, p.Setup.Reference.Temperature, 9);
    }
}
