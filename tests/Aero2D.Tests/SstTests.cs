using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Модель турбулентности k-ω SST.</summary>
public class SstTests(ITestOutputHelper output)
{
    private static Project FlatPlate(ViscousModel model)
    {
        // Пластина в канале: нижняя стенка с прилипанием, верх — симметрия, Re = 5·10⁶ на метр, M = 0.2
        var p = new Project { MeshKind = MeshKind.Channel };
        var c = p.Channel;
        c.Length = 2; c.Height = 1; c.Nx = 80; c.Ny = 60; c.WallGrowth = 1.2; c.BumpHeight = 0;
        p.Mesh = p.BuildMesh();
        var s = p.Setup;
        s.Boundaries.Clear(); p.SyncBoundaries();
        s.Viscous = model;
        double T = 300, M = 0.2, V = M * Math.Sqrt(s.Material.Gamma * s.Material.R * T);
        double rho = 5e6 * s.Material.Mu(T) / V, pr = rho * s.Material.R * T;
        foreach (var b in s.Boundaries) { b.Velocity = V; b.Temperature = T; b.Pressure = pr; b.TurbViscosityRatio = 0.1; b.TurbIntensity = 0.1; }
        s.Bc("top-wall")!.Type = BcType.Symmetry;
        p.UpdateReference();
        s.Reference.Length = 1; s.Reference.Area = 1;
        s.ForceZones.Add("bottom-wall");
        s.ConvergenceCriterion = 1e-5;
        return p;
    }

    /// <summary>
    /// Турбулентная пластина, Re_x = 5·10⁶ при x = 1 м: Cf ≈ 0.0027 (NASA TMR, CFL3D SST: 0.00271 при x = 0.97;
    /// корреляция Шульца-Грунова 0.37·(lg Re_x)^−2.584 = 0.00297, Уайт 0.0263·Re_x^(−1/7) = 0.00293).
    /// </summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void FlatPlate_SkinFriction()
    {
        var p = FlatPlate(ViscousModel.KOmegaSst);
        var f = new FvSolver(p.Mesh!, p.Setup);
        f.Run(600);
        var m = p.Mesh!;
        var z = m.FindZone("bottom-wall")!;
        var faces = m.ZoneFaces(z.Id).OrderBy(i => Math.Abs(m.FaceCenter[i].X - 1)).First();
        double cf = f.WallShear(faces).TauW / p.Setup.Reference.DynamicPressure;
        var (_, yplus) = f.WallShear(faces);
        output.WriteLine($"Cf(x=1) = {cf:F5}, y+ = {yplus:F2}, итераций {f.Iteration}, макс. μt/μ = {Enumerable.Range(0, m.CellCount).Max(c => f.MuT[c] / f.Mu[c]):F1}");
        Assert.InRange(cf, 0.0024, 0.0030);
    }

    /// <summary>
    /// RANS k-ω SST, NACA 0012, M = 0.15, Re = 6·10⁶, α = 0° (NASA Turbulence Modeling Resource).
    /// Эталон CFL3D/FUN3D SST: Cd ≈ 0.0081. Допуск −10…+20 % (грубая сетка).
    /// </summary>
    [SlowFact]
    public void Naca0012_NasaTmr()
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Structured.FirstCellHeight = 4e-6;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        var s = p.Setup;
        s.Viscous = ViscousModel.KOmegaSst;
        double T = 300, M = 0.15, V = M * Math.Sqrt(s.Material.Gamma * s.Material.R * T);
        double rho = 6e6 * s.Material.Mu(T) / V;
        foreach (var b in s.Boundaries) { b.Mach = M; b.FlowAngleDeg = 0; b.Temperature = T; b.Pressure = rho * s.Material.R * T; b.SlipWall = false; b.TurbViscosityRatio = 0.01; b.TurbIntensity = 0.05; }
        s.Controls.CflMax = 50; // SST на сетке с y+ ≈ 1 при CFL 200 расходится
        p.UpdateReference();
        var f = new FvSolver(p.Mesh, s);
        f.Run(900);
        var fc = f.Forces();
        output.WriteLine($"Cd = {fc.Cd:F5} (давление {fc.CdPressure:F5}, трение {fc.CdViscous:F5}), Cl = {fc.Cl:F5}, итераций {f.Iteration}");
        // на сетке 160×64 трение завышено: Cd ≈ 0.0090 (+11 %); допуск +20 %
        Assert.InRange(fc.Cd, 0.0073, 0.0097);
        Assert.InRange(Math.Abs(fc.Cl), 0, 0.002);
    }
}
