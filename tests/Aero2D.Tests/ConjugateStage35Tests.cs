using System.Globalization;
using Aero2D.Core.Case;
using Aero2D.Core.Conjugate;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Этап 35: теплопроводность в твёрдом теле — сетка тела и точные решения (без газа).</summary>
public class SolidConductionStage35Tests(ITestOutputHelper output)
{
    /// <summary>Сетка газа вокруг круга D = 1 (центр — по шаблону цилиндра).</summary>
    internal static (Project P, Mesh2D Mesh, string Zone) Cylinder(int surface = 120)
    {
        var p = CaseTemplates.Find("cylinder-heat-inc")!.Create();
        p.Unstructured.SurfacePoints = surface; p.Unstructured.FarfieldRadius = 12; p.Unstructured.MaxCellSize = 2;
        p.Unstructured.LayerCount = 6;
        var m = p.PrepareMesh();
        var zone = p.Setup.Boundaries.First(b => b.Type == BcType.Wall).Zone;
        return (p, m, zone);
    }

    private static SolidConduction Solve(Mesh2D m, SolidZone z, double tGas, double h)
    {
        var sm = SolidMesher.Build(m, z);
        var sc = new SolidConduction(sm, z, tGas);
        sc.SetFluidLengths(sc.FluidFaces.Select(f => m.FaceLength[f]).ToArray());
        var tg = Enumerable.Repeat(tGas, sc.FluidFaces.Length).ToArray();
        var kd = Enumerable.Repeat(h, sc.FluidFaces.Length).ToArray();
        sc.Solve(tg, kd);
        return sc;
    }

    [Fact]
    public void Annulus_RobinOutside_MatchesExactHeatFlow()
    {
        var (_, m, zone) = Cylinder();
        double k = 10, h = 50, ri = 0.25, ro = 0.5, ti = 400, tg = 300;
        var z = new SolidZone { Zone = zone, Material = SolidMaterial.Custom, Conductivity = k, Cavity = true, CavityRadius = ri, CavityTemperature = ti };
        var sc = Solve(m, z, tg, h);
        var c = sc.Solid.CavityCenter!.Value;
        Assert.Equal(0.5, c.X, 4); Assert.Equal(0, c.Y, 6);
        double exact = 2 * Math.PI * (ti - tg) / (Math.Log(ro / ri) / k + 1 / (ro * h));
        output.WriteLine($"ячеек {sc.Mesh.CellCount}, CG {sc.LastIterations}: Q = {sc.InterfaceHeat():F2} (полость {sc.CavityHeat():F2}), точно {exact:F2}");
        Assert.InRange(sc.InterfaceHeat() / exact, 0.99, 1.01);
        Assert.Equal(sc.CavityHeat(), sc.InterfaceHeat(), 1e-6 * exact);
        // температура поверхности: T_w = T_г + q/h
        double tw = tg + exact / (2 * Math.PI * ro * h);
        Assert.InRange(sc.WallTemperatures.Average(), tw - 0.5, tw + 0.5);
        // профиль в толще — логарифмический
        double tr(double r) => ti - (ti - tw) * Math.Log(r / ri) / Math.Log(ro / ri);
        double err = Enumerable.Range(0, sc.Mesh.CellCount).Max(cc => Math.Abs(sc.T[cc] - tr(Vec2.Dist(sc.Mesh.CellCenter[cc], c))));
        output.WriteLine($"наибольшее отклонение от логарифмического профиля {err:F3} К при перепаде {ti - tw:F1} К");
        Assert.True(err < 0.03 * (ti - tw), $"отклонение {err}");
    }

    [Fact]
    public void Disc_UniformSource_ParabolicProfile()
    {
        var (_, m, zone) = Cylinder();
        double k = 5, Q = 2000;
        var z = new SolidZone { Zone = zone, Material = SolidMaterial.Custom, Conductivity = k, HeatSource = Q };
        var sc = Solve(m, z, 300, 1e9);
        double dT = Q / (4 * Math.PI * k);
        var (mn, mx, mean) = sc.Range();
        output.WriteLine($"ячеек {sc.Mesh.CellCount}: ΔT max {mx - 300:F4} (точно {dT:F4}), среднее {mean - 300:F4} (точно {dT / 2:F4})");
        Assert.Equal(Q, sc.InterfaceHeat(), 1e-6 * Q);
        Assert.InRange(mx - 300, 0.97 * dT, 1.01 * dT);
        Assert.InRange(mean - 300, 0.97 * dT / 2, 1.03 * dT / 2);
        Assert.True(mn >= 300 - 1e-6);
    }
}

/// <summary>Этап 35: сопряжённый теплообмен — тело в потоке газа.</summary>
public class ConjugateFlowStage35Tests(ITestOutputHelper output)
{
    /// <summary>Нагретый цилиндр Re = 40 (несжимаемый, уравнение энергии) на грубой гибридной сетке.</summary>
    internal static (Project P, string Zone) Cylinder(int surface = 60, double firstLayer = 0.01)
    {
        var p = CaseTemplates.Find("cylinder-heat-inc")!.Create();
        p.Unstructured.SurfacePoints = surface; p.Unstructured.FarfieldRadius = 12; p.Unstructured.MaxCellSize = 2;
        p.Unstructured.LayerCount = 6; p.Unstructured.FirstLayerHeight = firstLayer;
        p.PrepareMesh();
        return (p, p.Setup.Boundaries.First(b => b.Type == BcType.Wall).Zone);
    }

    internal static double[] Last = Array.Empty<double>();

    /// <summary>Итерации до сходимости потока и теплового баланса тела (небаланс меньше tol от потока).</summary>
    internal static (FvSolver S, int It) Converge(Project p, string zone, double tol, int max = 3000)
    {
        var s = new FvSolver(p.Mesh!, p.Setup);
        s.Initialize();
        int it = 0;
        for (; it < max; it++)
        {
            var r = s.Iterate();
            Last = r;
            if (it < 20 || r.Max() >= 1e-6) continue;
            var sc = s.Conjugate?.Find(zone);
            if (sc == null || Math.Abs(s.Conjugate!.Imbalance(sc)) < tol * Math.Abs(sc.InterfaceHeat())) break;
        }
        return (s, it);
    }

    [Fact]
    public void SolidCylinderWithSource_EnergyBalanceAndUniformTemperature()
    {
        var (p, zone) = Cylinder();
        p.Setup.Solids.Add(new SolidZone { Zone = zone, Material = SolidMaterial.Custom, Conductivity = 2000, HeatSource = 10000 });
        Assert.Empty(p.Setup.Validate());
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var (s, it) = Converge(p, zone, 1e-4);
        var sc = s.Conjugate!.Find(zone)!;
        double qGas = s.ZoneHeatFlow(zone), qSolid = sc.InterfaceHeat();
        var (mn, mx, _) = sc.Range();
        var (_, tw, nu) = s.ZoneHeatTransfer(zone);
        output.WriteLine($"{s.Mesh.CellCount} + {sc.Mesh.CellCount} ячеек, {it} итераций, {sw.Elapsed.TotalSeconds:F1} с: Q газ {qGas:F2}, тело {qSolid:F2}, источник 10000; T тела {mn:F3}…{mx:F3}, T_w {tw:F3}, Nu {nu:F3}");
        Assert.Equal(10000, qSolid, 1e-6);
        Assert.InRange(qGas, 9990, 10010);
        // λ тела велико: температура почти одна, Nu — как у изотермического цилиндра (≈ 3.2–3.4)
        Assert.True(mx - mn < 0.05 * (tw - 300));
        Assert.InRange(nu, 2.9, 3.7);
    }

    [Fact]
    public void Tube_MatchesThinWallCondition()
    {
        // труба из нержавеющей стали r = 0.45…0.5 м, внутри 350 К: сопряжённый расчёт против условия «теплоотдача через
        // стенку» с толщиной, дающей то же радиальное сопротивление: δ = r_o·ln(r_o/r_i)
        double ri = 0.45, ro = 0.5, k = 16, tin = 350;
        var (p, zone) = Cylinder();
        p.Setup.Solids.Add(new SolidZone { Zone = zone, Material = SolidMaterial.StainlessSteel, Cavity = true, CavityRadius = ri, CavityTemperature = tin });
        var (s, it) = Converge(p, zone, 1e-4);
        var sc = s.Conjugate!.Find(zone)!;
        double qCht = s.ZoneHeatFlow(zone);
        output.WriteLine($"сопряжённый: {sc.Mesh.CellCount} ячеек тела, {it} итераций: Q = {qCht:F2} (полость {sc.CavityHeat():F2}), T_w {s.ZoneHeatTransfer(zone).Tw:F3}");
        Assert.Equal(sc.CavityHeat(), qCht, Math.Abs(qCht) * 2e-3);

        var (p2, _) = Cylinder();
        var bc = p2.Setup.Bc(zone)!;
        bc.Thermal = WallThermal.Convection; bc.HeatTransferCoefficient = 1e6; bc.ExternalTemperature = tin;
        bc.WallThickness = ro * Math.Log(ro / ri); bc.WallConductivity = k;
        var (s2, it2) = Converge(p2, zone, 1);
        double qThin = s2.ZoneHeatFlow(zone);
        output.WriteLine($"тонкая стенка δ = {bc.WallThickness:F5} м: {it2} итераций (невязки {string.Join(" ", Last.Select(x => x.ToString("E1", CultureInfo.InvariantCulture)))}), Q = {qThin:F2}, T_w {s2.ZoneHeatTransfer(zone).Tw:F3}");
        Assert.InRange(qCht / qThin, 0.98, 1.02);
    }
}
