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

/// <summary>Сопряжённый теплообмен: шаблоны, сетка тела, проверки постановки, проект, команды.</summary>
public class ConjugateSetupStage35Tests(ITestOutputHelper output)
{
    [Theory]
    [InlineData("cht-cylinder")]
    [InlineData("cht-tube")]
    public void Templates_ValidAndMeshable(string name)
    {
        var p = CaseTemplates.Find(name)!.Create();
        Assert.Empty(p.Setup.Validate());
        // сетка шаблона как есть: на ней поиск треугольника в генераторе Делоне зацикливался на точке, лежащей
        // на ребре с ошибкой округления в обе стороны (исправлено — «Точка вне триангуляции»)
        var m = p.PrepareMesh();
        var z = Assert.Single(p.Setup.Solids);
        Assert.Contains(p.Setup.Boundaries, b => b.Zone == z.Zone && b.Type == BcType.Wall);
        Assert.Empty(p.Setup.Validate());
        var sm = SolidMesher.Build(m, z);
        int zid = m.Zones.First(q => q.Name == z.Zone).Id;
        int wallFaces = Enumerable.Range(m.InternalFaceCount, m.FaceCount - m.InternalFaceCount).Count(f => m.FaceZoneId[f] == zid);
        Assert.Equal(wallFaces, sm.FluidFace.Where(f => f >= 0).Distinct().Count());
        Assert.Equal(z.Cavity, sm.FluidFace.Any(f => f < 0));
        double area = Enumerable.Range(0, sm.Mesh.CellCount).Sum(c => sm.Mesh.CellArea[c]);
        double exact = Math.PI * (0.25 - (z.Cavity ? z.CavityRadius * z.CavityRadius : 0));
        output.WriteLine($"{name}: {sm.Mesh.CellCount} ячеек тела, площадь {area:F5} (точно {exact:F5})");
        Assert.InRange(area / exact, 0.985, 1.001); // многоугольник вписан в окружность
        Assert.Equal(z.Cavity, sm.CavityCenter != null);
    }

    [Fact]
    public void NacaCGrid_SolidMeshCoversAirfoil()
    {
        var p = CaseTemplates.Find("subsonic")!.Create();
        var m = p.PrepareMesh();
        string zone = p.Setup.Boundaries.First(b => b.Type == BcType.Wall).Zone;
        var sm = SolidMesher.Build(m, new SolidZone { Zone = zone });
        double area = Enumerable.Range(0, sm.Mesh.CellCount).Sum(c => sm.Mesh.CellArea[c]);
        // площадь сечения NACA 0012: 0.6851·t·c² = 0.0822 м² при c = 1 м
        output.WriteLine($"NACA 0012: {sm.Mesh.CellCount} ячеек тела, площадь {area:F5}");
        Assert.InRange(area, 0.0812, 0.0832);
        Assert.All(Enumerable.Range(0, sm.Mesh.CellCount), c => Assert.True(sm.Mesh.CellArea[c] > 0));
        // каждая грань стенки газа покрыта гранями тела той же суммарной длины
        var len = new Dictionary<int, double>();
        for (int i = 0; i < sm.FluidFace.Length; i++)
            len[sm.FluidFace[i]] = len.GetValueOrDefault(sm.FluidFace[i]) + sm.Mesh.FaceLength[sm.Mesh.InternalFaceCount + i];
        Assert.DoesNotContain(-1, len.Keys);
        Assert.All(len, kv => Assert.Equal(m.FaceLength[kv.Key], kv.Value, 1e-9));
    }

    [Fact]
    public void Cavity_OutsideBody_Rejected()
    {
        var (p, zone) = ConjugateFlowStage35Tests.Cylinder(48, 0.02);
        var z = new SolidZone { Zone = zone, Cavity = true, CavityRadius = 0.49 };
        var e = Assert.ThrowsAny<Exception>(() => SolidMesher.Build(p.Mesh!, z));
        Assert.Contains("полость", e.Message);
        z.CavityRadius = 0.2; z.CavityCenter = new Vec2(0.85, 0);
        Assert.ThrowsAny<Exception>(() => SolidMesher.Build(p.Mesh!, z));
        z.CavityCenter = new Vec2(0.45, 0.05);
        var sm = SolidMesher.Build(p.Mesh!, z);
        Assert.Equal(0.45, sm.CavityCenter!.Value.X, 12);
    }

    [Fact]
    public void Validation_Messages()
    {
        var p = CaseTemplates.Find("cht-cylinder")!.Create();
        var s = p.Setup;
        string zone = s.Solids[0].Zone;
        s.EnergyEquation = false;
        Assert.Contains(s.Validate(), e => e.Contains("уравнения энергии", StringComparison.Ordinal));
        s.EnergyEquation = true; s.Viscous = ViscousModel.Inviscid;
        Assert.Contains(s.Validate(), e => e.Contains("вязкого", StringComparison.Ordinal));
        s.Viscous = ViscousModel.Laminar;
        s.Solids.Add(new SolidZone { Zone = zone });
        Assert.Contains(s.Validate(), e => e.Contains("дважды", StringComparison.Ordinal));
        s.Solids.RemoveAt(1);
        s.Solids.Add(new SolidZone { Zone = s.Boundaries.First(b => b.Type != BcType.Wall).Zone });
        Assert.Contains(s.Validate(), e => e.Contains("не стенка", StringComparison.Ordinal));
        s.Solids.RemoveAt(1);
        var z = s.Solids[0];
        z.Material = SolidMaterial.Custom; z.Conductivity = -1;
        Assert.Contains(s.Validate(), e => e.StartsWith("Твёрдое тело «", StringComparison.Ordinal));
        z.Conductivity = 10; z.Cavity = true; z.CavityRadius = 0;
        Assert.NotEmpty(z.Validate());
        z.CavityRadius = 0.1; z.CavityCondition = CavityCondition.Temperature; z.CavityTemperature = -5;
        Assert.NotEmpty(z.Validate());
        z.CavityTemperature = 400; z.CellSize = -1;
        Assert.NotEmpty(z.Validate());
        z.CellSize = 0;
        Assert.Empty(s.Validate());
        // выключенное тело не проверяется постановкой
        s.EnergyEquation = false; z.Enabled = false;
        Assert.DoesNotContain(s.Validate(), e => e.Contains("уравнения энергии", StringComparison.Ordinal));
        z.Enabled = true; s.EnergyEquation = true;
        s.Axisymmetric = true;
        Assert.Contains(s.Validate(), e => e.Contains("осесимметричной", StringComparison.Ordinal));
    }

    [Fact]
    public void Materials_Conductivity()
    {
        Assert.Equal(45, SolidZone.MaterialConductivity(SolidMaterial.Steel));
        Assert.Equal(390, SolidZone.MaterialConductivity(SolidMaterial.Copper));
        var z = new SolidZone { Material = SolidMaterial.Aluminium, Conductivity = 7 };
        Assert.Equal(205, z.EffectiveConductivity);
        z.Material = SolidMaterial.Custom;
        Assert.Equal(7, z.EffectiveConductivity);
        foreach (SolidMaterial m in Enum.GetValues<SolidMaterial>())
            Assert.False(string.IsNullOrEmpty(Aero2D.Core.Post.ConjugateReports.MaterialName(m)));
        var c = z.Clone(); c.Conductivity = 1;
        Assert.Equal(7, z.Conductivity);
    }

    [Fact]
    public void Project_SavesSolids()
    {
        var p = CaseTemplates.Find("cht-tube")!.Create();
        p.Setup.Solids.Add(new SolidZone { Zone = "other", Enabled = false, Material = SolidMaterial.Custom, Conductivity = 3.5, HeatSource = 12, Cavity = true, CavityCenter = new Vec2(0.4, 0.01), CavityCondition = CavityCondition.HeatFlux, CavityHeatFlux = 250, CellSize = 0.05 });
        string path = Path.Combine(Path.GetTempPath(), $"a2d-cht-{Guid.NewGuid():N}.a2d");
        try
        {
            CaseIO.Save(path, p);
            var q = CaseIO.Load(path);
            Assert.Equal(2, q.Setup.Solids.Count);
            var a = q.Setup.Solids[0];
            Assert.Equal((SolidMaterial.StainlessSteel, true, 0.3, 350.0), (a.Material, a.Cavity, a.CavityRadius, a.CavityTemperature));
            Assert.True(double.IsNaN(a.CavityCenter.X));
            var b = q.Setup.Solids[1];
            Assert.Equal(("other", false, SolidMaterial.Custom, 3.5, 12.0), (b.Zone, b.Enabled, b.Material, b.Conductivity, b.HeatSource));
            Assert.Equal((new Vec2(0.4, 0.01), CavityCondition.HeatFlux, 250.0, 0.05), (b.CavityCenter, b.CavityCondition, b.CavityHeatFlux, b.CellSize));
        }
        finally { File.Delete(path); }
    }

    [Fact]
    public void Commands_Solid()
    {
        var (p, zone) = ConjugateFlowStage35Tests.Cylinder(48, 0.02);
        p.Setup.EnergyEquation = false;
        Assert.Contains("Твёрдых тел нет", SolidCommands.Run(p, new[] { "solid" }, out bool ch));
        Assert.False(ch);
        Assert.Throws<ArgumentException>(() => SolidCommands.Run(p, new[] { "solid", "report" }, out _));
        Assert.Throws<ArgumentException>(() => SolidCommands.Run(p, new[] { "solid", "material", "steel" }, out _)); // тела ещё нет
        string st = SolidCommands.Run(p, new[] { "solid", "on", "material", "copper", "source", "500" }, out ch);
        Assert.True(ch);
        Assert.True(p.Setup.EnergyEquation); // включается вместе с телом
        var z = Assert.Single(p.Setup.Solids);
        Assert.Equal((zone, SolidMaterial.Copper, 500.0), (z.Zone, z.Material, z.HeatSource));
        Assert.Contains("медь", st);
        SolidCommands.Run(p, new[] { "solid", "k", "12", "cavity", "0.2", "qcav", "1000", "size", "0.04" }, out ch);
        Assert.Equal((SolidMaterial.Custom, 12.0, true, 0.2, CavityCondition.HeatFlux, 1000.0, 0.04),
            (z.Material, z.Conductivity, z.Cavity, z.CavityRadius, z.CavityCondition, z.CavityHeatFlux, z.CellSize));
        SolidCommands.Run(p, new[] { "solid", "tcav", "320", "cavity", "off" }, out _);
        Assert.Equal((CavityCondition.Temperature, 320.0, false), (z.CavityCondition, z.CavityTemperature, z.Cavity));
        Assert.Throws<ArgumentException>(() => SolidCommands.Run(p, new[] { "solid", "material", "wood" }, out _));
        Assert.Throws<ArgumentException>(() => SolidCommands.Run(p, new[] { "solid", "foo", "1" }, out _));
        Assert.Throws<ArgumentException>(() => SolidCommands.Run(p, new[] { "solid", "k" }, out _));
        Assert.Throws<ArgumentException>(() => SolidCommands.Run(p, new[] { "solid", "k", "-3" }, out _)); // проверка до изменения
        Assert.Equal(12, z.Conductivity);
        Assert.Throws<ArgumentException>(() => SolidCommands.Run(p, new[] { "solid", "on", "zone", "farfield" }, out _));
        SolidCommands.Run(p, new[] { "solid", "off" }, out ch);
        Assert.True(ch); Assert.False(z.Enabled);
        Assert.Contains("выключено", SolidCommands.Status(p));
        SolidCommands.Run(p, new[] { "solid", "source", "50" }, out _);
        Assert.False(z.Enabled); // правка параметров не включает тело
        Assert.Equal(50, z.HeatSource);
        p.Setup.EnergyEquation = false;
        SolidCommands.Run(p, new[] { "solid", "on" }, out _);
        Assert.True(z.Enabled);
        Assert.True(p.Setup.EnergyEquation);
        Assert.Equal(12, z.Conductivity); // параметры сохраняются
    }

    [Fact]
    public void Batch_TubeTemplate_ReportAndExport()
    {
        string csv = Path.Combine(Path.GetTempPath(), $"a2d-solid-{Guid.NewGuid():N}.csv");
        var log = new List<string>();
        var r = new BatchRunner(log.Add) { LogEvery = 0 };
        try
        {
            r.RunScript(string.Join("\n",
                "template cht-tube", "set unstructured.surfacepoints 48", "set unstructured.layercount 4", "mesh",
                "solid", "run 40", "solid report", "export solid " + csv));
            output.WriteLine(string.Join("\n", log));
            Assert.Contains(log, l => l.Contains("нержавеющая сталь"));
            Assert.Contains(log, l => l.Contains("температура тела"));
            var lines = File.ReadAllLines(csv);
            Assert.StartsWith("zone,x,y,area,T", lines[0]);
            Assert.True(lines.Length > 100);
            // температура тела — между газом и полостью
            var t = lines.Skip(1).Select(l => double.Parse(l.Split(',')[4], CultureInfo.InvariantCulture)).ToList();
            Assert.InRange(t.Min(), 299, 351); Assert.InRange(t.Max(), 299, 350.001);
        }
        finally { File.Delete(csv); }
    }

    /// <summary>Сжимаемый решатель: тело с источником в стенке нагретого цилиндра, поток M = 0.1 — без расходимости, тепло уходит в газ.</summary>
    [Fact]
    public void Compressible_SolidWithSource_Smoke()
    {
        var p = CaseTemplates.Find("cylinder-heat")!.Create();
        p.Unstructured.SurfacePoints = 48; p.Unstructured.FarfieldRadius = 12; p.Unstructured.MaxCellSize = 2; p.Unstructured.LayerCount = 4;
        p.PrepareMesh();
        string zone = p.Setup.Boundaries.First(b => b.Type == BcType.Wall).Zone;
        p.Setup.Solids.Add(new SolidZone { Zone = zone, Material = SolidMaterial.Steel, HeatSource = 200 });
        Assert.Empty(p.Setup.Validate());
        var s = new FvSolver(p.Mesh!, p.Setup);
        s.Initialize();
        for (int i = 0; i < 150; i++) s.Iterate();
        var sc = s.Conjugate!.Find(zone)!;
        var (mn, mx, _) = sc.Range();
        double q = s.ZoneHeatFlow(zone);
        output.WriteLine($"T тела {mn:F3}…{mx:F3}, Q газ {q:F3}, тело {sc.InterfaceHeat():F3}");
        Assert.True(double.IsFinite(q) && double.IsFinite(mx));
        Assert.Equal(200, sc.InterfaceHeat(), 1e-3);
        Assert.True(mn > s.FreestreamTemperature - 0.5);
        Assert.True(q > 0);
        Assert.Contains("баланс", Aero2D.Core.Post.ConjugateReports.Results(s)!);
    }
}
