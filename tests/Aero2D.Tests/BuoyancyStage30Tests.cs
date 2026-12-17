using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Этап 30: естественная конвекция — плавучесть в приближении Буссинеска в несжимаемом решателе с уравнением энергии.
/// Проверки: постановка и её проверка, направление силы, покой при устойчивой стратификации, произвольное направление g,
/// нормы невязок при старте из покоя, сетка каверны со сгущением, число Нуссельта каверны де Валь Дэвиса (1983).
/// </summary>
public class BuoyancyStage30Tests(ITestOutputHelper output)
{
    private static FvSolver Solve(Project p, int iterations)
    {
        var f = new FvSolver(p.PrepareMesh(), p.Setup);
        f.Run(iterations);
        return f;
    }

    /// <summary>Каверна с плавучестью на равномерной сетке n×n.</summary>
    private static Project Cavity(double ra, int n)
    {
        var p = CaseTemplates.NaturalConvectionCavity(ra, n);
        p.Channel.CavityClustering = 0;
        return p;
    }

    // ================= постановка =================

    [Fact]
    public void Template_RayleighPrandtlAndScales()
    {
        var p = CaseTemplates.Find("cavity-natural")!.Create();
        var s = p.Setup;
        var (ra, pr) = s.RayleighNumber();
        Assert.Equal(1e5, ra, 1e5 * 1e-9);
        Assert.Equal(0.71, pr, 12);
        var (t0, dT) = s.BuoyancyTemperatures();
        Assert.Equal(300, t0, 12);
        Assert.Equal(10, dT, 12);
        Assert.Equal(Math.Sqrt(9.81 / 300 * 10), s.BuoyancyVelocity(), 12);
        Assert.True(s.BuoyancyActive);
        Assert.Empty(s.Validate());
        Assert.Equal("Естественная конвекция в каверне, Ra = 10⁵", p.Name);
        Assert.Equal(2.5, p.Channel.CavityClustering);
        Assert.Equal(3.5, CaseTemplates.NaturalConvectionCavity(1e6).Channel.CavityClustering);
    }

    [Fact]
    public void ReferenceTemperature_Explicit()
    {
        var s = CaseTemplates.NaturalConvectionCavity(1e4).Setup;
        s.BuoyancyReferenceTemperature = 297;
        Assert.Equal((297.0, 10.0), s.BuoyancyTemperatures());
        // без температур в граничных условиях — опорная температура задачи, ΔT = 1 К
        var e = new FlowSetup { Solver = SolverKind.PressureBasedIncompressible, EnergyEquation = true, Buoyancy = true };
        e.Boundaries.Add(new BoundaryCondition { Zone = "w", Type = BcType.Wall });
        Assert.Equal((e.Reference.Temperature, 1.0), e.BuoyancyTemperatures());
    }

    [Fact]
    public void Validate_BuoyancyNeedsIncompressibleEnergy()
    {
        var s = CaseTemplates.NaturalConvectionCavity(1e4).Setup;
        s.EnergyEquation = false;
        Assert.False(s.BuoyancyActive);
        Assert.Contains(s.Validate(), m => m.Contains("Плавучесть"));
        s.EnergyEquation = true;
        s.Solver = SolverKind.DensityBased;
        Assert.False(s.BuoyancyActive);
        Assert.Contains(s.Validate(), m => m.Contains("Плавучесть"));

        s = CaseTemplates.NaturalConvectionCavity(1e4).Setup;
        s.Material.ThermalExpansion = 0;
        Assert.Contains(s.Validate(), m => m.Contains("теплового расширения"));
        s = CaseTemplates.NaturalConvectionCavity(1e4).Setup;
        s.Gravity = new Vec2(0, 0);
        Assert.Contains(s.Validate(), m => m.Contains("свободного падения"));
        s = CaseTemplates.NaturalConvectionCavity(1e4).Setup;
        s.BuoyancyReferenceTemperature = -5;
        Assert.Contains(s.Validate(), m => m.Contains("T₀"));
        // выключенная плавучесть не проверяется
        s.Buoyancy = false;
        Assert.Empty(s.Validate());
    }

    [Fact]
    public void Project_SavesBuoyancySettings()
    {
        var p = CaseTemplates.NaturalConvectionCavity(1e4);
        p.Setup.Gravity = new Vec2(-1, -9);
        p.Setup.Material.ThermalExpansion = 2.07e-4;
        string path = Path.Combine(Path.GetTempPath(), $"a2d-buoy-{Guid.NewGuid():N}.a2d");
        try
        {
            CaseIO.Save(path, p);
            var q = CaseIO.Load(path);
            Assert.True(q.Setup.Buoyancy);
            Assert.Equal(new Vec2(-1, -9), q.Setup.Gravity);
            Assert.True(double.IsNaN(q.Setup.BuoyancyReferenceTemperature));
            Assert.Equal(2.07e-4, q.Setup.Material.ThermalExpansion);
            Assert.Equal(2.5, q.Channel.CavityClustering);
        }
        finally { File.Delete(path); }
    }

    [Fact]
    public void ArtificialCompressibility_FromBuoyancyVelocity()
    {
        var p = CaseTemplates.NaturalConvectionCavity(1e5, 8);
        var f = new FvSolver(p.PrepareMesh(), p.Setup);
        var inc = Assert.IsType<IncompressibleFlowModel>(f.Flow);
        double ub = p.Setup.BuoyancyVelocity();
        // замкнутая область без потока: β = AC·(2·U_b)²
        Assert.Equal(p.Setup.Controls.ArtificialCompressibility * 4 * ub * ub, inc.Beta, 12);
        Assert.True(inc.HasBuoyancy);
        Assert.Equal(300, inc.BuoyancyReferenceTemperature, 12);
        Assert.Equal(0, inc.GravityExpansion.X);
        Assert.Equal(-9.81 / 300, inc.GravityExpansion.Y, 14);
        // начальная температура — опорная
        Assert.All(Enumerable.Range(0, f.Mesh.CellCount), c => Assert.Equal(300, f.Q[c * f.NVar + 3], 12));
        // без плавучести — прежний масштаб
        p.Setup.Buoyancy = false;
        var g = new FvSolver(p.PrepareMesh(), p.Setup);
        Assert.False(((IncompressibleFlowModel)g.Flow).HasBuoyancy);
    }

    [Fact]
    public void History_AmendJoinsDependentEdit()
    {
        var p = CaseTemplates.NaturalConvectionCavity(1e4, 8);
        var h = new ProjectHistory();
        h.Reset(p);
        p.Setup.EnergyEquation = false;
        Assert.True(h.Commit(p));
        p.Setup.Buoyancy = false; // зависимая правка — тем же шагом
        h.Amend(p);
        Assert.False(h.Commit(p));
        var u = h.Undo(p)!;
        Assert.True(u.Setup.EnergyEquation);
        Assert.True(u.Setup.Buoyancy);
        Assert.False(h.CanUndo);
        var r = h.Redo(u)!;
        Assert.False(r.Setup.EnergyEquation);
        Assert.False(r.Setup.Buoyancy);
    }

    // ================= сетка =================

    [Fact]
    public void TanhCluster_SymmetricAndFinerAtEnds()
    {
        Assert.Equal(0, StructuredGenerator.TanhCluster(0, 2.5), 14);
        Assert.Equal(1, StructuredGenerator.TanhCluster(1, 2.5), 14);
        Assert.Equal(0.5, StructuredGenerator.TanhCluster(0.5, 2.5), 14);
        Assert.Equal(0.3, StructuredGenerator.TanhCluster(0.3, 0), 14);
        for (double x = 0; x <= 1; x += 0.05)
            Assert.Equal(1 - StructuredGenerator.TanhCluster(x, 3), StructuredGenerator.TanhCluster(1 - x, 3), 12);
        // шаг у стенки меньше равномерного, в середине — больше
        double h0 = StructuredGenerator.TanhCluster(1.0 / 32, 2.5), hm = StructuredGenerator.TanhCluster(0.5, 2.5) - StructuredGenerator.TanhCluster(0.5 - 1.0 / 32, 2.5);
        Assert.InRange(h0, 0.25 / 32, 0.5 / 32);
        Assert.True(hm > 1.0 / 32);
    }

    [Fact]
    public void CavityMesh_ClusteredTowardAllWalls()
    {
        var p = CaseTemplates.NaturalConvectionCavity(1e5, 16);
        var m = p.PrepareMesh();
        Assert.Equal(256, m.CellCount);
        double minA = m.CellArea.Min(), maxA = m.CellArea.Max();
        Assert.Equal(1, m.CellArea.Sum(), 10);
        Assert.True(maxA / minA > 5, $"отношение площадей {maxA / minA}");
        // угловые ячейки — наименьшие
        int corner = Enumerable.Range(0, m.CellCount).MinBy(c => m.CellCenter[c].Length);
        Assert.Equal(minA, m.CellArea[corner], 12);
        foreach (var z in new[] { "left-wall", "right-wall", "bottom-wall", "lid" }) Assert.NotNull(m.FindZone(z));
    }

    // ================= физика =================

    [Fact]
    public void Buoyancy_HotFluidRisesAtHotWall()
    {
        var p = Cavity(1e4, 16);
        var f = Solve(p, 400);
        Assert.Equal("невязки", f.StopReason);
        Assert.Equal(0, f.RollBacks);
        var m = f.Mesh;
        int nv = f.NVar;
        // середина высоты: у горячей (левой) стенки жидкость поднимается, у холодной — опускается
        int hot = Enumerable.Range(0, m.CellCount).MinBy(c => Math.Abs(m.CellCenter[c].Y - 0.5) * 10 + m.CellCenter[c].X);
        int cold = Enumerable.Range(0, m.CellCount).MinBy(c => Math.Abs(m.CellCenter[c].Y - 0.5) * 10 + 1 - m.CellCenter[c].X);
        Assert.True(f.Q[hot * nv + 2] > 0, $"v у горячей стенки {f.Q[hot * nv + 2]}");
        Assert.True(f.Q[cold * nv + 2] < 0, $"v у холодной стенки {f.Q[cold * nv + 2]}");
        // вверху жидкость идёт от горячей стенки к холодной
        int top = Enumerable.Range(0, m.CellCount).MinBy(c => Math.Abs(m.CellCenter[c].X - 0.5) * 10 + 1 - m.CellCenter[c].Y);
        Assert.True(f.Q[top * nv + 1] > 0);
        // баланс тепла: поток с горячей стенки уходит в холодную
        var h = f.ZoneHeatTransfer("left-wall");
        double qc = f.ZoneHeatFlow("right-wall"), qh = f.ZoneHeatFlow("left-wall");
        Assert.Equal(1, -qc / qh, 3);
        output.WriteLine($"Ra 1e4, 16×16: Nu {h.Nu:F4}, итераций {f.Iteration}");
        Assert.InRange(h.Nu, 2.0, 2.6);
        Assert.Equal(305, h.Tw, 9);
    }

    /// <summary>Горячий верх, холодный низ: устойчивая стратификация (n×n, равномерная сетка).</summary>
    private static (FvSolver F, double VMax) Stratified(int n)
    {
        var p = Cavity(1e5, n);
        foreach (var b in p.Setup.Boundaries) b.Thermal = WallThermal.Adiabatic;
        p.Setup.Bc("lid")!.Thermal = WallThermal.Temperature; p.Setup.Bc("lid")!.WallTemperature = 305;
        p.Setup.Bc("bottom-wall")!.Thermal = WallThermal.Temperature; p.Setup.Bc("bottom-wall")!.WallTemperature = 295;
        p.Setup.ForceZones.Clear(); p.Setup.ForceZones.Add("lid");
        var f = Solve(p, 400);
        double vmax = 0;
        for (int c = 0; c < f.Mesh.CellCount; c++)
            vmax = Math.Max(vmax, Math.Sqrt(f.Q[c * f.NVar + 1] * f.Q[c * f.NVar + 1] + f.Q[c * f.NVar + 2] * f.Q[c * f.NVar + 2]));
        return (f, vmax / p.Setup.BuoyancyVelocity());
    }

    private static string WhereMax(FvSolver f)
    {
        int cm = Enumerable.Range(0, f.Mesh.CellCount).MaxBy(c => Math.Abs(f.Q[c * f.NVar + 1]) + Math.Abs(f.Q[c * f.NVar + 2]));
        return $"({f.Mesh.CellCenter[cm].X:F3}; {f.Mesh.CellCenter[cm].Y:F3}) u {f.Q[cm * f.NVar + 1]:E2} v {f.Q[cm * f.NVar + 2]:E2}";
    }

    [Fact]
    public void Buoyancy_StableStratificationStaysAtRest()
    {
        // сила плавучести — градиент (T линейна по высоте), её уравновешивает давление: течения нет, Nu = 1.
        // Давление восстанавливается на грани с гидростатическим перепадом (сбалансированная схема): равновесие
        // передаётся точно, остаточная скорость — на уровне сходимости. Без баланса было 2.9·10⁻³ и 1.4·10⁻³ U_b,
        // с одним гидростатическим давлением на стенке (этап 30) — 2.0·10⁻³ и 9·10⁻⁴ U_b
        var (f1, v1) = Stratified(12);
        var (f2, v2) = Stratified(24);
        output.WriteLine($"|V|max/U_b: 12×12 — {v1:E2} {WhereMax(f1)}, 24×24 — {v2:E2} {WhereMax(f2)}");
        Assert.Equal("невязки", f1.StopReason);
        Assert.Equal("невязки", f2.StopReason);
        Assert.True(v1 < 1e-6, $"|V|max/U_b = {v1}");
        Assert.True(v2 < 1e-6, $"|V|max/U_b = {v2}");
        foreach (var f in new[] { f1, f2 })
        {
            var (q, _, nu) = f.ZoneHeatTransfer("lid");
            Assert.Equal(1, nu, 3);
            Assert.True(q > 0);
        }
    }

    [Fact]
    public void Buoyancy_GravityDirectionIsGeneral()
    {
        // та же задача, отражённая относительно диагонали: горячий низ, холодный верх, g вдоль −x — Nu не меняется.
        // Сходимость — глубже обычной: при 10⁻⁶ расчёты останавливаются в разных точках установления (разница 5·10⁻⁵)
        var pa = Cavity(1e4, 12);
        pa.Setup.ConvergenceCriterion = 1e-9;
        var a = Solve(pa, 400);
        var p = Cavity(1e4, 12);
        var s = p.Setup;
        s.ConvergenceCriterion = 1e-9;
        foreach (var b in s.Boundaries) b.Thermal = WallThermal.Adiabatic;
        s.Bc("bottom-wall")!.Thermal = WallThermal.Temperature; s.Bc("bottom-wall")!.WallTemperature = 305;
        s.Bc("lid")!.Thermal = WallThermal.Temperature; s.Bc("lid")!.WallTemperature = 295;
        s.Gravity = new Vec2(-9.81, 0);
        s.ForceZones.Clear(); s.ForceZones.Add("bottom-wall");
        var b2 = Solve(p, 400);
        Assert.Equal("невязки", b2.StopReason);
        double nuA = a.ZoneHeatTransfer("left-wall").Nu, nuB = b2.ZoneHeatTransfer("bottom-wall").Nu;
        output.WriteLine($"Nu {nuA:F6} / {nuB:F6}");
        Assert.Equal(nuA, nuB, 6);
    }

    [Fact]
    public void Buoyancy_NormsFromBuoyancyForce_NoRollBacksFromRest()
    {
        // мелкая сгущённая сетка, малое Ra: раньше нормированные невязки импульса росли в десятки раз выше «начальных»
        // (покой, T = T₀), и контроллер откатывал развивающееся течение до конца расчёта
        var p = CaseTemplates.NaturalConvectionCavity(1e3, 40);
        var f = Solve(p, 400);
        output.WriteLine($"итераций {f.Iteration}, откатов {f.RollBacks}, Nu {f.ZoneHeatTransfer("left-wall").Nu:F4}");
        Assert.Equal("невязки", f.StopReason);
        Assert.Equal(0, f.RollBacks);
        Assert.Equal(1.118, f.ZoneHeatTransfer("left-wall").Nu, 2);
        Assert.True(FvSolver.BuoyancyNormShare > 0);
    }

    [Fact]
    public void Heat_ReportAndBatchCommand()
    {
        var p = Cavity(1e3, 10);
        var f = Solve(p, 200);
        var text = Reports.HeatTransfer(f);
        Assert.Contains("left-wall", text);
        Assert.Contains("Nu = ", text);
        Assert.Contains("T_ref = 295", text);

        var log = new List<string>();
        var b = new BatchRunner(log.Add) { LogEvery = 0 };
        b.RunScript("template cavity-natural\nset channel.nx 10\nset channel.ny 10\nmesh\nrun 50\nheat");
        Assert.Contains(log, l => l.Contains("Теплообмен стенок"));
        Assert.Contains(log, l => l.Contains("right-wall") && l.Contains("Nu = "));
        var b2 = new BatchRunner(_ => { }) { LogEvery = 0 };
        Assert.Throws<BatchException>(() => b2.RunScript("template cavity\nset channel.nx 8\nset channel.ny 8\nmesh\nrun 2\nheat"));
    }

    // ================= каверна де Валь Дэвиса =================

    /// <summary>Наибольшая |u| на вертикальной средней линии и |v| на горизонтальной (среднее двух рядов ячеек у линии).</summary>
    private static (double U, double V) MidlineMaxima(FvSolver f)
    {
        var m = f.Mesh;
        double MaxAcross(Func<Vec2, double> along, Func<Vec2, double> across, int k)
        {
            // ячейки, которые пересекает средняя линия (по узлам ячейки)
            var near = Enumerable.Range(0, m.CellCount).Where(c =>
            {
                var a = m.Cells[c].Select(i => across(m.Nodes[i])).ToArray();
                return a.Min() < 0.5 + 1e-9 && a.Max() > 0.5 - 1e-9;
            }).ToList();
            return near.GroupBy(c => Math.Round(along(m.CellCenter[c]), 6)).Max(g => Math.Abs(g.Average(c => f.Q[c * f.NVar + k])));
        }
        return (MaxAcross(p => p.Y, p => p.X, 1), MaxAcross(p => p.X, p => p.Y, 2));
    }

    /// <summary>
    /// Эталон de Vahl Davis (1983): Nu горячей стенки, u_max·L/a на вертикальной и v_max·L/a на горизонтальной средней линии.
    /// </summary>
    [Theory]
    [Trait("Category", "Heavy")]
    [InlineData(1e3, 48, 1.118, 3.649, 3.697)]
    [InlineData(1e4, 48, 2.243, 16.178, 19.617)]
    [InlineData(1e5, 48, 4.519, 34.73, 68.59)]
    [InlineData(1e6, 64, 8.800, 64.63, 219.36)]
    public void DeVahlDavis_NusseltAndVelocities(double ra, int n, double nu, double uMax, double vMax)
    {
        var p = CaseTemplates.NaturalConvectionCavity(ra, n);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var f = Solve(p, 1200);
        double a = p.Setup.Material.Viscosity / p.Setup.Material.Density / p.Setup.Material.Prandtl;
        var (u, v) = MidlineMaxima(f);
        var h = f.ZoneHeatTransfer("left-wall");
        output.WriteLine($"Ra {ra:G3}, {n}×{n}: Nu {h.Nu:F4} (эталон {nu}), u_max·L/a {u / a:F3} ({uMax}), v_max·L/a {v / a:F3} ({vMax}), " +
                         $"итераций {f.Iteration}, откатов {f.RollBacks}, {sw.Elapsed.TotalSeconds:F0} с");
        Assert.Equal("невязки", f.StopReason);
        Assert.Equal(0, f.RollBacks);
        Assert.InRange(h.Nu / nu, 0.99, 1.01);
        Assert.InRange(u / a / uMax, 0.97, 1.03);
        Assert.InRange(v / a / vMax, 0.97, 1.03);
        Assert.Equal(1, -f.ZoneHeatFlow("right-wall") / f.ZoneHeatFlow("left-wall"), 3);
    }
}
