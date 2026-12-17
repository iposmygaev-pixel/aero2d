using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Этап 31 — снятие известных ограничений: поправка дальнего поля для несжимаемого решателя,
/// огрубление адаптированной сетки.
/// </summary>
public class LimitsStage31Tests(ITestOutputHelper output)
{
    private static Mesh2D Square(int n) =>
        StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(1, 1), n, n, 1, "left", "right", "bottom", "top", null);

    private static void AssertValid(Mesh2D m, double area)
    {
        for (int f = 0; f < m.InternalFaceCount; f++)
            Assert.InRange(Math.Abs(m.Level(m.Owner[f]) - m.Level(m.Neighbour[f])), 0, 1);
        Assert.Equal(area, m.TotalArea, 10);
        Assert.All(m.CellArea, a => Assert.True(a > 0));
        for (int c = 0; c < m.CellCount; c++)
        {
            var s = Vec2.Zero;
            foreach (int f in m.CellFaces[c]) s += m.Owner[f] == c ? m.FaceNormal[f] : -m.FaceNormal[f];
            Assert.True(s.Length < 1e-12);
        }
    }

    /// <summary>Ячейка как цикл узлов: одинаковые с точностью до начальной точки.</summary>
    private static bool SameLoop(int[] a, int[] b)
    {
        if (a.Length != b.Length) return false;
        int s = Array.IndexOf(b, a[0]);
        if (s < 0) return false;
        for (int i = 0; i < a.Length; i++) if (a[i] != b[(s + i) % b.Length]) return false;
        return true;
    }

    private static void AssertSameMesh(Mesh2D orig, Mesh2D m)
    {
        Assert.Equal(orig.NodeCount, m.NodeCount);
        Assert.Equal(orig.CellCount, m.CellCount);
        for (int i = 0; i < orig.NodeCount; i++) Assert.Equal(orig.Nodes[i], m.Nodes[i]);
        var byFirst = m.Cells.ToLookup(c => c.Min());
        foreach (var c in orig.Cells) Assert.Contains(byFirst[c.Min()], x => SameLoop(c, x));
        foreach (var z in orig.Zones) Assert.Equal(z.FaceCount, m.FindZone(z.Name)!.FaceCount);
        Assert.All(Enumerable.Range(0, m.CellCount), c => Assert.Equal(0, m.Level(c)));
    }

    private static Mesh2D CoarsenAll(Mesh2D m, out int merged)
    {
        merged = 0;
        for (int i = 0; i < 20; i++)
        {
            var r = MeshAdaptation.Coarsen(m, Enumerable.Repeat(true, m.CellCount).ToArray());
            if (r.Merged == 0) break;
            merged += r.Merged;
            m = r.Mesh;
            AssertValid(m, 1);
        }
        return m;
    }

    /// <summary>Угол квадрата дробится четыре раза, затем огрубление всего возвращает исходную сетку узел в узел.</summary>
    [Fact]
    public void Coarsen_Quads_ReturnsOriginalMesh()
    {
        var orig = Square(8);
        var m = orig;
        for (int cycle = 0; cycle < 4; cycle++)
        {
            var mark = Enumerable.Range(0, m.CellCount).Select(c => m.CellCenter[c].LengthSq < 0.05).ToArray();
            m = MeshAdaptation.Refine(m, mark, maxLevel: 5).Mesh;
        }
        Assert.NotNull(m.History);
        Assert.True(m.CellLevel!.Max() >= 4);
        int fine = m.CellCount;
        var back = CoarsenAll(m, out int merged);
        output.WriteLine($"ячеек {orig.CellCount} → {fine} → {back.CellCount}, слито семей {merged}");
        AssertSameMesh(orig, back);
    }

    /// <summary>Анизотропное дробление (пополам) тоже сливается обратно.</summary>
    [Fact]
    public void Coarsen_DirectionalSplit_ReturnsOriginalMesh()
    {
        var orig = Square(6);
        var r = MeshAdaptation.Refine(orig, Enumerable.Repeat(true, orig.CellCount).ToArray(), direction: _ => new Vec2(1, 0));
        Assert.Equal(orig.CellCount, r.Directional);
        Assert.Equal(2 * orig.CellCount, r.Mesh.CellCount);
        AssertSameMesh(orig, CoarsenAll(r.Mesh, out _));
    }

    /// <summary>Огрубление части сетки сохраняет баланс 2:1: семья у более мелкого соседа не сливается.</summary>
    [Fact]
    public void Coarsen_Partial_KeepsBalance()
    {
        var m = Square(8);
        for (int cycle = 0; cycle < 3; cycle++)
        {
            var mark = Enumerable.Range(0, m.CellCount).Select(c => m.CellCenter[c].LengthSq < 0.1).ToArray();
            m = MeshAdaptation.Refine(m, mark, maxLevel: 5).Mesh;
        }
        // огрублять всё, кроме самого угла: баланс 2:1 оставляет переходные уровни вокруг него
        var cur = m;
        MeshAdaptation.CoarsenResult r = null!;
        int passes = 0, mergedTotal = 0;
        do
        {
            var cm = Enumerable.Range(0, cur.CellCount).Select(c => cur.CellCenter[c].LengthSq > 0.01).ToArray();
            r = MeshAdaptation.Coarsen(cur, cm);
            AssertValid(r.Mesh, 1);
            Assert.Equal(r.Mesh.CellCount, r.Sources.Length);
            Assert.Equal(cur.CellCount, r.Sources.Sum(x => x.Length));
            mergedTotal += r.Merged;
            if (r.Merged > 0) { if (passes == 0) CheckTransfer(cur, r); cur = r.Mesh; }
        } while (r.Merged > 0 && ++passes < 10);
        output.WriteLine($"проходов {passes}, слито {mergedTotal}, заблокировано {r.Blocked}, ячеек {m.CellCount} → {cur.CellCount}");
        Assert.True(mergedTotal > 0);
        Assert.True(r.Blocked > 0, "У мелкого угла часть семей должна остаться ради баланса 2:1");
        Assert.Equal(3, cur.CellLevel!.Max());
        Assert.True(cur.CellLevel!.Count(l => l > 0) < m.CellLevel!.Count(l => l > 0));
    }

    private static void CheckTransfer(Mesh2D m, MeshAdaptation.CoarsenResult r)
    {
        // перенос среднего по площади консервативен
        var w = Enumerable.Range(0, m.CellCount).Select(c => Math.Sin(5 * m.CellCenter[c].X) + m.CellCenter[c].Y).ToArray();
        var t = MeshAdaptation.TransferCoarsened(m, r, w, 1);
        double a = Enumerable.Range(0, m.CellCount).Sum(c => m.CellArea[c] * w[c]);
        double b = Enumerable.Range(0, r.Mesh.CellCount).Sum(c => r.Mesh.CellArea[c] * t[c]);
        Assert.Equal(a, b, 12);
    }

    /// <summary>
    /// Треугольная сетка цилиндра: дробление у стенки с проекцией узлов на окружность, затем «вернуть исходную сетку»
    /// — те же узлы и ячейки, стенка снова из исходных рёбер; решение переносится.
    /// </summary>
    [Fact]
    public void Unrefine_TrianglesWithProjection_RestoresMeshAndKeepsSolution()
    {
        var p = CaseTemplates.Find("cylinder")!.Create();
        p.MeshKind = MeshKind.Triangular;
        p.Unstructured.SurfacePoints = 40; p.Unstructured.MaxCellSize = 5;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        var orig = p.Mesh;
        var s = new FvSolver(orig, p.Setup);
        s.Run(5);
        p.Solver = s;
        double mass0 = Enumerable.Range(0, orig.CellCount).Sum(c => orig.CellArea[c] * s.W[c * s.NVar + 1]);
        p.Adaptation.Criterion = AdaptCriterion.Boundary; p.Adaptation.Zone = p.Bodies[0].Zone; p.Adaptation.ZoneLayers = 2;
        Adaptation.Adapt(p);
        Adaptation.Adapt(p);
        Assert.True(p.Mesh!.CellCount > orig.CellCount);
        Assert.True(p.Mesh.CellLevel!.Max() == 2);
        int merged = Adaptation.Unrefine(p);
        output.WriteLine($"слито {merged} семей, ячеек {p.Mesh.CellCount}");
        Assert.True(merged > 0);
        Assert.Null(p.Mesh.CellLevel);
        Assert.Null(p.Mesh.History);
        Assert.Equal(orig.NodeCount, p.Mesh.NodeCount);
        Assert.Equal(orig.CellCount, p.Mesh.CellCount);
        for (int i = 0; i < orig.NodeCount; i++) Assert.Equal(orig.Nodes[i], p.Mesh.Nodes[i]);
        foreach (var z in orig.Zones) Assert.Equal(z.FaceCount, p.Mesh.FindZone(z.Name)!.FaceCount);
        Assert.NotNull(p.Solver);
        var ns = p.Solver!;
        double mass1 = Enumerable.Range(0, p.Mesh.CellCount).Sum(c => p.Mesh.CellArea[c] * ns.W[c * ns.NVar + 1]);
        // проекция узлов на окружность меняет площади ячеек у стенки, поэтому сумма сохраняется приближённо
        Assert.True(Math.Abs(mass1 - mass0) < 1e-3 * Math.Abs(mass0) + 1e-9, $"{mass0} → {mass1}");
        Assert.Equal(0, Adaptation.Unrefine(p));
    }

    /// <summary>
    /// Гибридная сетка закрылка (тонкие призматические слои): дробление у стенки без ограничения удлинения и в области,
    /// затем возврат к исходной сетке. Середина ребра стенки, спроецированная на профиль дальше толщины ячейки,
    /// раньше оставляла ячейку неразбитой с лишними узлами на стенке — теперь дробление повторяется без проекции.
    /// </summary>
    [Fact]
    public void Unrefine_HybridThinLayers_RestoresMesh()
    {
        var p = CaseTemplates.Find("flap1-sa")!.Create();
        p.PrepareMesh();
        var orig = p.Mesh!;
        var a = p.Adaptation;
        a.Criterion = AdaptCriterion.Boundary; a.Zone = "wall"; a.ZoneLayers = 3; a.MaxAspectRatio = 0;
        Adaptation.Adapt(p);
        a.Criterion = AdaptCriterion.Region; a.RegionMin = new Vec2(-0.1, -0.2); a.RegionMax = new Vec2(0.4, 0.2);
        Adaptation.Adapt(p);
        Assert.All(p.Mesh!.CellArea, x => Assert.True(x > 0));
        Assert.True(Adaptation.Unrefine(p) > 0);
        var b = p.Mesh!;
        Assert.Equal(orig.NodeCount, b.NodeCount);
        Assert.Equal(orig.CellCount, b.CellCount);
        foreach (var z in orig.Zones) Assert.Equal(z.FaceCount, b.FindZone(z.Name)!.FaceCount);
        Assert.Equal(orig.TotalArea, b.TotalArea, 9);
    }

    /// <summary>Огрубление при адаптации: область дробления сместилась — старая измельчённая область сливается.</summary>
    [Fact]
    public void Adapt_WithCoarsen_MovesRefinedRegion()
    {
        var p = CaseTemplates.Find("cavity")!.Create();
        p.PrepareMesh();
        var a = p.Adaptation;
        a.Criterion = AdaptCriterion.Region; a.RegionMin = new Vec2(0, 0); a.RegionMax = new Vec2(0.3, 0.3); a.MaxAspectRatio = 0;
        Adaptation.Adapt(p); Adaptation.Adapt(p);
        int nA = p.Mesh!.CellCount;
        int InA(Mesh2D m) => Enumerable.Range(0, m.CellCount).Count(c => m.CellCenter[c].X < 0.25 && m.CellCenter[c].Y < 0.25);
        int inA0 = InA(p.Mesh);
        a.RegionMin = new Vec2(0.7, 0.7); a.RegionMax = new Vec2(1, 1); a.Coarsen = true;
        var rep = Adaptation.Adapt(p);
        output.WriteLine(rep.ToString());
        Assert.True(rep.Coarsened > 0);
        Assert.Contains("слито", rep.ToString());
        Assert.True(InA(p.Mesh!) < inA0 / 2, "Старая область должна огрубиться");
        AssertValid(p.Mesh!, p.Mesh!.TotalArea);
        Assert.True(Math.Abs(p.Mesh!.CellCount - nA) < nA, "Новая область измельчена вместо старой");
    }

    /// <summary>История адаптации сохраняется в проекте: после загрузки сетку можно огрубить.</summary>
    [Fact]
    public void History_SavedWithProject()
    {
        var p = CaseTemplates.Find("cavity")!.Create();
        p.PrepareMesh();
        var orig = p.Mesh!;
        p.Adaptation.Criterion = AdaptCriterion.Region; p.Adaptation.RegionMin = new Vec2(0, 0); p.Adaptation.RegionMax = new Vec2(0.5, 0.5);
        p.Adaptation.MaxAspectRatio = 0;
        Adaptation.Adapt(p);
        var file = Path.Combine(Path.GetTempPath(), $"a2d-s31-{Guid.NewGuid():N}.a2d");
        try
        {
            CaseIO.Save(file, p);
            var q = CaseIO.Load(file);
            Assert.NotNull(q.Mesh!.History);
            Assert.Equal(p.Mesh!.History!.Families.Count, q.Mesh.History!.Families.Count);
            Assert.True(Adaptation.Unrefine(q) > 0);
            Assert.Equal(orig.CellCount, q.Mesh!.CellCount);
            Assert.Equal(orig.NodeCount, q.Mesh.NodeCount);
        }
        finally { File.Delete(file); }
    }

    /// <summary>Сетка без истории (старый файл, импорт) не огрубляется и не ломается.</summary>
    [Fact]
    public void Coarsen_WithoutHistory_NoChange()
    {
        var m = Square(4);
        var r = MeshAdaptation.Coarsen(m, Enumerable.Repeat(true, m.CellCount).ToArray());
        Assert.Same(m, r.Mesh);
        Assert.Equal(0, r.Merged);
        var p = CaseTemplates.Find("cavity")!.Create();
        p.PrepareMesh();
        Assert.Equal(0, Adaptation.Unrefine(p));
        Assert.Throws<InvalidOperationException>(() => Adaptation.Unrefine(new Project()));
    }

    /// <summary>
    /// Несжимаемый невязкий NACA 0012, α = 5°: с поправкой дальнего поля Cl не зависит от расстояния до внешней границы
    /// (4 и 36 хорд при одинаковой сетке у профиля), без поправки граница в 4 хордах занижает Cl на ~4 %.
    /// </summary>
    [Fact]
    public void FarfieldVortex_Incompressible_ClIndependentOfBoundary()
    {
        double Cl(double distance, bool vortex)
        {
            var p = CaseTemplates.Find("subsonic")!.Create();
            int extra = (int)Math.Round(Math.Log(distance / 4) / Math.Log(3));
            p.Structured.SurfacePoints = 80; p.Structured.NormalLayers = 24 + 8 * extra; p.Structured.WakePoints = 12 + 4 * extra;
            p.Structured.FarfieldDistance = distance;
            var s = p.Setup;
            s.Solver = SolverKind.PressureBasedIncompressible;
            s.Material.Density = 1.225;
            foreach (var b in s.Boundaries) { b.Velocity = 30; b.FlowAngleDeg = 5; b.Pressure = 0; }
            s.Methods.FarfieldVortex = vortex;
            p.PrepareMesh();
            var f = new FvSolver(p.Mesh!, s);
            f.Run(800);
            Assert.Equal(vortex, f.FarfieldVortexActive);
            if (vortex) Assert.Equal(f.Forces().Cl * 0.5 * 30 * p.Setup.Reference.Area, f.FarfieldCirculation, 2);
            return f.Forces().Cl;
        }
        double far = Cl(36, true), nearOn = Cl(4, true), nearOff = Cl(4, false);
        output.WriteLine($"граница 36c: {far:F4}; 4c с поправкой {nearOn:F4}, без поправки {nearOff:F4}");
        Assert.True(Math.Abs(nearOn - far) < 2e-3, "С поправкой Cl не должен зависеть от границы");
        Assert.True(far - nearOff > 0.015, "Без поправки близкая граница занижает Cl");
    }

    /// <summary>Вихрь несжимаемого потока: скорость Γ/(2πr) по окружности, давление по Бернулли, на бесконечности — поток.</summary>
    [Fact]
    public void PointVortex_Incompressible_BernoulliState()
    {
        var qf = new double[] { 100, 30, 0, 7 };
        var v = PointVortex.Incompressible(qf, new Vec2(0.25, 0));
        Assert.True(v.IsIncompressible);
        var q = new double[4];
        v.State(new Vec2(5, 3), qf, q);
        Assert.Equal(qf, q); // без циркуляции — набегающий поток
        v.Circulation = 10;
        var x = new Vec2(0.25, 2);
        v.State(x, qf, q);
        // над вихрем (по часовой стрелке) скорость увеличивается на Γ/(2πr)
        Assert.Equal(30 + 10 / (2 * Math.PI * 2), q[1], 10);
        Assert.Equal(0, q[2], 10);
        Assert.Equal(100 + 0.5 * (30 * 30 - q[1] * q[1] - q[2] * q[2]), q[0], 10);
        Assert.Equal(7, q[3]); // температура не меняется
    }

    // ================= гидростатически сбалансированная схема =================

    /// <summary>
    /// Устойчивая стратификация на сгущённой к стенкам сетке и на треугольниках: сила плавучести — градиент,
    /// давление её уравновешивает, течения нет. Без сбалансированной схемы остаточная скорость — 3·10⁻⁴ U_b
    /// на сгущённой сетке (Ra = 10⁶) и 1.4·10⁻³ U_b на треугольниках (Ra = 10⁵).
    /// </summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Buoyancy_StableStratification_RestOnClusteredAndTriangles(bool triangles)
    {
        var p = CaseTemplates.NaturalConvectionCavity(triangles ? 1e5 : 1e6, 16);
        var s = p.Setup;
        foreach (var b in s.Boundaries) b.Thermal = WallThermal.Adiabatic;
        s.Bc("lid")!.Thermal = WallThermal.Temperature; s.Bc("lid")!.WallTemperature = 305;
        s.Bc("bottom-wall")!.Thermal = WallThermal.Temperature; s.Bc("bottom-wall")!.WallTemperature = 295;
        s.ForceZones.Clear(); s.ForceZones.Add("lid");
        var m = p.PrepareMesh();
        if (triangles)
        {
            // каждый четырёхугольник — два треугольника по чередующимся диагоналям
            var tags = m.BoundaryTags();
            var cells = new List<int[]>();
            for (int c = 0; c < m.CellCount; c++)
            {
                var q = m.Cells[c];
                if (c % 2 == 0) { cells.Add(new[] { q[0], q[1], q[2] }); cells.Add(new[] { q[0], q[2], q[3] }); }
                else { cells.Add(new[] { q[0], q[1], q[3] }); cells.Add(new[] { q[1], q[2], q[3] }); }
            }
            m = new Mesh2D(m.Nodes, cells, (a, b) => tags.TryGetValue(EdgeKey.Of(a, b), out var z) ? z : null);
        }
        var f = new FvSolver(m, s);
        f.Run(800);
        double vmax = 0;
        for (int c = 0; c < m.CellCount; c++)
            vmax = Math.Max(vmax, Math.Sqrt(f.Q[c * f.NVar + 1] * f.Q[c * f.NVar + 1] + f.Q[c * f.NVar + 2] * f.Q[c * f.NVar + 2]));
        vmax /= s.BuoyancyVelocity();
        double terr = Enumerable.Range(0, m.CellCount).Max(c => Math.Abs(f.Q[c * f.NVar + 3] - 295 - 10 * m.CellCenter[c].Y));
        output.WriteLine($"ячеек {m.CellCount}, |V|max/U_b = {vmax:E2}, итераций {f.Iteration}, отклонение T от линейной {terr:E2} К");
        Assert.Equal("невязки", f.StopReason);
        // на треугольниках остаток — не от баланса давления: температура у адиабатических стенок не точно линейна
        // (граничное значение для градиента — значение ячейки), сила плавучести там — не строго градиент
        Assert.True(vmax < (triangles ? 2.5e-4 : 2e-6), $"|V|max/U_b = {vmax}");
        Assert.Equal(1, f.ZoneHeatTransfer("lid").Nu, 3);
    }
}
