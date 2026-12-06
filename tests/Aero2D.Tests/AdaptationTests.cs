using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Адаптация сетки: дробление с висячими узлами, баланс 2:1, перенос решения, проекция на геометрию.</summary>
public class AdaptationTests(ITestOutputHelper output)
{
    private static Mesh2D Square(int n) =>
        StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(1, 1), n, n, 1, "left", "right", "bottom", "top", null);

    private static void AssertBalanced(Mesh2D m)
    {
        for (int f = 0; f < m.InternalFaceCount; f++)
            Assert.InRange(Math.Abs(m.Level(m.Owner[f]) - m.Level(m.Neighbour[f])), 0, 1);
    }

    [Fact]
    public void RefineAll_Triangles_QuadruplesCellsAndKeepsArea()
    {
        var p = CaseTemplates.Find("multi")!.Create();
        p.Unstructured.SurfacePoints = 50; p.Unstructured.MaxCellSize = 4;
        var m = p.BuildMesh();
        var r = MeshAdaptation.Refine(m, Enumerable.Repeat(true, m.CellCount).ToArray());
        Assert.Equal(m.CellCount, r.Refined);
        Assert.True(r.Mesh.CellCount >= 4 * m.CountCells(3));
        Assert.Equal(m.TotalArea, r.Mesh.TotalArea, 9);
        Assert.All(r.Mesh.CellArea, a => Assert.True(a > 0));
        foreach (var z in m.Zones) Assert.Equal(2 * z.FaceCount, r.Mesh.FindZone(z.Name)!.FaceCount);
    }

    /// <summary>Многократное дробление угла квадрата: висячие узлы, баланс уровней, площадь и замкнутость ячеек.</summary>
    [Fact]
    public void RepeatedCornerRefinement_KeepsBalanceAndClosure()
    {
        var m = Square(8);
        for (int cycle = 0; cycle < 4; cycle++)
        {
            var mark = Enumerable.Range(0, m.CellCount).Select(c => m.CellCenter[c].LengthSq < 0.05).ToArray();
            var r = MeshAdaptation.Refine(m, mark, maxLevel: 5);
            m = r.Mesh;
            AssertBalanced(m);
            Assert.Equal(1.0, m.TotalArea, 12);
        }
        output.WriteLine($"ячеек {m.CellCount}, многоугольников {m.CellCount - m.CountCells(3) - m.CountCells(4)}, макс. уровень {m.CellLevel!.Max()}");
        Assert.True(m.CellLevel!.Max() >= 4);
        Assert.True(m.CellCount - m.CountCells(4) > 0, "Должны появиться ячейки с висячими узлами");
        // Замкнутость: сумма нормалей граней ячейки = 0
        for (int c = 0; c < m.CellCount; c++)
        {
            var s = Vec2.Zero;
            foreach (int f in m.CellFaces[c]) s += m.Owner[f] == c ? m.FaceNormal[f] : -m.FaceNormal[f];
            Assert.True(s.Length < 1e-12);
        }
    }

    /// <summary>Перенос линейного поля точен и консервативен.</summary>
    [Fact]
    public void Transfer_IsConservativeAndExactForLinearField()
    {
        var m = Square(10);
        var mark = Enumerable.Range(0, m.CellCount).Select(c => m.CellCenter[c].X > 0.5).ToArray();
        var r = MeshAdaptation.Refine(m, mark);
        int nv = 2;
        var w = new double[m.CellCount * nv];
        for (int c = 0; c < m.CellCount; c++) { var x = m.CellCenter[c]; w[c * nv] = 1 + 2 * x.X - x.Y; w[c * nv + 1] = Math.Sin(3 * x.X) * Math.Cos(2 * x.Y); }
        var t = MeshAdaptation.Transfer(m, r, w, nv);
        var n = r.Mesh;
        for (int k = 0; k < nv; k++)
        {
            double a = 0, b = 0;
            for (int c = 0; c < m.CellCount; c++) a += m.CellArea[c] * w[c * nv + k];
            for (int c = 0; c < n.CellCount; c++) b += n.CellArea[c] * t[c * nv + k];
            Assert.Equal(a, b, 12);
        }
        // Линейное поле во внутренних ячейках (без экстремумов) переносится точно
        for (int c = 0; c < n.CellCount; c++)
        {
            var x = n.CellCenter[c];
            if (x.X < 0.15 || x.X > 0.85 || x.Y < 0.15 || x.Y > 0.85) continue;
            Assert.Equal(1 + 2 * x.X - x.Y, t[c * nv], 10);
        }
    }

    /// <summary>Новые узлы стенки цилиндра проецируются на окружность.</summary>
    [Fact]
    public void BoundaryRefinement_ProjectsToGeometry()
    {
        var p = CaseTemplates.Find("cylinder")!.Create();
        p.MeshKind = MeshKind.Triangular;
        p.Unstructured.SurfacePoints = 40; p.Unstructured.MaxCellSize = 5;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        var zone = p.Bodies[0].Zone;
        var center = new Vec2(p.Bodies[0].OffsetX + 0.5 * p.Bodies[0].Chord, p.Bodies[0].OffsetY);
        double r0 = 0.5 * p.Bodies[0].Chord;
        double MeanDev(Mesh2D mm)
        {
            var z = mm.FindZone(zone)!;
            return mm.ZoneFaces(z.Id).Average(f => Math.Abs(Vec2.Dist(mm.Nodes[mm.FaceN0[f]], center) - r0));
        }
        double dev0 = MeanDev(p.Mesh);
        int faces0 = p.Mesh.FindZone(zone)!.FaceCount;
        var base0 = p.Mesh;
        p.Adaptation.Criterion = AdaptCriterion.Boundary; p.Adaptation.Zone = zone; p.Adaptation.ZoneLayers = 2;
        p.Adaptation.ProjectToGeometry = false;
        Adaptation.Adapt(p);
        double devFlat = MeanDev(p.Mesh);
        p.Mesh = base0; p.Adaptation.ProjectToGeometry = true;
        var rep = Adaptation.Adapt(p);
        output.WriteLine(rep.ToString());
        var m = p.Mesh;
        double dev1 = MeanDev(m);
        output.WriteLine($"среднее отклонение узлов стенки от окружности: исходная {dev0:E2}, без проекции {devFlat:E2}, с проекцией {dev1:E2}");
        Assert.Equal(2 * faces0, m.FindZone(zone)!.FaceCount);
        Assert.True(devFlat > dev0, "Середины прямых рёбер отстоят от окружности");
        Assert.True(dev1 < 0.5 * devFlat && dev1 <= dev0, "Новые узлы должны лежать на исходной геометрии");
        Assert.All(m.CellArea, a => Assert.True(a > 0));
    }

    /// <summary>
    /// Дозвуковой профиль: адаптация по градиенту числа Маха после расчёта. Перенесённое решение сразу даёт близкий Cl,
    /// расчёт на адаптированной сетке продолжается и сходится.
    /// </summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void GradientAdaptation_ContinuesFromTransferredSolution()
    {
        var p = CaseTemplates.Find("multi")!.Create();
        p.Bodies.RemoveAt(1);
        p.Unstructured.SurfacePoints = 70; p.Unstructured.MaxCellSize = 3;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var s = new FvSolver(p.Mesh, p.Setup); s.Initialize();
        Assert.True(s.Run(400), "Расчёт на исходной сетке не сошёлся");
        p.Solver = s;
        double cl0 = s.Forces().Cl;
        p.Adaptation.Criterion = AdaptCriterion.Gradient; p.Adaptation.Field = FieldKind.Mach; p.Adaptation.RefineFraction = 0.15;
        var rep = Adaptation.Adapt(p);
        output.WriteLine(rep.ToString());
        Assert.True(rep.SolutionTransferred);
        Assert.True(rep.CellsAfter > rep.CellsBefore * 1.3);
        var n = p.Solver!;
        double clT = n.Forces().Cl;
        Assert.True(n.Run(400), "Расчёт на адаптированной сетке не сошёлся");
        double cl1 = n.Forces().Cl;
        output.WriteLine($"Cl: исходная {cl0:F4}, после переноса {clT:F4}, на адаптированной {cl1:F4}");
        Assert.InRange(Math.Abs(clT - cl0), 0, 0.1 * Math.Abs(cl0));
        Assert.InRange(Math.Abs(cl1 - cl0), 0, 0.05 * Math.Abs(cl0));
        // Отмечены прежде всего ячейки у передней кромки (наибольший градиент)
        var m = p.Mesh;
        int le = Enumerable.Range(0, m.CellCount).Where(c => m.Level(c) > 0).Count(c => m.CellCenter[c].X < 0.1 && Math.Abs(m.CellCenter[c].Y) < 0.1);
        Assert.True(le > 0);
    }

    /// <summary>Трансзвуковой профиль: адаптация по скачкам сгущает сетку у скачка на верхней поверхности.</summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [SlowFact]
    public void ShockAdaptation_RefinesNearShock()
    {
        var p = CaseTemplates.Find("transonic")!.Create();
        p.MeshKind = MeshKind.Triangular;
        p.Unstructured.SurfacePoints = 140; p.Unstructured.MaxCellSize = 3;
        p.Setup.Methods.VenkatK = 5; // на треугольной сетке ограничитель должен быть сильнее, чем на C-сетке
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var s = new FvSolver(p.Mesh, p.Setup); s.Initialize(); s.Run(400);
        double cl0 = s.Forces().Cl;
        p.Solver = s;
        p.Adaptation.Criterion = AdaptCriterion.Shock; p.Adaptation.RefineFraction = 0.03;
        for (int k = 0; k < 2; k++)
        {
            var rep = Adaptation.Adapt(p);
            output.WriteLine(rep.ToString());
            p.Solver!.Run(300);
        }
        var m = p.Mesh;
        var fine = Enumerable.Range(0, m.CellCount).Where(c => m.Level(c) >= 2).Select(c => m.CellCenter[c]).ToList();
        output.WriteLine($"ячеек уровня 2: {fine.Count}; Cl = {cl0:F4} → {p.Solver.Forces().Cl:F4}");
        Assert.Contains(fine, x => x.X > 0.4 && x.X < 0.8 && x.Y > 0 && x.Y < 0.5);
        Assert.InRange(p.Solver.Forces().Cl, 0.9 * cl0, 1.1 * cl0);
    }
}
