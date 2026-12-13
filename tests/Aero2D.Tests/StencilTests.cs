using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Шаблон МНК-градиента: у треугольников — ячейки с общим узлом (кроме лежащих за стенкой у острой кромки),
/// у четырёхугольников — соседи по граням.
/// </summary>
public class StencilTests(ITestOutputHelper output)
{
    private static Project Triangular(string id = "subsonic", int surface = 80)
    {
        var p = CaseTemplates.Find(id)!.Create();
        p.MeshKind = MeshKind.Triangular;
        p.Unstructured.SurfacePoints = surface; p.Unstructured.MaxCellSize = 3;
        p.PrepareMesh();
        return p;
    }

    [Theory]
    [InlineData(GradientStencil.Auto, 6)]
    [InlineData(GradientStencil.Nodes, 6)]
    [InlineData(GradientStencil.Faces, 3)]
    public void Triangles_StencilSize(GradientStencil stencil, int minInterior)
    {
        var p = Triangular();
        p.Setup.Methods.Stencil = stencil;
        var s = new FvSolver(p.Mesh!, p.Setup);
        var sizes = Enumerable.Range(0, p.Mesh!.CellCount).Select(c => s.StencilOf(c).Length).ToList();
        output.WriteLine($"{stencil}: средний размер шаблона {sizes.Average():F2}, наименьший {sizes.Min()}");
        if (stencil == GradientStencil.Faces) Assert.All(sizes, n => Assert.Equal(3, n));
        else Assert.True(sizes.Average() > 2 * minInterior - 1);
        // в шаблоне нет повторов и самой ячейки
        for (int c = 0; c < p.Mesh.CellCount; c++)
        {
            var st = s.StencilOf(c).ToArray();
            Assert.Equal(st.Length, st.Distinct().Count());
            Assert.DoesNotContain(c, st);
        }
    }

    [Fact]
    public void Quads_AutoUsesFaces()
    {
        var p = Cases.Structured("subsonic", 60, 16, 10);
        var s = new FvSolver(p.Mesh!, p.Setup);
        for (int c = 0; c < p.Mesh!.CellCount; c++) Assert.Equal(p.Mesh.CellFaces[c].Length, s.StencilOf(c).Length);
    }

    /// <summary>Отрезок от ячейки до соседа по шаблону не пересекает стенку; без проверки видимости у задней кромки такие соседи были бы.</summary>
    [Fact]
    public void NodeStencil_NotAcrossWall()
    {
        var p = Triangular(surface: 120);
        var mesh = p.Mesh!;
        var s = new FvSolver(mesh, p.Setup);
        var wall = Enumerable.Range(mesh.InternalFaceCount, mesh.FaceCount - mesh.InternalFaceCount)
            .Where(f => mesh.Zones[mesh.FaceZoneId[f]].Name == "wall").ToList();
        bool Crosses(int a, int b) => wall.Any(f => UnstructuredGenerator.SegmentsCross(
            mesh.CellCenter[a], mesh.CellCenter[b], mesh.Nodes[mesh.FaceN0[f]], mesh.Nodes[mesh.FaceN1[f]]));
        for (int c = 0; c < mesh.CellCount; c++)
            foreach (int nb in s.StencilOf(c).ToArray())
                if (nb >= 0) Assert.False(Crosses(c, nb), $"ячейка {c} → {nb} через стенку");
        // без проверки: ячейки вокруг узла задней кромки (по обе стороны профиля) видят друг друга сквозь стенку
        var te = wall.SelectMany(f => new[] { mesh.FaceN0[f], mesh.FaceN1[f] }).OrderByDescending(n => mesh.Nodes[n].X).First();
        var fan = Enumerable.Range(0, mesh.CellCount).Where(c => mesh.Cells[c].Contains(te)).ToList();
        int hidden = fan.Sum(a => fan.Count(b => b != a && Crosses(a, b)));
        output.WriteLine($"узел кромки {mesh.Nodes[te]}, ячеек вокруг {fan.Count}, пар «за стенкой» {hidden}");
        Assert.True(hidden > 0);
    }

    /// <summary>Узловой шаблон точен для линейного поля (вдали от границ).</summary>
    [Fact]
    public void NodeStencil_LinearFieldExact()
    {
        var p = Triangular();
        var mesh = p.Mesh!;
        p.Setup.Methods.Limiter = LimiterKind.None;
        var s = new FvSolver(mesh, p.Setup);
        s.Initialize();
        int nv = s.NVar;
        var w = s.ExportState();
        for (int c = 0; c < mesh.CellCount; c++)
        {
            var x = mesh.CellCenter[c];
            double rho = 1.2 + 0.01 * x.X - 0.02 * x.Y;
            w[c * nv] = rho; w[c * nv + 1] = 0; w[c * nv + 2] = 0;
        }
        s.ImportState(w, 100);
        s.ComputeResidual(second: true);
        int checkedCells = 0;
        for (int c = 0; c < mesh.CellCount; c++)
        {
            var st = s.StencilOf(c);
            bool interior = true;
            foreach (int nb in st) if (nb < 0 || s.StencilOf(nb).ToArray().Any(k => k < 0)) { interior = false; break; }
            if (!interior) continue;
            checkedCells++;
            Assert.Equal(0.01, s.Gradients[c * nv * 2], 9);
            Assert.Equal(-0.02, s.Gradients[c * nv * 2 + 1], 9);
        }
        Assert.True(checkedCells > mesh.CellCount / 2);
    }

    /// <summary>
    /// Трансзвук (M = 0.8, α = 1.25°) на треугольной сетке: с узловым шаблоном расчёт сходится по невязкам и Cl
    /// близок к расчёту на C-сетке (с поправкой дальнего поля на циркуляцию — на 4 % выше, без неё — на 4 % ниже);
    /// по граням ограничитель срезает пик разрежения (Cl на 6–9 % ниже).
    /// </summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void Transonic_Triangles_ConvergesAndMatchesCGrid()
    {
        var c = CaseTemplates.Find("transonic")!.Create();
        c.PrepareMesh();
        var sc = new FvSolver(c.Mesh!, c.Setup); sc.Run(600);
        double clC = sc.Forces().Cl;
        var t = CaseTemplates.Find("transonic")!.Create();
        t.MeshKind = MeshKind.Triangular;
        t.PrepareMesh();
        var st = new FvSolver(t.Mesh!, t.Setup);
        bool ok = st.Run(600);
        double clT = st.Forces().Cl;
        output.WriteLine($"C-сетка Cl {clC:F4}; треугольники ({t.Mesh!.CellCount} ячеек) Cl {clT:F4}, итераций {st.Iteration}, останов {st.StopReason}");
        Assert.True(ok);
        Assert.Equal("невязки", st.StopReason);
        Assert.InRange(clT / clC, 0.95, 1.06);
    }
}
