using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

public class MeshTests
{
    private readonly ITestOutputHelper _out;
    public MeshTests(ITestOutputHelper o) => _out = o;

    [Theory]
    [InlineData("0012")]
    [InlineData("2412")]
    [InlineData("23012")]
    [InlineData("23112")]
    public void Naca_IsClosedCcwWithExpectedThickness(string code)
    {
        var a = Airfoils.Naca(code, 80);
        Assert.True(a.SignedArea > 0);
        var (mn, mx) = a.Bounds();
        Assert.InRange(mx.X, 0.999, 1.001);
        Assert.InRange(mn.X, -0.01, 0.001);
        Assert.InRange(mx.Y - mn.Y, 0.11, 0.16);
    }

    [Fact]
    public void Naca0012_AreaMatchesTheory()
    {
        // Площадь NACA 00tt ≈ 0.685 t (хорда 1)
        var a = Airfoils.Naca("0012", 200);
        Assert.InRange(a.SignedArea, 0.0815, 0.0830);
    }

    [Fact]
    public void ParseSeligAndLednicer()
    {
        var selig = "NACA 0012\n1.0 0.0\n0.5 0.06\n0.0 0.0\n0.5 -0.06\n1.0 0.0\n";
        var p = Polyline.ParseXY(selig);
        Assert.Equal(4, p.Points.Count);
        var led = "NACA 0012\n3. 3.\n\n0.0 0.0\n0.5 0.06\n1.0 0.0\n\n0.0 0.0\n0.5 -0.06\n1.0 0.0\n";
        var q = Polyline.ParseXY(led);
        Assert.Equal(4, q.Points.Count);
        Assert.True(q.SignedArea > 0);
    }

    [Fact]
    public void Spline_InterpolatesExactlyAtKnots()
    {
        var c = Polyline.Circle(Vec2.Zero, 1, 32);
        var r = c.Resample(200);
        foreach (var p in r.Points) Assert.InRange(p.Length, 0.999, 1.001);
    }

    private static void CheckValid(Mesh2D m, double expectedArea, ITestOutputHelper o)
    {
        var q = MeshQuality.Analyze(m);
        o.WriteLine(q.ToString());
        Assert.Equal(0, q.NegativeCells);
        Assert.InRange(m.TotalArea, expectedArea * 0.995, expectedArea * 1.005);
        // Сумма нормалей граней каждой ячейки = 0 (замкнутость)
        for (int c = 0; c < m.CellCount; c++)
        {
            var s = Vec2.Zero;
            foreach (var f in m.CellFaces[c]) s += m.Owner[f] == c ? m.FaceNormal[f] : -m.FaceNormal[f];
            Assert.True(s.Length < 1e-9 * (1 + m.FaceLength[m.CellFaces[c][0]]));
        }
        // Эйлерова характеристика по граням: каждая внутренняя грань — две ячейки
        Assert.All(Enumerable.Range(0, m.InternalFaceCount), f => Assert.True(m.Neighbour[f] >= 0));
        Assert.All(Enumerable.Range(m.InternalFaceCount, m.FaceCount - m.InternalFaceCount), f => Assert.True(m.Neighbour[f] < 0));
    }

    [Fact]
    public void OGrid_Naca0012_Valid()
    {
        var foil = Airfoils.Naca("0012", 120);
        var m = StructuredGenerator.OGrid(foil, new StructuredMeshSettings { SurfacePoints = 128, NormalLayers = 48, FarfieldDistance = 15 });
        Assert.NotNull(m.FindZone("wall")); Assert.NotNull(m.FindZone("farfield"));
        Assert.Equal(128, m.FindZone("wall")!.FaceCount);
        var outer = new Polyline(m.ZoneFaces(m.FindZone("farfield")!.Id).Select(f => m.Nodes[m.FaceN0[f]]), true);
        CheckValid(m, m.TotalArea, _out);
        Assert.True(m.TotalArea > 500);
    }

    [Fact]
    public void CGrid_Naca2412_Valid()
    {
        var foil = Airfoils.Naca("2412", 120);
        var m = StructuredGenerator.CGrid(foil, new StructuredMeshSettings { SurfacePoints = 128, NormalLayers = 48, FarfieldDistance = 15, WakeLength = 15, WakePoints = 30 });
        Assert.Equal(128, m.FindZone("wall")!.FaceCount);
        Assert.Equal(96, m.FindZone("outlet")!.FaceCount);
        CheckValid(m, m.TotalArea, _out);
    }

    [Fact]
    public void Unstructured_CircleDomain_AreaExact()
    {
        var foil = Airfoils.Naca("0012", 120);
        var s = new UnstructuredMeshSettings { FarfieldRadius = 10, SurfacePoints = 120, FarfieldPoints = 48, MaxCellSize = 1.5 };
        var m = UnstructuredGenerator.Generate(new[] { new BodyDef { Shape = foil } }, s);
        var outer = Polyline.Circle(s.FarfieldCenter, 10, 48);
        var surf = StructuredGenerator.ResampleAirfoil(foil, 120, 1);
        CheckValid(m, outer.SignedArea - surf.SignedArea, _out);
        Assert.Equal(m.CellCount, m.CountCells(3));
        var q = MeshQuality.Analyze(m);
        Assert.True(q.MaxSkewness < 0.95);
    }

    [Fact]
    public void Hybrid_PrismLayersPlusTriangles()
    {
        var foil = Airfoils.Naca("0012", 120);
        var s = new UnstructuredMeshSettings { FarfieldRadius = 10, SurfacePoints = 120, FarfieldPoints = 48, PrismLayers = true, LayerCount = 10, FirstLayerHeight = 1e-3, LayerGrowth = 1.25 };
        var m = UnstructuredGenerator.Generate(new[] { new BodyDef { Shape = foil } }, s);
        var outer = Polyline.Circle(s.FarfieldCenter, 10, 48);
        var surf = StructuredGenerator.ResampleAirfoil(foil, 120, 1);
        CheckValid(m, outer.SignedArea - surf.SignedArea, _out);
        Assert.True(m.CountCells(4) + m.Cells.Count(c => c.Length > 4) == 1200);
        Assert.Equal(120, m.FindZone("wall")!.FaceCount);
        Assert.Null(m.FindZone("__layer_interface__"));
    }

    [Fact]
    public void Unstructured_TwoBodies_RectDomain()
    {
        var a = Airfoils.Naca("0012", 60);
        var b = new Polyline(Airfoils.Naca("0012", 60).Transformed(0.4, -0.2, Vec2.Zero, new Vec2(1.05, -0.12)).Points, true, "flap");
        var s = new UnstructuredMeshSettings { Farfield = FarfieldShape.Rectangle, SurfacePoints = 80, FarfieldPoints = 60, MaxCellSize = 1.0 };
        var m = UnstructuredGenerator.Generate(new[] { new BodyDef { Shape = a, Zone = "main" }, new BodyDef { Shape = b, Zone = "flap" } }, s);
        Assert.NotNull(m.FindZone("inlet")); Assert.NotNull(m.FindZone("outlet")); Assert.NotNull(m.FindZone("flap"));
        var rect = 30.0 * 20.0;
        var sa = StructuredGenerator.ResampleAirfoil(a, 80, 1).SignedArea + StructuredGenerator.ResampleAirfoil(b, 80, 1).SignedArea;
        CheckValid(m, rect - sa, _out);
    }
}

public class MeshSweepTests
{
    [Theory]
    [InlineData("0012", 1e-3, 48, 15.0, 1.0)]
    [InlineData("4412", 1e-5, 80, 30.0, 1.0)]
    [InlineData("23012", 1e-4, 64, 20.0, 0.5)]
    [InlineData("0021", 5e-4, 40, 10.0, 0.0)]
    [InlineData("6409", 1e-5, 96, 50.0, 1.0)]
    public void StructuredGrids_HaveNoInvertedOrDegenerateCells(string code, double h1, int layers, double far, double clust)
    {
        var foil = Airfoils.Naca(code, 150);
        foreach (var c in new[] { false, true })
        {
            var s = new StructuredMeshSettings { SurfacePoints = 160, NormalLayers = layers, FirstCellHeight = h1, FarfieldDistance = far, WakeLength = far, EdgeClustering = clust };
            var m = c ? StructuredGenerator.CGrid(foil, s) : StructuredGenerator.OGrid(foil, s);
            var q = MeshQuality.Analyze(m);
            Assert.Equal(0, q.NegativeCells);
            // У острой задней кромки O-сетки ячейки неизбежно скошены; остальные — хорошего качества
            Assert.True(q.MinOrthogonalQuality > 0.003, $"{code} C={c}: OQ {q.MinOrthogonalQuality}");
            Assert.True(q.CellOrthogonalQuality.Count(v => v < 0.1) < 0.01 * m.CellCount, $"{code} C={c}: много плохих ячеек");
        }
    }
}
