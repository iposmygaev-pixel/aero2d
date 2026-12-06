using System.Globalization;
using System.Text;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Импорт сеток Gmsh и Plot3D.</summary>
public class MeshImportTests(ITestOutputHelper output)
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    private static string Temp(string ext) => Path.Combine(Path.GetTempPath(), $"a2d-{Guid.NewGuid():N}{ext}");

    [Fact]
    public void Gmsh22_RoundTrip_KeepsCellsAndZones()
    {
        var p = CaseTemplates.Find("multi")!.Create();
        p.Unstructured.SurfacePoints = 60; p.Unstructured.MaxCellSize = 3;
        var m = p.BuildMesh();
        var path = Temp(".msh");
        try
        {
            MeshImport.WriteGmsh(path, m);
            var r = MeshImport.Load(new MeshImportSettings { Path = path });
            Assert.Equal(m.CellCount, r.CellCount);
            Assert.Equal(m.NodeCount, r.NodeCount);
            Assert.Equal(m.TotalArea, r.TotalArea, 9);
            foreach (var z in m.Zones) Assert.Equal(z.FaceCount, r.FindZone(z.Name)!.FaceCount);
        }
        finally { File.Delete(path); }
    }

    /// <summary>Gmsh 4.1: прямоугольник 2×1 из четырёхугольника и двух треугольников, физические группы рёбер.</summary>
    [Fact]
    public void Gmsh41_ReadsPhysicalGroupsAndMixedElements()
    {
        const string text = """
            $MeshFormat
            4.1 0 8
            $EndMeshFormat
            $PhysicalNames
            3
            1 1 "inlet"
            1 2 "outlet"
            1 3 "walls"
            $EndPhysicalNames
            $Entities
            0 4 1 0
            1 0 0 0 0 1 0 1 1 2 1 -2
            2 2 0 0 2 1 0 1 2 2 3 -4
            3 0 0 0 2 0 0 1 3 2 1 -3
            4 0 1 0 2 1 0 1 3 2 2 -4
            1 0 0 0 2 1 0 0 4 1 2 3 4
            $EndEntities
            $Nodes
            1 6 1 6
            2 1 0 6
            1
            2
            3
            4
            5
            6
            0 0 0
            1 0 0
            2 0 0
            0 1 0
            1 1 0
            2 1 0
            $EndNodes
            $Elements
            6 9 1 9
            1 1 1 1
            1 1 4
            1 2 1 1
            2 3 6
            1 3 1 2
            3 1 2
            4 2 3
            1 4 1 2
            5 4 5
            6 5 6
            2 1 3 1
            7 1 2 5 4
            2 1 2 2
            8 2 3 6
            9 2 6 5
            $EndElements
            """;
        var raw = MeshImport.ReadGmsh(text);
        var m = MeshImport.Build(raw, ZoneNaming.FromFile);
        Assert.Equal(3, m.CellCount);
        Assert.Equal(2.0, m.TotalArea, 12);
        Assert.Equal(1, m.FindZone("inlet")!.FaceCount);
        Assert.Equal(1, m.FindZone("outlet")!.FaceCount);
        Assert.Equal(4, m.FindZone("walls")!.FaceCount);
        Assert.Null(m.FindZone("default"));
    }

    /// <summary>Plot3D: одноблочная O-сетка вокруг круга (шов i = 1 / i = imax совпадает) — шов сливается, зоны по контурам.</summary>
    [Fact]
    public void Plot3D_OGrid_MergesSeamAndNamesLoops()
    {
        int ni = 65, nj = 33;
        var sb = new StringBuilder();
        sb.Append(ni).Append(' ').Append(nj).Append('\n');
        var xs = new List<double>(); var ys = new List<double>();
        for (int j = 0; j < nj; j++)
            for (int i = 0; i < ni; i++)
            {
                double r = 0.5 * Math.Pow(40, (double)j / (nj - 1)), t = -2 * Math.PI * i / (ni - 1); // по ч.с. — проверка ориентации
                xs.Add(r * Math.Cos(t)); ys.Add(r * Math.Sin(t));
            }
        foreach (var v in xs.Concat(ys)) sb.Append(v.ToString("R", Ci)).Append('\n');
        var path = Temp(".x");
        try
        {
            File.WriteAllText(path, sb.ToString());
            var m = MeshImport.Load(new MeshImportSettings { Path = path, Naming = ZoneNaming.ByLoops });
            Assert.Equal((ni - 1) * (nj - 1), m.CellCount);
            Assert.Equal(2, m.Zones.Count);
            Assert.Equal(ni - 1, m.FindZone("wall")!.FaceCount);
            Assert.Equal(ni - 1, m.FindZone("farfield")!.FaceCount);
            Assert.All(m.CellArea, a => Assert.True(a > 0));
            double ring = Math.PI * (20 * 20 - 0.25);
            Assert.InRange(m.TotalArea, 0.99 * ring, ring);
        }
        finally { File.Delete(path); }
    }

    /// <summary>Plot3D многоблочный 3D-файл (k = 1): два блока канала со стыком — стык становится внутренним.</summary>
    [Fact]
    public void Plot3D_MultiBlock3D_InterfaceBecomesInternal()
    {
        var sb = new StringBuilder("2\n11 6 1\n11 6 1\n");
        for (int b = 0; b < 2; b++)
        {
            var x = new List<double>(); var y = new List<double>(); var z = new List<double>();
            for (int j = 0; j < 6; j++) for (int i = 0; i < 11; i++) { x.Add(b + i / 10.0); y.Add(j / 5.0); z.Add(0); }
            foreach (var v in x.Concat(y).Concat(z)) sb.Append(v.ToString("E10", Ci)).Append(' ');
            sb.Append('\n');
        }
        var raw = MeshImport.ReadPlot3D(sb.ToString());
        var m = MeshImport.Build(raw, ZoneNaming.FromFile);
        Assert.Equal(2 * 10 * 5, m.CellCount);
        Assert.Equal(2.0, m.TotalArea, 10);
        Assert.Equal(5, m.FindZone("b1-imin")!.FaceCount);
        Assert.Equal(5, m.FindZone("b2-imax")!.FaceCount);
        Assert.Null(m.FindZone("b1-imax"));
        Assert.Null(m.FindZone("b2-imin"));
        Assert.Equal(2 * 10 + 2 * 10 + 10, m.FaceCount - m.InternalFaceCount);
    }

    /// <summary>Импортированная сетка в проекте: расчёт совпадает с расчётом на исходной сетке.</summary>
    [Fact]
    public void ImportedProject_SolvesLikeNative()
    {
        var p = CaseTemplates.Find("subsonic")!.Create();
        p.Structured.SurfacePoints = 80; p.Structured.NormalLayers = 24; p.Structured.WakePoints = 16;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var a = new FvSolver(p.Mesh, p.Setup); a.Initialize(); a.Run(40);
        var path = Temp(".msh");
        try
        {
            MeshImport.WriteGmsh(path, p.Mesh);
            var q = CaseTemplates.Find("subsonic")!.Create();
            q.MeshKind = MeshKind.Imported;
            q.Import.Path = path;
            q.Mesh = q.BuildMesh(); q.SyncBoundaries(); q.UpdateReference();
            Assert.Equal(p.Setup.Reference.Length, q.Setup.Reference.Length, 3);
            var b = new FvSolver(q.Mesh, q.Setup); b.Initialize(); b.Run(40);
            output.WriteLine($"исходная: Cl = {a.Forces().Cl:F6}; импорт: Cl = {b.Forces().Cl:F6}");
            Assert.Equal(a.Forces().Cl, b.Forces().Cl, 6);
        }
        finally { File.Delete(path); }
    }

    [Fact]
    public void Gmsh_Binary_IsRejectedWithMessage()
    {
        var ex = Assert.Throws<InvalidDataException>(() => MeshImport.ReadGmsh("$MeshFormat\n4.1 1 8\n$EndMeshFormat\n"));
        Assert.Contains("ASCII", ex.Message);
    }
}
