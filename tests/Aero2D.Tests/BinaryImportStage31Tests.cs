using System.Buffers.Binary;
using System.Text;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Xunit;

namespace Aero2D.Tests;

/// <summary>
/// Этап 31: чтение двоичных сеток Gmsh 2.2 и 4.1 и Plot3D (записи Фортрана и поток C, одинарная и двойная точность,
/// iblank, порядок байтов). Файлы пишутся здесь же по описанию формата, результат сверяется с исходной сеткой.
/// </summary>
public class BinaryImportStage31Tests
{
    private static string Temp(string ext) => Path.Combine(Path.GetTempPath(), $"a2d-bin-{Guid.NewGuid():N}{ext}");

    /// <summary>Запись чисел с выбранным порядком байтов.</summary>
    private sealed class Bin(bool big = false)
    {
        public readonly MemoryStream S = new();
        public void Text(string t) { var b = Encoding.ASCII.GetBytes(t); S.Write(b); }
        public void I32(int v) { Span<byte> b = stackalloc byte[4]; if (big) BinaryPrimitives.WriteInt32BigEndian(b, v); else BinaryPrimitives.WriteInt32LittleEndian(b, v); S.Write(b); }
        public void I64(long v) { Span<byte> b = stackalloc byte[8]; if (big) BinaryPrimitives.WriteInt64BigEndian(b, v); else BinaryPrimitives.WriteInt64LittleEndian(b, v); S.Write(b); }
        public void F64(double v) { Span<byte> b = stackalloc byte[8]; if (big) BinaryPrimitives.WriteDoubleBigEndian(b, v); else BinaryPrimitives.WriteDoubleLittleEndian(b, v); S.Write(b); }
        public void F32(float v) { Span<byte> b = stackalloc byte[4]; if (big) BinaryPrimitives.WriteSingleBigEndian(b, v); else BinaryPrimitives.WriteSingleLittleEndian(b, v); S.Write(b); }
        public byte[] Bytes => S.ToArray();
    }

    private static Mesh2D HybridMesh()
    {
        var p = CaseTemplates.Find("flap1-sa")!.Create();
        p.Unstructured.SurfacePoints = 60; p.Unstructured.LayerCount = 6;
        return p.BuildMesh();
    }

    /// <summary>Ячейки сетки как треугольники и четырёхугольники (многоугольники — треугольниками, как при экспорте).</summary>
    private static (List<int[]> Tri, List<int[]> Quad) Elements(Mesh2D m)
    {
        var tri = new List<int[]>(); var quad = new List<int[]>();
        foreach (var c in m.Cells)
        {
            if (c.Length == 3) tri.Add(c);
            else if (c.Length == 4) quad.Add(c);
            else tri.AddRange(MeshImport.Triangulate(m.Nodes, c));
        }
        return (tri, quad);
    }

    private static void PhysicalNames(Bin w, Mesh2D m)
    {
        w.Text("$PhysicalNames\n" + (m.Zones.Count + 1) + "\n");
        foreach (var z in m.Zones) w.Text($"1 {z.Id + 1} \"{z.Name}\"\n");
        w.Text($"2 {m.Zones.Count + 1} \"fluid\"\n$EndPhysicalNames\n");
    }

    /// <summary>Gmsh 2.2, двоичный: блоки элементов «тип, число, число тегов», затем номер, теги и узлы.</summary>
    private static byte[] Gmsh22Binary(Mesh2D m, bool big)
    {
        var w = new Bin(big);
        w.Text("$MeshFormat\n2.2 1 8\n"); w.I32(1); w.Text("\n$EndMeshFormat\n");
        PhysicalNames(w, m);
        w.Text($"$Nodes\n{m.NodeCount}\n");
        for (int i = 0; i < m.NodeCount; i++) { w.I32(i + 1); w.F64(m.Nodes[i].X); w.F64(m.Nodes[i].Y); w.F64(0); }
        w.Text("\n$EndNodes\n");
        int nb = m.FaceCount - m.InternalFaceCount;
        var (tri, quad) = Elements(m);
        w.Text($"$Elements\n{nb + tri.Count + quad.Count}\n");
        int id = 1;
        w.I32(1); w.I32(nb); w.I32(2);
        for (int f = m.InternalFaceCount; f < m.FaceCount; f++) { w.I32(id++); w.I32(m.FaceZoneId[f] + 1); w.I32(m.FaceZoneId[f] + 1); w.I32(m.FaceN0[f] + 1); w.I32(m.FaceN1[f] + 1); }
        foreach (var (cells, len) in new[] { (tri, 3), (quad, 4) })
        {
            if (cells.Count == 0) continue;
            w.I32(len == 3 ? 2 : 3); w.I32(cells.Count); w.I32(2);
            foreach (var c in cells) { w.I32(id++); w.I32(m.Zones.Count + 1); w.I32(1); foreach (int n in c) w.I32(n + 1); }
        }
        w.Text("\n$EndElements\n");
        return w.Bytes;
    }

    /// <summary>Gmsh 4.1, двоичный: сущности (кривые с физическими группами), узлы и элементы блоками, size_t = 8.</summary>
    private static byte[] Gmsh41Binary(Mesh2D m)
    {
        var w = new Bin();
        w.Text("$MeshFormat\n4.1 1 8\n"); w.I32(1); w.Text("\n$EndMeshFormat\n");
        PhysicalNames(w, m);
        w.Text("$Entities\n");
        w.I64(1); w.I64(m.Zones.Count); w.I64(1); w.I64(0);
        w.I32(1); w.F64(0); w.F64(0); w.F64(0); w.I64(0);                       // точка без групп
        foreach (var z in m.Zones)
        {
            w.I32(z.Id + 1); for (int k = 0; k < 6; k++) w.F64(k);
            w.I64(1); w.I32(z.Id + 1); w.I64(2); w.I32(1); w.I32(-1);            // группа, ограничивающие точки
        }
        w.I32(1); for (int k = 0; k < 6; k++) w.F64(k);
        w.I64(1); w.I32(m.Zones.Count + 1); w.I64(m.Zones.Count); foreach (var z in m.Zones) w.I32(z.Id + 1);
        w.Text("\n$EndEntities\n");
        // узлы двумя блоками, второй — параметрический на кривой (u после x, y, z)
        int half = m.NodeCount / 2;
        w.Text("$Nodes\n");
        w.I64(2); w.I64(m.NodeCount); w.I64(1); w.I64(m.NodeCount);
        w.I32(2); w.I32(1); w.I32(0); w.I64(half);
        for (int i = 0; i < half; i++) w.I64(i + 1);
        for (int i = 0; i < half; i++) { w.F64(m.Nodes[i].X); w.F64(m.Nodes[i].Y); w.F64(0); }
        w.I32(1); w.I32(1); w.I32(1); w.I64(m.NodeCount - half);
        for (int i = half; i < m.NodeCount; i++) w.I64(i + 1);
        for (int i = half; i < m.NodeCount; i++) { w.F64(m.Nodes[i].X); w.F64(m.Nodes[i].Y); w.F64(0); w.F64(0.5); }
        w.Text("\n$EndNodes\n");
        int nb = m.FaceCount - m.InternalFaceCount;
        var (tri, quad) = Elements(m);
        w.Text("$Elements\n");
        w.I64(m.Zones.Count + (tri.Count > 0 ? 1 : 0) + (quad.Count > 0 ? 1 : 0)); w.I64(nb + tri.Count + quad.Count); w.I64(1); w.I64(nb + tri.Count + quad.Count);
        long id = 1;
        foreach (var z in m.Zones)
        {
            var faces = m.ZoneFaces(z.Id).ToList();
            w.I32(1); w.I32(z.Id + 1); w.I32(1); w.I64(faces.Count);
            foreach (int f in faces) { w.I64(id++); w.I64(m.FaceN0[f] + 1); w.I64(m.FaceN1[f] + 1); }
        }
        foreach (var (cells, type) in new[] { (tri, 2), (quad, 3) })
        {
            if (cells.Count == 0) continue;
            w.I32(2); w.I32(1); w.I32(type); w.I64(cells.Count);
            foreach (var c in cells) { w.I64(id++); foreach (int n in c) w.I64(n + 1); }
        }
        w.Text("\n$EndElements\n");
        return w.Bytes;
    }

    private static void AssertSame(Mesh2D m, Mesh2D r)
    {
        var (tri, quad) = Elements(m);
        Assert.Equal(tri.Count + quad.Count, r.CellCount);
        Assert.Equal(m.NodeCount, r.NodeCount);
        Assert.Equal(m.TotalArea, r.TotalArea, 9);
        foreach (var z in m.Zones) Assert.Equal(z.FaceCount, r.FindZone(z.Name)!.FaceCount);
    }

    private static Mesh2D LoadBytes(byte[] data, string ext, ZoneNaming naming = ZoneNaming.FromFile)
    {
        var path = Temp(ext);
        try
        {
            File.WriteAllBytes(path, data);
            return MeshImport.Load(new MeshImportSettings { Path = path, Naming = naming });
        }
        finally { File.Delete(path); }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Gmsh22Binary_MatchesSourceMesh(bool bigEndian)
    {
        var m = HybridMesh();
        Assert.True(m.CountCells(3) > 0 && m.CountCells(4) > 0, "Гибридная сетка: треугольники и четырёхугольники");
        var data = Gmsh22Binary(m, bigEndian);
        Assert.True(MeshImport.IsBinaryGmsh(data));
        AssertSame(m, LoadBytes(data, ".msh"));
    }

    [Fact]
    public void Gmsh41Binary_MatchesSourceMesh()
    {
        var m = HybridMesh();
        var data = Gmsh41Binary(m);
        Assert.True(MeshImport.IsBinaryGmsh(data));
        AssertSame(m, LoadBytes(data, ".msh"));
        // без расширения формат определяется по содержимому
        AssertSame(m, LoadBytes(data, ".bin"));
    }

    [Fact]
    public void GmshBinary_Errors()
    {
        var m = HybridMesh();
        var data = Gmsh22Binary(m, false);
        Assert.Throws<InvalidDataException>(() => MeshImport.ReadGmshBinary(data[..(data.Length / 2)]));
        var bad = (byte[])data.Clone();
        int at = Encoding.ASCII.GetString(bad).IndexOf("2.2 1 8\n", StringComparison.Ordinal) + 8;
        bad[at] = 7; // контрольное целое не 1
        Assert.Contains("контрольное", Assert.Throws<InvalidDataException>(() => MeshImport.ReadGmshBinary(bad)).Message);
        Assert.False(MeshImport.IsBinaryGmsh(Encoding.ASCII.GetBytes("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n")));
        Assert.Throws<InvalidDataException>(() => MeshImport.GmshNodeCount(4)); // тетраэдр
    }

    /// <summary>O-сетка вокруг круга (как в текстовом тесте): узлы i = 1 и i = imax совпадают.</summary>
    private static (int Ni, int Nj, double[] X, double[] Y) OGrid()
    {
        int ni = 49, nj = 25;
        var x = new double[ni * nj]; var y = new double[ni * nj];
        for (int j = 0; j < nj; j++)
            for (int i = 0; i < ni; i++)
            {
                double r = 0.5 * Math.Pow(40, (double)j / (nj - 1)), t = 2 * Math.PI * i / (ni - 1);
                x[i + ni * j] = r * Math.Cos(t); y[i + ni * j] = r * Math.Sin(t);
            }
        return (ni, nj, x, y);
    }

    private static byte[] Plot3D(bool fortran, bool multi, bool threeD, bool dbl, bool iblank, bool big)
    {
        var (ni, nj, x, y) = OGrid();
        var w = new Bin(big);
        int dims = threeD ? 3 : 2;
        int real = dbl ? 8 : 4;
        if (multi) { if (fortran) w.I32(4); w.I32(1); if (fortran) w.I32(4); }
        if (fortran) w.I32(4 * dims);
        w.I32(ni); w.I32(nj); if (threeD) w.I32(1);
        if (fortran) w.I32(4 * dims);
        int np = ni * nj;
        int rec = np * dims * real + (iblank ? 4 * np : 0);
        if (fortran) w.I32(rec);
        foreach (var arr in threeD ? new[] { x, y, new double[np] } : new[] { x, y })
            foreach (var v in arr) { if (dbl) w.F64(v); else w.F32((float)v); }
        if (iblank) for (int k = 0; k < np; k++) w.I32(1);
        if (fortran) w.I32(rec);
        return w.Bytes;
    }

    [Theory]
    [InlineData(true, false, false, true, false, false)]   // Фортран, один блок 2D, double
    [InlineData(true, true, true, true, false, false)]     // Фортран, многоблочный 3D, double
    [InlineData(false, true, true, false, true, false)]    // поток C, многоблочный 3D, float, iblank
    [InlineData(false, false, false, true, false, false)]  // поток C, один блок 2D, double
    [InlineData(true, true, false, false, false, true)]    // Фортран, многоблочный 2D, float, big-endian
    public void Plot3DBinary_Variants(bool fortran, bool multi, bool threeD, bool dbl, bool iblank, bool big)
    {
        var data = Plot3D(fortran, multi, threeD, dbl, iblank, big);
        Assert.False(MeshImport.LooksLikeText(data));
        var m = LoadBytes(data, ".x", ZoneNaming.ByLoops);
        var (ni, nj, _, _) = OGrid();
        Assert.Equal((ni - 1) * (nj - 1), m.CellCount);
        Assert.Equal(ni - 1, m.FindZone("wall")!.FaceCount);
        Assert.Equal(ni - 1, m.FindZone("farfield")!.FaceCount);
        Assert.All(m.CellArea, a => Assert.True(a > 0));
        double ring = Math.PI * (20 * 20 - 0.25);
        Assert.InRange(m.TotalArea, 0.99 * ring, ring * (1 + 1e-6));
    }

    [Fact]
    public void Plot3DBinary_UnknownLayout_Throws()
    {
        var data = Plot3D(true, false, false, true, false, false);
        Assert.Throws<InvalidDataException>(() => MeshImport.ReadPlot3DBinary(data[..^3]));
        Assert.True(MeshImport.LooksLikeText(Encoding.ASCII.GetBytes("2 2\n0 1 0 1\n0 0 1 1\n")));
    }
}
