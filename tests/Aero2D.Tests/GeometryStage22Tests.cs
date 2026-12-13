using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using PureHDF;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Этап 22: профили NACA 6-й серии, правка контура мышью, анизотропная адаптация, формат CGNS.</summary>
public class GeometryStage22Tests(ITestOutputHelper output)
{
    private static string Temp(string ext) => Path.Combine(Path.GetTempPath(), $"a2d-{Guid.NewGuid():N}{ext}");

    // ================= NACA 6-й серии =================

    [Theory]
    [InlineData("65-010", 2, 0.0, 0.10, 1.0, false)]
    [InlineData("NACA 64-212", 1, 0.2, 0.12, 1.0, false)]
    [InlineData("63(2)-415", 0, 0.4, 0.15, 1.0, false)]
    [InlineData("65₂-415 a=0.5", 2, 0.4, 0.15, 0.5, false)]
    [InlineData("67-310", 4, 0.3, 0.10, 1.0, false)]
    [InlineData("64A210", 6, 0.2, 0.10, 0.8, true)]
    public void Naca6_Parse(string code, int family, double cl, double t, double a, bool aSeries)
    {
        Assert.True(Naca6.IsSixSeries(code));
        var s = Naca6.Parse(code);
        Assert.Equal(family, s.Family);
        Assert.Equal(cl, s.DesignCl, 12);
        Assert.Equal(t, s.Thickness, 12);
        Assert.Equal(aSeries, s.ASeries);
        if (!aSeries) Assert.Equal(a, s.A, 12);
    }

    [Theory]
    [InlineData("2412")]
    [InlineData("23012")]
    [InlineData("6412")] // 4 цифры — четырёхзначный профиль, не 6-я серия
    public void Naca6_NotSixSeries(string code) => Assert.False(Naca6.IsSixSeries(code));

    [Theory]
    [InlineData("68-012")]
    [InlineData("65-0x2")]
    [InlineData("66A210")]
    public void Naca6_InvalidCodes_Rejected(string code)
    {
        Assert.NotNull(Airfoils.CheckNaca(code));
    }

    /// <summary>Толщина 65-010 по таблице Эбботта и фон Дёнхоффа (полутолщина в % хорды).</summary>
    [Theory]
    [InlineData(0.005, 0.772)]
    [InlineData(0.0125, 1.169)]
    [InlineData(0.025, 1.574)]
    [InlineData(0.05, 2.177)]
    [InlineData(0.10, 3.040)]
    [InlineData(0.40, 4.995)]
    [InlineData(0.70, 3.156)]
    [InlineData(0.90, 0.810)]
    public void Naca65010_MatchesPublishedOrdinates(double x, double ytPercent)
    {
        var poly = Naca6.Build("65-010", 200);
        double y = UpperAt(poly.Points, x);
        Assert.Equal(ytPercent / 100, y, 0.0002);
    }

    private static double UpperAt(IReadOnlyList<Vec2> pts, double x)
    {
        // верхняя сторона — от задней кромки к носку, x убывает
        for (int i = 0; i + 1 < pts.Count; i++)
        {
            var a = pts[i]; var b = pts[i + 1];
            if (b.X > a.X) break;
            if (x <= a.X && x >= b.X) return a.Y + (b.Y - a.Y) * (x - a.X) / (b.X - a.X);
        }
        throw new InvalidOperationException("x вне верхней стороны");
    }

    /// <summary>Максимальная толщина — заданная, её положение сдвигается назад от 63 к 67 серии.</summary>
    [Fact]
    public void Naca6_MaxThicknessPosition_MovesAftWithFamily()
    {
        double prev = 0;
        foreach (var code in new[] { "63-012", "64-012", "65-012", "66-012", "67-012" })
        {
            var pts = Naca6.Build(code, 300).Points;
            var top = pts.MaxBy(p => p.Y);
            var bottom = pts.MinBy(p => p.Y);
            output.WriteLine($"{code}: t = {top.Y - bottom.Y:F5} при x = {top.X:F3}");
            Assert.Equal(0.12, top.Y - bottom.Y, 0.0005);
            Assert.True(top.X > prev);
            prev = top.X;
        }
        Assert.InRange(prev, 0.45, 0.52);
    }

    /// <summary>Средняя линия a = 1: при cl = 1 стрелка в середине хорды −(1/4π)·[0.25·ln 0.25 + …] ≈ 0.0552.</summary>
    [Fact]
    public void Naca6_MeanLine_A1_Analytic()
    {
        var (y, slope) = Naca6.MeanLine(1.0, 1.0, 0.5);
        Assert.Equal(-(0.5 * Math.Log(0.5) + 0.5 * Math.Log(0.5)) / (4 * Math.PI), y, 1e-9);
        Assert.Equal(0, slope, 1e-9);
        // профиль 65-410 изогнут: средняя точка выше нуля, а контур замкнут и без самопересечений
        var pts = Airfoils.Naca("65-410", 120).Points;
        Assert.False(ContourEditor.SelfIntersects(pts));
        Assert.True(pts.Average(p => p.Y) > 0.01);
    }

    [Fact]
    public void Naca6_Project_BuildsMesh()
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Bodies[0].NacaCode = "64A210";
        p.PrepareMesh();
        Assert.True(p.Mesh!.CellCount > 1000);
        Assert.All(p.Mesh.CellArea, a => Assert.True(a > 0));
    }

    // ================= правка контура =================

    [Fact]
    public void ContourEditor_Handles_IncludeLeadingEdge()
    {
        var pts = Airfoils.Naca("0012", 80).Points;
        var h = ContourEditor.Handles(pts, 12);
        int le = Enumerable.Range(0, pts.Count).MinBy(i => pts[i].X);
        Assert.Contains(le, h);
        Assert.Contains(0, h);
        Assert.InRange(h.Length, 11, 12);
        Assert.Equal(h.Distinct().Count(), h.Length);
    }

    /// <summary>Сдвиг опорной точки: она смещается целиком, точки дальше радиуса влияния не двигаются, контур гладкий.</summary>
    [Fact]
    public void ContourEditor_Drag_IsLocalAndSmooth()
    {
        var pts = Airfoils.Naca("0012", 100).Points;
        var s = ContourEditor.ArcLength(pts);
        int h = Enumerable.Range(0, pts.Count).MinBy(i => Math.Abs(pts[i].X - 0.4) + (pts[i].Y > 0 ? 0 : 1));
        var delta = new Vec2(0, 0.02);
        double radius = 0.2;
        var moved = ContourEditor.Drag(pts, h, delta, radius);
        Assert.Equal(pts[h] + delta, moved[h]);
        for (int i = 0; i < pts.Count; i++)
        {
            double d = Math.Abs(s[i] - s[h]); d = Math.Min(d, s[^1] - d);
            if (d >= radius) Assert.Equal(pts[i], moved[i]);
            else Assert.InRange((moved[i] - pts[i]).Y, 0, 0.02 + 1e-15);
        }
        Assert.False(ContourEditor.SelfIntersects(moved));
        // большой сдвиг вниз через профиль — самопересечение
        var bad = ContourEditor.Drag(pts, h, new Vec2(0, -0.2), 0.02);
        Assert.True(ContourEditor.SelfIntersects(bad));
    }

    /// <summary>Контур в мировых координатах → тело из точек: Build возвращает те же точки, сетка строится.</summary>
    [Fact]
    public void Body_SetWorldContour_RoundTrip()
    {
        var p = new Project { MeshKind = MeshKind.Triangular };
        var b = p.Bodies[0];
        b.AngleDeg = 4; b.Chord = 2; b.OffsetX = 0.3;
        var world = b.Build().Points.ToArray();
        int h = ContourEditor.Handles(world, 16)[3];
        var moved = ContourEditor.Drag(world, h, new Vec2(0.01, 0.03), 0.4);
        b.SetWorldContour(moved);
        var back = b.Build().Points;
        Assert.Equal(moved.Length, back.Count);
        for (int i = 0; i < moved.Length; i++) Assert.True(Vec2.Dist(moved[i], back[i]) < 1e-12);
        p.PrepareMesh();
        Assert.True(p.Mesh!.CellCount > 500);
    }

    // ================= анизотропная адаптация =================

    /// <summary>Направление роста поля вдоль x: четырёхугольники делятся пополам поперёк x (ширина вдвое меньше).</summary>
    [Fact]
    public void Refine_Directional_HalvesAlongDirection()
    {
        var m = StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(1, 1), 8, 8, 1, "left", "right", "bottom", "top", null);
        var mark = Enumerable.Range(0, m.CellCount).Select(c => m.CellCenter[c].X > 0.4 && m.CellCenter[c].X < 0.6).ToArray();
        int marked = mark.Count(x => x);
        var r = MeshAdaptation.Refine(m, mark, direction: c => new Vec2(1, 0.05));
        Assert.Equal(marked, r.Directional);
        Assert.Equal(m.CellCount + marked, r.Mesh.CellCount);
        Assert.Equal(1.0, r.Mesh.TotalArea, 12);
        var thin = Enumerable.Range(0, r.Mesh.CellCount).Where(c => r.Mesh.CellCenter[c].X > 0.4 && r.Mesh.CellCenter[c].X < 0.6).ToList();
        foreach (int c in thin)
        {
            var xs = r.Mesh.Cells[c].Select(n => r.Mesh.Nodes[n].X).ToArray();
            var ys = r.Mesh.Cells[c].Select(n => r.Mesh.Nodes[n].Y).ToArray();
            Assert.Equal(1.0 / 16, xs.Max() - xs.Min(), 9);
            Assert.Equal(1.0 / 8, ys.Max() - ys.Min(), 9);
        }
        // без направления — изотропно, четыре дочерние ячейки
        var iso = MeshAdaptation.Refine(m, mark);
        Assert.Equal(0, iso.Directional);
        Assert.Equal(m.CellCount + 3 * marked, iso.Mesh.CellCount);
    }

    /// <summary>Наклонное направление (45°) не делит ячейку пополам — только изотропно.</summary>
    [Fact]
    public void Refine_DiagonalDirection_StaysIsotropic()
    {
        var m = StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(1, 1), 4, 4, 1, "left", "right", "bottom", "top", null);
        var mark = Enumerable.Repeat(true, m.CellCount).ToArray();
        var r = MeshAdaptation.Refine(m, mark, direction: c => new Vec2(1, 1));
        Assert.Equal(0, r.Directional);
        Assert.Equal(4 * m.CellCount, r.Mesh.CellCount);
    }

    /// <summary>Адаптация по скачку с анизотропией на C-сетке: часть ячеек делится пополам, ячеек меньше, чем при изотропной.</summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void ShockAdaptation_Anisotropic_FewerCells()
    {
        int Cells(bool aniso)
        {
            var q = new Project { MeshKind = MeshKind.CGrid };
            q.Structured.SurfacePoints = 80; q.Structured.NormalLayers = 24; q.Structured.WakePoints = 16;
            q.PrepareMesh();
            foreach (var b in q.Setup.Boundaries) { b.Mach = 0.8; b.FlowAngleDeg = 1.25; }
            q.UpdateReference();
            q.Solver = new FvSolver(q.Mesh!, q.Setup);
            q.Solver.Run(120);
            var rep = Adaptation.Adapt(q, new AdaptSettings { Criterion = AdaptCriterion.Shock, Anisotropic = aniso });
            output.WriteLine(rep.ToString());
            if (aniso) Assert.True(rep.Directional > 0);
            else Assert.Equal(0, rep.Directional);
            return rep.CellsAfter;
        }
        Assert.True(Cells(true) < Cells(false));
    }

    // ================= CGNS =================

    [Theory]
    [InlineData(MeshKind.CGrid)]
    [InlineData(MeshKind.Hybrid)]
    [InlineData(MeshKind.Triangular)]
    public void Cgns_RoundTrip_KeepsMeshAndZones(MeshKind kind)
    {
        var p = new Project { MeshKind = kind };
        p.PrepareMesh();
        var m = p.Mesh!;
        var path = Temp(".cgns");
        try
        {
            Fields.ExportCgns(path, m, null, p.Setup);
            Assert.Equal(MeshFileFormat.Cgns, MeshImport.Detect(path));
            var r = MeshImport.Load(new MeshImportSettings { Path = path });
            Assert.Equal(m.NodeCount, r.NodeCount);
            Assert.Equal(m.TotalArea, r.TotalArea, 9);
            // многоугольники (висячие узлы) записываются треугольниками — ячеек не меньше, зоны те же
            Assert.True(r.CellCount >= m.CellCount);
            Assert.Equal(m.Zones.Select(z => (z.Name, z.FaceCount)).OrderBy(z => z.Name), r.Zones.Select(z => (z.Name, z.FaceCount)).OrderBy(z => z.Name));
        }
        finally { File.Delete(path); }
    }

    /// <summary>Сетка после адаптации (многоугольники с висячими узлами): запись CGNS/Gmsh/SU2 без вырожденных треугольников.</summary>
    [Fact]
    public void Export_AdaptedMesh_TriangulatesWithoutDegenerateCells()
    {
        var m = StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(1, 1), 6, 6, 1, "left", "right", "bottom", "top", null);
        var mark = Enumerable.Range(0, m.CellCount).Select(c => m.CellCenter[c].LengthSq < 0.1).ToArray();
        m = MeshAdaptation.Refine(m, mark).Mesh;
        int polys = m.Cells.Count(c => c.Length > 4);
        Assert.True(polys > 0);
        foreach (var poly in m.Cells.Where(c => c.Length > 4))
        {
            var tris = MeshImport.Triangulate(m.Nodes, poly);
            Assert.Equal(poly.Length - 2, tris.Count);
            foreach (var t in tris) Assert.True(Vec2.Cross(m.Nodes[t[1]] - m.Nodes[t[0]], m.Nodes[t[2]] - m.Nodes[t[0]]) > 1e-6 * m.CellArea.Min());
        }
        foreach (var ext in new[] { ".cgns", ".msh", ".su2" })
        {
            var path = Temp(ext);
            try
            {
                if (ext == ".cgns") Cgns.Write(path, m);
                else if (ext == ".msh") MeshImport.WriteGmsh(path, m);
                else MeshImport.WriteSu2(path, m);
                var r = MeshImport.Load(new MeshImportSettings { Path = path });
                Assert.Equal(1.0, r.TotalArea, 12);
                Assert.Null(r.FindZone(Mesh2D.DefaultZone));
                foreach (var z in m.Zones) Assert.Equal(z.FaceCount, r.FindZone(z.Name)!.FaceCount);
            }
            finally { File.Delete(path); }
        }
    }

    /// <summary>Поля решения в CGNS: имена по SIDS, порядок совпадает с элементами.</summary>
    [Fact]
    public void Cgns_WritesSolutionFields()
    {
        var p = new Project { MeshKind = MeshKind.Triangular };
        p.Unstructured.SurfacePoints = 60;
        p.PrepareMesh();
        var s = new FvSolver(p.Mesh!, p.Setup);
        s.Run(3);
        var path = Temp(".cgns");
        try
        {
            Fields.ExportCgns(path, p.Mesh!, s, p.Setup);
            using var f = PureHDF.H5File.OpenRead(path);
            var fs = f.Group("Aero2D").Group("Zone").Group("FlowSolution");
            var rho = fs.Group("Density").Dataset(" data").Read<double[]>();
            Assert.Equal(p.Mesh!.CellCount, rho.Length);
            var expected = Fields.CellValues(p.Mesh, s, FieldKind.Density);
            Assert.Equal(expected, rho);
            Assert.True(fs.LinkExists("Pressure"));
            Assert.True(fs.LinkExists("Mach"));
            Assert.Equal("BCWall", Text(f.Group("Aero2D").Group("Zone").Group("ZoneBC").Group("wall")));
            Assert.Equal("BCFarfield", Text(f.Group("Aero2D").Group("Zone").Group("ZoneBC").Group("farfield")));
        }
        finally { File.Delete(path); }
    }

    private static string Text(PureHDF.IH5Group g) =>
        System.Text.Encoding.ASCII.GetString(g.Dataset(" data").Read<byte[]>()).TrimEnd('\0');

    /// <summary>
    /// Файл, записанный библиотекой CGNS (Data/cgnslib-mixed-structured.c): неструктурированная зона MIXED
    /// (четырёхугольник и два треугольника, ГУ по номерам отрезков и по узлам) и структурированная зона 3×2 (ГУ — диапазоны).
    /// </summary>
    [Fact]
    public void Cgns_ReadsFileWrittenByReferenceLibrary()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Data", "cgnslib-mixed-structured.cgns");
        var m = MeshImport.Load(new MeshImportSettings { Path = path });
        Assert.Equal(5, m.CellCount);
        Assert.Equal(10, m.NodeCount); // узлы на стыке зон слиты
        Assert.Equal(4.0, m.TotalArea, 12);
        Assert.Equal(4, m.FindZone("outer")!.FaceCount);
        Assert.Equal(1, m.FindZone("left")!.FaceCount);
        Assert.Equal(1, m.FindZone("right")!.FaceCount);
        Assert.Equal(2, m.FindZone("bottom")!.FaceCount);
        Assert.Equal(2, m.FindZone(Mesh2D.DefaultZone)!.FaceCount); // верх структурированной зоны без ГУ
        foreach (int f in m.ZoneFaces(m.FindZone("right")!.Id)) Assert.Equal(4.0, m.FaceCenter[f].X, 12);
    }

    [Fact]
    public void Cgns_Errors_AreReadable()
    {
        var path = Temp(".cgns");
        try
        {
            File.WriteAllText(path, "не HDF5");
            Assert.ThrowsAny<Exception>(() => MeshImport.Load(new MeshImportSettings { Path = path, Format = MeshFileFormat.Cgns }));
            // HDF5 без базы CGNS
            var h = new PureHDF.H5File { ["x"] = new[] { 1, 2, 3 } };
            h.Write(path);
            var ex = Assert.Throws<InvalidDataException>(() => MeshImport.Load(new MeshImportSettings { Path = path }));
            Assert.Contains("CGNSBase_t", ex.Message);
        }
        finally { File.Delete(path); }
    }

    /// <summary>Контрольная сумма суперблока HDF5 (lookup3) — по опубликованным значениям hashlittle.</summary>
    [Fact]
    public void HashLittle_KnownValues()
    {
        Assert.Equal(0xdeadbeefu, Cgns.HashLittle(ReadOnlySpan<byte>.Empty));
        Assert.Equal(0x17770551u, Cgns.HashLittle("Four score and seven years ago"u8));
        Assert.Equal(0xcd628161u, Cgns.HashLittle("Four score and seven years ago"u8, 1));
    }
}
