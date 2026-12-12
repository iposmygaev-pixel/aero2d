using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Профили CST и PARSEC, подгонка CST по контуру.</summary>
public class ParametricAirfoilTests(ITestOutputHelper output)
{
    /// <summary>Подгонка по контуру CST того же порядка восстанавливает веса.</summary>
    [Theory]
    [InlineData(0.0)]
    [InlineData(0.004)]
    public void Cst_FitRecoversWeights(double te)
    {
        var p = new CstParams { Upper = new() { 0.2, 0.3, 0.1, 0.25 }, Lower = new() { -0.15, -0.05, -0.2, 0.02 }, TrailingEdgeThickness = te };
        var shape = Parametric.Cst(p, 120);
        var fit = Parametric.FitCst(shape, 3);
        Assert.Equal(te, fit.TrailingEdgeThickness, 9);
        for (int i = 0; i < 4; i++)
        {
            Assert.Equal(p.Upper[i], fit.Upper[i], 6);
            Assert.Equal(p.Lower[i], fit.Lower[i], 6);
        }
    }

    /// <summary>Подгонка NACA 0012, 4412, 23012 (9 весов на сторону): контур отклоняется меньше чем на 5·10⁻⁴ хорды.</summary>
    [Theory]
    [InlineData("0012")]
    [InlineData("4412")]
    [InlineData("23012")]
    public void Cst_FitsNaca(string code)
    {
        var naca = Airfoils.Naca(code, 150);
        var cst = Parametric.FitCst(naca);
        Assert.Equal(9, cst.Upper.Count);
        var back = Parametric.Cst(cst, 150);
        var (u, l, _) = Parametric.SplitNormalized(naca);
        double err = u.Concat(l).Max(q => HighLiftSpec.Distance(back, q));
        output.WriteLine($"NACA {code}: отклонение {err:E2}");
        Assert.True(err < 5e-4);
        Assert.True(back.SignedArea > 0);
    }

    [Fact]
    public void Cst_BluntTrailingEdgeThickness()
    {
        var blunt = Airfoils.Naca("0012", 120, sharpTrailingEdge: false);
        var cst = Parametric.FitCst(blunt, 6);
        Assert.InRange(cst.TrailingEdgeThickness, 0.0024, 0.0027);
        var shape = Parametric.Cst(cst, 120);
        Assert.Equal(2 * 120 + 1, shape.Points.Count); // кромка не замыкается в точку
        Assert.Equal(cst.TrailingEdgeThickness, Vec2.Dist(shape.Points[0], shape.Points[^1]), 9);
    }

    [Fact]
    public void Cst_DefaultIsNaca0012()
    {
        var a = Parametric.Cst(new CstParams(), 150);
        var naca = Airfoils.Naca("0012", 150);
        Assert.Equal(naca.SignedArea, a.SignedArea, 3);
        Assert.True(naca.Points.Max(q => HighLiftSpec.Distance(a, q)) < 5e-4);
    }

    [Fact]
    public void Cst_TextEditing()
    {
        var p = new CstParams { UpperText = "0.1 0.2; 0,3" };
        Assert.Equal(new[] { 0.1, 0.2, 0.3 }, p.Upper);
        Assert.Equal("0.1 0.2 0.3", p.UpperText);
        Assert.Throws<FormatException>(() => p.LowerText = "0.1 abc");
        Assert.Throws<FormatException>(() => p.LowerText = "  ");
        Assert.Throws<FormatException>(() => p.LowerText = string.Join(" ", Enumerable.Repeat("0.1", 17)));
        Assert.Equal(6, p.Lower.Count); // неудачный ввод не меняет веса
    }

    [Fact]
    public void Cst_InvalidParameters()
    {
        Assert.Throws<ArgumentException>(() => Parametric.Cst(new CstParams { Upper = new(), Lower = { -0.1 } }));
        Assert.Throws<ArgumentException>(() => Parametric.Cst(new CstParams { TrailingEdgeThickness = 0.2 }));
        Assert.Throws<ArgumentException>(() => Parametric.Cst(new CstParams(), 3));
        Assert.Throws<ArgumentException>(() => Parametric.FitCst(Airfoils.Naca("0012", 50), 0));
        Assert.Throws<ArgumentException>(() => Parametric.FitCst(new Polyline(new[] { new Vec2(0, 0), new Vec2(1, 0), new Vec2(1, 1) }, true)));
    }

    /// <summary>PARSEC: условия построения выполнены — радиус носка, экстремумы сторон, кривизна, задняя кромка.</summary>
    [Fact]
    public void Parsec_SatisfiesConstraints()
    {
        var p = new ParsecParams
        {
            LeadingEdgeRadius = 0.01, XUpper = 0.35, YUpper = 0.08, YxxUpper = -0.6, XLower = 0.25, YLower = -0.04,
            YxxLower = 0.4, YTrailingEdge = -0.01, TrailingEdgeThickness = 0.002, TrailingEdgeDirectionDeg = -5, TrailingEdgeWedgeDeg = 12,
        };
        foreach (bool up in new[] { true, false })
        {
            var a = Parametric.ParsecCoefficients(p, up);
            double xm = up ? p.XUpper : p.XLower, ym = up ? p.YUpper : p.YLower, yxx = up ? p.YxxUpper : p.YxxLower;
            double h = 1e-5;
            double Y(double x) => Parametric.ParsecY(a, x);
            Assert.Equal(ym, Y(xm), 9);
            Assert.Equal(0, (Y(xm + h) - Y(xm - h)) / (2 * h), 5);
            Assert.Equal(yxx, (Y(xm + h) - 2 * Y(xm) + Y(xm - h)) / (h * h), 3);
            double s = up ? 1 : -1;
            Assert.Equal(p.YTrailingEdge + s * 0.5 * p.TrailingEdgeThickness, Y(1), 9);
            double slope = (Y(1) - Y(1 - h)) / h;
            Assert.Equal(Math.Tan((p.TrailingEdgeDirectionDeg - s * 0.5 * p.TrailingEdgeWedgeDeg) * Math.PI / 180), slope, 3);
            Assert.Equal(s * Math.Sqrt(2 * p.LeadingEdgeRadius), a[0], 12); // y ≈ ±√(2 r x) у носка
        }
        var shape = Parametric.Parsec(p, 80);
        Assert.True(shape.SignedArea > 0);
    }

    [Fact]
    public void Parsec_DefaultCloseToNaca0012()
    {
        var a = Parametric.Parsec(new ParsecParams(), 100);
        var (mn, mx) = a.Bounds();
        Assert.Equal(0.06, mx.Y, 3);
        Assert.Equal(-0.06, mn.Y, 3);
        Assert.InRange(a.SignedArea, 0.078, 0.084);
    }

    [Fact]
    public void Parsec_InvalidParameters()
    {
        Assert.Throws<ArgumentException>(() => Parametric.Parsec(new ParsecParams { YUpper = -0.1 }));
        Assert.Throws<ArgumentException>(() => Parametric.Parsec(new ParsecParams { LeadingEdgeRadius = 0 }));
        Assert.Throws<ArgumentException>(() => Parametric.Parsec(new ParsecParams { XUpper = 1.2 }));
        Assert.Throws<ArgumentException>(() => Parametric.Parsec(new ParsecParams { TrailingEdgeWedgeDeg = 80 }));
        Assert.Throws<ArgumentException>(() => Parametric.Parsec(new ParsecParams { YxxLower = double.NaN }));
        // стороны пересекаются: нижняя «выгибается» выше верхней
        var ex = Assert.Throws<ArgumentException>(() => Parametric.Parsec(new ParsecParams { XUpper = 0.2, YUpper = 0.02, XLower = 0.8, YLower = 0.015, YxxLower = -0.5 }));
        output.WriteLine(ex.Message);
    }

    /// <summary>Тело CST/PARSEC строится с хордой, углом и смещением; подгонка CST сохраняет положение и форму.</summary>
    [Fact]
    public void Body_SourcesAndConvertToCst()
    {
        var b = new BodySpec { NacaCode = "4412", Chord = 2, AngleDeg = 5, OffsetX = 0.3, OffsetY = -0.1, PointsPerSide = 120 };
        var before = b.Build();
        b.ConvertToCst();
        Assert.Equal(BodySource.Cst, b.Source);
        var after = b.Build();
        double err = before.Points.Max(q => HighLiftSpec.Distance(after, q));
        output.WriteLine($"отклонение после подгонки {err:E2} м (хорда 2 м)");
        Assert.True(err < 2 * 5e-4);
        Assert.Equal(2, b.Chord, 1); Assert.Equal(5, b.AngleDeg, 0); // поправки на хорду «носок — кромка» малы
        b.Source = BodySource.Parsec;
        var ps = b.Build();
        var (mn, mx) = ps.Bounds();
        Assert.InRange(mx.X - mn.X, 1.9, 2.05);
    }

    [Fact]
    public void Project_SavesParametricBodies()
    {
        var p = new Project();
        p.Bodies[0].Source = BodySource.Cst;
        p.Bodies[0].Cst = new CstParams { Upper = new() { 0.2, 0.1 }, Lower = new() { -0.1, -0.05 }, TrailingEdgeThickness = 0.003 };
        p.Bodies.Add(new BodySpec { Name = "b2", Zone = "wall2", Source = BodySource.Parsec, Parsec = new ParsecParams { YUpper = 0.07 }, OffsetY = 1 });
        p.HighLift.Slat = true; p.HighLift.SlatGap = 0.03;
        var f = Path.Combine(Path.GetTempPath(), $"a2d-{Guid.NewGuid():N}.a2d");
        try
        {
            CaseIO.Save(f, p);
            var q = CaseIO.Load(f);
            Assert.Equal(new[] { 0.2, 0.1 }, q.Bodies[0].Cst.Upper);
            Assert.Equal(0.003, q.Bodies[0].Cst.TrailingEdgeThickness);
            Assert.Equal(0.07, q.Bodies[1].Parsec.YUpper);
            Assert.True(q.HighLift.Slat);
            Assert.Equal(0.03, q.HighLift.SlatGap);
        }
        finally { File.Delete(f); }
    }

    /// <summary>Профиль CST с тупой кромкой: строятся C-сетка и треугольная.</summary>
    [Theory]
    [InlineData(MeshKind.CGrid)]
    [InlineData(MeshKind.Triangular)]
    public void Cst_BluntEdge_Meshes(MeshKind kind)
    {
        var p = new Project { MeshKind = kind };
        p.Bodies[0].Source = BodySource.Cst;
        p.Bodies[0].Cst.TrailingEdgeThickness = 0.005;
        p.Structured.SurfacePoints = 80; p.Structured.NormalLayers = 24;
        p.Unstructured.SurfacePoints = 80; p.Unstructured.MaxCellSize = 3;
        var m = p.PrepareMesh();
        Assert.True(m.CellArea.All(a => a > 0));
        Assert.NotNull(m.FindZone("wall"));
    }
}

/// <summary>Предкрылок в разделе «Механизация».</summary>
public class SlatTests(ITestOutputHelper output)
{
    [Theory]
    [InlineData(0.02, 0.02, 25)]
    [InlineData(0.01, 0.0, 15)]
    [InlineData(0.03, -0.02, 30)]
    public void Slat_GapAndOverlapExact(double gap, double overlap, double defl)
    {
        var h = new HighLiftSpec { Slat = true, SlatGap = gap, SlatOverlap = overlap, SlatDeflectionDeg = defl };
        var bodies = h.BuildBodies();
        Assert.Equal(new[] { "main", "slat" }, bodies.Select(b => b.Name));
        var main = bodies[0]; var slat = bodies[1];
        var mainShape = main.Build(); var slatShape = slat.Build();
        var te = HighLiftSpec.TrailingEdge(slat, slatShape);
        double d = HighLiftSpec.Distance(mainShape, te);
        output.WriteLine($"зазор {gap}: {d:F6}, кромка предкрылка {te}, просвет {HighLiftSpec.Clearance(mainShape, slatShape):F4}");
        Assert.Equal(gap, d, 5);
        Assert.Equal(HighLiftSpec.LeadingEdge(main).X + overlap, te.X, 9);
        Assert.True(te.Y > 0); // над носком
        Assert.True(HighLiftSpec.LeadingEdge(slat).X < te.X);
        Assert.True(HighLiftSpec.LeadingEdge(slat).Y < te.Y); // носок опущен
        Assert.True(HighLiftSpec.Clearance(mainShape, slatShape) > 0.5 * gap);
        Assert.Equal("slat", slat.Zone);
    }

    [Fact]
    public void Slat_WithFlap_RotatesWholeSystem()
    {
        var h = new HighLiftSpec { Kind = FlapKind.SingleSlotted, Slat = true };
        var a = h.BuildBodies();
        h.AngleDeg = 10;
        var b = h.BuildBodies();
        Assert.Equal(new[] { "main", "slat", "flap" }, b.Select(x => x.Name));
        // поворот вокруг 1/4 хорды основного: расстояния между элементами сохраняются
        for (int i = 0; i < 3; i++)
            Assert.Equal(Vec2.Dist(HighLiftSpec.LeadingEdge(a[i]), new Vec2(0.25, 0)), Vec2.Dist(HighLiftSpec.LeadingEdge(b[i]), new Vec2(0.25, 0)), 9);
        Assert.Equal(a[1].AngleDeg + 10, b[1].AngleDeg, 9);
    }

    [Fact]
    public void Slat_Validation()
    {
        var h = new HighLiftSpec { Slat = true };
        Assert.True(h.Enabled);
        h.SlatNaca = "12x"; Assert.Contains("Предкрылок", Assert.Throws<InvalidOperationException>(() => h.BuildBodies()).Message);
        h.SlatNaca = "4412"; h.SlatChord = 0.8; Assert.Throws<InvalidOperationException>(() => h.BuildBodies());
        h.SlatChord = 0.15; h.SlatGap = 0; Assert.Throws<InvalidOperationException>(() => h.BuildBodies());
        h.SlatGap = 0.02; h.SlatDeflectionDeg = 80; Assert.Throws<InvalidOperationException>(() => h.BuildBodies());
        h.Slat = false;
        Assert.False(h.Enabled);
        var p = new Project();
        h.Apply(p);
        Assert.Single(p.Bodies); // без механизации тела не меняются
    }

    /// <summary>Опорная длина — хорда основного профиля (не первого тела и не предкрылка).</summary>
    [Fact]
    public void Slat_ReferenceIsMainChord()
    {
        var p = CaseTemplates.Find("slat")!.Create();
        p.HighLift.Chord = 1.5; p.HighLift.Apply(p);
        p.Unstructured.SurfacePoints = 60; p.Unstructured.MaxCellSize = 3;
        var m = p.PrepareMesh();
        Assert.Equal(1.5, p.Setup.Reference.Length);
        Assert.Equal(new Vec2(0.375, 0), p.Setup.Reference.MomentCenter);
        Assert.Equal(new[] { "farfield", "flap", "slat", "wall" }, m.Zones.Select(z => z.Name).OrderBy(n => n));
        Assert.All(p.Setup.Boundaries.Where(b => b.Zone is "slat" or "flap"), b => Assert.Equal(BcType.Wall, b.Type));
    }

    /// <summary>Шаблон «slat» сходится по невязкам; подъёмная сила выше, чем у того же профиля с закрылком без предкрылка.</summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void SlatTemplate_Converges()
    {
        var p = CaseTemplates.Find("slat")!.Create();
        p.PrepareMesh();
        var s = new FvSolver(p.Mesh!, p.Setup);
        bool ok = s.Run(p.IterationsToRun);
        var f = s.Forces();
        output.WriteLine($"Cl = {f.Cl:F4}, Cd = {f.Cd:F5}, итераций {s.Iteration}, останов {s.StopReason}");
        Assert.True(ok);
        Assert.InRange(f.Cl, 3.0, 4.5);
    }
}

/// <summary>Сетки SU2: запись и чтение.</summary>
public class Su2MeshTests
{
    private static string Temp(string ext) => Path.Combine(Path.GetTempPath(), $"a2d-{Guid.NewGuid():N}{ext}");

    [Theory]
    [InlineData("multi", MeshKind.Triangular)]
    [InlineData("subsonic", MeshKind.CGrid)]
    [InlineData("subsonic", MeshKind.Hybrid)]
    public void RoundTrip_KeepsCellsAndZones(string id, MeshKind kind)
    {
        var p = CaseTemplates.Find(id)!.Create();
        p.MeshKind = kind;
        p.Unstructured.SurfacePoints = 60; p.Unstructured.MaxCellSize = 3;
        p.Structured.SurfacePoints = 60; p.Structured.NormalLayers = 16;
        var m = p.BuildMesh();
        var path = Temp(".su2");
        try
        {
            MeshImport.WriteSu2(path, m);
            Assert.Equal(MeshFileFormat.Su2, MeshImport.Detect(path));
            var r = MeshImport.Load(new MeshImportSettings { Path = path });
            // многоугольники (переход от слоёв к треугольникам) записываются веером треугольников; треугольник
            // нулевой площади (узел на прямой стороне) при чтении отбрасывается
            if (m.Cells.All(c => c.Length <= 4)) Assert.Equal(m.CellCount, r.CellCount);
            else Assert.InRange(r.CellCount, m.CellCount, m.Cells.Sum(c => c.Length <= 4 ? 1 : c.Length - 2));
            Assert.Equal(m.NodeCount, r.NodeCount);
            Assert.Equal(m.TotalArea, r.TotalArea, 9);
            foreach (var z in m.Zones) Assert.Equal(z.FaceCount, r.FindZone(z.Name)!.FaceCount);
        }
        finally { File.Delete(path); }
    }

    /// <summary>Комментарии, узлы перед ячейками, смешанные ячейки, зоны.</summary>
    [Fact]
    public void Read_HandWritten()
    {
        const string text = """
            % квадрат 2×1: четырёхугольник и два треугольника
            NDIME= 2
            NPOIN= 6
            0 0 0
            1 0 1
            2 0 2
            0 1 3
            1 1 4
            2 1 5
            NELEM= 3
            9 0 1 4 3 0
            5 1 2 5 1
            5 1 5 4 2
            NMARK= 2
            MARKER_TAG= wall
            MARKER_ELEMS= 2
            3 0 1
            3 1 2
            MARKER_TAG= farfield % остальная граница
            MARKER_ELEMS= 4
            3 2 5
            3 5 4
            3 4 3
            3 3 0
            """;
        var raw = MeshImport.ReadSu2(text);
        Assert.Equal(6, raw.Nodes.Count);
        Assert.Equal(3, raw.Cells.Count);
        var m = MeshImport.Build(raw, ZoneNaming.FromFile);
        Assert.Equal(2.0, m.TotalArea, 12);
        Assert.Equal(2, m.FindZone("wall")!.FaceCount);
        Assert.Equal(4, m.FindZone("farfield")!.FaceCount);
    }

    [Theory]
    [InlineData("NDIME= 3\nNELEM= 0\nNPOIN= 0\n", "двумерные")]
    [InlineData("NDIME= 2\nNELEM= 1\n10 0 1 2 3 0\nNPOIN= 4\n0 0\n1 0\n0 1\n0 0 1\n", "тип ячейки 10")]
    [InlineData("NDIME= 2\nNELEM= 1\n5 0 1 7 0\nNPOIN= 3\n0 0\n1 0\n0 1\n", "номер узла 7")]
    [InlineData("NELEM= 1\n", "NDIME")]
    [InlineData("NDIME= 2\nNELEM= 1\n5 0 1 2\nNPOIN= 3\n0 0\n1 0\n0 1\nNMARK= 1\nMARKER_TAG= w\nMARKER_ELEMS= 1\n5 0 1 2\n", "отрезки")]
    public void Read_Errors(string text, string fragment)
    {
        var ex = Assert.Throws<InvalidDataException>(() => MeshImport.ReadSu2(text));
        Assert.Contains(fragment, ex.Message);
    }
}
