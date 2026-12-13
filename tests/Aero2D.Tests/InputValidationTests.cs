using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Ошибки, найденные на этапе 13: неверные входные данные давали падение, мусорную сетку или молча неверный расчёт.
/// Теперь — понятное сообщение до построения сетки или до расчёта.
/// </summary>
public class InputValidationTests(ITestOutputHelper output)
{
    // ---------- профили NACA ----------

    [Theory]
    [InlineData("abc")]
    [InlineData("12")]
    [InlineData("")]
    [InlineData("0000")]
    [InlineData("24000")]
    [InlineData("21112")] // x11xx не определён
    public void Naca_InvalidCode_ClearMessage(string code)
    {
        var msg = Airfoils.CheckNaca(code);
        output.WriteLine($"«{code}»: {msg}");
        Assert.NotNull(msg);
        Assert.Throws<ArgumentException>(() => Airfoils.Naca(code));
    }

    [Theory]
    [InlineData("0012")]
    [InlineData("2412")]
    [InlineData("naca 4415")]
    [InlineData("23012")]
    [InlineData("23112")]
    public void Naca_ValidCode(string code) => Assert.Null(Airfoils.CheckNaca(code));

    /// <summary>Было: отрицательное число точек — ArgumentOutOfRangeException без объяснения.</summary>
    [Theory]
    [InlineData(-5)]
    [InlineData(0)]
    [InlineData(3)]
    public void Naca_TooFewPoints(int n)
    {
        var e = Assert.Throws<ArgumentException>(() => Airfoils.Naca("0012", n));
        Assert.Contains("не меньше 4", e.Message);
        Assert.Equal(8, Airfoils.Naca("0012", 4).Points.Count); // 2n точек: на острой задней кромке концы сливаются
    }

    /// <summary>Было: неверный код NACA в параметрах закрылка — ArgumentException, который интерфейс не перехватывал.</summary>
    [Theory]
    [InlineData("MainNaca", "Основной профиль")]
    [InlineData("FlapNaca", "Закрылок")]
    [InlineData("VaneNaca", "Дефлектор")]
    public void HighLift_InvalidNaca_InvalidOperation(string property, string prefix)
    {
        var h = new HighLiftSpec { Kind = FlapKind.DoubleSlotted };
        typeof(HighLiftSpec).GetProperty(property)!.SetValue(h, "12x4");
        var e = Assert.Throws<InvalidOperationException>(() => h.BuildBodies());
        Assert.StartsWith(prefix, e.Message);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(10)]
    [InlineData(5000)]
    public void HighLift_PointsPerSideRange(int n)
    {
        var h = new HighLiftSpec { Kind = FlapKind.SingleSlotted, PointsPerSide = n };
        Assert.Throws<InvalidOperationException>(() => h.BuildBodies());
    }

    // ---------- импорт координат ----------

    /// <summary>Было: Lednicer без пустых строк — строка количеств «3. 3.» попадала в контур точкой (3; 3).</summary>
    [Fact]
    public void ParseXY_LednicerWithoutBlankLines()
    {
        const string withBlanks = "NACA 0012\n3. 3.\n\n0 0\n0.5 0.06\n1 0\n\n0 0\n0.5 -0.06\n1 0\n";
        const string without = "NACA 0012\n3. 3.\n0 0\n0.5 0.06\n1 0\n0 0\n0.5 -0.06\n1 0\n";
        var a = Polyline.ParseXY(withBlanks).Points;
        var b = Polyline.ParseXY(without).Points;
        Assert.Equal(a, b);
        Assert.Equal(4, b.Count);
        Assert.All(b, p => Assert.InRange(p.X, 0, 1));
        Assert.True(new Polyline(b, true).SignedArea != 0);
    }

    /// <summary>Selig с целыми координатами в первой строке не принимается за заголовок Lednicer.</summary>
    [Fact]
    public void ParseXY_SeligStartingWithIntegers()
    {
        var pts = Polyline.ParseXY("2 0\n1 0.1\n0 0\n1 -0.1\n").Points;
        Assert.Equal(4, pts.Count);
        Assert.Equal(new Vec2(2, 0), pts[0]);
    }

    /// <summary>Было: файл без координат (или не тот файл) давал тело из 0–2 точек — ошибка всплывала лишь при построении сетки.</summary>
    [Theory]
    [InlineData("")]
    [InlineData("просто текст\nбез чисел\n")]
    [InlineData("0 0\n1 0\n")]
    [InlineData("0 0\n0.5 0\n1 0\n")]          // на одной прямой
    [InlineData("0 0\ninf 1\n1 0\nnan nan\n")] // нечисловые значения отбрасываются
    public void ParseXY_NoContour_Throws(string text)
    {
        var e = Assert.Throws<InvalidDataException>(() => Polyline.ParseXY(text));
        output.WriteLine(e.Message);
    }

    // ---------- проверка геометрии перед построением сетки ----------

    private static BodyDef Body(string zone, double dx = 0, double angle = 0, double scale = 1) =>
        new() { Zone = zone, Shape = Airfoils.Naca("0012", 60).Transformed(scale, angle, new Vec2(0, 0), new Vec2(dx, 0)) };

    private static UnstructuredMeshSettings Coarse() => new() { SurfacePoints = 60, MaxCellSize = 4 };

    /// <summary>Было: пересекающиеся тела давали «успешную» сетку с безымянной зоной «default».</summary>
    [Fact]
    public void Unstructured_OverlappingBodies_Throw()
    {
        var e = Assert.Throws<InvalidOperationException>(() =>
            UnstructuredGenerator.Generate(new[] { Body("wall"), Body("flap", dx: 0.5, angle: 0.3) }, Coarse()));
        Assert.Contains("пересекаются", e.Message);
        Assert.Contains("flap", e.Message);
    }

    /// <summary>Было: «Точка вне триангуляции».</summary>
    [Fact]
    public void Unstructured_BodyOutsideFarfield_Throws()
    {
        var e = Assert.Throws<InvalidOperationException>(() => UnstructuredGenerator.Generate(new[] { Body("wall", scale: 40) }, Coarse()));
        Assert.Contains("внешнюю границу", e.Message);
        var rect = Coarse(); rect.Farfield = FarfieldShape.Rectangle; rect.RectMin = new Vec2(-1, -1); rect.RectMax = new Vec2(0.5, 1);
        Assert.Throws<InvalidOperationException>(() => UnstructuredGenerator.Generate(new[] { Body("wall") }, rect));
    }

    [Fact]
    public void Unstructured_BodyInsideBody_Throws()
    {
        var inner = new BodyDef { Zone = "inner", Shape = Polyline.Circle(new Vec2(0.3, 0), 0.02, 40) };
        var e = Assert.Throws<InvalidOperationException>(() => UnstructuredGenerator.Generate(new[] { Body("wall"), inner }, Coarse()));
        Assert.Contains("внутри", e.Message);
    }

    [Fact]
    public void Unstructured_SelfIntersectingContour_Throws()
    {
        // «восьмёрка»
        var eight = new Polyline(new[] { new Vec2(0, 0), new Vec2(1, 1), new Vec2(1, 0), new Vec2(0, 1) }, true);
        Assert.True(UnstructuredGenerator.SelfIntersects(eight));
        Assert.False(UnstructuredGenerator.SelfIntersects(Airfoils.Naca("2412", 50)));
        var outer = Polyline.Circle(new Vec2(0.5, 0.5), 10, 40);
        var e = Assert.Throws<InvalidOperationException>(() => UnstructuredGenerator.CheckGeometry(new[] { eight }, new[] { "w" }, outer));
        Assert.Contains("самопересекается", e.Message);
    }

    [Fact]
    public void Unstructured_ValidMultiBody_Builds()
    {
        var p = CaseTemplates.Find("flap2")!.Create();
        p.Unstructured.SurfacePoints = 60;
        var m = p.BuildMesh();
        Assert.DoesNotContain(m.Zones, z => z.Name == Mesh2D.DefaultZone);
        Assert.Equal(new[] { "farfield", "flap", "vane", "wall" }, m.Zones.Select(z => z.Name).Order());
    }

    [Theory]
    [InlineData(0, 0, 2, 2, 0, 2, 2, 0, true)]       // крест
    [InlineData(0, 0, 1, 0, 0, 1, 1, 1, false)]      // параллельные
    [InlineData(0, 0, 1, 0, 1, 0, 2, 1, true)]       // общий конец
    [InlineData(0, 0, 2, 0, 1, 0, 3, 0, true)]       // наложение на одной прямой
    [InlineData(0, 0, 1, 0, 2, 0, 3, 0, false)]      // одна прямая, без общих точек
    [InlineData(0, 0, 1, 1, 0.6, 0.5, 2, 0.5, false)] // прямые пересекаются вне отрезка
    public void SegmentsCross_Cases(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy, bool expected)
    {
        Assert.Equal(expected, UnstructuredGenerator.SegmentsCross(new(ax, ay), new(bx, by), new(cx, cy), new(dx, dy)));
        Assert.Equal(expected, UnstructuredGenerator.SegmentsCross(new(cx, cy), new(dx, dy), new(ax, ay), new(bx, by)));
    }

    /// <summary>Повторяющаяся точка контура (частая в файлах .dat) не ломает восстановление границ.</summary>
    [Fact]
    public void Delaunay_DuplicatePointInLoop()
    {
        var mesher = new DelaunayMesher { SmoothingPasses = 0 };
        mesher.AddLoop(Polyline.Circle(new Vec2(0, 0), 5, 24, "ff"), true, _ => "farfield");
        var pts = Polyline.Circle(new Vec2(0, 0), 1, 16).Points;
        pts.Insert(5, pts[5]); // повтор
        mesher.AddLoop(new Polyline(pts, true), false, _ => "wall");
        mesher.SizeFunction = _ => 0.8;
        var r = mesher.Generate();
        Assert.Equal(24 + 17, r.SegmentChains.Count); // по цепочке на каждый исходный отрезок
        Assert.Single(r.SegmentChains[24 + 5]);        // нулевой отрезок — один узел
        var mesh = new Mesh2D(r.Nodes, r.Triangles, (a, b) => r.BoundaryTags.TryGetValue(DelaunayMesher.Key(a, b), out var z) ? z : null);
        Assert.DoesNotContain(mesh.Zones, z => z.Name == Mesh2D.DefaultZone);
        Assert.All(mesh.CellArea, a => Assert.True(a > 0));
    }

    // ---------- проверка постановки ----------

    public static IEnumerable<object[]> BadSetups() => new (string, Action<FlowSetup>, string)[]
    {
        ("cfl", s => s.Controls.Cfl = -1, "Куранта"),
        ("cflmax", s => s.Controls.CflMax = 0, "Наибольшее"),
        ("ramp", s => s.Controls.CflRamp = 0.5, "Множитель"),
        ("gamma", s => s.Material.Gamma = 1, "γ"),
        ("R", s => s.Material.R = 0, "Газовая постоянная"),
        ("p", s => s.Boundaries[0].Pressure = 0, "давление"),
        ("T", s => s.Boundaries[0].Temperature = -10, "температура"),
        ("M", s => s.Boundaries[0].Mach = -0.5, "Маха"),
        ("mu", s => { s.Viscous = ViscousModel.Laminar; s.Material.SutherlandMu0 = 0; }, "Сазерленда"),
        ("muConst", s => { s.Viscous = ViscousModel.Laminar; s.Material.ViscosityLaw = ViscosityLaw.Constant; s.Material.Viscosity = -1; }, "Вязкость"),
        ("Pr", s => { s.Viscous = ViscousModel.Laminar; s.Material.Prandtl = 0; }, "Прандтля"),
        ("nut", s => { s.Viscous = ViscousModel.SpalartAllmaras; s.Boundaries[0].TurbViscosityRatio = 0; }, "турбулентной вязкости"),
        ("Tu", s => { s.Viscous = ViscousModel.KOmegaSst; s.Boundaries[0].TurbIntensity = 0; }, "интенсивность"),
        ("gmres", s => s.Controls.GmresTolerance = 1.5, "GMRES"),
        ("reuse", s => s.Controls.PreconditionerReuse = 0, "предобуславливателя"),
        ("threads", s => s.Controls.Threads = -2, "потоков"),
        ("venkat", s => s.Methods.VenkatK = 0, "Венкатакришнана"),
        ("freeze", s => s.Methods.FreezeLimiterBelow = 0, "заморозки"),
        ("dt", s => { s.Unsteady.Enabled = true; s.Unsteady.TimeStep = 0; }, "Шаг по времени"),
        ("steps", s => { s.Unsteady.Enabled = true; s.Unsteady.Steps = 0; }, "шагов"),
        ("conv", s => s.ConvergenceCriterion = -1, "Критерий"),
        ("window", s => s.ForceWindow = 0, "Окно"),
        ("refL", s => s.Reference.Length = 0, "Опорные длина"),
        ("refV", s => s.Reference.Velocity = 0, "Опорные плотность"),
        ("wallT", s => s.Boundaries.First(b => b.Type == BcType.Wall).WallTemperature = -1, "стенки"),
    }.Select(t => new object[] { t.Item1, t.Item2, t.Item3 });

    private static Project Subsonic() => Cases.Structured("subsonic", 40, 12, 6);

    /// <summary>
    /// Было: CFL = −1 давал Cl = −0.5 без ошибки, нулевое давление — NaN, γ = 1 и T &lt; 0 — «Решение разошлось… уменьшите CFL».
    /// </summary>
    [Theory]
    [MemberData(nameof(BadSetups))]
    public void Setup_Invalid_SolverRefuses(string name, Action<FlowSetup> spoil, string expected)
    {
        var p = Subsonic();
        Assert.Empty(p.Setup.Validate(p.Mesh!.Zones.Select(z => z.Name)));
        spoil(p.Setup);
        var errors = p.Setup.Validate(p.Mesh.Zones.Select(z => z.Name));
        output.WriteLine($"{name}: {string.Join("; ", errors)}");
        Assert.Contains(errors, e => e.Contains(expected));
        var ex = Assert.Throws<InvalidOperationException>(() => new FvSolver(p.Mesh!, p.Setup));
        Assert.StartsWith("Ошибки в постановке задачи", ex.Message);
    }

    /// <summary>Каждый шаблон проходит проверку постановки.</summary>
    [Theory]
    [MemberData(nameof(TemplateTests.Ids), MemberType = typeof(TemplateTests))]
    public void Setup_Templates_Valid(string id)
    {
        var p = CaseTemplates.Find(id)!.Create();
        p.PrepareMesh();
        Assert.Empty(p.Setup.Validate(p.Mesh!.Zones.Select(z => z.Name)));
    }

    /// <summary>Условия зон, которых нет в сетке, не проверяются; в несжимаемом решателе давление избыточное (может быть 0).</summary>
    [Fact]
    public void Setup_OnlyMeshZones_AndGaugePressure()
    {
        var s = new FlowSetup();
        s.Boundaries.Add(new BoundaryCondition { Zone = "farfield", Type = BcType.PressureFarfield });
        s.Boundaries.Add(new BoundaryCondition { Zone = "unused", Type = BcType.PressureOutlet, Pressure = -5 });
        Assert.Empty(s.Validate(new[] { "farfield" }));
        Assert.Single(s.Validate());
        var inc = new FlowSetup { Solver = SolverKind.PressureBasedIncompressible };
        inc.Boundaries.Add(new BoundaryCondition { Zone = "outlet", Type = BcType.PressureOutlet, Pressure = 0 });
        Assert.Empty(inc.Validate());
        inc.Controls.UnderRelaxation = 0;
        Assert.Contains(inc.Validate(), e => e.Contains("релаксации"));
    }

    /// <summary>Было: при синхронизации дальнего поля не копировалась интенсивность турбулентности (k-ω SST).</summary>
    [Fact]
    public void SyncBoundaries_CopiesTurbulenceIntensity()
    {
        var p = CaseTemplates.Find("subsonic")!.Create();
        p.Structured.SurfacePoints = 40; p.Structured.NormalLayers = 12; p.Structured.WakePoints = 6;
        p.Mesh = p.BuildMesh();
        var ff = p.Setup.Boundaries.First(b => b.Type == BcType.PressureFarfield);
        ff.TurbIntensity = 0.042; ff.TurbViscosityRatio = 7;
        p.SyncBoundaries();
        var others = p.Setup.Boundaries.Where(b => b.Type == BcType.PressureFarfield && b != ff && p.Mesh.Zones.Any(z => z.Name == b.Zone)).ToList();
        Assert.NotEmpty(others);
        Assert.All(others, b => { Assert.Equal(0.042, b.TurbIntensity); Assert.Equal(7, b.TurbViscosityRatio); });
    }
}
