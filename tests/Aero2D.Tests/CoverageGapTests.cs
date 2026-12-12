using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Ветки, не покрытые другими тестами (по отчёту покрытия этапа 11).</summary>
public class CoverageGapTests(ITestOutputHelper output)
{
    /// <summary>Точка по длине дуги: замкнутый контур — по модулю периметра, открытый — с ограничением концами.</summary>
    [Fact]
    public void Polyline_PointAt()
    {
        var sq = Polyline.Rectangle(new Vec2(0, 0), new Vec2(2, 1));
        Assert.Equal(6, sq.Length, 12);
        Assert.Equal(new Vec2(1, 0), sq.PointAt(1));
        Assert.Equal(new Vec2(2, 0.5), sq.PointAt(2.5));
        Assert.Equal(new Vec2(1, 0), sq.PointAt(7));    // 7 mod 6 = 1
        Assert.Equal(new Vec2(0, 0.5), sq.PointAt(-0.5)); // −0.5 + 6 = 5.5: последняя сторона (0,1)→(0,0)
        var open = new Polyline(new[] { new Vec2(0, 0), new Vec2(3, 0), new Vec2(3, 4) }, false);
        Assert.Equal(new Vec2(0, 0), open.PointAt(-5));
        Assert.Equal(new Vec2(3, 4), open.PointAt(100));
        Assert.Equal(new Vec2(3, 2), open.PointAt(5));
        // повторяющаяся точка (отрезок нулевой длины) не даёт деления на ноль
        var dup = new Polyline(new[] { new Vec2(0, 0), new Vec2(0, 0), new Vec2(1, 0) }, false);
        Assert.Equal(new Vec2(0.5, 0), dup.PointAt(0.5));
    }

    /// <summary>Эллипс: площадь πab (с точностью вписанного многоугольника), обход против часовой стрелки.</summary>
    [Fact]
    public void Polyline_Ellipse()
    {
        var e = Polyline.Ellipse(new Vec2(1, 2), 3, 1, 400);
        Assert.True(e.Closed);
        Assert.Equal(Math.PI * 3, e.SignedArea, 1e-3);
        var (mn, mx) = e.Bounds();
        Assert.Equal(-2, mn.X, 1e-9); Assert.Equal(4, mx.X, 1e-9);
        Assert.Equal(e.Points.Count, e.Reversed().Points.Count);
        Assert.True(e.Reversed().SignedArea < 0);
    }

    /// <summary>Экспорт в текст и обратный разбор — тот же контур.</summary>
    [Fact]
    public void Polyline_XyRoundTrip()
    {
        var a = Airfoils.Naca("2412", 61);
        var b = Polyline.ParseXY(a.ToXY());
        Assert.Equal(a.Points.Count, b.Points.Count);
        for (int i = 0; i < a.Points.Count; i++) Assert.True(Vec2.Dist(a.Points[i], b.Points[i]) < 1e-9);
        // запятые как разделители и строки комментариев допускаются
        var c = Polyline.ParseXY("контур\n0,0\n1,0\n1,1\n");
        Assert.Equal(3, c.Points.Count);
    }

    /// <summary>Углы поляры: в обе стороны, с нулевым шагом (заменяется на 1°), концы включены.</summary>
    [Fact]
    public void Polar_AnglesAndReport()
    {
        Assert.Equal(new[] { -2.0, 0, 2, 4 }, new PolarSettings { AlphaStart = -2, AlphaEnd = 4, AlphaStep = 2 }.Angles());
        Assert.Equal(new[] { 6.0, 3.5, 1 }, new PolarSettings { AlphaStart = 6, AlphaEnd = 1, AlphaStep = 2.5 }.Angles());
        Assert.Equal(new[] { 0.0, 1, 2 }, new PolarSettings { AlphaStart = 0, AlphaEnd = 2, AlphaStep = 0 }.Angles());
        Assert.Equal(new[] { 0.0, 0.1, 0.2, 0.3 }, new PolarSettings { AlphaStart = 0, AlphaEnd = 0.3, AlphaStep = 0.1 }.Angles());
        var pts = new[]
        {
            new PolarPoint(0, 0.0, 0.008, 0.0, 0.002, 0.006, 120, true, "силы"),
            new PolarPoint(4, 0.44, 0.0, -0.01, 0, 0, 300, false, null),
        };
        var rep = PolarSweep.Report(pts);
        output.WriteLine(rep);
        Assert.Contains("* — точка не сошлась", rep);
        Assert.Contains("0.44000", rep);
        var csv = PolarSweep.ToCsv(pts);
        Assert.Equal(3, csv.Trim().Split('\n').Length);
    }

    /// <summary>
    /// Каверна с подвижной крышкой в сжимаемом вязком решателе (ветка подвижной непроницаемой стенки):
    /// у крышки поток идёт за ней, у дна — обратно, расход через стенки нулевой.
    /// </summary>
    [Fact]
    public void CompressibleLidDrivenCavity_Circulates()
    {
        var m = StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(1e-3, 1e-3), 16, 16, 1, "left", "right", "bottom", "lid");
        var s = new FlowSetup { Viscous = ViscousModel.Laminar };
        foreach (var z in new[] { "left", "right", "bottom" }) s.Boundaries.Add(new BoundaryCondition { Zone = z, Type = BcType.Wall });
        s.Boundaries.Add(new BoundaryCondition { Zone = "lid", Type = BcType.Wall, WallSpeed = 30, Mach = 0.1 });
        s.Controls.CflMax = 100; s.Controls.FirstOrderIterations = 10;
        var solver = new FvSolver(m, s); solver.Initialize();
        solver.Run(150);
        int top = Enumerable.Range(0, m.CellCount).MaxBy(c => m.CellCenter[c].Y + 1e-9 * Math.Abs(m.CellCenter[c].X - 5e-4));
        var mid = Enumerable.Range(0, m.CellCount).Where(c => Math.Abs(m.CellCenter[c].X - 5e-4) < 4e-5).ToList();
        int low = mid.Where(c => m.CellCenter[c].Y < 4e-4).MinBy(c => solver.Velocity(c).X);
        output.WriteLine($"у крышки u = {solver.Velocity(top).X:F2}, в нижней половине мин. u = {solver.Velocity(low).X:F2}, невязка {solver.ResidualHistory[^1].Max():E1}");
        Assert.InRange(solver.Velocity(top).X, 5, 30);
        Assert.True(solver.Velocity(low).X < -1);
        Assert.All(new[] { "left", "right", "bottom", "lid" }, z => Assert.Equal(0, solver.ZoneMassFlow(z)));
        Assert.True(double.IsNaN(solver.ZoneMassFlow("нет такой зоны")));
    }

    /// <summary>Свойства несжимаемой модели: постоянная плотность, кинематическая вязкость, нулевое число Маха.</summary>
    [Fact]
    public void IncompressibleModel_Properties()
    {
        var setup = new FlowSetup { Solver = SolverKind.PressureBasedIncompressible };
        setup.Material.Density = 998; setup.Material.Viscosity = 1e-3;
        var bc = new BoundaryCondition { Velocity = 2 };
        var model = new IncompressibleFlowModel(setup, bc);
        double[] q = { 50, 1.5, -0.5 };
        Assert.False(model.IsCompressible);
        Assert.Equal(998, model.Density(q));
        Assert.Equal(50 * 998, model.Pressure(q));
        Assert.Equal(0, model.Mach(q));
        Assert.Equal(288.15, model.Temperature(q));
        Assert.True(model.IsAdmissible(q));
        Assert.Equal(1e-3 / 998, model.FreestreamKinematicViscosity(bc), 1e-15);
        Assert.True(model.Beta > 0);
        Assert.Equal(new[] { "continuity", "x-velocity", "y-velocity" }, model.EquationNames);
        Assert.False(((IFlowModel)model).PseudoTimeMatrix(q, 1, new double[9])); // предобусловливания малых M нет
    }

    /// <summary>Сверхзвуковой вход несовместим с несжимаемым решателем — понятная ошибка при создании решателя.</summary>
    [Fact]
    public void SupersonicInlet_RejectedForIncompressible()
    {
        var m = StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(2, 1), 8, 4);
        var s = new FlowSetup { Solver = SolverKind.PressureBasedIncompressible };
        s.Boundaries.Add(new BoundaryCondition { Zone = "inlet", Type = BcType.SupersonicInlet, Mach = 2 });
        s.Boundaries.Add(new BoundaryCondition { Zone = "outlet", Type = BcType.PressureOutlet, Pressure = 0 });
        s.Boundaries.Add(new BoundaryCondition { Zone = "top", Type = BcType.Symmetry });
        s.Boundaries.Add(new BoundaryCondition { Zone = "bottom", Type = BcType.Symmetry });
        var ex = Assert.Throws<NotSupportedException>(() => new FvSolver(m, s));
        Assert.Contains("inlet", ex.Message);
        // симметрия: непроницаема, без вязкого потока, не стенка (силы на ней не считаются)
        s.Solver = SolverKind.DensityBased;
        s.Bc("outlet")!.Pressure = 101325; // в сжимаемом решателе давление абсолютное
        var solver = new FvSolver(m, s);
        var sym = solver.ZoneHandler(m.Zones.First(z => z.Name == "top").Id);
        Assert.True(sym.Impermeable); Assert.False(sym.HasViscousFlux); Assert.False(sym.IsWall); Assert.True(sym.Adiabatic);
        var inl = solver.ZoneHandler(m.Zones.First(z => z.Name == "inlet").Id);
        Assert.False(inl.Impermeable); Assert.False(inl.IsWall);
    }

    /// <summary>Не заданное граничное условие зоны — понятная ошибка с именем зоны.</summary>
    [Fact]
    public void MissingBoundaryCondition_NamedInError()
    {
        var m = StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(2, 1), 8, 4);
        var s = new FlowSetup();
        s.Boundaries.Add(new BoundaryCondition { Zone = "inlet", Type = BcType.PressureFarfield });
        var ex = Assert.Throws<InvalidOperationException>(() => new FvSolver(m, s));
        Assert.Contains("Не задано граничное условие", ex.Message);
        Assert.Contains(new[] { "outlet", "top", "bottom" }, z => ex.Message.Contains($"«{z}»"));
    }
}
