using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Этап 32: калькулятор полей (выражения), зонды с историей и спектром, интегралы по зоне, линии и области.
/// </summary>
public class PostStage32Tests(ITestOutputHelper output)
{
    /// <summary>Значение постоянного выражения (без решения — на сетке из одной ячейки).</summary>
    private static double Eval(string text)
    {
        var m = new Mesh2D(new[] { new Vec2(0, 0), new Vec2(1, 0), new Vec2(1, 1), new Vec2(0, 1) }, new[] { new[] { 0, 1, 2, 3 } }, (_, _) => "wall");
        return FieldContext.Evaluate(m, null, null, text)[0];
    }

    // ================= разбор и вычисление =================

    [Theory]
    [InlineData("2+3*4^2", 50)]
    [InlineData("-2^2", -4)]
    [InlineData("2^-1", 0.5)]
    [InlineData("2^3^2", 512)]
    [InlineData("(1+2)*(3-5)/4", -1.5)]
    [InlineData("1.5e2 + .5 - 2E-1", 150.3)]
    [InlineData("10 − 4 × 2", 2)]
    [InlineData("sqrt(16) + abs(-3) + exp(0) + ln(1) + log10(1000)", 11)]
    [InlineData("atan2(1, 1)*4/pi", 1)]
    [InlineData("min(3, 1, 2) + max(3, 7) + clamp(5, 0, 2) + pow(2, 10)", 1034)]
    [InlineData("if(1 < 2, 10, 20) + if(2 <= 1, 1, 2) + (3 == 3) + (3 != 3) + (2 >= 2) + (1 > 2)", 14)]
    [InlineData("(1 < 2) && (2 < 1) || !0", 1)]
    [InlineData("sign(-5) + floor(2.7) + ceil(2.1) + round(2.5)", 7)]
    [InlineData("sinh(0) + cosh(0) + tanh(0) + sin(0) + cos(0) + tan(0) + asin(0) + acos(1) + atan(0)", 2)]
    [InlineData("AREA * 2 + X + Y", 3)]
    public void Expression_ArithmeticAndFunctions(string text, double expected)
    {
        Assert.Equal(expected, Eval(text), 10);
    }

    [Theory]
    [InlineData("", "пустое")]
    [InlineData("1 +", "оборвано")]
    [InlineData("(1 + 2", "ожидалось «)»")]
    [InlineData("1 + 2)", "конец выражения")]
    [InlineData("foo + 1", "неизвестное имя «foo»")]
    [InlineData("bar(1)", "неизвестная функция «bar»")]
    [InlineData("sqrt(1, 2)", "аргументов должно быть 1")]
    [InlineData("min(1)", "от 2 до 16")]
    [InlineData("sqrt + 1", "нужны скобки")]
    [InlineData("a = 1", "«==»")]
    [InlineData("1 $ 2", "недопустимый символ «$»")]
    [InlineData("1 & 2", "«&&»")]
    public void Expression_ErrorsWithPosition(string text, string message)
    {
        var e = Assert.Throws<FormatException>(() => FieldExpression.Parse(text));
        Assert.Contains(message, e.Message);
        if (text.Length > 0) Assert.Contains("позиция", e.Message);
        Assert.Equal(e.Message, FieldExpression.Check(text));
        Assert.Null(FieldExpression.Check("p + 1"));
    }

    [Fact]
    public void Expression_NamesAndReserved()
    {
        var e = FieldExpression.Parse("cp*nx + MyField - sqrt(u^2) + pi", n => n == "myfield");
        Assert.Equal(new[] { "cp", "myfield", "nx", "pi", "u" }, e.Names);
        Assert.False(e.UsesDerivatives);
        Assert.True(FieldExpression.Parse("ddx(p) + 1").UsesDerivatives);
        Assert.Null(FieldExpression.NameError("cp_ratio"));
        Assert.Null(FieldExpression.NameError("ПотериДавления"));
        Assert.Contains("занято", FieldExpression.NameError("Cp"));
        Assert.Contains("занято", FieldExpression.NameError("sqrt"));
        Assert.Contains("занято", FieldExpression.NameError("p_inf"));
        Assert.Contains("допустимы", FieldExpression.NameError("2x"));
        Assert.Contains("допустимы", FieldExpression.NameError("a-b"));
        Assert.Contains("не задано", FieldExpression.NameError(" "));
        Assert.Equal("Δp, Па", new CustomField("Δp", "p - p_inf", "Па").Title);
        Assert.Equal("k2", new CustomField("k2", "k*2").Title);
    }

    private static FvSolver Subsonic(int iterations = 30)
    {
        var p = CaseTemplates.Find("subsonic")!.Create();
        p.Structured.SurfacePoints = 60; p.Structured.NormalLayers = 16; p.Structured.WakePoints = 10;
        var f = new FvSolver(p.PrepareMesh(), p.Setup);
        f.Run(iterations);
        return f;
    }

    [Fact]
    public void Expression_SolutionVariablesCustomFieldsAndDerivatives()
    {
        var f = Subsonic();
        var m = f.Mesh;
        var s = f.Setup;
        double[] E(string text) => FieldContext.Evaluate(m, f, s.CustomFields, text);
        var u = E("u"); var cp = E("cp"); var dv = E("sqrt(u^2 + v^2) - vmag");
        for (int c = 0; c < m.CellCount; c += 37)
        {
            Assert.Equal(f.Velocity(c).X, u[c], 12);
            Assert.Equal(Fields.CellValue(f, FieldKind.PressureCoefficient, c), cp[c], 12);
            Assert.Equal(0, dv[c], 8);
        }
        Assert.Equal(1, E("(p - p_inf)/q_inf - cp + 1").Average(), 9);
        Assert.Equal(s.Reference.Velocity / Math.Sqrt(1.4 * s.Material.R * s.Reference.Temperature), E("mach_inf")[0], 12);
        Assert.Equal(0, E("rho*u - rho_inf*v_inf*0 - rho*u").Max(), 12);
        // пользовательские поля, в том числе ссылки на другие поля; регистр имён не важен
        s.CustomFields.Add(new CustomField("dp", "p - p_inf", "Па"));
        s.CustomFields.Add(new CustomField("dpq", "DP / q_inf"));
        var dpq = E("dpq - cp");
        Assert.All(dpq, x => Assert.Equal(0, x, 9));
        s.CustomFields.Add(new CustomField("loop1", "loop2 + 1"));
        s.CustomFields.Add(new CustomField("loop2", "loop1 * 2"));
        Assert.Contains("ссылается само на себя", Assert.Throws<InvalidOperationException>(() => E("loop1")).Message);
        // производная линейного поля точна во внутренних ячейках (МНК по шаблону решателя)
        var gx = E("ddx(3*x + 2*y)"); var gy = E("ddy(3*x + 2*y)");
        var inner = Enumerable.Range(0, m.CellCount).Where(c => m.CellFaces[c].All(fc => m.Neighbour[fc] >= 0)).ToList();
        Assert.True(inner.Count > 100);
        foreach (int c in inner) { Assert.Equal(3, gx[c], 9); Assert.Equal(2, gy[c], 9); }
        // производные на наборе ячеек (зонд) — те же значения
        var sub = new FieldContext(m, f, s.CustomFields, inner.Take(5).ToArray());
        var gs = FieldExpression.Parse("ddx(3*x + 2*y)").Evaluate(sub);
        Assert.All(gs, x => Assert.Equal(3, x, 9));
        // нормаль — только в интегралах; турбулентности в невязком расчёте нет
        Assert.Contains("только в интегралах", Assert.Throws<InvalidOperationException>(() => E("nx")).Message);
        Assert.Contains("не определена", Assert.Throws<InvalidOperationException>(() => E("k")).Message);
        // без решения — только сетка
        Assert.Equal(m.CellArea.Sum(), FieldContext.Evaluate(m, null, null, "area").Sum(), 9);
        Assert.Contains("требует решения", Assert.Throws<InvalidOperationException>(() => FieldContext.Evaluate(m, null, null, "p")).Message);
        Assert.Contains("требует решения", Assert.Throws<InvalidOperationException>(() => FieldContext.Evaluate(m, null, null, "q_inf")).Message);
        Assert.Equal(m.CellCount, FieldContext.Evaluate(m, null, null, "oq + skew + ar").Length);
        Assert.Equal(f.Mu[3], E("mu")[3]);
    }

    // ================= зонды =================

    [Fact]
    public void Probes_RecordHistory_ExactForLinearField_SyncWithSetup()
    {
        var p = CaseTemplates.Find("subsonic")!.Create();
        p.Structured.SurfacePoints = 60; p.Structured.NormalLayers = 16; p.Structured.WakePoints = 10;
        var s = p.Setup;
        s.Probes.Add(new ProbeSpec("lin", 0.31, 0.47, "3*x - 2*y + 1"));
        s.Probes.Add(new ProbeSpec("wake", 1.5, 0.02, "cp"));
        s.Probes.Add(new ProbeSpec("out", 500, 0, "p"));
        s.Probes.Add(new ProbeSpec("bad", 0.5, 0.5, "p +"));
        var f = new FvSolver(p.PrepareMesh(), s);
        f.Run(10);
        var lin = f.Probes.Find("LIN")!;
        Assert.Equal(10, lin.Values.Count);
        Assert.Equal(Enumerable.Range(1, 10).Select(i => (double)i), lin.X);
        Assert.False(lin.ByTime);
        Assert.Equal(3 * 0.31 - 2 * 0.47 + 1, lin.Last, 10);
        Assert.True(lin.Cell >= 0);
        var wake = f.Probes.Find("wake")!;
        Assert.Equal(10, wake.Values.Count);
        Assert.NotEqual(wake.Values[0], wake.Values[^1]);
        Assert.Equal(wake.Last, ProbeMonitor.ValueAt(f, "cp", new Vec2(1.5, 0.02)), 12);
        var outside = f.Probes.Find("out")!;
        Assert.Equal(-1, outside.Cell);
        Assert.All(outside.Values, v => Assert.True(double.IsNaN(v)));
        var bad = f.Probes.Find("bad")!;
        Assert.Contains("оборвано", bad.Error);
        Assert.Empty(bad.Values);

        // добавленный во время расчёта зонд пишет сразу, у прежних история сохраняется
        s.Probes.Add(new ProbeSpec("late", 0.5, -0.3, "mach"));
        f.Run(5);
        Assert.Equal(15, f.Probes.Find("lin")!.Values.Count);
        Assert.Equal(5, f.Probes.Find("late")!.Values.Count);
        // изменённый зонд начинает историю заново
        s.Probes[1].Expression = "vmag";
        f.Run(2);
        Assert.Equal(2, f.Probes.Find("wake")!.Values.Count);
        // удаление
        s.Probes.RemoveAt(0);
        f.Run(1);
        Assert.Null(f.Probes.Find("lin"));
        // новая инициализация очищает историю
        f.Initialize();
        Assert.All(f.Probes.Traces, t => Assert.Empty(t.Values));
    }

    [Fact]
    public void Probes_SavedWithProject()
    {
        var p = CaseTemplates.Find("subsonic")!.Create();
        p.Setup.Probes.Add(new ProbeSpec("a", 1, 2, "cp*2"));
        p.Setup.CustomFields.Add(new CustomField("dp", "p - p_inf", "Па"));
        var path = Path.Combine(Path.GetTempPath(), "a2d-probe-" + Guid.NewGuid().ToString("N")[..8] + ".a2d");
        try
        {
            CaseIO.Save(path, p);
            var q = CaseIO.Load(path);
            var pr = Assert.Single(q.Setup.Probes);
            Assert.Equal(("a", 1.0, 2.0, "cp*2"), (pr.Name, pr.X, pr.Y, pr.Expression));
            var cf = Assert.Single(q.Setup.CustomFields);
            Assert.Equal(("dp", "p - p_inf", "Па"), (cf.Name, cf.Expression, cf.Unit));
        }
        finally { File.Delete(path); }
    }

    [Fact]
    public void Probes_UnsteadyRecordByTime()
    {
        var p = CaseTemplates.Find("cylinder-re100")!.Create();
        p.Structured.SurfacePoints = 40; p.Structured.NormalLayers = 16;
        var s = p.Setup;
        s.Unsteady.InnerIterations = 3;
        s.Probes.Add(new ProbeSpec("wake", 1.5, 0.3, "v"));
        var f = new FvSolver(p.PrepareMesh(), s);
        f.Run(5);
        Assert.Equal(5, f.Probes.Find("wake")!.Values.Count);
        f.RunUnsteady(4);
        var tr = f.Probes.Find("wake")!;
        Assert.True(tr.ByTime);
        Assert.Equal(4, tr.Values.Count);
        Assert.Equal(4 * s.Unsteady.TimeStep, tr.X[^1], 12);
    }

    // ================= спектр =================

    [Fact]
    public void Spectrum_FindsFrequencyAndAmplitude()
    {
        var rnd = new Random(1);
        double f0 = 3.7, a0 = 0.8, dt = 0.01;
        var t = Enumerable.Range(0, 3000).Select(i => i * dt).ToList();
        // переходный участок (затухающий всплеск) отбрасывается
        var y = t.Select(x => 5 + a0 * Math.Sin(2 * Math.PI * f0 * x + 0.3) + 0.2 * Math.Sin(2 * Math.PI * 11 * x)
                              + 20 * Math.Exp(-x) + 0.01 * (rnd.NextDouble() - 0.5)).ToList();
        var r = Spectrum.Compute(t, y);
        output.WriteLine($"f = {r.PeakFrequency:F5}, A = {r.PeakAmplitude:F4}, отсчётов {r.Samples}");
        Assert.Equal(f0, r.PeakFrequency, 2);
        Assert.InRange(r.PeakFrequency / f0, 0.998, 1.002);
        Assert.InRange(r.PeakAmplitude / a0, 0.97, 1.03);
        Assert.Equal(5, r.Mean, 1);
        Assert.Equal(1500, r.Samples);
        Assert.Equal(r.PeakFrequency * 2 / 4, r.Strouhal(2, 4), 12);
        Assert.True(double.IsNaN(r.Strouhal(1, 0)));
        // вторая гармоника видна в спектре
        int k11 = Array.FindIndex(r.Frequency, x => x >= 11);
        Assert.InRange(r.Amplitude.Skip(k11 - 3).Take(7).Max(), 0.17, 0.23);
        // неравномерный шаг пересчитывается на равномерную сетку
        var tj = t.Select((x, i) => x + (i % 2 == 0 ? 0 : 0.002)).ToList();
        var yj = tj.Select(x => a0 * Math.Sin(2 * Math.PI * f0 * x)).ToList();
        Assert.InRange(Spectrum.Compute(tj, yj, 0).PeakFrequency / f0, 0.995, 1.005);
        Assert.Contains("Мало отсчётов", Assert.Throws<InvalidOperationException>(() => Spectrum.Compute(t.Take(20).ToList(), y.Take(20).ToList())).Message);
        Assert.Throws<ArgumentException>(() => Spectrum.Compute(t, y.Take(10).ToList()));
    }

    [Fact]
    public void Fft_MatchesDirectTransform()
    {
        int n = 64;
        var rnd = new Random(5);
        var x = Enumerable.Range(0, n).Select(_ => rnd.NextDouble() - 0.5).ToArray();
        var re = (double[])x.Clone(); var im = new double[n];
        Spectrum.Fft(re, im);
        for (int k = 0; k < n; k += 7)
        {
            double sr = 0, si = 0;
            for (int j = 0; j < n; j++) { sr += x[j] * Math.Cos(-2 * Math.PI * k * j / n); si += x[j] * Math.Sin(-2 * Math.PI * k * j / n); }
            Assert.Equal(sr, re[k], 10); Assert.Equal(si, im[k], 10);
        }
        Assert.Throws<ArgumentException>(() => Spectrum.Fft(new double[6], new double[6]));
    }

    // ================= интегралы =================

    [Fact]
    public void Integrals_ZonePressureForceEqualsForces()
    {
        var f = Subsonic(40);
        var forces = f.Forces();
        var fx = Integrals.Zone(f, "wall", "(p - p_inf)*nx");
        var fy = Integrals.Zone(f, "wall", "(p - p_inf)*ny");
        output.WriteLine(fx.ToString());
        Assert.Equal(forces.Fx, fx.Integral, 9);
        Assert.Equal(forces.Fy, fy.Integral, 9);
        var len = Integrals.Zone(f, "wall", "1");
        Assert.Equal(len.Measure, len.Integral, 12);
        Assert.Equal(1, len.Average, 12);
        Assert.InRange(len.Measure, 2.0, 2.1); // периметр NACA 0012 ≈ 2.04 хорды
        Assert.Equal(0, len.MassFlow);
        Assert.True(double.IsNaN(len.MassAverage));
        // через внешнюю границу: расход по граничному состоянию, как у massflow
        var ff = Integrals.Zone(f, "farfield", "1");
        Assert.Equal(f.ZoneMassFlow("farfield"), ff.MassFlow, 9);
        Assert.Equal(1, ff.MassAverage, 9);
        Assert.Contains("зона «wall»", fx.ToString());
        Assert.Contains("длина", fx.ToString());
        Assert.Throws<ArgumentException>(() => Integrals.Zone(f, "nope", "1"));
        Assert.Throws<FormatException>(() => Integrals.Zone(f, "wall", "p +"));
    }

    [Fact]
    public void Integrals_LineMassFlowInPipe_AndArea()
    {
        var p = CaseTemplates.Pipe();
        p.Channel.Nx = 40; p.Channel.Ny = 10;
        var f = new FvSolver(p.PrepareMesh(), p.Setup);
        f.Run(400);
        Assert.Equal("невязки", f.StopReason);
        double inflow = -f.ZoneMassFlow("inlet");
        // расход границы — численный поток схемы: вход и выход сходятся точно (по граничному состоянию было 1.5 %)
        Assert.Equal(1, f.ZoneMassFlow("outlet") / inflow, 6);
        // поперёк трубы: нормаль — вправо от направления отрезка (снизу вверх — по потоку, +x)
        var line = Integrals.Line(f, new Vec2(6, 0), new Vec2(6, 0.5), "u", 200);
        output.WriteLine($"вход {inflow:G6}, линия {line}");
        // интерполяция в точках на сетке 10 ячеек по радиусу — с точностью около процента
        Assert.InRange(line.MassFlow / inflow, 0.985, 1.015);
        Assert.Equal(Math.PI * 0.25, line.Measure, 9); // площадь сечения πR² (осесимметрично)
        // средняя по площади скорость — U, по расходу — больше (профиль Пуазейля: 4/3 U)
        Assert.InRange(line.Average / 10, 0.98, 1.02);
        Assert.InRange(line.MassAverage / line.Average, 1.25, 1.36);
        // обратное направление — расход с другим знаком
        Assert.Equal(-line.MassFlow, Integrals.Line(f, new Vec2(6, 0.5), new Vec2(6, 0), "u", 200).MassFlow, 9);
        // часть отрезка вне области не учитывается
        var longer = Integrals.Line(f, new Vec2(6, 0), new Vec2(6, 1.5), "1", 600);
        Assert.Equal(Math.PI * 0.25, longer.Measure, 6);
        Assert.Throws<ArgumentException>(() => Integrals.Line(f, new Vec2(1, 1), new Vec2(1, 1), "1"));

        // по области: объём трубы, центр масс по x
        var vol = Integrals.Area(f, "1");
        Assert.Equal(Math.PI * 0.25 * 10, vol.Measure, 6);
        Assert.Equal(5, Integrals.Area(f, "x").Average, 6);
        var half = Integrals.Area(f, "1", new Vec2(0, 0), new Vec2(5, 1));
        Assert.Equal(vol.Measure / 2, half.Measure, 6);
        Assert.Contains("площадь", half.ToString());
        Assert.Throws<ArgumentException>(() => Integrals.Area(f, "1", new Vec2(20, 20), new Vec2(30, 30)));
    }
}
