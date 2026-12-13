using Aero2D.Core.Case;
using Aero2D.Core.Design;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

/// <summary>Этап 18: эксперимент из CSV, графики SVG, сравнение расчётов, отчёт HTML/PDF, видео MP4.</summary>
public class ReportStage18Tests
{
    private static Project Solved(string id = "subsonic", int it = 80, int surface = 40)
    {
        var p = Cases.Structured(id, surface, 10, 6);
        var s = new FvSolver(p.Mesh!, p.Setup); s.Initialize(); s.Run(it);
        p.Solver = s;
        return p;
    }

    // ---------------- эксперимент ----------------

    [Fact]
    public void Experiment_ParsesCommonFormats()
    {
        var a = ExperimentData.Parse("# Cp NACA 0012\nx;Cp\n0,0;1,0\n0,1;-0,5\n0,5;-0,1\n");
        Assert.Single(a);
        Assert.Equal(new[] { (0.0, 1.0), (0.1, -0.5), (0.5, -0.1) }, a[0].Points);
        var b = ExperimentData.Parse("x,cl,cd\n0,0.0,0.008\n2,0.22,0.0085\n", "exp");
        Assert.Equal(2, b.Count);
        Assert.Equal("exp: cl", b[0].Name); Assert.Equal("exp: cd", b[1].Name);
        Assert.Equal(0.0085, b[1].Points[1].Y);
        var c = ExperimentData.Parse("  0.0   1.0\n\t\n 1e-1  -5E-1 \n% comment\n// c\n");
        Assert.Equal(2, c[0].Points.Count);
        var d = ExperimentData.Parse("0\t1,5\n1\t2,5");
        Assert.Equal(2.5, d[0].Points[1].Y);
        var e = ExperimentData.Parse("0, 1\n1, 2");
        Assert.Equal(2, e[0].Points[1].Y);
        Assert.Throws<FormatException>(() => ExperimentData.Parse("x;y\nabc;def\n"));
        Assert.Throws<FormatException>(() => ExperimentData.Parse("1\n2\n"));
        var tmp = Path.Combine(Path.GetTempPath(), "a2d-exp-" + Guid.NewGuid().ToString("N") + ".csv");
        File.WriteAllText(tmp, "0;0\n1;1");
        try { Assert.Equal(Path.GetFileNameWithoutExtension(tmp), ExperimentData.Load(tmp)[0].Name); }
        finally { File.Delete(tmp); }
        var curve = ExperimentCurve.From(a[0], ExperimentTarget.Cp);
        Assert.Equal(3, curve.Line.Points.Count);
    }

    // ---------------- SVG ----------------

    [Fact]
    public void Svg_TicksAndRender()
    {
        Assert.Equal(new[] { 0.0, 0.2, 0.4, 0.6, 0.8, 1.0 }, SvgPlot.NiceTicks(0, 1));
        Assert.Equal(new[] { -2.0, 0, 2, 4, 6, 8, 10 }, SvgPlot.NiceTicks(-1.3, 9.2));
        Assert.True(SvgPlot.NiceTicks(5, 5).Length >= 2);
        var p = new SvgPlot { Title = "Cp <тест>", XLabel = "x/c", YLabel = "Cp", InvertY = true };
        p.Add(new PlotLine("верх", new() { (0, 1), (0.5, -0.5), (1, 0.2) }), markers: true);
        p.Add(new PlotLine("эксп.", new() { (0.2, -0.3) }), lines: false, markers: true, dashed: true);
        var svg = p.Render();
        Assert.StartsWith("<svg", svg); Assert.EndsWith("</svg>", svg);
        Assert.Contains("&lt;тест&gt;", svg);
        Assert.Contains("polyline", svg);
        Assert.Contains("эксп.", svg);
        var log = new SvgPlot { LogY = true };
        log.Add(new PlotLine("r", new() { (1, 1), (2, 1e-3), (3, 1e-8), (4, 0) }));
        Assert.Contains("1e-8", log.Render());
        Assert.Contains("нет данных", new SvgPlot().Render());
        // уникальные id областей отсечения
        Assert.NotEqual(Clip(p.Render()), Clip(p.Render()));
        static string Clip(string s) { int i = s.IndexOf("clipPath id=\"", StringComparison.Ordinal); return s.Substring(i, 30); }
    }

    // ---------------- сравнение ----------------

    [Fact]
    public void Comparison_SameMeshAndInterpolated()
    {
        var a = Solved();
        var b = Solved();
        ParameterSeries.Apply(b, SeriesParameter.AngleOfAttack, 4);
        b.Solver = new FvSolver(b.Mesh!, b.Setup); b.Solver.Initialize(); b.Solver.Run(80);
        var c = new Comparison(a, b);
        Assert.True(c.SameMesh);
        Assert.NotEqual(c.NameA, c.NameB);
        var d = c.Difference(FieldKind.PressureCoefficient);
        var (mx, rms, outside) = Comparison.Stats(d);
        Assert.True(mx > 0.05 && rms > 0 && outside == 0);
        var t = c.ForceTable();
        Assert.Contains("Cl", t); Assert.Contains("одна сетка", t);
        var w = c.Wall("wall", WallQuantity.Cp);
        Assert.Equal(4, w.Count);
        Assert.Contains(w, l => l.Name.StartsWith(c.NameB, StringComparison.Ordinal));
        // сама с собой: разность нулевая
        Assert.Equal(0, Comparison.Stats(new Comparison(a, a, "x", "y").Difference(FieldKind.Mach)).MaxAbs, 12);

        // другая сетка: интерполяция, разность небольшая для близких решений
        var fine = Solved(surface: 56);
        var c2 = new Comparison(a, fine);
        Assert.False(c2.SameMesh);
        var (mx2, rms2, out2) = Comparison.Stats(c2.Difference(FieldKind.Mach));
        Assert.True(double.IsFinite(mx2) && rms2 < 0.05, $"rms {rms2}");
        Assert.True(out2 < 0.05);
        Assert.Contains("интерполируется", c2.ForceTable());
        Assert.Equal((double.NaN, double.NaN, 1.0), Comparison.Stats(new[] { double.NaN }));

        Assert.Throws<InvalidOperationException>(() => new Comparison(new Project(), a));
        Assert.Throws<InvalidOperationException>(() => new Comparison(a, new Project()));
    }

    [Fact]
    public void Comparison_FromFile()
    {
        var a = Solved();
        var f = Path.Combine(Path.GetTempPath(), "a2d-cmp-" + Guid.NewGuid().ToString("N") + ".a2d");
        try
        {
            CaseIO.Save(f, a);
            var c = Comparison.WithFile(a, f);
            Assert.True(c.SameMesh);
            Assert.Equal(Path.GetFileNameWithoutExtension(f), c.NameB);
            Assert.Equal(0, Comparison.Stats(c.Difference(FieldKind.StaticPressure)).MaxAbs, 6);
            var noSol = Cases.Structured("subsonic", 40, 10, 6);
            noSol.Solver = null;
            CaseIO.Save(f, noSol);
            Assert.Throws<InvalidOperationException>(() => Comparison.WithFile(a, f));
        }
        finally { File.Delete(f); }
    }

    // ---------------- отчёт ----------------

    [Fact]
    public void Report_ContainsAllSections()
    {
        var p = Solved("rans-sa", 30);
        p.Polar.Add(new PolarPoint(0, 0, 0.01, 0, 0.005, 0.005, 10, true, ""));
        p.Polar.Add(new PolarPoint(2, 0.22, 0.011, -0.01, 0.005, 0.006, 12, false, ""));
        p.SeriesResult.Add(new SeriesPoint(0.3, 0.2, 0.01, 0, 0.005, 0.005, 10, true, 100, null));
        p.SeriesResultParameter = SeriesParameter.Mach;
        p.Experiments.Add(ExperimentCurve.From(new PlotLine("Ladson", new() { (0.0, 1.0), (0.3, -0.4) }), ExperimentTarget.Cp));
        p.Experiments.Add(ExperimentCurve.From(new PlotLine("Ladson Cl", new() { (0.0, 0.0), (2.0, 0.21) }), ExperimentTarget.ClAlpha));
        p.Experiments.Add(ExperimentCurve.From(new PlotLine("cf", new() { (0.5, 0.003) }), ExperimentTarget.Cf));
        p.Experiments.Add(ExperimentCurve.From(new PlotLine("s", new() { (0.3, 0.2) }), ExperimentTarget.Series));
        var opt = new OptimizationResult { Zone = "wall", InitialWall = new[] { new Core.Geometry.Vec2(0, 0), new(1, 0.1), new(1, 0) }, FinalWall = new[] { new Core.Geometry.Vec2(0, 0), new(1, 0.05), new(1, 0) } };
        opt.History.Add(new DesignStep(0, 0.3, 0.02, 0, 0.12, 0.02, new double[2], true, 0.003, 10, ""));
        p.Optimization = opt;
        p.Sensitivity = new SurfaceSensitivity(DesignObjective.Drag, "wall", new[] { new Core.Geometry.Vec2(0.5, 0.05) }, new[] { new Core.Geometry.Vec2(0, 1) }, new[] { 0.5 }, new[] { true }, new[] { 1.5 });
        var x = new ReportExtras { Label = e => "«" + e + "»", Version = "9.9.9", Comparison = new Comparison(p, p, "A", "B") };
        x.Images.Add(("снимок", new byte[] { 137, 80, 78, 71 }));
        var html = HtmlReport.Build(p, x);
        foreach (var t in new[] { "<!DOCTYPE html>", "Постановка", "Граничные условия", "Геометрия и сетка", "Сходимость", "Силы", "Cp — wall", "Cf — wall",
                     "Поляра", "Серия", "Оптимизация формы", "Чувствительность", "Сравнение", "data:image/png;base64,iVBORw==", "Ladson", "9.9.9", "«SpalartAllmaras»", "Число Рейнольдса", "@media print" })
            Assert.Contains(t, html);
        Assert.True(System.Text.RegularExpressions.Regex.Matches(html, "<svg").Count >= 8);
        // без решения — только постановка и геометрия
        var empty = HtmlReport.Build(new Project());
        Assert.Contains("Постановка", empty);
        Assert.DoesNotContain("Сходимость", empty);
        var f = Path.Combine(Path.GetTempPath(), "a2d-rep-" + Guid.NewGuid().ToString("N") + ".html");
        try { HtmlReport.Save(f, p); Assert.True(new FileInfo(f).Length > 10000); }
        finally { File.Delete(f); }
    }

    [Fact]
    public void Report_Pdf_ViaBrowserOrClearError()
    {
        var p = Solved();
        var f = Path.Combine(Path.GetTempPath(), "a2d-rep-" + Guid.NewGuid().ToString("N") + ".pdf");
        try
        {
            if (ExternalTools.FindBrowser() == null)
            {
                var ex = Assert.Throws<InvalidOperationException>(() => HtmlReport.Save(f, p));
                Assert.Contains("браузер", ex.Message, StringComparison.OrdinalIgnoreCase);
                return;
            }
            HtmlReport.Save(f, p);
            var head = File.ReadAllBytes(f).Take(5).ToArray();
            Assert.Equal("%PDF-", System.Text.Encoding.ASCII.GetString(head));
        }
        finally { if (File.Exists(f)) File.Delete(f); }
        Assert.Throws<InvalidOperationException>(() => ExternalTools.HtmlToPdf("x.html", f, "/нет/такого/браузера"));
    }

    // ---------------- видео ----------------

    [Fact]
    public void Mp4_WritesWithFfmpegOrExplains()
    {
        int w = 33, h = 21;
        var frames = Enumerable.Range(0, 6).Select(k =>
        {
            var b = new byte[w * h * 4];
            for (int i = 0; i < w * h; i++) { b[4 * i] = (byte)(k * 40); b[4 * i + 1] = (byte)(i % 255); b[4 * i + 2] = 80; b[4 * i + 3] = 255; }
            return b;
        }).ToList();
        var f = Path.Combine(Path.GetTempPath(), "a2d-vid-" + Guid.NewGuid().ToString("N") + ".mp4");
        try
        {
            Assert.Throws<ArgumentException>(() => ExternalTools.WriteMp4(f, Array.Empty<byte[]>(), w, h));
            Assert.Throws<ArgumentException>(() => ExternalTools.WriteMp4(f, new[] { new byte[3] }, w, h));
            Assert.Throws<ArgumentOutOfRangeException>(() => ExternalTools.WriteMp4(f, frames, 0, h));
            if (ExternalTools.FindFfmpeg() is null)
            {
                Assert.Contains("ffmpeg", Assert.Throws<InvalidOperationException>(() => ExternalTools.WriteMp4(f, frames, w, h)).Message);
                return;
            }
            ExternalTools.WriteMp4(f, frames, w, h, 6);
            var bytes = File.ReadAllBytes(f);
            Assert.Equal("ftyp", System.Text.Encoding.ASCII.GetString(bytes, 4, 4));
            Assert.Throws<InvalidOperationException>(() => ExternalTools.WriteMp4(f, frames, w, h, 6, "/нет/ffmpeg"));
        }
        finally { if (File.Exists(f)) File.Delete(f); }
    }

    [Fact]
    public void FindInPath_FindsShell()
    {
        Assert.Null(ExternalTools.FindInPath("нет-такой-программы-a2d"));
        if (!OperatingSystem.IsWindows()) Assert.NotNull(ExternalTools.FindInPath("sh"));
    }

    [Fact]
    public void Experiments_SavedInProject()
    {
        var p = new Project();
        p.Experiments.Add(ExperimentCurve.From(new PlotLine("e", new() { (1.0, 2.0) }), ExperimentTarget.ClCd));
        var f = Path.Combine(Path.GetTempPath(), "a2d-e-" + Guid.NewGuid().ToString("N") + ".a2d");
        try
        {
            CaseIO.Save(f, p);
            var q = CaseIO.Load(f);
            Assert.Single(q.Experiments);
            Assert.Equal(ExperimentTarget.ClCd, q.Experiments[0].Target);
            Assert.Equal(2.0, q.Experiments[0].Points[0][1]);
        }
        finally { File.Delete(f); }
    }
}
