using System.Globalization;
using System.Text;
using Aero2D.Core.Case;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>Куда накладываются экспериментальные точки.</summary>
public enum ExperimentTarget { Cp, Cf, ClAlpha, CdAlpha, CmAlpha, ClCd, Series }

/// <summary>Экспериментальная кривая проекта (сохраняется в *.a2d).</summary>
public sealed class ExperimentCurve
{
    public string Name { get; set; } = "эксперимент";
    public ExperimentTarget Target { get; set; } = ExperimentTarget.Cp;
    public List<double[]> Points { get; set; } = new();
    /// <summary>Зона стенки для Cp и Cf (пусто — первая зона стенки).</summary>
    public string Zone { get; set; } = "";
    public PlotLine Line => new(Name, Points.Where(p => p.Length >= 2).Select(p => (p[0], p[1])).ToList());
    public static ExperimentCurve From(PlotLine l, ExperimentTarget t) => new() { Name = l.Name, Target = t, Points = l.Points.Select(p => new[] { p.X, p.Y }).ToList() };
}

/// <summary>Дополнения отчёта от интерфейса: снимки окон, сравнение, подписи перечислений.</summary>
public sealed class ReportExtras
{
    /// <summary>Изображения PNG с подписями (вставляются в отчёт в base64).</summary>
    public List<(string Caption, byte[] Png)> Images { get; } = new();
    public Comparison? Comparison { get; set; }
    /// <summary>Подпись значения перечисления (по умолчанию — имя).</summary>
    public Func<Enum, string> Label { get; set; } = e => e.ToString();
    public DateTime Time { get; set; } = DateTime.Now;
    public string Version { get; set; } = typeof(HtmlReport).Assembly.GetName().Version?.ToString(3) ?? "";
}

/// <summary>
/// Отчёт по расчёту одним файлом HTML: постановка, сетка, сходимость, силы, распределения по стенке, поляра, серия,
/// оптимизация, сравнение и снимки. Графики — SVG, изображения встроены; стили печати A4 — PDF печатью из браузера.
/// </summary>
public static class HtmlReport
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    public static string Build(Project p, ReportExtras? x = null)
    {
        x ??= new ReportExtras();
        var L = x.Label;
        var sb = new StringBuilder();
        sb.Append("<!DOCTYPE html><html lang=\"ru\"><head><meta charset=\"utf-8\"><title>").Append(E(p.Name)).Append(" — отчёт Aero2D</title><style>")
          .Append(Css).Append("</style></head><body>");
        sb.Append("<header><h1>").Append(E(p.Name)).Append("</h1><div class=\"meta\">Отчёт Aero2D ").Append(E(x.Version)).Append(" · ")
          .Append(x.Time.ToString("dd.MM.yyyy HH:mm", Ci)).Append("</div></header>");

        var s = p.Solver;
        // ---- итог ----
        if (s != null)
        {
            var f = s.Forces();
            sb.Append("<section class=\"summary\">");
            Card(sb, "Cl", f.Cl.ToString("F5", Ci));
            Card(sb, "Cd", f.Cd.ToString("F6", Ci));
            Card(sb, "Cm", f.Cm.ToString("F5", Ci));
            Card(sb, "Cl/Cd", Math.Abs(f.Cd) > 1e-12 ? (f.Cl / f.Cd).ToString("F2", Ci) : "—");
            Card(sb, "Итераций", s.Iteration.ToString(Ci));
            sb.Append("</section>");
        }

        // ---- постановка ----
        var st = p.Setup;
        sb.Append("<h2>Постановка</h2><table class=\"kv\">");
        Kv(sb, "Решатель", L(st.Solver));
        Kv(sb, "Модель", L(st.Viscous) + (st.Axisymmetric ? ", осесимметричная" : ""));
        Kv(sb, "Схема потоков", L(st.Methods.Flux) + ", " + L(st.Methods.Order));
        if (st.Unsteady.Enabled) Kv(sb, "Время", string.Create(Ci, $"нестационарный, Δt = {st.Unsteady.TimeStep:G4} с, шагов {st.Unsteady.Steps}"));
        var rf = st.Reference;
        Kv(sb, "Опорные величины", string.Create(Ci, $"V = {rf.Velocity:G5} м/с, ρ = {rf.Density:G5} кг/м³, p = {rf.Pressure:G6} Па, T = {rf.Temperature:G5} К, L = {rf.Length:G4} м, q = {rf.DynamicPressure:G5} Па"));
        Kv(sb, "Угол потока", string.Create(Ci, $"{rf.FlowAngleDeg:G4}°"));
        double re = Re(p);
        if (re > 0) Kv(sb, "Число Рейнольдса", re.ToString("G4", Ci));
        sb.Append("</table>");
        sb.Append("<h3>Граничные условия</h3><table><tr><th>Зона</th><th>Тип</th><th>Параметры</th></tr>");
        foreach (var b in st.Boundaries.Where(b => p.Mesh == null || p.Mesh.Zones.Any(z => z.Name == b.Zone)))
            sb.Append("<tr><td>").Append(E(b.Zone)).Append("</td><td>").Append(E(L(b.Type))).Append("</td><td>").Append(E(BcText(b, L))).Append("</td></tr>");
        sb.Append("</table>");

        // ---- геометрия и сетка ----
        sb.Append("<h2>Геометрия и сетка</h2><table><tr><th>Тело</th><th>Контур</th><th>Хорда, м</th><th>Угол, °</th><th>Зона</th></tr>");
        foreach (var b in p.Bodies)
            sb.Append("<tr><td>").Append(E(b.Name)).Append("</td><td>").Append(E(b.Source == BodySource.Naca ? "NACA " + b.NacaCode : L(b.Source)))
              .Append("</td><td>").Append(b.Chord.ToString("G4", Ci)).Append("</td><td>").Append(b.AngleDeg.ToString("G4", Ci))
              .Append("</td><td>").Append(E(b.Zone)).Append("</td></tr>");
        sb.Append("</table>");
        if (p.Mesh is { } m)
        {
            var q = MeshQuality.Analyze(m);
            sb.Append("<table class=\"kv\">");
            Kv(sb, "Тип сетки", L(p.MeshKind));
            Kv(sb, "Ячеек", string.Create(Ci, $"{m.CellCount} (треугольников {q.Triangles}, четырёхугольников {q.Quads}, многоугольников {q.Polygons}), узлов {m.NodeCount}"));
            Kv(sb, "Зоны", string.Join(", ", m.Zones.Select(z => $"{z.Name} ({z.FaceCount})")));
            Kv(sb, "Качество", string.Create(Ci, $"мин. ортогональное {q.MinOrthogonalQuality:F3}, макс. скошенность {q.MaxSkewness:F3}, макс. удлинение {q.MaxAspectRatio:G4}"));
            sb.Append("</table>");
        }

        // ---- сходимость и силы ----
        if (s != null)
        {
            sb.Append("<h2>Сходимость</h2>");
            if (s.ResidualHistory.Count > 0)
            {
                var plot = new SvgPlot { Title = "Невязки", XLabel = "итерация", YLabel = "невязка", LogY = true };
                int nv = s.ResidualHistory[0].Length;
                int stride = Math.Max(1, s.ResidualHistory.Count / 1500);
                for (int k = 0; k < nv; k++)
                    plot.Add(new PlotLine(k < s.EquationNames.Length ? s.EquationNames[k] : "R" + k,
                        s.ResidualHistory.Where((_, i) => i % stride == 0 || i == s.ResidualHistory.Count - 1)
                            .Select((r, i) => ((double)Math.Min(i * stride + 1, s.ResidualHistory.Count), r[k])).ToList()));
                sb.Append(plot.Render());
                sb.Append("<p>Последние невязки: ").Append(E(string.Join(", ", s.ResidualHistory[^1].Select((r, k) =>
                    (k < s.EquationNames.Length ? s.EquationNames[k] : "R" + k) + " " + r.ToString("0.00E+00", Ci))))).Append(". ");
                sb.Append(E(s.StopReason)).Append("</p>");
            }
            if (s.ForceHistory.Count > 1)
            {
                var fp = new SvgPlot { Title = "Коэффициенты по итерациям", XLabel = "итерация" };
                fp.Add(new PlotLine("Cl", s.ForceHistory.Select((f, i) => ((double)(i + 1), f.Cl)).ToList()));
                fp.Add(new PlotLine("Cd × 10", s.ForceHistory.Select((f, i) => ((double)(i + 1), 10 * f.Cd)).ToList()));
                sb.Append(fp.Render());
            }
            sb.Append("<h2>Силы</h2><pre>").Append(E(Reports.Forces(s.Forces(), st.Reference, s.Iteration))).Append("</pre>");

            // ---- распределения по стенке ----
            var walls = st.Boundaries.Where(b => b.Type == BcType.Wall && p.Mesh!.Zones.Any(z => z.Name == b.Zone)).Select(b => b.Zone).ToList();
            bool viscous = st.Viscous != ViscousModel.Inviscid;
            foreach (var zone in walls)
            {
                var cp = new SvgPlot { Title = "Cp — " + zone, XLabel = p.MeshKind == MeshKind.Channel ? "x, м" : "x/c", YLabel = "Cp", InvertY = true };
                foreach (var l in PlotData.Wall(p, zone, WallQuantity.Cp)) cp.Add(l, markers: l.Points.Count < 60, dashed: l.Name.StartsWith("Панель", StringComparison.Ordinal));
                AddExperiments(cp, p, ExperimentTarget.Cp, zone, walls);
                if (x.Comparison is { } c)
                    foreach (var l in c.Wall(zone, WallQuantity.Cp).Where(l => l.Name.StartsWith(c.NameB, StringComparison.Ordinal))) cp.Add(l, dashed: true);
                sb.Append(cp.Render());
                if (viscous)
                {
                    var cf = new SvgPlot { Title = "Cf — " + zone, XLabel = cp.XLabel, YLabel = "Cf" };
                    foreach (var l in PlotData.Wall(p, zone, WallQuantity.Cf).Where(l => l.Name.StartsWith("МКО", StringComparison.Ordinal))) cf.Add(l);
                    AddExperiments(cf, p, ExperimentTarget.Cf, zone, walls);
                    sb.Append(cf.Render());
                }
            }
        }

        // ---- поляра ----
        if (p.Polar.Count > 0)
        {
            sb.Append("<h2>Поляра</h2><table><tr><th>α, °</th><th>Cl</th><th>Cd</th><th>Cm</th><th>Cl/Cd</th><th>Итераций</th></tr>");
            foreach (var pt in p.Polar)
                sb.Append(string.Create(Ci, $"<tr><td>{pt.Alpha:F2}</td><td>{pt.Cl:F5}</td><td>{pt.Cd:F6}</td><td>{pt.Cm:F5}</td><td>{(Math.Abs(pt.Cd) > 1e-12 ? pt.Cl / pt.Cd : 0):F2}</td><td>{pt.Iterations}{(pt.Converged ? "" : " *")}</td></tr>"));
            sb.Append("</table><div class=\"row\">");
            foreach (var (kind, target) in new[] { (PolarPlot.ClAlpha, ExperimentTarget.ClAlpha), (PolarPlot.CdAlpha, ExperimentTarget.CdAlpha), (PolarPlot.ClCd, ExperimentTarget.ClCd), (PolarPlot.CmAlpha, ExperimentTarget.CmAlpha) })
            {
                var (xl, yl) = PlotData.PolarAxes(kind);
                var pl = new SvgPlot { Title = PlotData.PolarPlotNames[(int)kind], XLabel = xl, YLabel = yl, Width = 460, Height = 320 };
                pl.Add(new PlotLine("расчёт", PlotData.Polar(p.Polar, kind)), markers: true);
                AddExperiments(pl, p, target, "", null);
                sb.Append(pl.Render());
            }
            sb.Append("</div>");
        }

        // ---- серия ----
        if (p.SeriesResult.Count > 0)
        {
            var par = p.SeriesResultParameter;
            sb.Append("<h2>Серия: ").Append(E(ParameterSeries.Title(par))).Append("</h2><pre>").Append(E(ParameterSeries.Report(par, p.SeriesResult))).Append("</pre><div class=\"row\">");
            foreach (var (n, fn) in new (string, Func<SeriesPoint, double>)[] { ("Cl", v => v.Cl), ("Cd", v => v.Cd), ("Cm", v => v.Cm) })
            {
                var pl = new SvgPlot { Title = n, XLabel = ParameterSeries.Title(par), YLabel = n, Width = 460, Height = 300 };
                pl.Add(new PlotLine("расчёт", p.SeriesResult.Select(v => (v.Value, fn(v))).ToList()), markers: true);
                if (n == "Cl") AddExperiments(pl, p, ExperimentTarget.Series, "", null);
                sb.Append(pl.Render());
            }
            sb.Append("</div>");
        }

        // ---- оптимизация и чувствительность ----
        if (p.Optimization is { History.Count: > 0 } opt)
        {
            sb.Append("<h2>Оптимизация формы</h2><pre>").Append(E(opt.Report())).Append("</pre>");
            var sh = new SvgPlot { Title = "Контур", XLabel = "x", YLabel = "y", Height = 260 };
            sh.Add(new PlotLine("исходный", Close(opt.InitialWall)), dashed: true, color: "#808080");
            sh.Add(new PlotLine("оптимизированный", Close(opt.FinalWall)), color: "#d0322e");
            sb.Append(sh.Render());
        }
        if (p.Sensitivity is { } sens)
        {
            var pl = new SvgPlot { Title = "Чувствительность к форме: " + L(sens.Objective), XLabel = "x/c", YLabel = "dI/dn" };
            foreach (bool up in new[] { true, false })
                pl.Add(new PlotLine(up ? "верх" : "низ", Enumerable.Range(0, sens.Values.Length).Where(i => sens.Upper[i] == up)
                    .Select(i => (sens.ChordPosition[i], sens.Values[i])).OrderBy(t => t.Item1).ToList()), markers: true);
            sb.Append("<h2>Чувствительность</h2>").Append(pl.Render());
        }

        // ---- сравнение ----
        if (x.Comparison is { } cmp)
        {
            sb.Append("<h2>Сравнение: ").Append(E(cmp.NameA)).Append(" и ").Append(E(cmp.NameB)).Append("</h2><pre>").Append(E(cmp.ForceTable())).Append("</pre>");
            var (mx, rms, outside) = Comparison.Stats(cmp.Difference(FieldKind.PressureCoefficient));
            sb.Append(string.Create(Ci, $"<p>Разность Cp по полю (B − A): max |ΔCp| = {mx:G4}, среднеквадратичная {rms:G4}{(outside > 0 ? $", вне области B {100 * outside:F1} % ячеек" : "")}.</p>"));
        }

        // ---- снимки ----
        if (x.Images.Count > 0)
        {
            sb.Append("<h2>Изображения</h2>");
            foreach (var (cap, png) in x.Images)
                sb.Append("<figure><img src=\"data:image/png;base64,").Append(Convert.ToBase64String(png)).Append("\" alt=\"").Append(E(cap))
                  .Append("\"><figcaption>").Append(E(cap)).Append("</figcaption></figure>");
        }
        sb.Append("<footer>Aero2D — двумерная аэродинамика. Отчёт сформирован автоматически.</footer></body></html>");
        return sb.ToString();
    }

    /// <summary>Записать отчёт; PDF — печатью HTML в браузере (см. <see cref="ExternalTools.HtmlToPdf"/>).</summary>
    public static void Save(string path, Project p, ReportExtras? x = null)
    {
        string html = Build(p, x);
        if (path.EndsWith(".pdf", StringComparison.OrdinalIgnoreCase))
        {
            var tmp = Path.Combine(Path.GetTempPath(), "aero2d-report-" + Guid.NewGuid().ToString("N") + ".html");
            File.WriteAllText(tmp, html, new UTF8Encoding(false));
            try { ExternalTools.HtmlToPdf(tmp, path); }
            finally { File.Delete(tmp); }
        }
        else File.WriteAllText(path, html, new UTF8Encoding(false));
    }

    private static void AddExperiments(SvgPlot plot, Project p, ExperimentTarget t, string zone, List<string>? walls)
    {
        foreach (var e in p.Experiments.Where(e => e.Target == t))
        {
            if (walls != null && (e.Zone.Length > 0 ? e.Zone != zone : zone != walls.FirstOrDefault())) continue;
            plot.Add(e.Line, lines: false, markers: true, color: "#111111");
        }
    }

    private static List<(double, double)> Close(Geometry.Vec2[] a) =>
        a.Select(v => (v.X, v.Y)).Concat(a.Length > 0 ? new[] { (a[0].X, a[0].Y) } : Array.Empty<(double, double)>()).ToList();

    private static double Re(Project p)
    {
        try { return p.Setup.Viscous == ViscousModel.Inviscid ? 0 : ParameterSeries.Reynolds(p); }
        catch (Exception) { return 0; }
    }

    private static string BcText(BoundaryCondition b, Func<Enum, string> L) => b.Type switch
    {
        BcType.PressureFarfield => string.Create(Ci, $"M = {b.Mach:G4}, p = {b.Pressure:G6} Па, T = {b.Temperature:G5} К, угол {b.FlowAngleDeg:G4}°"),
        BcType.VelocityInlet => string.Create(Ci, $"V = {b.Velocity:G5} м/с, T = {b.Temperature:G5} К, угол {b.FlowAngleDeg:G4}°"),
        BcType.PressureOutlet => string.Create(Ci, $"p = {b.Pressure:G6} Па"),
        BcType.Wall => (b.SlipWall ? "со скольжением" : "с прилипанием") + ", " + L(b.Thermal),
        _ => "",
    };

    private static void Card(StringBuilder sb, string k, string v) =>
        sb.Append("<div class=\"card\"><div class=\"k\">").Append(E(k)).Append("</div><div class=\"v\">").Append(E(v)).Append("</div></div>");
    private static void Kv(StringBuilder sb, string k, string v) => sb.Append("<tr><th>").Append(E(k)).Append("</th><td>").Append(E(v)).Append("</td></tr>");
    private static string E(string? s) => (s ?? "").Replace("&", "&amp;").Replace("<", "&lt;").Replace(">", "&gt;").Replace("\"", "&quot;");

    private const string Css = """
        body{font-family:"Segoe UI",Arial,sans-serif;color:#1f2933;max-width:1000px;margin:24px auto;padding:0 16px;font-size:14px}
        header{border-bottom:3px solid #2363b4;margin-bottom:16px}h1{margin:0 0 4px;font-size:24px}.meta{color:#6b7785;margin-bottom:8px}
        h2{font-size:18px;color:#2363b4;border-bottom:1px solid #d5dde6;padding-bottom:3px;margin-top:28px}h3{font-size:15px}
        table{border-collapse:collapse;margin:8px 0;font-size:13px}td,th{border:1px solid #d5dde6;padding:3px 8px;text-align:left}
        th{background:#f1f5f9;font-weight:600}table.kv th{width:190px}pre{background:#f7f9fb;border:1px solid #e3e7ec;padding:8px;font-size:12px;overflow:auto}
        .summary{display:flex;gap:10px;flex-wrap:wrap}.card{border:1px solid #d5dde6;border-radius:6px;padding:6px 14px;min-width:90px}
        .card .k{color:#6b7785;font-size:12px}.card .v{font-size:20px;font-weight:600}.row{display:flex;flex-wrap:wrap;gap:8px}
        svg{max-width:100%;height:auto;margin:6px 0}figure{margin:10px 0}figure img{max-width:100%;border:1px solid #d5dde6}figcaption{color:#6b7785;font-size:12px}
        footer{margin-top:32px;color:#9aa5b1;font-size:12px;border-top:1px solid #e3e7ec;padding-top:6px}
        @media print{body{margin:0;max-width:none}h2{break-after:avoid}svg,figure,table,pre{break-inside:avoid}@page{size:A4;margin:14mm}}
        """;
}
