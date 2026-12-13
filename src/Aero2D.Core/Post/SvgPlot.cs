using System.Globalization;
using System.Text;

namespace Aero2D.Core.Post;

/// <summary>Кривая графика SVG: линия, маркеры или то и другое; пунктир.</summary>
public sealed record SvgSeries(PlotLine Line, bool Lines = true, bool Markers = false, bool Dashed = false, string? Color = null);

/// <summary>
/// Простой график XY в SVG для отчётов (без окна): оси с «круглыми» делениями, сетка, легенда,
/// логарифмическая ось Y (невязки) и обращённая ось Y (Cp).
/// </summary>
public sealed class SvgPlot
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;
    public static readonly string[] Palette = { "#1f5fb4", "#d0322e", "#2e9a48", "#e5820e", "#7b3fb0", "#0f9aa8", "#8a5a2b", "#5a6270" };

    private static int _clipId;
    public string Title { get; set; } = "";
    public string XLabel { get; set; } = "";
    public string YLabel { get; set; } = "";
    public bool LogY { get; set; }
    public bool InvertY { get; set; }
    public int Width { get; set; } = 640;
    public int Height { get; set; } = 380;
    public List<SvgSeries> Series { get; } = new();

    public SvgPlot Add(PlotLine line, bool lines = true, bool markers = false, bool dashed = false, string? color = null)
    {
        Series.Add(new SvgSeries(line, lines, markers, dashed, color));
        return this;
    }

    /// <summary>«Круглые» деления оси: шаг 1, 2 или 5·10ⁿ, около <paramref name="n"/> штук.</summary>
    public static double[] NiceTicks(double lo, double hi, int n = 6)
    {
        if (!(hi > lo)) { double d = Math.Abs(lo) > 0 ? Math.Abs(lo) * 0.1 : 1; lo -= d; hi += d; }
        double raw = (hi - lo) / Math.Max(1, n);
        double mag = Math.Pow(10, Math.Floor(Math.Log10(raw)));
        double step = new[] { 1.0, 2, 5, 10 }.Select(k => k * mag).First(s => s >= raw * 0.999);
        var t = new List<double>();
        // деления охватывают данные: от ближайшего снизу до ближайшего сверху
        long k0 = (long)Math.Floor(lo / step + 1e-9), k1 = (long)Math.Ceiling(hi / step - 1e-9);
        for (long k = k0; k <= k1 && t.Count < 100; k++)
            t.Add(double.Parse((k * step).ToString("G12", Ci), Ci)); // без хвостов вида 0.6000000000000001
        return t.ToArray();
    }

    public string Render()
    {
        var pts = Series.SelectMany(s => s.Line.Points).Where(p => double.IsFinite(p.X) && double.IsFinite(p.Y) && (!LogY || p.Y > 0)).ToList();
        var sb = new StringBuilder();
        sb.Append(Ci, $"<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {Width} {Height}\" width=\"{Width}\" height=\"{Height}\" font-family=\"Segoe UI, Arial, sans-serif\" font-size=\"12\">");
        sb.Append(Ci, $"<rect width=\"{Width}\" height=\"{Height}\" fill=\"#fff\"/>");
        if (Title.Length > 0) sb.Append(Ci, $"<text x=\"{Width / 2}\" y=\"18\" text-anchor=\"middle\" font-size=\"14\" font-weight=\"600\">{E(Title)}</text>");
        if (pts.Count == 0)
        {
            sb.Append(Ci, $"<text x=\"{Width / 2}\" y=\"{Height / 2}\" text-anchor=\"middle\" fill=\"#888\">нет данных</text></svg>");
            return sb.ToString();
        }
        double x0 = pts.Min(p => p.X), x1 = pts.Max(p => p.X);
        double Ty(double y) => LogY ? Math.Log10(y) : y;
        double y0 = pts.Min(p => Ty(p.Y)), y1 = pts.Max(p => Ty(p.Y));
        double[] xt = NiceTicks(x0, x1), yt;
        if (LogY)
        {
            int a = (int)Math.Floor(y0), b = (int)Math.Ceiling(y1);
            if (a == b) b = a + 1;
            int stepDec = Math.Max(1, (b - a) / 8);
            yt = Enumerable.Range(0, (b - a) / stepDec + 1).Select(i => (double)(a + i * stepDec)).ToArray();
        }
        else yt = NiceTicks(y0, y1);
        x0 = Math.Min(x0, xt[0]); x1 = Math.Max(x1, xt[^1]); y0 = Math.Min(y0, yt[0]); y1 = Math.Max(y1, yt[^1]);
        if (!(x1 > x0)) x1 = x0 + 1;
        if (!(y1 > y0)) y1 = y0 + 1;
        const double L = 64, R = 16, T = 30, B = 46;
        double pw = Width - L - R, ph = Height - T - B;
        bool legend = Series.Count > 1 || Series.Any(s => s.Line.Name.Length > 0);
        double X(double x) => L + (x - x0) / (x1 - x0) * pw;
        double Y(double y) { double f = (Ty(y) - y0) / (y1 - y0); return InvertY ? T + f * ph : T + (1 - f) * ph; }
        double Yt(double t) { double f = (t - y0) / (y1 - y0); return InvertY ? T + f * ph : T + (1 - f) * ph; }

        sb.Append(Ci, $"<g stroke=\"#e3e7ec\" stroke-width=\"1\">");
        foreach (var t in xt) sb.Append(Ci, $"<line x1=\"{X(t):F1}\" y1=\"{T}\" x2=\"{X(t):F1}\" y2=\"{T + ph}\"/>");
        foreach (var t in yt) sb.Append(Ci, $"<line x1=\"{L}\" y1=\"{Yt(t):F1}\" x2=\"{L + pw}\" y2=\"{Yt(t):F1}\"/>");
        sb.Append("</g>");
        sb.Append(Ci, $"<rect x=\"{L}\" y=\"{T}\" width=\"{pw}\" height=\"{ph}\" fill=\"none\" stroke=\"#5a6270\"/>");
        foreach (var t in xt) sb.Append(Ci, $"<text x=\"{X(t):F1}\" y=\"{T + ph + 16}\" text-anchor=\"middle\" fill=\"#374250\">{Fmt(t)}</text>");
        foreach (var t in yt)
            sb.Append(Ci, $"<text x=\"{L - 6}\" y=\"{Yt(t) + 4:F1}\" text-anchor=\"end\" fill=\"#374250\">{(LogY ? "1e" + t.ToString("F0", Ci) : Fmt(t))}</text>");
        if (XLabel.Length > 0) sb.Append(Ci, $"<text x=\"{L + pw / 2}\" y=\"{Height - 8}\" text-anchor=\"middle\">{E(XLabel)}</text>");
        if (YLabel.Length > 0) sb.Append(Ci, $"<text transform=\"translate(14 {T + ph / 2}) rotate(-90)\" text-anchor=\"middle\">{E(YLabel)}</text>");

        string cid = "a2dclip" + Interlocked.Increment(ref _clipId).ToString(Ci); // id уникален в документе с несколькими графиками
        sb.Append(Ci, $"<clipPath id=\"{cid}\"><rect x=\"{L}\" y=\"{T}\" width=\"{pw}\" height=\"{ph}\"/></clipPath><g clip-path=\"url(#{cid})\">");
        for (int i = 0; i < Series.Count; i++)
        {
            var s = Series[i];
            string col = s.Color ?? Palette[i % Palette.Length];
            var p = s.Line.Points.Where(q => double.IsFinite(q.X) && double.IsFinite(q.Y) && (!LogY || q.Y > 0)).ToList();
            if (p.Count == 0) continue;
            if (s.Lines && p.Count > 1)
            {
                sb.Append(Ci, $"<polyline fill=\"none\" stroke=\"{col}\" stroke-width=\"1.8\"{(s.Dashed ? " stroke-dasharray=\"6 4\"" : "")} points=\"");
                foreach (var q in p) sb.Append(Ci, $"{X(q.X):F1},{Y(q.Y):F1} ");
                sb.Append("\"/>");
            }
            if (s.Markers || p.Count == 1)
                foreach (var q in p) sb.Append(Ci, $"<circle cx=\"{X(q.X):F1}\" cy=\"{Y(q.Y):F1}\" r=\"3\" fill=\"{(s.Lines ? col : "#fff")}\" stroke=\"{col}\" stroke-width=\"1.4\"/>");
        }
        sb.Append("</g>");
        if (legend)
        {
            double ly = T + 8;
            foreach (var (s, i) in Series.Select((s, i) => (s, i)))
            {
                if (s.Line.Name.Length == 0) continue;
                string col = s.Color ?? Palette[i % Palette.Length];
                double lx = L + pw - 150;
                sb.Append(Ci, $"<line x1=\"{lx:F1}\" y1=\"{ly:F1}\" x2=\"{lx + 20:F1}\" y2=\"{ly:F1}\" stroke=\"{col}\" stroke-width=\"2\"{(s.Dashed ? " stroke-dasharray=\"4 3\"" : "")}{(s.Lines ? "" : " stroke-opacity=\"0\"")}/>");
                if (s.Markers || !s.Lines) sb.Append(Ci, $"<circle cx=\"{lx + 10:F1}\" cy=\"{ly:F1}\" r=\"3\" fill=\"{(s.Lines ? col : "#fff")}\" stroke=\"{col}\"/>");
                sb.Append(Ci, $"<text x=\"{lx + 26:F1}\" y=\"{ly + 4:F1}\">{E(s.Line.Name)}</text>");
                ly += 16;
            }
        }
        sb.Append("</svg>");
        return sb.ToString();
    }

    private static string Fmt(double v) => Math.Abs(v) >= 1e5 || (v != 0 && Math.Abs(v) < 1e-3) ? v.ToString("0.##E+0", Ci) : v.ToString("G6", Ci);
    private static string E(string? s) => (s ?? "").Replace("&", "&amp;").Replace("<", "&lt;").Replace(">", "&gt;").Replace("\"", "&quot;");
}
