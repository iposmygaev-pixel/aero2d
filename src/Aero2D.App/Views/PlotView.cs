using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;

namespace Aero2D.App.Views;

public sealed class PlotSeries
{
    public string Name { get; set; } = "";
    public Color Color { get; set; } = Colors.Blue;
    public List<Point> Points { get; } = new();
    public bool Markers { get; set; }
    public bool Line { get; set; } = true;
    /// <summary>Пунктирная линия (второй расчёт при сравнении).</summary>
    public bool Dashed { get; set; }
}

/// <summary>XY-график: невязки (логарифмическая ось), распределения по стенке, история сил.</summary>
public sealed class PlotView : Control
{
    public List<PlotSeries> Series { get; } = new();
    public string Title { get; set; } = "";
    public string XLabel { get; set; } = "";
    public string YLabel { get; set; } = "";
    public bool LogY { get; set; }
    public bool InvertY { get; set; }

    public static readonly Color[] Palette =
    {
        Color.FromRgb(0xD0, 0x20, 0x20), Color.FromRgb(0x10, 0x40, 0xD0), Color.FromRgb(0x10, 0x90, 0x30),
        Color.FromRgb(0xB0, 0x40, 0xC0), Color.FromRgb(0xE0, 0x80, 0x00), Color.FromRgb(0x00, 0x90, 0x90),
        Color.FromRgb(0x50, 0x50, 0x50),
    };

    public void Refresh() => InvalidateVisual();

    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    /// <summary>Очень тёмные кривые (экспериментальные точки, серые линии) на тёмном фоне рисуются светлыми.</summary>
    private static Color Visible(Color c) =>
        ViewPalette.Dark && Math.Max(c.R, Math.Max(c.G, c.B)) < 0x60 ? Color.FromRgb((byte)(255 - c.R / 2), (byte)(255 - c.G / 2), (byte)(255 - c.B / 2)) : c;

    private static FormattedText T(string s, double size, IBrush? b = null, bool bold = false) =>
        new(Aero2D.App.Services.Loc.T(s), Ci, FlowDirection.LeftToRight, new Typeface(FontFamily.Default, FontStyle.Normal, bold ? FontWeight.SemiBold : FontWeight.Normal), size, b ?? ViewPalette.Ink);

    public override void Render(DrawingContext ctx)
    {
        var B = Bounds;
        ctx.FillRectangle(ViewPalette.Paper, new Rect(B.Size));
        double l = 70, r = 16, t = 30, bo = 42;
        var area = new Rect(l, t, Math.Max(10, B.Width - l - r), Math.Max(10, B.Height - t - bo));
        if (!string.IsNullOrEmpty(Title)) ctx.DrawText(T(Title, 13, null, true), new Point(l, 7));

        var pts = Series.SelectMany(s => s.Points).Where(p => double.IsFinite(p.X) && double.IsFinite(p.Y) && (!LogY || p.Y > 0)).ToList();
        ctx.DrawRectangle(new Pen(ViewPalette.Frame, 1), area);
        if (pts.Count == 0)
        {
            var ft = T("Нет данных", 12, ViewPalette.Frame);
            ctx.DrawText(ft, new Point(area.Center.X - ft.Width / 2, area.Center.Y - ft.Height / 2));
            return;
        }
        double x0 = pts.Min(p => p.X), x1 = pts.Max(p => p.X);
        double y0, y1;
        if (LogY)
        {
            y0 = Math.Floor(Math.Log10(pts.Min(p => p.Y))); y1 = Math.Ceiling(Math.Log10(pts.Max(p => p.Y)));
            if (y1 <= y0) y1 = y0 + 1;
        }
        else
        {
            y0 = pts.Min(p => p.Y); y1 = pts.Max(p => p.Y);
            if (y1 - y0 < 1e-12 * Math.Max(1, Math.Abs(y1))) { y0 -= 0.5; y1 += 0.5; }
            var (a, b2, _) = Nice(y0, y1); y0 = a; y1 = b2;
        }
        if (x1 <= x0) x1 = x0 + 1;
        var (nx0, nx1, xs) = Nice(x0, x1);
        x0 = nx0; x1 = nx1;

        double X(double x) => area.Left + (x - x0) / (x1 - x0) * area.Width;
        double Y(double y)
        {
            double v = LogY ? Math.Log10(Math.Max(y, 1e-300)) : y;
            double f = (v - y0) / (y1 - y0);
            if (InvertY) f = 1 - f;
            return area.Bottom - f * area.Height;
        }

        var grid = new Pen(ViewPalette.Grid, 1);
        // ось X
        for (double x = x0; x <= x1 + 1e-9 * xs; x += xs)
        {
            double px = X(x);
            ctx.DrawLine(grid, new Point(px, area.Top), new Point(px, area.Bottom));
            var ft = T(Fmt(x), 10.5);
            ctx.DrawText(ft, new Point(px - ft.Width / 2, area.Bottom + 3));
        }
        // ось Y
        if (LogY)
        {
            for (double e = y0; e <= y1 + 1e-9; e += 1)
            {
                double py = Y(Math.Pow(10, e));
                ctx.DrawLine(grid, new Point(area.Left, py), new Point(area.Right, py));
                var ft = T("1e" + e.ToString("0", Ci), 10.5);
                ctx.DrawText(ft, new Point(area.Left - ft.Width - 4, py - ft.Height / 2));
            }
        }
        else
        {
            var (_, _, ys) = Nice(y0, y1);
            for (double y = y0; y <= y1 + 1e-9 * ys; y += ys)
            {
                double py = Y(y);
                ctx.DrawLine(grid, new Point(area.Left, py), new Point(area.Right, py));
                var ft = T(Fmt(y), 10.5);
                ctx.DrawText(ft, new Point(area.Left - ft.Width - 4, py - ft.Height / 2));
            }
        }
        ctx.DrawRectangle(new Pen(ViewPalette.Frame, 1), area);
        if (!string.IsNullOrEmpty(XLabel))
        {
            var ft = T(XLabel, 11);
            ctx.DrawText(ft, new Point(area.Center.X - ft.Width / 2, area.Bottom + 20));
        }
        if (!string.IsNullOrEmpty(YLabel))
        {
            var ft = T(YLabel, 11);
            using (ctx.PushTransform(Matrix.CreateTranslation(-ft.Width / 2, -ft.Height / 2) * Matrix.CreateRotation(-Math.PI / 2) * Matrix.CreateTranslation(14, area.Center.Y)))
                ctx.DrawText(ft, new Point(0, 0));
        }

        using (ctx.PushClip(area))
        {
            foreach (var s in Series)
            {
                var pen = new Pen(new SolidColorBrush(Visible(s.Color)), s.Dashed ? 1.6 : 1.3) { DashStyle = s.Dashed ? new DashStyle(new[] { 5.0, 3.0 }, 0) : null };
                var valid = s.Points.Where(p => double.IsFinite(p.X) && double.IsFinite(p.Y) && (!LogY || p.Y > 0)).ToList();
                if (s.Line && valid.Count > 1)
                {
                    var g = new StreamGeometry();
                    using (var gc = g.Open())
                    {
                        gc.BeginFigure(new Point(X(valid[0].X), Y(valid[0].Y)), false);
                        for (int i = 1; i < valid.Count; i++) gc.LineTo(new Point(X(valid[i].X), Y(valid[i].Y)));
                        gc.EndFigure(false);
                    }
                    ctx.DrawGeometry(null, pen, g);
                }
                if (s.Markers)
                    foreach (var p in valid)
                        ctx.DrawEllipse(null, pen, new Point(X(p.X), Y(p.Y)), 2.2, 2.2);
            }
        }
        // легенда
        double ly = area.Top + 6;
        double lw = Series.Count == 0 ? 0 : Series.Max(s => T(s.Name, 11).Width) + 34;
        if (Series.Count > 0)
        {
            ctx.FillRectangle(ViewPalette.Paper, new Rect(area.Right - lw - 6, ly - 2, lw, Series.Count * 16 + 4));
            foreach (var s in Series)
            {
                var pen = new Pen(new SolidColorBrush(Visible(s.Color)), 2) { DashStyle = s.Dashed ? new DashStyle(new[] { 3.0, 2.0 }, 0) : null };
                double lx = area.Right - lw;
                if (s.Line) ctx.DrawLine(pen, new Point(lx, ly + 7), new Point(lx + 20, ly + 7));
                if (s.Markers) ctx.DrawEllipse(null, pen, new Point(lx + 10, ly + 7), 2.5, 2.5);
                // текст легенды — геометрией: DrawText здесь пропадает при отрисовке в RenderTargetBitmap (экспорт PNG)
                var ft = T(s.Name, 11);
                var geo = ft.BuildGeometry(new Point(lx + 26, ly));
                if (geo != null) ctx.DrawGeometry(ViewPalette.Ink, null, geo); else ctx.DrawText(ft, new Point(lx + 26, ly));
                ly += 16;
            }
        }
    }

    private static string Fmt(double v)
    {
        double a = Math.Abs(v);
        if (a < 1e-12) return "0";
        if (a < 1e-3 || a >= 1e6) return v.ToString("0.##e+0", Ci);
        return v.ToString("G6", Ci);
    }

    /// <summary>«Красивые» границы и шаг сетки.</summary>
    private static (double Lo, double Hi, double Step) Nice(double lo, double hi)
    {
        double range = hi - lo;
        double raw = range / 6;
        double p = Math.Pow(10, Math.Floor(Math.Log10(raw)));
        double f = raw / p;
        double step = (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * p;
        return (Math.Floor(lo / step) * step, Math.Ceiling(hi / step) * step, step);
    }
}
