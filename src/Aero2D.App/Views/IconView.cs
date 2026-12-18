using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;

namespace Aero2D.App.Views;

/// <summary>
/// Векторные иконки ленты. Рисуются в сетке 32×32 и масштабируются (32 — крупные кнопки, 16 — мелкие).
/// Новая иконка — ветка в <see cref="Draw"/>.
/// </summary>
public sealed class IconView : Control
{
    public static readonly StyledProperty<string> KindProperty = AvaloniaProperty.Register<IconView, string>(nameof(Kind), "");
    public string Kind { get => GetValue(KindProperty); set => SetValue(KindProperty, value); }

    static IconView() => AffectsRender<IconView>(KindProperty, IsEnabledProperty);

    public IconView() { }
    public IconView(string kind, double size) { Kind = kind; Width = Height = size; }

    // палитра
    private static Color Blue => ViewPalette.Dark ? Color.FromRgb(0x5A, 0x9B, 0xE6) : Color.FromRgb(0x23, 0x63, 0xB4);
    private static readonly Color LightBlue = Color.FromRgb(0xCF, 0xE0, 0xF5);
    private static Color Dark => ViewPalette.Dark ? Color.FromRgb(0xC8, 0xD0, 0xDA) : Color.FromRgb(0x37, 0x42, 0x50);
    private static readonly Color Gray = Color.FromRgb(0x8A, 0x94, 0xA2);
    private static readonly Color Body = Color.FromRgb(0xB8, 0xC4, 0xD4);
    private static readonly Color Green = Color.FromRgb(0x2E, 0x9A, 0x48);
    private static readonly Color Orange = Color.FromRgb(0xE5, 0x82, 0x0E);
    private static readonly Color Red = Color.FromRgb(0xD0, 0x32, 0x2E);
    private static readonly Color Yellow = Color.FromRgb(0xF2, 0xB8, 0x3C);
    private static readonly Color Paper = Colors.White;

    private DrawingContext _c = null!;
    private double _k;
    private bool _off;

    public override void Render(DrawingContext ctx)
    {
        double s = Math.Min(Bounds.Width, Bounds.Height);
        if (s <= 0 || string.IsNullOrEmpty(Kind)) return;
        _c = ctx; _k = s / 32.0; _off = !IsEffectivelyEnabled;
        using (ctx.PushOpacity(_off ? 0.4 : 1))
            Draw(Kind);
    }

    // ---------- примитивы (координаты 0..32) ----------
    private Point P(double x, double y) => new(x * _k, y * _k);
    private IBrush B(Color c) => new SolidColorBrush(c);
    private Pen Pn(Color c, double w = 1.6) => new(B(c), w * _k) { LineCap = PenLineCap.Round, LineJoin = PenLineJoin.Round };
    private void Line(Color c, double w, params double[] xy)
    {
        var g = new StreamGeometry();
        using (var gc = g.Open())
        {
            gc.BeginFigure(P(xy[0], xy[1]), false);
            for (int i = 2; i + 1 < xy.Length; i += 2) gc.LineTo(P(xy[i], xy[i + 1]));
            gc.EndFigure(false);
        }
        _c.DrawGeometry(null, Pn(c, w), g);
    }
    private void Poly(Color? fill, Color? stroke, double w, params double[] xy)
    {
        var g = new StreamGeometry();
        using (var gc = g.Open())
        {
            gc.BeginFigure(P(xy[0], xy[1]), fill != null);
            for (int i = 2; i + 1 < xy.Length; i += 2) gc.LineTo(P(xy[i], xy[i + 1]));
            gc.EndFigure(true);
        }
        _c.DrawGeometry(fill is { } f ? B(f) : null, stroke is { } s ? Pn(s, w) : null, g);
    }
    private void Rect(Color? fill, Color? stroke, double x, double y, double w, double h, double r = 0, double sw = 1.4) =>
        _c.DrawRectangle(fill is { } f ? B(f) : null, stroke is { } s ? Pn(s, sw) : null, new Rect(P(x, y), P(x + w, y + h)), r * _k, r * _k);
    private void Circle(Color? fill, Color? stroke, double x, double y, double r, double sw = 1.4) =>
        _c.DrawEllipse(fill is { } f ? B(f) : null, stroke is { } s ? Pn(s, sw) : null, P(x, y), r * _k, r * _k);
    private void Ellipse(Color? fill, Color? stroke, double x, double y, double rx, double ry, double sw = 1.2) =>
        _c.DrawEllipse(fill is { } f ? B(f) : null, stroke is { } s ? Pn(s, sw) : null, P(x, y), rx * _k, ry * _k);
    private void Curve(Color c, double w, double x0, double y0, double x1, double y1, double x2, double y2, double x3, double y3)
    {
        var g = new StreamGeometry();
        using (var gc = g.Open())
        {
            gc.BeginFigure(P(x0, y0), false);
            gc.CubicBezierTo(P(x1, y1), P(x2, y2), P(x3, y3));
            gc.EndFigure(false);
        }
        _c.DrawGeometry(null, Pn(c, w), g);
    }
    private void Text(string t, double x, double y, double size, Color c, bool bold = true)
    {
        var ft = new FormattedText(t, CultureInfo.InvariantCulture, FlowDirection.LeftToRight,
            new Typeface(FontFamily.Default, FontStyle.Normal, bold ? FontWeight.Bold : FontWeight.Normal), size * _k, B(c));
        _c.DrawText(ft, new Point(x * _k - ft.Width / 2, y * _k - ft.Height / 2));
    }
    private void Arrow(Color c, double w, double x0, double y0, double x1, double y1, double head = 3.5)
    {
        Line(c, w, x0, y0, x1, y1);
        double dx = x1 - x0, dy = y1 - y0, l = Math.Sqrt(dx * dx + dy * dy);
        if (l < 1e-9) return;
        dx /= l; dy /= l;
        Poly(c, c, w * 0.6, x1 + dx * 0.8, y1 + dy * 0.8, x1 - dx * head - dy * head * 0.6, y1 - dy * head + dx * head * 0.6,
            x1 - dx * head + dy * head * 0.6, y1 - dy * head - dx * head * 0.6);
    }

    /// <summary>Симметричный профиль NACA 00tt: передняя кромка (x, y), хорда c, угол a (рад, положительный — нос вверх).</summary>
    private void Airfoil(double x, double y, double c, double t, double a, Color fill, Color stroke, double sw = 1.2)
    {
        const int n = 14;
        var pts = new List<Point>();
        double ca = Math.Cos(a), sa = Math.Sin(a);
        Point Pt(double u, double v) => P(x + (u * ca + v * sa) * c, y + (-u * sa + v * ca) * c);
        for (int i = n; i >= 0; i--) { double u = 0.5 * (1 - Math.Cos(Math.PI * i / n)); pts.Add(Pt(u, -Yt(u, t))); }
        for (int i = 1; i <= n; i++) { double u = 0.5 * (1 - Math.Cos(Math.PI * i / n)); pts.Add(Pt(u, Yt(u, t))); }
        var g = new StreamGeometry();
        using (var gc = g.Open())
        {
            gc.BeginFigure(pts[0], true);
            for (int i = 1; i < pts.Count; i++) gc.LineTo(pts[i]);
            gc.EndFigure(true);
        }
        _c.DrawGeometry(B(fill), Pn(stroke, sw), g);
    }
    private static double Yt(double u, double t) =>
        5 * t * (0.2969 * Math.Sqrt(u) - 0.126 * u - 0.3516 * u * u + 0.2843 * u * u * u - 0.1036 * u * u * u * u);

    private void Page(double x = 6, double y = 3, double w = 19, double h = 25)
    {
        Poly(Paper, Gray, 1.3, x, y, x + w - 6, y, x + w, y + 6, x + w, y + h, x, y + h);
        Poly(Color.FromRgb(0xE3, 0xE8, 0xEF), Gray, 1.1, x + w - 6, y, x + w - 6, y + 6, x + w, y + 6);
    }
    private void Plus(Color c, double x, double y, double r = 4.5)
    {
        Circle(c, null, x, y, r + 0.6);
        Line(Paper, 1.8, x - r * 0.55, y, x + r * 0.55, y);
        Line(Paper, 1.8, x, y - r * 0.55, x, y + r * 0.55);
    }
    private void Grid(Color c, double x, double y, double w, double h, int nx, int ny, double sw = 1)
    {
        for (int i = 0; i <= nx; i++) Line(c, sw, x + w * i / nx, y, x + w * i / nx, y + h);
        for (int j = 0; j <= ny; j++) Line(c, sw, x, y + h * j / ny, x + w, y + h * j / ny);
    }
    private void Axes(double x0 = 5, double y0 = 27, double x1 = 28, double y1 = 4)
    {
        Line(Dark, 1.3, x0, y1, x0, y0, x1, y0);
    }
    private void Check(Color c, double x, double y)
    {
        Circle(c, null, x, y, 5.5);
        Line(Paper, 2, x - 2.8, y, x - 0.6, y + 2.4, x + 3, y - 2.2);
    }
    private void Gear(Color c, double x, double y, double r)
    {
        for (int i = 0; i < 8; i++)
        {
            double a = i * Math.PI / 4;
            Line(c, r * 0.45, x + Math.Cos(a) * r * 0.6, y + Math.Sin(a) * r * 0.6, x + Math.Cos(a) * r * 1.15, y + Math.Sin(a) * r * 1.15);
        }
        Circle(c, null, x, y, r * 0.85);
        Circle(Paper, null, x, y, r * 0.38);
    }
    private void Floppy(Color c)
    {
        Poly(c, null, 0, 4, 4, 24, 4, 28, 8, 28, 28, 4, 28);
        Rect(Paper, null, 9, 4, 13, 8);
        Rect(c, null, 17, 5.5, 3, 5);
        Rect(Paper, null, 8, 17, 16, 11, 1);
        Line(Gray, 1, 11, 21, 21, 21); Line(Gray, 1, 11, 24.5, 21, 24.5);
    }

    // ---------- иконки ----------
    private void Draw(string kind)
    {
        switch (kind)
        {
            // файл
            case "new": Page(); Plus(Green, 23, 24); break;
            case "template":
                Page(); Airfoil(9, 13, 13, 0.14, 0.1, Body, Blue, 1);
                Line(Gray, 1, 9, 19, 21, 19); Line(Gray, 1, 9, 22, 18, 22);
                Rect(Orange, null, 18, 21, 9, 7, 1); Line(Paper, 1.4, 20, 23.5, 25, 23.5); Line(Paper, 1.4, 20, 26, 25, 26);
                break;
            case "example":
                Page(); Airfoil(9, 13, 13, 0.14, 0.1, Body, Blue, 1);
                Airfoil(16, 18, 7, 0.12, 0.1, Body, Blue, 1);
                Check(Green, 23, 24);
                break;
            case "open":
                Poly(Color.FromRgb(0xD9, 0x9A, 0x22), null, 0, 3, 8, 12, 8, 14, 11, 27, 11, 27, 26, 3, 26);
                Poly(Yellow, null, 0, 3, 26, 7, 14, 30, 14, 26, 26);
                break;
            case "save": Floppy(Blue); break;
            case "saveas":
                Floppy(Blue);
                Poly(Orange, Dark, 0.8, 19, 30, 20, 25, 28, 17, 31, 20, 23, 28);
                break;
            case "import":
                Page(10, 3, 18, 25);
                Arrow(Green, 2.6, 2, 18, 17, 18, 4.5);
                break;
            case "export":
                Page(3, 3, 18, 25);
                Arrow(Blue, 2.6, 14, 18, 30, 18, 4.5);
                break;
            case "vtk":
                Page(); Text("VTK", 15.5, 19, 7.5, Blue); break;
            case "csv":
                Rect(Paper, Green, 4, 5, 24, 22, 1.5, 1.4);
                Rect(Green, null, 4, 5, 24, 6, 1.5);
                Grid(Green, 4, 11, 24, 16, 3, 3, 0.9);
                break;
            case "image":
                Rect(Paper, Dark, 3, 6, 26, 20, 1.5, 1.4);
                Circle(Yellow, null, 21, 12, 2.6);
                Poly(Green, null, 0, 4, 25, 12, 14, 18, 21, 22, 17, 28, 25);
                break;
            case "undo":
                Curve(Blue, 2.8, 26, 24, 27, 12, 18, 9, 9, 11);
                Poly(Blue, Blue, 0.6, 3, 11, 11, 5, 11, 17);
                break;
            case "redo":
                Curve(Blue, 2.8, 6, 24, 5, 12, 14, 9, 23, 11);
                Poly(Blue, Blue, 0.6, 29, 11, 21, 5, 21, 17);
                break;
            case "info": Circle(Blue, null, 16, 16, 12); Text("i", 16, 16.5, 17, Paper); break;
            case "help": Circle(Blue, null, 16, 16, 12); Text("?", 16, 16.5, 17, Paper); break;
            case "keyboard":
                Rect(LightBlue, Dark, 2, 8, 28, 17, 2, 1.4);
                for (int r = 0; r < 2; r++)
                    for (int c = 0; c < 5; c++) Rect(Paper, Dark, 5 + c * 4.6, 11 + r * 4.6, 3.2, 3.2, 0.5, 0.8);
                Rect(Paper, Dark, 9, 20.5, 14, 2.8, 0.5, 0.8);
                break;
            case "exit":
                Rect(LightBlue, Dark, 5, 4, 14, 24, 1, 1.4);
                Arrow(Red, 2.4, 13, 16, 29, 16, 4);
                break;
            case "manual":
                Rect(LightBlue, Dark, 5, 3, 20, 26, 1.5, 1.4);
                Line(Dark, 1.4, 9, 3, 9, 29);
                Rect(Paper, Dark, 22, 5, 5, 22, 1, 1.2);
                Text("?", 17, 16.5, 15, Blue);
                break;
            case "console":
                Rect(Color.FromRgb(0x37, 0x42, 0x50), null, 3, 5, 26, 22, 2);
                Line(Paper, 1.8, 8, 12, 12, 16, 8, 20); Line(Paper, 1.8, 14, 21, 21, 21);
                break;

            // геометрия
            case "airfoil": Airfoil(2, 18, 28, 0.2, 0.14, Body, Dark, 1.4); break;
            case "cascade":
                // три лопатки решётки (ряд вдоль вертикали, угол установки) и стрелка потока
                Airfoil(9, 23, 16, 0.14, 0.55, Body, Dark, 1.1);
                Airfoil(9, 14.5, 16, 0.14, 0.55, Body, Dark, 1.1);
                Airfoil(9, 6, 16, 0.14, 0.55, Body, Dark, 1.1);
                Arrow(Blue, 1.4, 1, 24, 6, 20, 2.6);
                break;
            case "add-body":
                Airfoil(2, 14, 20, 0.15, 0.08, Body, Dark, 1.2);
                Airfoil(19, 20, 10, 0.12, -0.35, Body, Dark, 1.1);
                Plus(Green, 24, 7);
                break;
            case "show-geometry":
                Rect(Paper, Gray, 3, 5, 26, 22, 1, 1.2);
                Airfoil(5, 17, 22, 0.15, 0.1, Body, Dark, 1.2);
                break;

            // сетка
            case "ogrid":
                for (int i = 0; i < 12; i++)
                {
                    double a = i * Math.PI / 6;
                    Line(Gray, 0.9, 16 + Math.Cos(a) * 6, 16 + Math.Sin(a) * 3.5, 16 + Math.Cos(a) * 14, 16 + Math.Sin(a) * 12);
                }
                Ellipse(null, Blue, 16, 16, 9, 6.5, 1); Ellipse(null, Blue, 16, 16, 14, 12, 1.1);
                Airfoil(9, 16, 14, 0.14, 0, Body, Dark, 1.1);
                break;
            case "cgrid":
                Curve(Blue, 1.1, 30, 4, 4, 4, 4, 28, 30, 28);
                Curve(Blue, 1.1, 30, 9, 10, 9, 10, 23, 30, 23);
                Line(Gray, 0.9, 16, 4, 16, 9); Line(Gray, 0.9, 16, 23, 16, 28); Line(Gray, 0.9, 24, 4, 24, 9);
                Line(Gray, 0.9, 24, 23, 24, 28); Line(Gray, 0.9, 4.5, 16, 10, 16); Line(Gray, 0.9, 7, 8, 12, 12);
                Line(Gray, 0.9, 7, 24, 12, 20);
                Airfoil(11, 16, 12, 0.14, 0, Body, Dark, 1.1); Line(Gray, 0.9, 23, 16, 30, 16);
                break;
            case "trimesh":
                Poly(LightBlue, Blue, 1.1, 3, 27, 16, 4, 29, 27);
                Line(Blue, 1, 9.5, 15.5, 22.5, 15.5, 16, 27, 9.5, 15.5);
                break;
            case "hybrid":
                Poly(LightBlue, Blue, 1, 2, 29, 9, 17, 16, 29);
                Poly(LightBlue, Blue, 1, 16, 29, 23, 17, 30, 29);
                Poly(LightBlue, Blue, 1, 9, 17, 16, 29, 23, 17);
                Grid(Orange, 2, 4, 28, 8, 7, 2, 1);
                Line(Dark, 2, 2, 4, 30, 4);
                break;
            case "channel":
                Rect(Paper, Gray, 2, 8, 28, 16, 0, 1);
                Curve(Dark, 1.6, 2, 24, 12, 24, 13, 17, 16, 17); Curve(Dark, 1.6, 16, 17, 19, 17, 20, 24, 30, 24);
                Line(Dark, 1.6, 2, 8, 30, 8);
                Arrow(Blue, 1.4, 4, 14, 10, 14, 2.5);
                break;
            case "mesh-params":
                Grid(Gray, 3, 3, 18, 18, 4, 4, 1);
                Gear(Dark, 23, 23, 6);
                break;
            case "mesh-build":
                Grid(Blue, 3, 3, 20, 20, 4, 4, 1.1);
                Circle(Green, null, 24, 24, 6.5);
                Poly(Paper, null, 0, 22, 20.5, 28, 24, 22, 27.5);
                break;
            case "mesh-check": Grid(Gray, 3, 3, 20, 20, 4, 4, 1); Check(Green, 24, 24); break;
            case "mesh-import":
                Grid(Blue, 12, 3, 18, 18, 3, 3, 1);
                Arrow(Green, 2.6, 2, 26, 17, 26, 4.5);
                break;
            case "mesh-export":
                Grid(Blue, 3, 3, 18, 18, 3, 3, 1);
                Arrow(Blue, 2.6, 14, 26, 30, 26, 4.5);
                break;
            case "adapt":
                Grid(Gray, 3, 3, 26, 26, 2, 2, 1);
                Grid(Orange, 3, 3, 13, 13, 2, 2, 1);
                Grid(Red, 3, 3, 6.5, 6.5, 2, 2, 0.8);
                break;
            case "adapt-run":
                Grid(Gray, 3, 3, 20, 20, 2, 2, 1);
                Grid(Orange, 3, 3, 10, 10, 2, 2, 1);
                Circle(Green, null, 24, 24, 6.5);
                Poly(Paper, null, 0, 22, 20.5, 28, 24, 22, 27.5);
                break;
            case "adapt-undo":
                Grid(Gray, 3, 3, 26, 26, 2, 2, 1);
                Grid(Orange, 3, 3, 13, 13, 2, 2, 0.8);
                Curve(Blue, 2.6, 28, 26, 29, 16, 22, 13, 15, 15);
                Poly(Blue, Blue, 0.6, 10, 15, 16, 10, 16, 20);
                break;
            case "mesh-quality":
                Grid(Gray, 3, 3, 24, 24, 4, 4, 1);
                Rect(Red, null, 15.2, 9.2, 5.6, 5.6); Rect(Orange, null, 9.2, 15.2, 5.6, 5.6);
                break;
            case "zones":
                Line(Blue, 2.4, 4, 26, 4, 6); Line(Red, 2.4, 4, 6, 28, 6); Line(Green, 2.4, 28, 6, 28, 26); Line(Orange, 2.4, 28, 26, 4, 26);
                Airfoil(9, 16, 14, 0.15, 0, Body, Dark, 1.6);
                break;
            case "show-mesh":
                Grid(Dark, 3, 5, 26, 22, 5, 4, 0.9);
                break;
            case "zone-colors":
                Line(Blue, 2.6, 5, 27, 5, 5); Line(Red, 2.6, 5, 5, 27, 5); Line(Green, 2.6, 27, 5, 27, 27); Line(Orange, 2.6, 27, 27, 5, 27);
                break;

            // постановка
            case "general": Gear(Gray, 16, 16, 10); break;
            case "models":
                Curve(Blue, 1.8, 16, 16, 16, 12, 22, 12, 22, 16);
                Curve(Blue, 1.8, 22, 16, 22, 23, 10, 23, 10, 16);
                Curve(Blue, 1.8, 10, 16, 10, 7, 27, 7, 27, 16);
                Curve(Gray, 1.4, 2, 26, 9, 22, 16, 30, 30, 26);
                break;
            case "material":
                var g = new StreamGeometry();
                using (var gc = g.Open())
                {
                    gc.BeginFigure(P(16, 3), true);
                    gc.CubicBezierTo(P(10, 12), P(7, 16), P(7, 20));
                    gc.CubicBezierTo(P(7, 31), P(25, 31), P(25, 20));
                    gc.CubicBezierTo(P(25, 16), P(22, 12), P(16, 3));
                    gc.EndFigure(true);
                }
                _c.DrawGeometry(B(Blue), null, g);
                Curve(Paper, 1.6, 11, 20, 11, 24, 13, 26, 15, 26);
                break;
            case "bc":
                Rect(Paper, Gray, 7, 5, 22, 22, 0, 1);
                Line(Green, 2.6, 7, 5, 7, 27); Line(Red, 2.6, 29, 5, 29, 27);
                Arrow(Blue, 1.8, 1, 11, 10, 11, 3); Arrow(Blue, 1.8, 1, 21, 10, 21, 3);
                Airfoil(13, 17, 11, 0.15, 0, Body, Dark, 1);
                break;
            case "reference":
                Poly(Yellow, Dark, 1.1, 3, 22, 22, 3, 29, 10, 10, 29);
                for (int i = 0; i < 6; i++) { double t = 6 + i * 3; Line(Dark, 1, t, 22 - (t - 3) + 3, t + 2.5, 22 - (t - 3) + 5.5); }
                break;
            case "aeroelastic":
                // профиль на пружине изгиба (зигзаг сверху) и стрелка кручения
                Line(Gray, 1.1, 16, 2, 16, 4);
                Line(Dark, 1.2, 16, 4, 13, 6, 19, 8, 13, 10, 19, 12, 16, 14);
                Airfoil(4, 18, 24, 0.15, 0.12, Body, Dark, 1.2);
                Circle(Orange, null, 16, 17.5, 1.6);
                Curve(Orange, 1.6, 9, 27, 13, 30, 20, 30, 24, 26);
                Poly(Orange, null, 0, 22, 25, 26, 23.5, 25.5, 28);
                break;
            case "solid":
                // сечение трубы: стенка (штриховка), полость, тепловые стрелки наружу
                Circle(Gray, Dark, 16, 16, 9.5);
                for (int i = 0; i < 4; i++) { double a = i * Math.PI / 2 + Math.PI / 4; Line(Dark, 0.9, 16 + 5.2 * Math.Cos(a), 16 + 5.2 * Math.Sin(a), 16 + 9 * Math.Cos(a), 16 + 9 * Math.Sin(a)); }
                Circle(Paper, Dark, 16, 16, 5);
                Circle(Red, null, 16, 16, 2.2);
                Arrow(Orange, 1.6, 26, 16, 31, 16, 2.4); Arrow(Orange, 1.6, 16, 6, 16, 1, 2.4);
                break;
            case "motion":
                Airfoil(4, 19, 22, 0.15, 0.22, Body, Dark, 1.2);
                Curve(Orange, 1.8, 22, 4, 28, 7, 30, 13, 28, 19);
                Poly(Orange, null, 0, 24.5, 18, 28, 23, 31, 17.5);
                Line(Gray, 1.2, 8, 19, 8, 27);
                Poly(Gray, null, 0, 6, 26, 8, 30, 10, 26);
                break;

            // решение
            case "methods": Rect(LightBlue, Blue, 3, 5, 26, 22, 2, 1.2); Text("∇·F", 16, 16, 10, Blue); break;
            case "controls":
                Line(Gray, 1.6, 4, 8, 28, 8); Line(Gray, 1.6, 4, 16, 28, 16); Line(Gray, 1.6, 4, 24, 28, 24);
                Rect(Blue, null, 18, 5, 4, 6, 1); Rect(Blue, null, 8, 13, 4, 6, 1); Rect(Blue, null, 14, 21, 4, 6, 1);
                break;
            case "monitors":
                Rect(Paper, Gray, 3, 4, 26, 24, 1, 1.1);
                Line(Green, 1.8, 5, 24, 10, 14, 15, 18, 21, 9, 27, 10);
                Circle(Green, null, 10, 14, 1.6); Circle(Green, null, 21, 9, 1.6);
                break;
            case "unsteady":
                Circle(Paper, Gray, 13, 13, 10, 1.4);
                Line(Dark, 1.6, 13, 7, 13, 13, 17, 15);
                Curve(Blue, 1.8, 4, 27, 12, 19, 18, 31, 29, 21);
                break;
            case "init":
                Line(Dark, 1.8, 7, 29, 7, 3);
                Poly(Green, null, 0, 7, 4, 27, 8, 7, 16);
                break;
            case "run": Circle(Green, null, 16, 16, 13); Poly(Paper, null, 0, 12, 9, 24, 16, 12, 23); break;
            case "stop": Circle(Red, null, 16, 16, 13); Rect(Paper, null, 11, 11, 10, 10, 1); break;
            case "polar":
                Axes();
                Curve(Blue, 2, 9, 27, 7, 16, 10, 7, 27, 5);
                for (int i = 0; i < 5; i++) Circle(Blue, null, new[] { 9.0, 7.6, 8.6, 12.5, 20 }[i], new[] { 25.5, 19, 13, 8.5, 5.8 }[i], 1.5);
                break;
            case "series":
                Axes();
                Line(Blue, 1.8, 8, 25, 13, 19, 18, 15, 23, 13, 28, 12);
                Line(Orange, 1.8, 8, 27, 13, 24, 18, 20, 23, 15, 28, 8);
                foreach (var x in new[] { 8.0, 13, 18, 23, 28 }) Line(Gray, 0.8, x, 28, x, 30);
                break;
            case "sensitivity":
                Airfoil(3, 18, 26, 0.16, 0, Color.FromRgb(0xE7, 0xEC, 0xF2), Dark, 1.2);
                Arrow(Red, 1.4, 9, 14, 9, 5, 2.5); Arrow(Red, 1.4, 15, 14, 15, 7, 2.5);
                Arrow(Blue, 1.4, 21, 16, 21, 11, 2.5); Arrow(Blue, 1.4, 12, 22, 12, 28, 2.5);
                break;
            case "optimize":
                Airfoil(3, 18, 26, 0.12, 0, Paper, Gray, 1.0);
                Airfoil(3, 18, 26, 0.18, 0, Color.FromRgb(0xD8, 0xF0, 0xDD), Green, 1.4);
                Arrow(Orange, 1.6, 20, 9, 27, 3, 2.5);
                break;
            case "flap-optimize":
                Airfoil(2, 15, 20, 0.16, 0, Color.FromRgb(0xE7, 0xEC, 0xF2), Dark, 1.2);
                Line(Gray, 2.6, 22, 17, 29, 20);
                Line(Green, 3, 22, 18, 28, 25);
                Arrow(Orange, 1.6, 26, 6, 26, 13, 2.5);
                break;
            case "compare":
                Axes();
                Curve(Blue, 2, 6, 22, 11, 10, 18, 10, 28, 16);
                Line(Red, 1.6, 6, 24, 9, 17); Line(Red, 1.6, 11, 13, 15, 12); Line(Red, 1.6, 19, 13, 23, 15); Line(Red, 1.6, 25, 17, 28, 19);
                break;
            case "wizard":
                Line(Dark, 2.4, 5, 27, 20, 12);
                Poly(Orange, Dark, 0.8, 22, 4, 23.5, 8, 28, 8.5, 24.5, 11.5, 25.5, 16, 22, 13.5, 18, 16, 19, 11.5, 15.5, 8.5, 20, 8);
                Circle(Blue, null, 10, 8, 1.4); Circle(Blue, null, 27, 22, 1.4); Circle(Green, null, 16, 24, 1.2);
                break;
            case "queue":
                for (int i = 0; i < 3; i++)
                {
                    double y = 5 + 8 * i;
                    Rect(i == 0 ? Blue : Paper, Dark, 4, y, 24, 6, 1.2, 1.2);
                    if (i == 0) Line(Paper, 1.6, 7, y + 3, 9, y + 3);
                }
                Check(Green, 24, 25);
                break;
            case "settings":
                Circle(Gray, Dark, 16, 16, 9, 1.2);
                for (int i = 0; i < 8; i++)
                {
                    double a = i * Math.PI / 4;
                    Line(Dark, 3.2, 16 + 8.5 * Math.Cos(a), 16 + 8.5 * Math.Sin(a), 16 + 12 * Math.Cos(a), 16 + 12 * Math.Sin(a));
                }
                Circle(Paper, Dark, 16, 16, 3.5, 1.2);
                break;
            case "recent":
                Circle(Paper, Blue, 16, 16, 11, 2);
                Line(Dark, 2, 16, 16, 16, 9); Line(Dark, 2, 16, 16, 21, 19);
                break;
            case "experiment":
                Axes();
                Curve(Blue, 1.8, 6, 26, 10, 12, 18, 8, 28, 9);
                foreach (var (x, y) in new[] { (8.0, 20.0), (12, 13), (17, 10), (22, 8.5), (27, 10) }) Circle(Paper, Dark, x, y, 1.8, 1.2);
                break;
            case "panel":
                Airfoil(3, 16, 26, 0.16, 0, Color.FromRgb(0xE7, 0xEC, 0xF2), Dark, 1.2);
                for (int i = 0; i <= 6; i++)
                {
                    double u = 0.5 * (1 - Math.Cos(Math.PI * i / 6));
                    Circle(Orange, null, 3 + 26 * u, 16 - 26 * Yt(u, 0.16), 1.3);
                    Circle(Orange, null, 3 + 26 * u, 16 + 26 * Yt(u, 0.16), 1.3);
                }
                break;

            // результаты
            case "contours":
                Ellipse(Color.FromRgb(0x30, 0x60, 0xE0), null, 16, 16, 14, 12);
                Ellipse(Color.FromRgb(0x20, 0xC0, 0xE0), null, 16, 16, 11, 9);
                Ellipse(Color.FromRgb(0x40, 0xC8, 0x40), null, 16, 16, 8, 6.5);
                Ellipse(Color.FromRgb(0xF0, 0xD0, 0x20), null, 16, 16, 5, 4);
                Ellipse(Red, null, 16, 16, 2.4, 2);
                break;
            case "vectors":
                Arrow(Blue, 1.6, 3, 8, 12, 6, 3); Arrow(Blue, 1.6, 17, 7, 28, 5, 3);
                Arrow(Blue, 1.6, 3, 17, 13, 16, 3); Arrow(Blue, 1.6, 17, 16, 29, 16, 3);
                Arrow(Blue, 1.6, 3, 25, 11, 26, 3); Arrow(Blue, 1.6, 17, 26, 26, 27, 3);
                break;
            case "streamlines":
                Curve(Blue, 1.4, 2, 7, 12, 7, 18, 3, 30, 4);
                Curve(Blue, 1.4, 2, 13, 10, 13, 14, 9, 30, 10);
                Curve(Blue, 1.4, 2, 23, 12, 23, 18, 25, 30, 24);
                Airfoil(8, 17, 18, 0.15, 0.1, Body, Dark, 1.1);
                break;
            case "animation":
                Rect(LightBlue, Dark, 3, 6, 26, 18, 1.5, 1.1);
                for (int i = 0; i < 4; i++) { Rect(Dark, null, 5 + i * 6.5, 7.5, 3, 2, 0); Rect(Dark, null, 5 + i * 6.5, 20.5, 3, 2, 0); }
                Poly(Green, null, 0, 13, 11, 13, 19, 20, 15);
                Line(Gray, 1.6, 4, 28, 28, 28);
                Circle(Orange, null, 18, 28, 2.2);
                break;
            case "wallplot":
                Axes();
                Curve(Red, 1.8, 6, 20, 7, 6, 12, 8, 27, 15);
                Curve(Blue, 1.8, 6, 20, 9, 24, 16, 20, 27, 16);
                break;
            case "lineplot":
                Axes();
                Line(Orange, 1.3, 7, 22, 27, 22);
                Curve(Blue, 1.8, 7, 18, 13, 18, 15, 6, 19, 8);
                Curve(Blue, 1.8, 19, 8, 22, 10, 23, 14, 27, 14);
                break;
            case "residuals":
                Axes();
                Line(Red, 1.5, 6, 6, 9, 9, 11, 8, 14, 13, 17, 12, 21, 18, 27, 23);
                Line(Blue, 1.5, 6, 9, 9, 12, 12, 12, 15, 16, 19, 17, 23, 22, 27, 26);
                break;
            case "forcemon":
                Axes();
                Line(Gray, 0.9, 6, 10, 28, 10);
                Curve(Green, 1.8, 6, 26, 9, 4, 13, 14, 28, 10);
                break;
            case "forces":
                Airfoil(3, 20, 24, 0.15, 0.12, Body, Dark, 1.2);
                Arrow(Green, 2.2, 12, 17, 12, 3, 4);
                Arrow(Red, 2.2, 14, 21, 28, 21, 4);
                break;
            case "calc":
                Rect(LightBlue, Dark, 5, 3, 22, 26, 2, 1.3);
                Rect(Paper, Dark, 8, 6, 16, 6, 1, 1);
                Text("f(x)", 16, 9, 5.2, Blue);
                for (int r = 0; r < 3; r++) for (int c2 = 0; c2 < 3; c2++) Rect(c2 == 2 && r == 2 ? Orange : Gray, null, 8.5 + c2 * 5.5, 15 + r * 4.5, 4, 3, 0.6);
                break;
            case "probe":
                Curve(Blue, 1.3, 2, 10, 10, 10, 14, 6, 30, 7);
                Curve(Blue, 1.3, 2, 22, 10, 22, 16, 26, 30, 25);
                Line(Dark, 1.6, 16, 16, 24, 6);
                Circle(Red, Dark, 16, 16, 3.4, 1.2);
                Rect(Paper, Dark, 21, 2, 9, 6, 1, 1);
                Line(Green, 1.2, 22, 6, 24, 3.5, 26, 6, 28, 3.5);
                break;
            case "spectrum":
                Axes();
                Line(Blue, 2.2, 9, 26, 9, 22); Line(Blue, 2.2, 13, 26, 13, 19); Line(Red, 2.2, 17, 26, 17, 6);
                Line(Blue, 2.2, 21, 26, 21, 17); Line(Blue, 2.2, 25, 26, 25, 23);
                break;
            case "integral":
                Rect(Paper, Gray, 3, 4, 26, 24, 1.5, 1.1);
                Poly(LightBlue, null, 0, 13, 24, 13, 12, 17, 9, 22, 11, 26, 15, 26, 24);
                Curve(Blue, 1.6, 13, 12, 16, 8, 21, 10, 26, 15);
                Text("∫", 8, 15, 15, Dark, false);
                break;
            case "report":
                Page();
                for (int i = 0; i < 5; i++) Line(i == 0 ? Blue : Gray, i == 0 ? 1.8 : 1.1, 9, 10 + i * 3.6, i == 0 ? 17 : 22, 10 + i * 3.6);
                break;

            // вид
            case "fit":
                Line(Dark, 2, 3, 10, 3, 3, 10, 3); Line(Dark, 2, 22, 3, 29, 3, 29, 10);
                Line(Dark, 2, 29, 22, 29, 29, 22, 29); Line(Dark, 2, 10, 29, 3, 29, 3, 22);
                Rect(LightBlue, Blue, 9, 9, 14, 14, 1, 1.2);
                break;
            case "fitbody":
                Circle(Paper, Dark, 13, 13, 10, 2);
                Airfoil(5, 13, 16, 0.16, 0.05, Body, Dark, 1);
                Line(Dark, 3.2, 21, 21, 29, 29);
                break;
            case "view-graphics":
                Rect(Paper, Gray, 3, 5, 26, 22, 1, 1.2);
                Ellipse(Color.FromRgb(0x40, 0xC8, 0x40), null, 16, 16, 11, 8); Ellipse(Color.FromRgb(0xF0, 0xD0, 0x20), null, 16, 16, 6, 4);
                break;
            default:
                Rect(LightBlue, Gray, 6, 6, 20, 20, 2);
                break;
        }
    }
}
