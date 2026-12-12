using System.Globalization;

namespace Aero2D.Core.Geometry;

/// <summary>Замкнутый или открытый контур, заданный точками.</summary>
public sealed class Polyline
{
    public List<Vec2> Points { get; }
    public bool Closed { get; }
    public string Name { get; set; }

    public Polyline(IEnumerable<Vec2> points, bool closed, string name = "curve")
    {
        Points = points.ToList();
        Closed = closed;
        Name = name;
    }

    public int SegmentCount => Closed ? Points.Count : Points.Count - 1;

    public (Vec2 A, Vec2 B) Segment(int i) => (Points[i], Points[(i + 1) % Points.Count]);

    public double Length
    {
        get
        {
            double s = 0;
            for (int i = 0; i < SegmentCount; i++) { var (a, b) = Segment(i); s += Vec2.Dist(a, b); }
            return s;
        }
    }

    /// <summary>Ориентированная площадь (положительна при обходе против часовой стрелки).</summary>
    public double SignedArea
    {
        get
        {
            double a = 0;
            for (int i = 0; i < Points.Count; i++)
            {
                var p = Points[i]; var q = Points[(i + 1) % Points.Count];
                a += Vec2.Cross(p, q);
            }
            return 0.5 * a;
        }
    }

    public (Vec2 Min, Vec2 Max) Bounds()
    {
        double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
        foreach (var p in Points) { x0 = Math.Min(x0, p.X); y0 = Math.Min(y0, p.Y); x1 = Math.Max(x1, p.X); y1 = Math.Max(y1, p.Y); }
        return (new(x0, y0), new(x1, y1));
    }

    public Polyline Reversed() { var p = new List<Vec2>(Points); p.Reverse(); return new Polyline(p, Closed, Name); }

    public Polyline Transformed(double scale, double angleRad, Vec2 pivot, Vec2 shift) =>
        new(Points.Select(p => pivot + ((p - pivot) * scale).Rotate(angleRad) + shift), Closed, Name);

    /// <summary>Чётно-нечётное правило: лежит ли точка внутри замкнутого контура.</summary>
    public bool Contains(Vec2 p)
    {
        bool inside = false;
        int n = Points.Count;
        for (int i = 0, j = n - 1; i < n; j = i++)
        {
            var a = Points[i]; var b = Points[j];
            if ((a.Y > p.Y) != (b.Y > p.Y) && p.X < (b.X - a.X) * (p.Y - a.Y) / (b.Y - a.Y) + a.X)
                inside = !inside;
        }
        return inside;
    }

    /// <summary>Длины дуг вдоль контура от первой точки (n+1 значений для замкнутого).</summary>
    public double[] ArcLengths()
    {
        int n = SegmentCount;
        var s = new double[n + 1];
        for (int i = 0; i < n; i++) { var (a, b) = Segment(i); s[i + 1] = s[i] + Vec2.Dist(a, b); }
        return s;
    }

    /// <summary>Точка на контуре по длине дуги (линейная интерполяция).</summary>
    public Vec2 PointAt(double arc)
    {
        var s = ArcLengths();
        double L = s[^1];
        if (Closed) { arc %= L; if (arc < 0) arc += L; }
        else arc = Math.Clamp(arc, 0, L);
        int lo = 0, hi = s.Length - 1;
        while (hi - lo > 1) { int m = (lo + hi) / 2; if (s[m] <= arc) lo = m; else hi = m; }
        var (a, b) = Segment(Math.Min(lo, SegmentCount - 1));
        double ds = s[lo + 1] - s[lo];
        return ds > 0 ? Vec2.Lerp(a, b, (arc - s[lo]) / ds) : a;
    }

    /// <summary>Перераспределение точек по натуральному кубическому сплайну с заданным распределением параметра.</summary>
    public Polyline Resample(int count, Func<double, double>? distribution = null)
    {
        distribution ??= t => t;
        var s = ArcLengths();
        double L = s[^1];
        var pts = new List<Vec2>(Points);
        if (Closed) pts.Add(Points[0]);
        var sx = CubicSpline.Build(s, pts.Select(p => p.X).ToArray(), Closed);
        var sy = CubicSpline.Build(s, pts.Select(p => p.Y).ToArray(), Closed);
        var res = new List<Vec2>();
        int m = Closed ? count : count - 1;
        for (int i = 0; i < count; i++)
        {
            double t = distribution((double)i / m) * L;
            res.Add(new Vec2(sx.Eval(t), sy.Eval(t)));
        }
        return new Polyline(res, Closed, Name);
    }

    public static Polyline Circle(Vec2 c, double r, int n, string name = "circle") =>
        new(Enumerable.Range(0, n).Select(i => c + new Vec2(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n)) * r), true, name);

    public static Polyline Ellipse(Vec2 c, double a, double b, int n, string name = "ellipse") =>
        new(Enumerable.Range(0, n).Select(i => c + new Vec2(a * Math.Cos(2 * Math.PI * i / n), b * Math.Sin(2 * Math.PI * i / n))), true, name);

    public static Polyline Rectangle(Vec2 min, Vec2 max, string name = "rect") =>
        new(new[] { min, new Vec2(max.X, min.Y), max, new Vec2(min.X, max.Y) }, true, name);

    /// <summary>Загрузка контура из текстового файла: строки "x y" (форматы Selig/Lednicer для профилей).</summary>
    public static Polyline ParseXY(string text, string name = "imported")
    {
        var pts = new List<Vec2>();
        var lines = text.Split('\n');
        foreach (var raw in lines)
        {
            var parts = raw.Trim().Replace(',', ' ').Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length < 2) { if (pts.Count > 0 && parts.Length == 0) pts.Add(new Vec2(double.NaN, double.NaN)); continue; }
            if (double.TryParse(parts[0], NumberStyles.Float, CultureInfo.InvariantCulture, out var x) &&
                double.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out var y) &&
                double.IsFinite(x) && double.IsFinite(y))
                pts.Add(new Vec2(x, y));
        }
        // Формат Lednicer: первая строка — количества точек (например "61. 61."), затем верх и низ от носка.
        // Пустые строки между частями необязательны: если после заголовка ровно n₁ + n₂ точек, части делятся по счёту.
        var data = pts.Where(p => !double.IsNaN(p.X)).ToList();
        if (data.Count > 4 && IsCount(data[0].X) && IsCount(data[0].Y) && data[0].X + data[0].Y == data.Count - 1)
        {
            int n1 = (int)data[0].X;
            var up = data.Skip(1).Take(n1).Reverse().ToList();
            var low = data.Skip(1 + n1).ToList();
            if (low.Count > 0 && Vec2.Dist(low[0], up[^1]) < 1e-12) low.RemoveAt(0);
            up.AddRange(low);
            if (up.Count > 2 && Vec2.Dist(up[0], up[^1]) < 1e-12) up.RemoveAt(up.Count - 1);
            return Checked(up, name);
        }
        var groups = new List<List<Vec2>> { new() };
        foreach (var p in pts) { if (double.IsNaN(p.X)) { if (groups[^1].Count > 0) groups.Add(new()); } else groups[^1].Add(p); }
        groups.RemoveAll(g => g.Count == 0);
        List<Vec2> outPts;
        if (groups.Count >= 2 && groups[0].Count == 1 && groups[0][0].X > 1.5)
        {
            var upper = groups[1]; var lower = groups.Count > 2 ? groups[2] : new List<Vec2>();
            outPts = Enumerable.Reverse(upper).ToList();
            outPts.AddRange(lower.Skip(1));
        }
        else if (groups.Count >= 3 && groups[0].Count == 1)
        {
            var upper = groups[1]; var lower = groups[2];
            outPts = Enumerable.Reverse(upper).ToList();
            outPts.AddRange(lower.Skip(1));
        }
        else outPts = groups.SelectMany(g => g).ToList();
        // Удалить дублирующую замыкающую точку
        if (outPts.Count > 2 && Vec2.Dist(outPts[0], outPts[^1]) < 1e-12) outPts.RemoveAt(outPts.Count - 1);
        return Checked(outPts, name);
    }

    /// <summary>Контур из файла: не меньше трёх точек и ненулевая площадь (иначе файл — не координаты профиля).</summary>
    private static Polyline Checked(List<Vec2> pts, string name)
    {
        if (pts.Count < 3) throw new InvalidDataException($"В файле не найдены координаты контура: точек {pts.Count}, нужно не меньше 3 (строки «x y»)");
        var pl = new Polyline(pts, true, name);
        var (mn, mx) = pl.Bounds();
        double size = Math.Max(mx.X - mn.X, mx.Y - mn.Y);
        if (!(Math.Abs(pl.SignedArea) > 1e-12 * size * size)) throw new InvalidDataException("Контур из файла вырожден: все точки на одной прямой");
        return pl;
    }

    /// <summary>Число точек в заголовке Lednicer: целое больше 1 (координаты профиля в долях хорды не больше ~1).</summary>
    private static bool IsCount(double v) => v >= 2 && v == Math.Floor(v) && v < 1e6;

    public string ToXY() =>
        string.Join("\n", Points.Select(p => string.Create(CultureInfo.InvariantCulture, $"{p.X:G10} {p.Y:G10}")));
}
