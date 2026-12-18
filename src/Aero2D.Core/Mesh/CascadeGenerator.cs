using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

/// <summary>
/// Плоская решётка профилей: бесконечный ряд одинаковых лопаток с шагом <see cref="Pitch"/> вдоль оси y,
/// поток — вдоль оси x. Расчётная область — один межлопаточный канал: вход, выход и две периодические границы
/// по середине канала (средняя линия профиля, сдвинутая на полшага, с прямыми продолжениями до входа и выхода).
/// </summary>
public sealed class CascadeSpec
{
    public bool Enabled { get; set; }
    /// <summary>Шаг решётки s (расстояние между лопатками вдоль оси y), м.</summary>
    public double Pitch { get; set; } = 1;
    /// <summary>Расстояние от передней кромки до входной границы, в хордах.</summary>
    public double InletDistance { get; set; } = 1;
    /// <summary>Расстояние от задней кромки до выходной границы, в хордах.</summary>
    public double OutletDistance { get; set; } = 1.5;

    public const string InletZone = "inlet", OutletZone = "outlet", LowerZone = "periodic-lower", UpperZone = "periodic-upper";

    /// <summary>Вектор шага: лопатка над текущей — её копия, сдвинутая на этот вектор.</summary>
    public Vec2 Translation => new(0, Pitch);
}

/// <summary>Сетка межлопаточного канала решётки: треугольная или гибридная, периодические границы сшиты.</summary>
public static class CascadeGenerator
{
    /// <summary>Средняя линия профиля в координатах области: <paramref name="n"/> точек от носка до кромки (сгущение к кромкам).</summary>
    public static List<Vec2> CamberLine(Polyline blade, int n = 81)
    {
        var (upper, lower, _) = Parametric.SplitNormalized(blade);
        var (le, te) = Parametric.ChordLine(blade);
        double c = Vec2.Dist(le, te), ang = Math.Atan2(te.Y - le.Y, te.X - le.X);
        var res = new List<Vec2>(n);
        for (int i = 0; i < n; i++)
        {
            double x = 0.5 * (1 - Math.Cos(Math.PI * i / (n - 1)));
            double y = 0.5 * (Interp(upper, x) + Interp(lower, x));
            res.Add(le + (new Vec2(x, y) * c).Rotate(ang));
        }
        return res;
    }

    private static double Interp(List<Vec2> side, double x)
    {
        if (x <= side[0].X) return side[0].Y;
        for (int i = 0; i + 1 < side.Count; i++)
        {
            var a = side[i]; var b = side[i + 1];
            if ((x - a.X) * (x - b.X) <= 0 && a.X != b.X) return a.Y + (b.Y - a.Y) * (x - a.X) / (b.X - a.X);
        }
        return side[^1].Y;
    }

    /// <summary>
    /// Нижняя периодическая линия (до дискретизации): прямая от входа до носка, средняя линия между лопаткой и её
    /// нижним соседом, прямая от кромки до выхода. Три участка — углы между ними остаются вершинами.
    /// </summary>
    public static List<List<Vec2>> PeriodicPieces(Polyline blade, CascadeSpec c)
    {
        var (le, te) = Parametric.ChordLine(blade);
        if (te.X <= le.X) throw new InvalidOperationException("Лопатка решётки должна быть направлена по потоку: задняя кромка правее передней");
        double chord = Vec2.Dist(le, te);
        var half = c.Translation * 0.5;
        var mid = CamberLine(blade).Select(p => p - half).ToList();
        double xMin = blade.Points.Min(p => p.X), xMax = blade.Points.Max(p => p.X);
        double xIn = Math.Min(xMin, mid[0].X) - c.InletDistance * chord, xOut = Math.Max(xMax, mid[^1].X) + c.OutletDistance * chord;
        return new()
        {
            new() { new Vec2(xIn, mid[0].Y), mid[0] },
            mid,
            new() { mid[^1], new Vec2(xOut, mid[^1].Y) },
        };
    }

    /// <summary>Внешний контур области решётки: нижняя периодическая линия, выход, верхняя (копия нижней со сдвигом), вход.</summary>
    public static OuterBoundary Outer(IReadOnlyList<Polyline> blades, CascadeSpec c, double hSurface, double hMax, double growth)
    {
        if (c.Pitch <= 0) throw new InvalidOperationException("Шаг решётки должен быть положительным");
        var t = c.Translation;
        var segs = blades.SelectMany(b => b.Points.Select((p, i) => (p, b.Points[(i + 1) % b.Points.Count]))).ToList();
        var tree = new SegmentTree(segs);
        double Spacing(Vec2 p)
        {
            double d = Math.Sqrt(Math.Min(tree.NearestDistanceSq(p), tree.NearestDistanceSq(p + t)));
            return Math.Min(hMax, hSurface + growth * d);
        }
        var lower = new List<Vec2>();
        foreach (var piece in PeriodicPieces(blades[0], c))
        {
            var pts = Resample(piece, Spacing);
            if (lower.Count > 0) pts.RemoveAt(0);
            lower.AddRange(pts);
        }
        int n = lower.Count - 1;
        var upper = lower.Select(p => p + t).ToList();
        List<Vec2> Side(Vec2 a, Vec2 b)
        {
            double h = Math.Min(Spacing(a), Spacing(b));
            int k = Math.Max(2, (int)Math.Ceiling(Vec2.Dist(a, b) / h));
            return Enumerable.Range(1, k - 1).Select(i => a + (b - a) * ((double)i / k)).ToList();
        }
        var outlet = Side(lower[^1], upper[^1]);
        var inlet = Side(upper[0], lower[0]);
        var loop = new List<Vec2>(lower);
        loop.AddRange(outlet);
        for (int i = n; i >= 0; i--) loop.Add(upper[i]);
        loop.AddRange(inlet);
        int nOut = outlet.Count + 1, upStart = n + nOut, inStart = upStart + n;
        string Zone(int i) => i < n ? CascadeSpec.LowerZone : i < upStart ? CascadeSpec.OutletZone : i < inStart ? CascadeSpec.UpperZone : CascadeSpec.InletZone;
        // отрезок верхней линии upStart + k идёт от upper[n − k] к upper[n − k − 1] — двойник нижнего отрезка n − k − 1
        var links = Enumerable.Range(0, n).Select(i => (i, upStart + (n - 1 - i))).ToList();
        return new OuterBoundary { Loop = new Polyline(loop, true, "cascade"), Zones = Zone, Links = links };
    }

    /// <summary>Точки на ломаной с шагом по функции размера (вершины-концы сохраняются).</summary>
    public static List<Vec2> Resample(IReadOnlyList<Vec2> path, Func<Vec2, double> h)
    {
        // мелкая разбивка: τ = ∫ ds/h, точки — при равных приращениях τ
        var fine = new List<Vec2> { path[0] };
        double total = 0;
        for (int i = 0; i + 1 < path.Count; i++) total += Vec2.Dist(path[i], path[i + 1]);
        double step = Math.Max(total / 4000, 1e-12);
        for (int i = 0; i + 1 < path.Count; i++)
        {
            var a = path[i]; var b = path[i + 1];
            int k = Math.Max(1, (int)Math.Ceiling(Vec2.Dist(a, b) / step));
            for (int j = 1; j <= k; j++) fine.Add(a + (b - a) * ((double)j / k));
        }
        var tau = new double[fine.Count];
        for (int i = 1; i < fine.Count; i++)
        {
            double ds = Vec2.Dist(fine[i - 1], fine[i]);
            tau[i] = tau[i - 1] + ds / Math.Max(0.5 * (h(fine[i - 1]) + h(fine[i])), 1e-300);
        }
        int n = Math.Max(1, (int)Math.Round(tau[^1]));
        var res = new List<Vec2> { fine[0] };
        int q = 1;
        for (int k = 1; k < n; k++)
        {
            double target = tau[^1] * k / n;
            while (q < fine.Count - 1 && tau[q] < target) q++;
            double w = (target - tau[q - 1]) / Math.Max(tau[q] - tau[q - 1], 1e-300);
            res.Add(fine[q - 1] + (fine[q] - fine[q - 1]) * w);
        }
        res.Add(fine[^1]);
        return res;
    }

    /// <summary>Сетка канала решётки по телам (первое — лопатка, по ней строятся периодические линии).</summary>
    public static Mesh2D Generate(IReadOnlyList<BodyDef> bodies, UnstructuredMeshSettings s, CascadeSpec c)
    {
        if (bodies.Count == 0) throw new InvalidOperationException("Для решётки нужна лопатка (тело)");
        var shapes = bodies.Select(b => b.Shape).ToList();
        var t = c.Translation;
        foreach (var a in shapes)
            foreach (var b in shapes)
                if (UnstructuredGenerator.Intersect(a, new Polyline(b.Points.Select(p => p + t).ToList(), true)))
                    throw new InvalidOperationException("Шаг решётки слишком мал: соседние лопатки пересекаются");
        double perimeter = shapes[0].Points.Select((p, i) => Vec2.Dist(p, shapes[0].Points[(i + 1) % shapes[0].Points.Count])).Sum();
        double hSurf = perimeter / Math.Max(s.SurfacePoints, 8);
        var outer = Outer(shapes, c, 2 * hSurf, Math.Min(s.MaxCellSize, 0.25 * c.Pitch), s.GrowthRate);
        var mesh = UnstructuredGenerator.Generate(bodies, s, outer);
        return mesh.WithPeriodic(new[] { (CascadeSpec.LowerZone, CascadeSpec.UpperZone) });
    }
}
