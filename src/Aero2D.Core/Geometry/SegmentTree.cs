namespace Aero2D.Core.Geometry;

/// <summary>
/// Иерархия ограничивающих прямоугольников (BVH) над набором отрезков для поиска ближайшего отрезка:
/// O(log m) на запрос вместо перебора всех m отрезков. Узлы делятся пополам по медиане середин отрезков вдоль
/// длинной стороны прямоугольника; поиск — обход с отсечением узлов, прямоугольник которых дальше найденного минимума,
/// ближний потомок первым. Расстояние до отрезка считается той же формулой, что при переборе, поэтому результат
/// совпадает с перебором побитово.
/// </summary>
public sealed class SegmentTree
{
    private const int LeafSize = 4;
    private readonly Vec2[] _a, _b;
    private readonly List<Node> _nodes = new();

    private struct Node
    {
        public double X0, Y0, X1, Y1;
        /// <summary>Лист: отрезки [Start, End); внутренний узел: потомки Left и Right (Start = −1).</summary>
        public int Start, End, Left, Right;
    }

    public int Count => _a.Length;

    public SegmentTree(IReadOnlyList<(Vec2 A, Vec2 B)> segments)
    {
        int m = segments.Count;
        var idx = new int[m];
        for (int i = 0; i < m; i++) idx[i] = i;
        if (m > 0) Build(segments, idx, 0, m);
        _a = new Vec2[m]; _b = new Vec2[m];
        for (int i = 0; i < m; i++) { _a[i] = segments[idx[i]].A; _b[i] = segments[idx[i]].B; }
    }

    private int Build(IReadOnlyList<(Vec2 A, Vec2 B)> s, int[] idx, int from, int to)
    {
        double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
        double cx0 = double.MaxValue, cy0 = double.MaxValue, cx1 = double.MinValue, cy1 = double.MinValue;
        for (int k = from; k < to; k++)
        {
            var (a, b) = s[idx[k]];
            x0 = Math.Min(x0, Math.Min(a.X, b.X)); x1 = Math.Max(x1, Math.Max(a.X, b.X));
            y0 = Math.Min(y0, Math.Min(a.Y, b.Y)); y1 = Math.Max(y1, Math.Max(a.Y, b.Y));
            double mx = 0.5 * (a.X + b.X), my = 0.5 * (a.Y + b.Y);
            cx0 = Math.Min(cx0, mx); cx1 = Math.Max(cx1, mx); cy0 = Math.Min(cy0, my); cy1 = Math.Max(cy1, my);
        }
        int id = _nodes.Count;
        _nodes.Add(new Node { X0 = x0, Y0 = y0, X1 = x1, Y1 = y1, Start = from, End = to, Left = -1, Right = -1 });
        if (to - from <= LeafSize) return id;
        bool byX = cx1 - cx0 >= cy1 - cy0;
        // устойчивая сортировка по середине (при равенстве — по номеру): дерево детерминировано
        var keys = new (double, int)[to - from];
        for (int k = from; k < to; k++)
        {
            var (a, b) = s[idx[k]];
            keys[k - from] = (byX ? a.X + b.X : a.Y + b.Y, idx[k]);
        }
        keys.AsSpan().Sort(idx.AsSpan(from, to - from));
        int mid = (from + to) / 2;
        int left = Build(s, idx, from, mid), right = Build(s, idx, mid, to);
        var n = _nodes[id];
        n.Start = -1; n.Left = left; n.Right = right;
        _nodes[id] = n;
        return id;
    }

    private static double BoxDistanceSq(in Node n, Vec2 p)
    {
        double dx = Math.Max(Math.Max(n.X0 - p.X, 0), p.X - n.X1);
        double dy = Math.Max(Math.Max(n.Y0 - p.Y, 0), p.Y - n.Y1);
        return dx * dx + dy * dy;
    }

    /// <summary>Квадрат расстояния от точки до отрезка AB (с проекцией, обрезанной концами).</summary>
    public static double DistanceSq(Vec2 p, Vec2 a, Vec2 b)
    {
        var ab = b - a;
        double t = Math.Clamp(Vec2.Dot(p - a, ab) / Math.Max(ab.LengthSq, 1e-300), 0, 1);
        return (a + ab * t - p).LengthSq;
    }

    /// <summary>Квадрат расстояния от точки до ближайшего отрезка (<see cref="double.MaxValue"/> — отрезков нет).</summary>
    public double NearestDistanceSq(Vec2 p)
    {
        double best = double.MaxValue;
        if (_a.Length == 0) return best;
        Span<int> stack = stackalloc int[128];
        int top = 0;
        stack[top++] = 0;
        while (top > 0)
        {
            var n = _nodes[stack[--top]];
            // запас 1e-9: отрезок на границе прямоугольника не теряется из-за округления
            if (BoxDistanceSq(n, p) > best * (1 + 1e-9)) continue;
            if (n.Start >= 0)
            {
                for (int k = n.Start; k < n.End; k++) best = Math.Min(best, DistanceSq(p, _a[k], _b[k]));
                continue;
            }
            var l = _nodes[n.Left]; var r = _nodes[n.Right];
            bool leftFirst = BoxDistanceSq(l, p) <= BoxDistanceSq(r, p);
            if (top + 2 > stack.Length) { var big = new int[stack.Length * 2]; stack.CopyTo(big); stack = big; }
            stack[top++] = leftFirst ? n.Right : n.Left;
            stack[top++] = leftFirst ? n.Left : n.Right;
        }
        return best;
    }
}
