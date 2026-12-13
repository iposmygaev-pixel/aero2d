namespace Aero2D.Core.Geometry;

/// <summary>
/// Правка замкнутого контура перетаскиванием опорных точек. Опорные точки — вершины контура, равномерно
/// расставленные по длине дуги (с носком и задней кромкой профиля). При сдвиге опорной точки соседние вершины
/// следуют за ней с весом cos²(π/2·s/R), где s — расстояние по дуге до опорной точки, R — радиус влияния:
/// контур остаётся гладким, а за пределами радиуса не меняется.
/// </summary>
public static class ContourEditor
{
    /// <summary>Накопленная длина дуги замкнутого контура (последний элемент — периметр).</summary>
    public static double[] ArcLength(IReadOnlyList<Vec2> pts)
    {
        int n = pts.Count;
        var s = new double[n + 1];
        for (int i = 1; i <= n; i++) s[i] = s[i - 1] + Vec2.Dist(pts[i - 1], pts[i % n]);
        return s;
    }

    /// <summary>
    /// Индексы опорных точек: <paramref name="count"/> вершин через равные доли периметра, начиная с первой вершины
    /// (у профиля в порядке Selig — задняя кромка); носок (вершина с наименьшим x) всегда входит.
    /// </summary>
    public static int[] Handles(IReadOnlyList<Vec2> pts, int count)
    {
        int n = pts.Count;
        if (n < 3) return Array.Empty<int>();
        count = Math.Clamp(count, 3, n);
        var s = ArcLength(pts);
        double per = s[n];
        var set = new SortedSet<int>();
        for (int k = 0, j = 0; k < count; k++)
        {
            double target = per * k / count;
            while (j < n - 1 && s[j + 1] <= target) j++;
            set.Add(target - s[j] <= s[Math.Min(j + 1, n)] - target || j + 1 >= n ? j : j + 1);
        }
        int le = 0;
        for (int i = 1; i < n; i++) if (pts[i].X < pts[le].X) le = i;
        // носок заменяет ближайшую по дуге опорную точку
        int near = set.MinBy(h => Math.Abs(s[h] - s[le]));
        if (near != 0) set.Remove(near);
        set.Add(le);
        return set.ToArray();
    }

    /// <summary>
    /// Сдвинуть вершину <paramref name="handle"/> на <paramref name="delta"/>; соседние вершины в пределах
    /// <paramref name="radius"/> по длине дуги (в обе стороны, через начало контура) — с убывающим весом.
    /// </summary>
    public static Vec2[] Drag(IReadOnlyList<Vec2> pts, int handle, Vec2 delta, double radius)
    {
        int n = pts.Count;
        var s = ArcLength(pts);
        double per = s[n];
        var res = new Vec2[n];
        for (int i = 0; i < n; i++)
        {
            double d = Math.Abs(s[i] - s[handle]);
            d = Math.Min(d, per - d);
            double w = d >= radius ? 0 : Math.Pow(Math.Cos(0.5 * Math.PI * d / radius), 2);
            res[i] = pts[i] + delta * w;
        }
        return res;
    }

    /// <summary>Есть ли у замкнутого контура пересекающиеся несоседние рёбра.</summary>
    public static bool SelfIntersects(IReadOnlyList<Vec2> pts)
    {
        int n = pts.Count;
        for (int i = 0; i < n; i++)
        {
            var a = pts[i]; var b = pts[(i + 1) % n];
            for (int j = i + 2; j < n; j++)
            {
                if (i == 0 && j == n - 1) continue; // соседние через начало контура
                var c = pts[j]; var d = pts[(j + 1) % n];
                if (Cross(a, b, c) * Cross(a, b, d) < 0 && Cross(c, d, a) * Cross(c, d, b) < 0) return true;
            }
        }
        return false;
    }

    private static double Cross(Vec2 o, Vec2 a, Vec2 b) => (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
}
