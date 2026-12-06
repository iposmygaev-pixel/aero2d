using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

/// <summary>
/// Построение слоёв сетки от кривой (стенки) маршем по сглаженным нормалям —
/// упрощённый гиперболический генератор. Используется для O/C-сеток и пристеночных призматических слоёв.
/// </summary>
public static class LayerMarching
{
    /// <summary>Высоты слоёв с геометрическим ростом: первая h1, сумма = total (коэффициент роста подбирается).</summary>
    public static double[] GeometricHeights(double h1, double total, int layers)
    {
        if (layers <= 0) return Array.Empty<double>();
        if (h1 * layers >= total) return Enumerable.Repeat(total / layers, layers).ToArray();
        double lo = 1.0, hi = 10.0;
        for (int it = 0; it < 200; it++)
        {
            double g = 0.5 * (lo + hi);
            double s = h1 * (Math.Pow(g, layers) - 1) / (g - 1);
            if (s > total) hi = g; else lo = g;
        }
        double gr = 0.5 * (lo + hi);
        var h = new double[layers];
        for (int j = 0; j < layers; j++) h[j] = h1 * Math.Pow(gr, j);
        return h;
    }

    /// <summary>Высоты слоёв с заданным коэффициентом роста.</summary>
    public static double[] GrowthHeights(double h1, double growth, int layers) =>
        Enumerable.Range(0, layers).Select(j => h1 * Math.Pow(growth, j)).ToArray();

    /// <param name="curve">Точки исходной кривой.</param>
    /// <param name="closed">Замкнута ли кривая.</param>
    /// <param name="outwardLeft">true — марш влево от направления обхода (для контура по ч.с.), false — вправо (тело против ч.с.).</param>
    /// <param name="heights">Шаги по нормали для каждого слоя.</param>
    /// <param name="smoothing">Максимальный коэффициент сглаживания положения (к последнему слою).</param>
    /// <param name="fixedEndDirections">Для открытой кривой: фиксированные направления марша концевых точек.</param>
    /// <param name="pointScale">Множители высоты слоёв по точкам (ограничение в узких зазорах).</param>
    /// <returns>layers[j][i]: j = 0 — исходная кривая.</returns>
    public static List<Vec2[]> March(IReadOnlyList<Vec2> curve, bool closed, bool outwardLeft, double[] heights,
        double smoothing = 0.35, (Vec2 First, Vec2 Last)? fixedEndDirections = null, int normalSmoothPasses = 4, double[]? pointScale = null)
    {
        int n = curve.Count;
        var layers = new List<Vec2[]> { curve.ToArray() };
        var cur = curve.ToArray();
        int L = heights.Length;
        for (int j = 0; j < L; j++)
        {
            var nrm = Normals(cur, closed, outwardLeft);
            if (!closed && fixedEndDirections is { } fe) { nrm[0] = fe.First.Normalized(); nrm[n - 1] = fe.Last.Normalized(); }
            // Сглаживание нормалей (устраняет пересечения у вогнутостей)
            for (int pass = 0; pass < normalSmoothPasses; pass++)
            {
                var tmp = (Vec2[])nrm.Clone();
                for (int i = 0; i < n; i++)
                {
                    if (!closed && (i == 0 || i == n - 1)) continue;
                    var a = nrm[(i - 1 + n) % n]; var b = nrm[(i + 1) % n];
                    tmp[i] = (nrm[i] * 2 + a + b).Normalized();
                }
                nrm = tmp;
            }
            var next = new Vec2[n];
            int jj = j;
            double H(int i) => heights[jj] * (pointScale?[i] ?? 1);
            for (int i = 0; i < n; i++) next[i] = cur[i] + nrm[i] * H(i);
            // Сглаживание положений (диссипация) — растёт от стенки к внешней границе
            double eps = smoothing * Math.Pow((double)(j + 1) / L, 1.5);
            if (eps > 0)
            {
                for (int pass = 0; pass < 2; pass++)
                {
                    var tmp = (Vec2[])next.Clone();
                    for (int i = 0; i < n; i++)
                    {
                        if (!closed && (i == 0 || i == n - 1)) continue;
                        var a = next[(i - 1 + n) % n]; var b = next[(i + 1) % n];
                        var avg = (a + b) * 0.5;
                        // в основном касательная составляющая, чтобы не терять толщину слоя
                        var d = avg - next[i];
                        var t = (b - a).Normalized();
                        tmp[i] = next[i] + Clamp(t * (Vec2.Dot(d, t) * eps), MaxShift(H(i), 0.5 * Vec2.Dist(a, b)));
                    }
                    next = tmp;
                }
            }
            // Перераспределение по длине дуги: постепенное выравнивание шага от слоя к слою
            // (не даёт линиям i = const сходиться и перекручиваться вдали от стенки)
            double beta = smoothing * 0.3 * Math.Pow((double)(j + 1) / L, 2);
            if (beta > 0) Redistribute(next, closed, beta, i => 0.3 * H(i));
            RepairStrip(cur, next, closed, outwardLeft);
            layers.Add(next);
            cur = next;
        }
        return layers;
    }

    /// <summary>Локальное сглаживание нового слоя, пока все четырёхугольники полосы не станут невырожденными.</summary>
    private static void RepairStrip(Vec2[] cur, Vec2[] next, bool closed, bool left)
    {
        int n = cur.Length, m = closed ? n : n - 1;
        double sign = left ? 1 : -1;
        // Угол при вершине не меньше ~4° (sin > 0.07) — исключает вырожденные и перекрученные ячейки
        bool Ok(Vec2 a, Vec2 b) => sign * Vec2.Cross(a, b) > 0.07 * a.Length * b.Length;
        bool Good(int i)
        {
            int i1 = (i + 1) % n;
            Vec2 p0 = cur[i], p1 = cur[i1], p2 = next[i1], p3 = next[i];
            return Ok(p1 - p0, p3 - p0) && Ok(p2 - p1, p0 - p1) && Ok(p3 - p2, p1 - p2) && Ok(p0 - p3, p2 - p3);
        }
        for (int it = 0; it < 150; it++)
        {
            var bad = new List<int>();
            for (int i = 0; i < m; i++) if (!Good(i)) bad.Add(i);
            if (bad.Count == 0) return;
            var mark = new HashSet<int>();
            int w = 1 + it / 25; // расширяем окно сглаживания при неудаче
            foreach (var i in bad) for (int k = -w; k <= w + 1; k++) mark.Add(closed ? ((i + k) % n + n) % n : Math.Clamp(i + k, 0, n - 1));
            var tmp = (Vec2[])next.Clone();
            foreach (var i in mark)
            {
                if (!closed && (i == 0 || i == n - 1)) continue;
                var pm = next[(i - 1 + n) % n]; var pp = next[(i + 1) % n];
                var t = (pp - pm).Normalized();
                // только касательный сдвиг к середине соседей, высота слоя сохраняется
                var shift = t * (Vec2.Dot((pm + pp) * 0.5 - next[i], t) * 0.5);
                double h = Vec2.Dist(next[i], cur[i]);
                tmp[i] = cur[i] + (next[i] + Clamp(shift, 0.8 * h) - cur[i]).Normalized() * h;
            }
            Array.Copy(tmp, next, n);
        }
    }

    private static Vec2 Clamp(Vec2 d, double max) { double l = d.Length; return l > max ? d * (max / l) : d; }
    /// <summary>Допустимый касательный сдвиг: у стенки (h ≪ шага) почти ноль — сохраняется ортогональность.</summary>
    private static double MaxShift(double h, double ds) => 0.3 * h * Math.Min(1, h / Math.Max(ds, 1e-300));

    private static void Redistribute(Vec2[] p, bool closed, double beta, Func<int, double> maxShift)
    {
        int n = p.Length, m = closed ? n : n - 1;
        var s = new double[m + 1];
        for (int i = 0; i < m; i++) s[i + 1] = s[i] + Vec2.Dist(p[i], p[(i + 1) % n]);
        double L = s[m];
        if (L <= 0) return;
        var src = (Vec2[])p.Clone();
        int seg = 0;
        for (int i = 1; i < (closed ? n : n - 1); i++)
        {
            double target = ((1 - beta) * s[i] / L + beta * (double)i / m) * L;
            while (seg < m - 1 && s[seg + 1] < target) seg++;
            double ds = s[seg + 1] - s[seg];
            double t = ds > 0 ? (target - s[seg]) / ds : 0;
            p[i] = src[i] + Clamp(Vec2.Lerp(src[seg], src[(seg + 1) % n], Math.Clamp(t, 0, 1)) - src[i], MaxShift(maxShift(i) / 0.3, 0.5 * Vec2.Dist(src[(i - 1 + n) % n], src[(i + 1) % n])));
        }
    }

    public static Vec2[] Normals(Vec2[] p, bool closed, bool left)
    {
        int n = p.Length;
        var nrm = new Vec2[n];
        for (int i = 0; i < n; i++)
        {
            Vec2 t;
            if (closed) t = (p[(i + 1) % n] - p[i]).Normalized() + (p[i] - p[(i - 1 + n) % n]).Normalized();
            else if (i == 0) t = p[1] - p[0];
            else if (i == n - 1) t = p[n - 1] - p[n - 2];
            else t = (p[i + 1] - p[i]).Normalized() + (p[i] - p[i - 1]).Normalized();
            if (t.LengthSq < 1e-30) t = closed ? p[(i + 1) % n] - p[(i - 1 + n) % n] : (i > 0 ? p[i] - p[i - 1] : p[1] - p[0]);
            t = t.Normalized();
            nrm[i] = left ? t.Perp() : -t.Perp();
        }
        return nrm;
    }
}
