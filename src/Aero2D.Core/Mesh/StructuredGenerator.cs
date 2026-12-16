using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

public sealed class StructuredMeshSettings
{
    /// <summary>Число точек по поверхности тела (для C-сетки — по профилю).</summary>
    public int SurfacePoints { get; set; } = 160;
    /// <summary>Число слоёв по нормали.</summary>
    public int NormalLayers { get; set; } = 64;
    /// <summary>Высота первой пристеночной ячейки (в единицах хорды).</summary>
    public double FirstCellHeight { get; set; } = 1e-3;
    /// <summary>Расстояние до внешней границы (в хордах).</summary>
    public double FarfieldDistance { get; set; } = 20;
    /// <summary>Длина следа за задней кромкой для C-сетки (в хордах).</summary>
    public double WakeLength { get; set; } = 20;
    /// <summary>Точек вдоль следа (для C-сетки).</summary>
    public int WakePoints { get; set; } = 40;
    /// <summary>Сгущение к кромкам (0 — равномерно, 1 — косинус).</summary>
    public double EdgeClustering { get; set; } = 1.0;
    public double Smoothing { get; set; } = 0.35;
    public string WallZone { get; set; } = "wall";
    public string FarfieldZone { get; set; } = "farfield";
    public string OutletZone { get; set; } = "outlet";
}

/// <summary>Структурированные O- и C-сетки вокруг одиночного тела.</summary>
public static class StructuredGenerator
{
    /// <summary>Перераспределение точек контура профиля с косинусным сгущением к передней и задней кромке.</summary>
    public static Polyline ResampleAirfoil(Polyline body, int n, double clustering)
    {
        var b = body.SignedArea < 0 ? body.Reversed() : body;
        // Начать с точки задней кромки (макс. x)
        int te = 0;
        for (int i = 1; i < b.Points.Count; i++) if (b.Points[i].X > b.Points[te].X) te = i;
        var pts = b.Points.Skip(te).Concat(b.Points.Take(te)).ToList();
        var shifted = new Polyline(pts, true, b.Name);
        // Двойной косинус: сгущение к TE (t=0,1) и к LE (t≈0.5 по длине дуги)
        // На каждой стороне u: 0 — задняя кромка, 1 — носок. Сильное сгущение к носку (касательная 0),
        // умеренное к задней кромке (шаг ≈ teRatio от равномерного), чтобы не вырождались ячейки у кромки.
        double teRatio = 1 - 0.75 * clustering;
        double a = 1 - teRatio / (Math.PI / 2);
        Func<double, double> side = u => a * Airfoils.CosineSpacing(u) + (1 - a) * Math.Sin(Math.PI * u / 2);
        Func<double, double> dist = t => t < 0.5 ? 0.5 * side(2 * t) : 1 - 0.5 * side(2 - 2 * t);
        // Носок — посередине по длине дуги лишь приближённо; найдём долю дуги до мин. x
        var s = shifted.ArcLengths();
        int le = 0; for (int i = 1; i < pts.Count; i++) if (pts[i].X < pts[le].X) le = i;
        double fLe = s[le] / s[^1];
        Func<double, double> dist2 = t =>
        {
            double v = dist(t);
            return v < 0.5 ? v / 0.5 * fLe : fLe + (v - 0.5) / 0.5 * (1 - fLe);
        };
        // Открытая кривая TE→…→TE: естественный сплайн не скругляет острую заднюю кромку
        var open = new Polyline(pts.Append(pts[0]), false, b.Name);
        var res = open.Resample(n + 1, dist2).Points;
        res.RemoveAt(res.Count - 1);
        return new Polyline(res, true, b.Name);
    }

    public static Mesh2D OGrid(Polyline body, StructuredMeshSettings s)
    {
        var surf = ResampleAirfoil(body, s.SurfacePoints, s.EdgeClustering);
        var heights = LayerMarching.GeometricHeights(s.FirstCellHeight, s.FarfieldDistance, s.NormalLayers);
        var (bmin, bmax) = surf.Bounds();
        double chord = Math.Max(bmax.X - bmin.X, bmax.Y - bmin.Y);
        var center = (bmin + bmax) * 0.5;
        double R = s.FarfieldDistance + 0.5 * chord;
        Vec2[] Outer(Vec2[] top, double[] f)
        {
            double th0 = Math.Atan2(top[0].Y - center.Y, top[0].X - center.X);
            int n = f.Length;
            return f.Select((g, i) => { double u = 0.4 * g + 0.6 * i / (double)n; return center + new Vec2(Math.Cos(th0 + 2 * Math.PI * u), Math.Sin(th0 + 2 * Math.PI * u)) * R; }).ToArray();
        }
        var layers = EllipticLayers(surf.Points.ToArray(), true, false, heights, Outer, null, chord, s.Smoothing);
        int ni = surf.Points.Count, nj = layers.Count;
        var nodes = new List<Vec2>(ni * nj);
        foreach (var l in layers) nodes.AddRange(l);
        int Id(int i, int j) => j * ni + (i % ni);
        var cells = new List<int[]>();
        for (int j = 0; j < nj - 1; j++)
            for (int i = 0; i < ni; i++)
                cells.Add(new[] { Id(i, j), Id(i + 1, j), Id(i + 1, j + 1), Id(i, j + 1) });
        string? Tag(int a, int b)
        {
            int ja = a / ni, jb = b / ni;
            if (ja == 0 && jb == 0) return s.WallZone;
            if (ja == nj - 1 && jb == nj - 1) return s.FarfieldZone;
            return null;
        }
        return new Mesh2D(nodes, cells, Tag);
    }

    /// <summary>C-сетка: профиль с острой задней кромкой + разрез вдоль следа.</summary>
    public static Mesh2D CGrid(Polyline body, StructuredMeshSettings s)
    {
        var surf = ResampleAirfoil(body, s.SurfacePoints, s.EdgeClustering).Points; // от TE по верху (против ч.с.)
        // Замкнуть заднюю кромку: точка 0 — TE
        var te = surf[0];
        // Направление следа — биссектриса задней кромки
        var dirUp = (surf[1] - te).Normalized(); var dirLo = (surf[^1] - te).Normalized();
        var wakeDir = -(dirUp + dirLo).Normalized();
        if (wakeDir.LengthSq < 0.5) wakeDir = new Vec2(1, 0);
        // Шаг следа: первая ячейка ≈ шагу на кромке, геометрический рост
        double ds0 = Math.Max(Vec2.Dist(surf[0], surf[1]), 1e-4);
        var wh = LayerMarching.GeometricHeights(ds0, s.WakeLength, s.WakePoints);
        var wake = new List<Vec2>(); var acc = 0.0;
        foreach (var h in wh) { acc += h; wake.Add(te + wakeDir * acc); }
        // C-кривая: след снизу (от дальнего конца к TE), профиль по ч.с. (TE→низ→носок→верх→TE), след сверху
        // Профиль хранится против ч.с. (TE→верх→носок→низ); для марша вправо-нормали наружу обходим по ч.с.
        var foilCw = new List<Vec2> { te };
        for (int i = surf.Count - 1; i >= 1; i--) foilCw.Add(surf[i]);
        foilCw.Add(te);
        // Обход по ч.с.: от TE по нижней стороне... проверим: surf против ч.с. начинается с TE и идёт по верху,
        // значит обратный порядок идёт по низу к носку и вверх по верху. Наружу — левая нормаль.
        var curve = new List<Vec2>();
        for (int k = wake.Count - 1; k >= 0; k--) curve.Add(wake[k]);
        int teLow = curve.Count; // индекс TE (нижняя ветвь)
        curve.AddRange(foilCw);
        int teUp = curve.Count - 1;
        curve.AddRange(wake);
        // Нормаль левая при обходе: нижний след идёт к TE в направлении -wakeDir, левая нормаль = вниз? Проверка:
        // направление обхода (-1,0), левая нормаль (0,-1) — вниз, наружу. Верно.
        var heights = LayerMarching.GeometricHeights(s.FirstCellHeight, s.FarfieldDistance, s.NormalLayers);
        var endLo = -wakeDir.Perp(); var endUp = wakeDir.Perp();
        var (bmin, bmax) = new Polyline(surf, true).Bounds();
        double chord = Math.Max(bmax.X - bmin.X, bmax.Y - bmin.Y);
        double R = s.FarfieldDistance + 0.5 * chord;
        double xc = te.X, yc = te.Y;
        int teLowC = teLow, teUpC = teUp;
        Vec2[] Outer(Vec2[] top, double[] f)
        {
            // След ↔ горизонтальные прямые, профиль ↔ полуокружность с центром в задней кромке
            int n = top.Length;
            var o = new Vec2[n];
            double xOut = Math.Max(top[0].X, top[n - 1].X);
            // След: доля дуги, смешанная с равномерной по индексу (иначе линии скапливаются в углу)
            for (int i = 0; i <= teLowC; i++)
            {
                double u = 0.6 * (f[teLowC] - f[i]) / f[teLowC] + 0.4 * (double)(teLowC - i) / teLowC;
                o[i] = new Vec2(xc + (xOut - xc) * u, yc - R);
            }
            for (int i = teUpC; i < n; i++)
            {
                double u = 0.6 * (f[i] - f[teUpC]) / (1 - f[teUpC]) + 0.4 * (double)(i - teUpC) / (n - 1 - teUpC);
                o[i] = new Vec2(xc + (xOut - xc) * u, yc + R);
            }
            double a0 = f[teLowC], a1 = f[teUpC];
            for (int i = teLowC + 1; i < teUpC; i++)
            {
                double u = 0.4 * (f[i] - a0) / (a1 - a0) + 0.6 * (double)(i - teLowC) / (teUpC - teLowC);
                double th = -Math.PI / 2 - Math.PI * u;
                o[i] = new Vec2(xc + R * Math.Cos(th), yc + R * Math.Sin(th));
            }
            return o;
        }
        // Номер столбца следа, считая от задней кромки (0 — не след): в следе высота первой ячейки растёт
        var wakeCol = new int[curve.Count];
        for (int i = 0; i < teLow; i++) wakeCol[i] = teLow - i;
        for (int i = teUp + 1; i < curve.Count; i++) wakeCol[i] = i - teUp;
        var layers = EllipticLayers(curve.ToArray(), false, true, heights, Outer, (endLo, endUp), chord, s.Smoothing, wakeCol);
        // Верхняя ветвь следа на j=0 совпадает с нижней — объединяем узлы
        int ni = curve.Count, nj = layers.Count;
        var nodes = new List<Vec2>();
        var id = new int[nj, ni];
        for (int j = 0; j < nj; j++)
            for (int i = 0; i < ni; i++)
            {
                if (j == 0 && i >= teUp) { id[j, i] = id[0, teLow - (i - teUp)]; continue; }
                id[j, i] = nodes.Count; nodes.Add(layers[j][i]);
            }
        var cells = new List<int[]>();
        for (int j = 0; j < nj - 1; j++)
            for (int i = 0; i < ni - 1; i++)
                cells.Add(new[] { id[j, i], id[j + 1, i], id[j + 1, i + 1], id[j, i + 1] });
        var wallSet = EdgeKey.Set();
        for (int i = teLow; i < teUp; i++) wallSet.Add(Key(id[0, i], id[0, i + 1]));
        var outletSet = EdgeKey.Set();
        for (int j = 0; j < nj - 1; j++) { outletSet.Add(Key(id[j, 0], id[j + 1, 0])); outletSet.Add(Key(id[j, ni - 1], id[j + 1, ni - 1])); }
        string? Tag(int a, int b)
        {
            long k = Key(a, b);
            if (wallSet.Contains(k)) return s.WallZone;
            if (outletSet.Contains(k)) return s.OutletZone;
            return s.FarfieldZone;
        }
        return new Mesh2D(nodes, cells, Tag);
    }

    /// <summary>
    /// Тонкий пристеночный слой строится маршем по нормалям (ортогональность у стенки),
    /// остальная часть — эллиптическим генератором Уинслоу с управляющей функцией сгущения по η.
    /// </summary>
    private static List<Vec2[]> EllipticLayers(Vec2[] curve, bool closed, bool left, double[] heights,
        Func<Vec2[], double[], Vec2[]> outer, (Vec2, Vec2)? ends, double chord, double smoothing, int[]? wakeColumn = null)
    {
        int L = heights.Length, n = curve.Length;
        double lim = Math.Max(0.02 * chord, 3 * heights[0]);
        int jFix = 0; double acc = 0;
        while (jFix < L - 2 && acc + heights[jFix] <= lim) { acc += heights[jFix]; jFix++; }
        jFix = Math.Max(1, Math.Min(jFix, L - 2));
        var layers = LayerMarching.March(curve, closed, left, heights[..jFix], 0.0, ends);
        if (wakeColumn != null) RelaxWakeLayers(layers, heights, jFix, wakeColumn);
        var top = layers[^1];
        // Доли длины дуги верхнего пристеночного слоя
        int m = closed ? n : n - 1;
        var sArc = new double[m + 1];
        for (int i = 0; i < m; i++) sArc[i + 1] = sArc[i] + Vec2.Dist(top[i], top[(i + 1) % n]);
        var f = new double[n];
        for (int i = 0; i < n; i++) f[i] = sArc[i] / sArc[m];
        var o = outer(top, f);
        // Начальное приближение: интерполяция между пристеночным слоем и внешней границей
        var cum = new double[L + 1];
        for (int j = 0; j < L; j++) cum[j + 1] = cum[j] + heights[j];
        for (int j = jFix + 1; j <= L; j++)
        {
            double t = (cum[j] - cum[jFix]) / (cum[L] - cum[jFix]);
            layers.Add(Enumerable.Range(0, n).Select(i => Vec2.Lerp(top[i], o[i], t)).ToArray());
        }
        // Функции управления по начальной алгебраической сетке: φ, ψ подбираются так, чтобы она точно
        // удовлетворяла уравнениям α(x_ξξ+φx_ξ) − 2βx_ξη + γ(x_ηη+ψx_η) = 0. Затем поля φ, ψ сглаживаются —
        // решение сохраняет распределение шагов (и непрерывность высот на стыке с пристеночными слоями),
        // а изломы линий сетки убираются.
        var phi = new double[L + 1][]; var psi = new double[L + 1][];
        for (int j = 0; j <= L; j++) { phi[j] = new double[n]; psi[j] = new double[n]; }
        int iLo = closed ? 0 : 1, iHi = closed ? n - 1 : n - 2;
        for (int j = jFix + 1; j < L; j++)
        {
            var row = layers[j]; var dn = layers[j - 1]; var up = layers[j + 1];
            for (int i = iLo; i <= iHi; i++)
            {
                int im = (i - 1 + n) % n, ip = (i + 1) % n;
                var xi = (row[ip] - row[im]) * 0.5; var eta = (up[i] - dn[i]) * 0.5;
                var xixi = row[ip] + row[im] - row[i] * 2; var etaeta = up[i] + dn[i] - row[i] * 2;
                var xie = (up[ip] - dn[ip] - up[im] + dn[im]) * 0.25;
                double al = eta.LengthSq, be = Vec2.Dot(xi, eta), ga = xi.LengthSq;
                var R = xixi * al - xie * (2 * be) + etaeta * ga;
                // [x_ξ x_η]·[αφ; γψ] = −R
                double det = Vec2.Cross(xi, eta);
                if (Math.Abs(det) < 1e-300) continue;
                double u = Vec2.Cross(-1 * R, eta) / det, v = Vec2.Cross(xi, -1 * R) / det;
                phi[j][i] = u / Math.Max(al, 1e-300);
                psi[j][i] = v / Math.Max(ga, 1e-300);
            }
        }
        // сглаживание функций управления (по ξ и η)
        for (int pass = 0; pass < 20; pass++)
        {
            for (int j = jFix + 1; j < L; j++)
            {
                var a0 = (double[])phi[j].Clone(); var b0 = (double[])psi[j].Clone();
                for (int i = iLo; i <= iHi; i++)
                {
                    int im = (i - 1 + n) % n, ip = (i + 1) % n;
                    if (!closed) { im = Math.Max(im, iLo); ip = Math.Min(ip, iHi); }
                    phi[j][i] = 0.25 * a0[im] + 0.5 * a0[i] + 0.25 * a0[ip];
                    psi[j][i] = 0.25 * b0[im] + 0.5 * b0[i] + 0.25 * b0[ip];
                }
            }
        }
        Winslow(layers, closed, jFix + 1, L - 1, phi, psi, chord);
        return layers;
    }

    /// <summary>Рост высоты первой ячейки за столбец следа.</summary>
    private const double WakeFirstCellGrowth = 1.25;

    /// <summary>
    /// В следе C-сетки пристеночное сгущение не нужно: без этого высота первой ячейки остаётся равной пристеночной
    /// до выходной границы (удлинение до 10⁶), и перенос вдоль следа идёт крошечными локальными шагами — решатель
    /// (особенно с моделью турбулентности) практически не сходится. Высота первой ячейки растёт от задней кромки
    /// геометрически до равномерного шага пристеночного блока; толщина блока не меняется.
    /// </summary>
    private static void RelaxWakeLayers(List<Vec2[]> layers, double[] heights, int jFix, int[] wakeColumn)
    {
        double total = 0;
        for (int j = 0; j < jFix; j++) total += heights[j];
        double cap = total / jFix;
        var s = new double[jFix + 1];
        var col = new Vec2[jFix + 1];
        for (int i = 0; i < wakeColumn.Length; i++)
        {
            int k = wakeColumn[i];
            if (k <= 0) continue;
            double h1 = Math.Min(heights[0] * Math.Pow(WakeFirstCellGrowth, k), cap);
            if (h1 <= heights[0]) continue;
            for (int j = 0; j <= jFix; j++) col[j] = layers[j][i];
            for (int j = 0; j < jFix; j++) s[j + 1] = s[j] + Vec2.Dist(col[j], col[j + 1]);
            double len = s[jFix];
            var nh = LayerMarching.GeometricHeights(h1 * len / total, len, jFix);
            double acc = 0; int seg = 0;
            for (int j = 1; j < jFix; j++)
            {
                acc += nh[j - 1];
                while (seg < jFix - 1 && s[seg + 1] < acc) seg++;
                double t = (acc - s[seg]) / Math.Max(s[seg + 1] - s[seg], 1e-300);
                layers[j][i] = Vec2.Lerp(col[seg], col[seg + 1], Math.Clamp(t, 0, 1));
            }
        }
    }

    /// <summary>Итерации Гаусса–Зейделя для уравнений Уинслоу на свободных слоях j0..j1.</summary>
    private static void Winslow(List<Vec2[]> x, bool periodic, int j0, int j1, double[][] phi, double[][] psi, double scale, int maxIter = 2000)
    {
        int n = x[0].Length;
        int i0 = periodic ? 0 : 1, i1 = periodic ? n - 1 : n - 2;
        double tol = 2e-7 * scale;
        for (int it = 0; it < maxIter; it++)
        {
            double maxd = 0;
            for (int j = j0; j <= j1; j++)
            {
                var row = x[j]; var dn = x[j - 1]; var up = x[j + 1];
                for (int i = i0; i <= i1; i++)
                {
                    int im = (i - 1 + n) % n, ip = (i + 1) % n;
                    var xi = (row[ip] - row[im]) * 0.5;
                    var eta = (up[i] - dn[i]) * 0.5;
                    double a = eta.LengthSq, b = Vec2.Dot(xi, eta), g = xi.LengthSq;
                    var xie = (up[ip] - dn[ip] - up[im] + dn[im]) * 0.25;
                    var num = (row[ip] + row[im] + xi * phi[j][i]) * a - xie * (2 * b) + (up[i] + dn[i] + eta * psi[j][i]) * g;
                    var p = num / (2 * (a + g));
                    var np = row[i] + (p - row[i]) * 1.5;
                    maxd = Math.Max(maxd, Vec2.Dist(np, row[i]));
                    row[i] = np;
                }
            }
            if (maxd < tol) break;
        }
    }

    /// <summary>Прямоугольная структурированная сетка канала (для тестов и задач во внутренних течениях).</summary>
    public static Mesh2D Rectangle(Vec2 min, Vec2 max, int nx, int ny, double yGrowth = 1.0,
        string left = "inlet", string right = "outlet", string bottom = "bottom", string top = "top", Func<double, double>? bottomShape = null,
        double cluster = 0)
    {
        var nodes = new List<Vec2>();
        double[] ys = new double[ny + 1];
        if (cluster > 0) for (int j = 0; j <= ny; j++) ys[j] = TanhCluster((double)j / ny, cluster);
        else if (Math.Abs(yGrowth - 1) < 1e-12) for (int j = 0; j <= ny; j++) ys[j] = (double)j / ny;
        else { double s = 0; var h = new double[ny]; for (int j = 0; j < ny; j++) { h[j] = Math.Pow(yGrowth, j); s += h[j]; } double a = 0; for (int j = 0; j < ny; j++) { ys[j] = a / s; a += h[j]; } ys[ny] = 1; }
        for (int j = 0; j <= ny; j++)
            for (int i = 0; i <= nx; i++)
            {
                double xi = (double)i / nx;
                double x = min.X + (max.X - min.X) * (cluster > 0 ? TanhCluster(xi, cluster) : xi);
                double yb = min.Y + (bottomShape?.Invoke(x) ?? 0);
                nodes.Add(new Vec2(x, yb + (max.Y - yb) * ys[j]));
            }
        int Id(int i, int j) => j * (nx + 1) + i;
        var cells = new List<int[]>();
        for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) cells.Add(new[] { Id(i, j), Id(i + 1, j), Id(i + 1, j + 1), Id(i, j + 1) });
        string? Tag(int a, int b)
        {
            int ia = a % (nx + 1), ja = a / (nx + 1), ib = b % (nx + 1), jb = b / (nx + 1);
            if (ia == 0 && ib == 0) return left;
            if (ia == nx && ib == nx) return right;
            if (ja == 0 && jb == 0) return bottom;
            return top;
        }
        return new Mesh2D(nodes, cells, Tag);
    }

    /// <summary>
    /// Симметричное сгущение к обоим концам отрезка [0, 1]: s(ξ) = ½·(1 + tanh(δ·(ξ − ½))/tanh(δ/2)), δ — параметр
    /// (δ → 0 — равномерно; δ = 3 — шаг у стенки в ~3.3 раза меньше равномерного).
    /// </summary>
    public static double TanhCluster(double xi, double delta) =>
        delta > 1e-9 ? 0.5 * (1 + Math.Tanh(delta * (xi - 0.5)) / Math.Tanh(0.5 * delta)) : xi;

    internal static long Key(int a, int b) => EdgeKey.Of(a, b);
}
