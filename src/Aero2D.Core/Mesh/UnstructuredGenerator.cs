using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

public enum FarfieldShape { Circle, Rectangle }

public sealed class BodyDef
{
    public Polyline Shape { get; set; } = Airfoils.Naca("0012");
    public string Zone { get; set; } = "wall";
}

public sealed class UnstructuredMeshSettings
{
    public FarfieldShape Farfield { get; set; } = FarfieldShape.Circle;
    /// <summary>Радиус круга внешней границы / полуразмер прямоугольника.</summary>
    public double FarfieldRadius { get; set; } = 15;
    /// <summary>Для прямоугольника: границы области.</summary>
    public Vec2 RectMin { get; set; } = new(-10, -10);
    public Vec2 RectMax { get; set; } = new(20, 10);
    public Vec2 FarfieldCenter { get; set; } = new(0.5, 0);
    public int SurfacePoints { get; set; } = 160;
    public double SurfaceClustering { get; set; } = 1.0;
    public int FarfieldPoints { get; set; } = 64;
    /// <summary>Максимальный размер ячейки в дальнем поле.</summary>
    public double MaxCellSize { get; set; } = 1.5;
    /// <summary>Скорость роста размера ячейки от тела (dh/ds).</summary>
    public double GrowthRate { get; set; } = 0.15;
    public double MinAngle { get; set; } = 25;
    public int SmoothingPasses { get; set; } = 4;

    // --- Пристеночные призматические слои (гибридная сетка) ---
    public bool PrismLayers { get; set; } = false;
    public int LayerCount { get; set; } = 15;
    public double FirstLayerHeight { get; set; } = 1e-3;
    public double LayerGrowth { get; set; } = 1.2;
    /// <summary>Целевой y+ для первой ячейки (0 — высота задаётся вручную). Высота считается по опорным величинам.</summary>
    public double TargetYPlus { get; set; } = 0;
    /// <summary>Число слоёв подбирается так, чтобы верхний слой плавно переходил в треугольники.</summary>
    public bool AutoLayerCount { get; set; } = false;
    /// <summary>Отношение высоты последнего слоя к шагу по поверхности при автоматическом числе слоёв.</summary>
    public double TransitionRatio { get; set; } = 0.6;
    public int MaxLayers { get; set; } = 40;
    /// <summary>Ограничение толщины слоёв в узких зазорах (между телами, в вогнутостях) — слои не пересекаются.</summary>
    public bool ProximityLimit { get; set; } = true;

    public string FarfieldZone { get; set; } = "farfield";
    public string InletZone { get; set; } = "inlet";
    public string OutletZone { get; set; } = "outlet";
    public string TopZone { get; set; } = "top";
    public string BottomZone { get; set; } = "bottom";
}

/// <summary>
/// Внешняя граница, заданная явно (например, область решётки профилей): контур против часовой стрелки, зона каждого
/// отрезка (точки i → i+1) и пары периодических отрезков (b — копия a со сдвигом), которые делятся вместе.
/// </summary>
public sealed class OuterBoundary
{
    public required Polyline Loop { get; init; }
    public required Func<int, string> Zones { get; init; }
    public List<(int A, int B)> Links { get; init; } = new();
}

/// <summary>Неструктурированные треугольные и гибридные (призматический слой + треугольники) сетки.</summary>
public static class UnstructuredGenerator
{
    public static Mesh2D Generate(IReadOnlyList<BodyDef> bodies, UnstructuredMeshSettings s, OuterBoundary? boundary = null)
    {
        var mesher = new DelaunayMesher { MinAngleDeg = s.MinAngle, SmoothingPasses = s.SmoothingPasses };
        // Внешняя граница (обход против ч.с.)
        Polyline outer; Func<int, string> outerZones;
        if (boundary != null)
        {
            outer = boundary.Loop; outerZones = boundary.Zones;
        }
        else if (s.Farfield == FarfieldShape.Circle)
        {
            outer = Polyline.Circle(s.FarfieldCenter, s.FarfieldRadius, s.FarfieldPoints, "farfield");
            outerZones = _ => s.FarfieldZone;
        }
        else
        {
            var (mn, mx) = (s.RectMin, s.RectMax);
            double w = mx.X - mn.X, h = mx.Y - mn.Y;
            int nx = Math.Max(2, (int)Math.Round(s.FarfieldPoints * w / (2 * (w + h)))), ny = Math.Max(2, (int)Math.Round(s.FarfieldPoints * h / (2 * (w + h))));
            var pts = new List<Vec2>(); var zones = new List<string>();
            for (int i = 0; i < nx; i++) { pts.Add(new Vec2(mn.X + w * i / nx, mn.Y)); zones.Add(s.BottomZone); }
            for (int j = 0; j < ny; j++) { pts.Add(new Vec2(mx.X, mn.Y + h * j / ny)); zones.Add(s.OutletZone); }
            for (int i = 0; i < nx; i++) { pts.Add(new Vec2(mx.X - w * i / nx, mx.Y)); zones.Add(s.TopZone); }
            for (int j = 0; j < ny; j++) { pts.Add(new Vec2(mn.X, mx.Y - h * j / ny)); zones.Add(s.InletZone); }
            outer = new Polyline(pts, true, "farfield");
            outerZones = i => zones[i];
        }
        mesher.AddLoop(outer, true, outerZones);
        if (boundary != null) foreach (var (a, b) in boundary.Links) mesher.LinkSegments(a, b);

        // Тела
        var surfaces = new List<Polyline>();
        var layerData = new List<(List<Vec2[]> Layers, string Zone)>();
        double hBodyMin = double.MaxValue;
        var allSurf = bodies.Select(b => StructuredGenerator.ResampleAirfoil(b.Shape, s.SurfacePoints, s.SurfaceClustering)).ToList();
        CheckGeometry(allSurf, bodies.Select(b => b.Zone).ToList(), outer);
        for (int bi = 0; bi < bodies.Count; bi++)
        {
            var b = bodies[bi];
            var surf = allSurf[bi];
            surfaces.Add(surf);
            if (s.PrismLayers && s.LayerCount > 0)
            {
                int nl = s.AutoLayerCount ? AutoLayers(surf, s) : s.LayerCount;
                var heights = LayerMarching.GrowthHeights(s.FirstLayerHeight, s.LayerGrowth, nl);
                double[]? scale = s.ProximityLimit
                    ? ProximityScale(surf.Points, allSurf.Where((_, k) => k != bi).Select(p => p.Points).Append(outer.Points), heights.Sum())
                    : null;
                var layers = LayerMarching.March(surf.Points, true, outwardLeft: false, heights, smoothing: 0.15, pointScale: scale);
                layerData.Add((layers, b.Zone));
                var top = new Polyline(layers[^1], true, b.Shape.Name + "-layer");
                // Контур отверстия для треугольной части — по ч.с. не обязателен, Inside работает по чётности
                mesher.AddLoop(top, false, _ => "__layer_interface__");
                hBodyMin = Math.Min(hBodyMin, MeanSpacing(top));
            }
            else
            {
                mesher.AddLoop(surf, false, _ => b.Zone);
                hBodyMin = Math.Min(hBodyMin, MeanSpacing(surf));
            }
        }
        // Функция размера: линейный рост от поверхности тел до MaxCellSize
        var bodyPts = (layerData.Count > 0 ? layerData.Select(l => new Polyline(l.Layers[^1], true)) : surfaces)
            .SelectMany(pl => SpacingSamples(pl)).ToArray();
        mesher.SizeFunction = p =>
        {
            double h = s.MaxCellSize;
            foreach (var (q, h0) in bodyPts) h = Math.Min(h, h0 + s.GrowthRate * Vec2.Dist(p, q));
            return h;
        };
        mesher.MinLength = hBodyMin * 0.05;
        var res = mesher.Generate();

        var nodes = res.Nodes;
        var cells = new List<int[]>(res.Triangles);
        var tags = EdgeKey.Map(res.BoundaryTags);

        // Призматические слои: добавить четырёхугольники, сшить с треугольниками по цепочкам сегментов
        if (layerData.Count > 0)
        {
            int loopIdx = 0, segBase = outer.Points.Count; // цепочки: сначала внешняя граница, затем тела
            foreach (var (layers, zone) in layerData)
            {
                int ni = layers[0].Length, nj = layers.Count;
                var id = new int[nj, ni];
                // Верхний слой: узлы из триангуляции (начала цепочек сегментов)
                for (int i = 0; i < ni; i++) id[nj - 1, i] = res.SegmentChains[segBase + i][0];
                for (int j = 0; j < nj - 1; j++)
                    for (int i = 0; i < ni; i++) { id[j, i] = nodes.Count; nodes.Add(layers[j][i]); }
                for (int j = 0; j < nj - 1; j++)
                    for (int i = 0; i < ni; i++)
                    {
                        int i1 = (i + 1) % ni;
                        var cell = new List<int> { id[j, i], id[j, i1] };
                        if (j == nj - 2)
                        {
                            // верхнее ребро — цепочка от id[top,i] до id[top,i1], добавляем в обратном порядке
                            var chain = res.SegmentChains[segBase + i];
                            for (int k = chain.Length - 1; k >= 0; k--) cell.Add(chain[k]);
                        }
                        else { cell.Add(id[j + 1, i1]); cell.Add(id[j + 1, i]); }
                        cells.Add(cell.ToArray());
                    }
                for (int i = 0; i < ni; i++) tags[DelaunayMesher.Key(id[0, i], id[0, (i + 1) % ni])] = zone;
                segBase += ni; loopIdx++;
            }
        }
        var mesh = new Mesh2D(nodes, cells, (a, b) => tags.TryGetValue(DelaunayMesher.Key(a, b), out var z) ? z : null);
        // каждая граничная грань должна лежать на заданном контуре: иначе триангуляция области не удалась
        if (mesh.Zones.Any(z => z.Name == Mesh2D.DefaultZone && mesh.ZoneFaces(z.Id).Any()))
            throw new InvalidOperationException("Сетка построена с границей вне заданных контуров (перекрытие тел или самопересечение контура). Проверьте геометрию.");
        return mesh;
    }

    /// <summary>
    /// Проверка геометрии до построения: контуры тел не самопересекаются, не пересекают друг друга и внешнюю границу,
    /// одно тело не лежит внутри другого, все тела внутри внешней границы. Иначе триангуляция даёт мусорную сетку.
    /// </summary>
    public static void CheckGeometry(IReadOnlyList<Polyline> bodies, IReadOnlyList<string> names, Polyline outer)
    {
        for (int i = 0; i < bodies.Count; i++)
        {
            if (SelfIntersects(bodies[i])) throw new InvalidOperationException($"Контур тела «{names[i]}» самопересекается");
            if (!bodies[i].Points.All(outer.Contains) || Intersect(bodies[i], outer))
                throw new InvalidOperationException($"Тело «{names[i]}» выходит за внешнюю границу области: увеличьте её размер");
            for (int j = 0; j < i; j++)
            {
                if (Intersect(bodies[i], bodies[j]))
                    throw new InvalidOperationException($"Тела «{names[j]}» и «{names[i]}» пересекаются: раздвиньте их (для закрылка — увеличьте зазор)");
                if (bodies[j].Contains(bodies[i].Points[0]) || bodies[i].Contains(bodies[j].Points[0]))
                    throw new InvalidOperationException($"Одно из тел «{names[j]}», «{names[i]}» лежит внутри другого");
            }
        }
    }

    /// <summary>Пересекаются ли отрезки контуров (с отсевом по габаритам).</summary>
    public static bool Intersect(Polyline a, Polyline b)
    {
        var (amin, amax) = a.Bounds(); var (bmin, bmax) = b.Bounds();
        if (amax.X < bmin.X || bmax.X < amin.X || amax.Y < bmin.Y || bmax.Y < amin.Y) return false;
        for (int i = 0; i < a.SegmentCount; i++)
        {
            var (p, q) = a.Segment(i);
            if (Math.Max(p.X, q.X) < bmin.X || Math.Min(p.X, q.X) > bmax.X || Math.Max(p.Y, q.Y) < bmin.Y || Math.Min(p.Y, q.Y) > bmax.Y) continue;
            for (int j = 0; j < b.SegmentCount; j++)
            {
                var (r, t) = b.Segment(j);
                if (SegmentsCross(p, q, r, t)) return true;
            }
        }
        return false;
    }

    /// <summary>Самопересечение замкнутого контура (соседние отрезки не проверяются).</summary>
    public static bool SelfIntersects(Polyline a)
    {
        int n = a.SegmentCount;
        for (int i = 0; i < n; i++)
        {
            var (p, q) = a.Segment(i);
            for (int j = i + 2; j < n; j++)
            {
                if (i == 0 && j == n - 1) continue;
                var (r, t) = a.Segment(j);
                if (SegmentsCross(p, q, r, t)) return true;
            }
        }
        return false;
    }

    /// <summary>Отрезки pq и rt имеют общую точку (включая касание концом).</summary>
    public static bool SegmentsCross(Vec2 p, Vec2 q, Vec2 r, Vec2 t)
    {
        double d1 = Vec2.Cross(q - p, r - p), d2 = Vec2.Cross(q - p, t - p), d3 = Vec2.Cross(t - r, p - r), d4 = Vec2.Cross(t - r, q - r);
        if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) return true;
        static bool On(Vec2 a, Vec2 b, Vec2 c, double d) =>
            d == 0 && Math.Min(a.X, b.X) <= c.X && c.X <= Math.Max(a.X, b.X) && Math.Min(a.Y, b.Y) <= c.Y && c.Y <= Math.Max(a.Y, b.Y);
        return On(p, q, r, d1) || On(p, q, t, d2) || On(r, t, p, d3) || On(r, t, q, d4);
    }

    /// <summary>Число слоёв: последний слой ≈ TransitionRatio × медианный шаг по поверхности.</summary>
    public static int AutoLayers(Polyline surf, UnstructuredMeshSettings s)
    {
        var ds = new List<double>();
        for (int i = 0; i < surf.Points.Count; i++) ds.Add(Vec2.Dist(surf.Points[i], surf.Points[(i + 1) % surf.Points.Count]));
        ds.Sort();
        double target = s.TransitionRatio * ds[ds.Count / 2];
        double g = Math.Max(s.LayerGrowth, 1.01), h1 = Math.Max(s.FirstLayerHeight, 1e-12);
        int n = target > h1 ? (int)Math.Ceiling(Math.Log(target / h1) / Math.Log(g)) + 1 : 1;
        return Math.Clamp(n, 3, Math.Max(3, s.MaxLayers));
    }

    /// <summary>
    /// Множители толщины слоёв по точкам поверхности: расстояние до других тел и внешней границы, луч по нормали до своей поверхности (вогнутости); толщина слоёв не больше 40 % зазора. Множители сглажены вдоль контура.
    /// </summary>
    public static double[]? ProximityScale(IReadOnlyList<Vec2> surf, IEnumerable<IReadOnlyList<Vec2>> others, double thickness)
    {
        int n = surf.Count;
        var pts = surf.ToArray();
        var nrm = LayerMarching.Normals(pts, true, false);
        var segs = new List<(Vec2 A, Vec2 B)>();
        foreach (var o in others) for (int i = 0; i < o.Count; i++) segs.Add((o[i], o[(i + 1) % o.Count]));
        var s0 = new double[n];
        bool any = false;
        for (int i = 0; i < n; i++)
        {
            double gap = double.MaxValue;
            var p = pts[i]; var d = nrm[i];
            // другие тела и внешняя граница — по кратчайшему расстоянию (надёжно и при косом сближении слоёв)
            foreach (var (a, b) in segs) gap = Math.Min(gap, Vec2.Dist(p, Closest(p, a, b)));
            // своя поверхность, кроме соседних сегментов
            for (int k = 0; k < n; k++)
            {
                int k1 = (k + 1) % n;
                if (k == i || k1 == i || k == (i - 1 + n) % n || k1 == (i + 1) % n) continue;
                gap = Math.Min(gap, Ray(p, d, pts[k], pts[k1]));
            }
            s0[i] = gap < double.MaxValue ? Math.Min(1, 0.4 * gap / Math.Max(thickness, 1e-300)) : 1;
            if (s0[i] < 1) any = true;
        }
        if (!any) return null;
        var sc = (double[])s0.Clone();
        for (int pass = 0; pass < 30; pass++)
        {
            var t = (double[])sc.Clone();
            for (int i = 0; i < n; i++) t[i] = Math.Min(s0[i], 0.5 * sc[i] + 0.25 * (sc[(i - 1 + n) % n] + sc[(i + 1) % n]));
            sc = t;
        }
        return sc;
    }

    private static Vec2 Closest(Vec2 p, Vec2 a, Vec2 b)
    {
        var d = b - a;
        double t = d.LengthSq > 0 ? Math.Clamp(Vec2.Dot(p - a, d) / d.LengthSq, 0, 1) : 0;
        return a + d * t;
    }

    /// <summary>Расстояние вдоль луча p + t·d (t &gt; 0) до отрезка ab; MaxValue — нет пересечения.</summary>
    private static double Ray(Vec2 p, Vec2 d, Vec2 a, Vec2 b)
    {
        var e = b - a;
        double den = Vec2.Cross(d, e);
        if (Math.Abs(den) < 1e-300) return double.MaxValue;
        var w = a - p;
        double t = Vec2.Cross(w, e) / den, u = Vec2.Cross(w, d) / den;
        return t > 1e-12 && u >= 0 && u <= 1 ? t : double.MaxValue;
    }

    private static double MeanSpacing(Polyline p) => p.Length / p.SegmentCount;

    private static IEnumerable<(Vec2, double)> SpacingSamples(Polyline p)
    {
        int n = p.Points.Count;
        for (int i = 0; i < n; i++)
        {
            double h = 0.5 * (Vec2.Dist(p.Points[i], p.Points[(i + 1) % n]) + Vec2.Dist(p.Points[i], p.Points[(i - 1 + n) % n]));
            yield return (p.Points[i], h);
        }
    }
}
