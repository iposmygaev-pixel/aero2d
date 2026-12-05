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

    public string FarfieldZone { get; set; } = "farfield";
    public string InletZone { get; set; } = "inlet";
    public string OutletZone { get; set; } = "outlet";
    public string TopZone { get; set; } = "top";
    public string BottomZone { get; set; } = "bottom";
}

/// <summary>Неструктурированные треугольные и гибридные (призматический слой + треугольники) сетки.</summary>
public static class UnstructuredGenerator
{
    public static Mesh2D Generate(IReadOnlyList<BodyDef> bodies, UnstructuredMeshSettings s)
    {
        var mesher = new DelaunayMesher { MinAngleDeg = s.MinAngle, SmoothingPasses = s.SmoothingPasses };
        // Внешняя граница (обход против ч.с.)
        Polyline outer; Func<int, string> outerZones;
        if (s.Farfield == FarfieldShape.Circle)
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

        // Тела
        var surfaces = new List<Polyline>();
        var layerData = new List<(List<Vec2[]> Layers, string Zone)>();
        double hBodyMin = double.MaxValue;
        foreach (var b in bodies)
        {
            var surf = StructuredGenerator.ResampleAirfoil(b.Shape, s.SurfacePoints, s.SurfaceClustering);
            surfaces.Add(surf);
            if (s.PrismLayers && s.LayerCount > 0)
            {
                var heights = LayerMarching.GrowthHeights(s.FirstLayerHeight, s.LayerGrowth, s.LayerCount);
                var layers = LayerMarching.March(surf.Points, true, outwardLeft: false, heights, smoothing: 0.15);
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
        var tags = new Dictionary<long, string>(res.BoundaryTags);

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
        return new Mesh2D(nodes, cells, (a, b) => tags.TryGetValue(DelaunayMesher.Key(a, b), out var z) ? z : null);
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
