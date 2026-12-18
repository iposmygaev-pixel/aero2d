using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Conjugate;

/// <summary>
/// Сетка твёрдого тела: треугольники внутри контура зоны стенки, построенные по узлам граней этой зоны в сетке газа,
/// с необязательной круглой полостью. Грани контура при построении могут дробиться — каждая грань тела знает свою
/// «родительскую» грань газа (<see cref="SolidMesh.FluidFace"/>).
/// </summary>
public static class SolidMesher
{
    /// <summary>Имя зоны стенки полости в сетке тела.</summary>
    public const string CavityZone = "cavity";

    public static SolidMesh Build(Mesh2D fluid, SolidZone s)
    {
        var zone = fluid.FindZone(s.Zone) ?? throw new InvalidOperationException($"Твёрдое тело: нет зоны «{s.Zone}» в сетке");
        var loops = Loops(fluid, zone.Id);
        if (loops.Count == 0) throw new InvalidOperationException($"Твёрдое тело: у зоны «{s.Zone}» нет граней");
        var mesher = new DelaunayMesher { MinAngleDeg = 25, SmoothingPasses = 2 };
        var segFace = new List<int>(); // исходный сегмент → грань газа (−1 — полость)
        var bnd = new List<(Vec2 A, Vec2 B, double H)>();
        double area = 0; var centroid = new Vec2(0, 0);
        foreach (var loop in loops)
        {
            var pts = loop.Select(f => fluid.Nodes[fluid.FaceN0[f]]).ToList();
            mesher.AddLoop(new Polyline(pts, true), true, _ => s.Zone);
            segFace.AddRange(loop);
            foreach (var f in loop)
            {
                var a = fluid.Nodes[fluid.FaceN0[f]]; var b = fluid.Nodes[fluid.FaceN1[f]];
                bnd.Add((a, b, fluid.FaceLength[f]));
                double cr = Vec2.Cross(a, b);
                area += 0.5 * cr; centroid += (a + b) * (cr / 6);
            }
        }
        if (Math.Abs(area) < 1e-300) throw new InvalidOperationException($"Твёрдое тело: контур зоны «{s.Zone}» вырожден");
        centroid /= area;
        double hMean = bnd.Average(x => x.H);
        Vec2 cavityCenter = default;
        if (s.Cavity)
        {
            cavityCenter = double.IsFinite(s.CavityCenter.X) && double.IsFinite(s.CavityCenter.Y) ? s.CavityCenter : centroid;
            int n = Math.Max(16, (int)Math.Ceiling(2 * Math.PI * s.CavityRadius / hMean));
            var circle = new List<Vec2>(n);
            for (int i = 0; i < n; i++)
            {
                double t = 2 * Math.PI * i / n;
                circle.Add(cavityCenter + new Vec2(s.CavityRadius * Math.Cos(t), s.CavityRadius * Math.Sin(t)));
            }
            double gap = circle.Min(p => Distance(p, bnd));
            if (!loops.Any(l => Inside(cavityCenter, l.Select(f => fluid.Nodes[fluid.FaceN0[f]]).ToList())) || gap < 0.5 * hMean
                || circle.Any(p => !loops.Any(l => Inside(p, l.Select(f => fluid.Nodes[fluid.FaceN0[f]]).ToList()))))
                throw new InvalidOperationException($"Твёрдое тело «{s.Zone}»: полость выходит за контур тела или слишком близко к нему");
            mesher.AddLoop(new Polyline(circle, true), false, _ => CavityZone);
            for (int i = 0; i < n; i++) segFace.Add(-1);
            double hc = 2 * Math.PI * s.CavityRadius / n;
            for (int i = 0; i < n; i++) bnd.Add((circle[i], circle[(i + 1) % n], hc));
        }
        double cap = s.CellSize > 0 ? s.CellSize : double.PositiveInfinity;
        mesher.SizeFunction = p =>
        {
            double best = double.MaxValue, h = hMean;
            foreach (var (a, b, hs) in bnd)
            {
                double d = SegmentDistance(p, a, b);
                if (d < best) { best = d; h = hs; }
            }
            return Math.Min(cap, h + 0.3 * best);
        };
        var res = mesher.Generate();
        var mesh = new Mesh2D(res.Nodes, res.Triangles,
            (a, b) => res.BoundaryTags.TryGetValue(DelaunayMesher.Key(a, b), out var z) ? z : null);
        // грани тела → грани газа по цепочкам дроблёных сегментов
        var byEdge = new Dictionary<long, int>();
        for (int f = mesh.InternalFaceCount; f < mesh.FaceCount; f++) byEdge[DelaunayMesher.Key(mesh.FaceN0[f], mesh.FaceN1[f])] = f;
        var fluidFace = new int[mesh.FaceCount - mesh.InternalFaceCount];
        Array.Fill(fluidFace, -1);
        for (int i = 0; i < segFace.Count && i < res.SegmentChains.Count; i++)
        {
            if (segFace[i] < 0) continue;
            var chain = res.SegmentChains[i];
            for (int k = 0; k + 1 < chain.Length; k++)
            {
                if (!byEdge.TryGetValue(DelaunayMesher.Key(chain[k], chain[k + 1]), out int f))
                    throw new InvalidOperationException($"Твёрдое тело «{s.Zone}»: сетка тела не совпала с контуром");
                fluidFace[f - mesh.InternalFaceCount] = segFace[i];
            }
        }
        for (int f = mesh.InternalFaceCount; f < mesh.FaceCount; f++)
            if (mesh.Zones[mesh.FaceZoneId[f]].Name != CavityZone && fluidFace[f - mesh.InternalFaceCount] < 0)
                throw new InvalidOperationException($"Твёрдое тело «{s.Zone}»: грань контура без пары в сетке газа");
        return new SolidMesh(mesh, fluidFace, s.Cavity ? cavityCenter : null);
    }

    /// <summary>Замкнутые цепочки граней зоны (по узлам: конец грани — начало следующей).</summary>
    public static List<List<int>> Loops(Mesh2D m, int zoneId)
    {
        var faces = new List<int>();
        for (int f = m.InternalFaceCount; f < m.FaceCount; f++) if (m.FaceZoneId[f] == zoneId) faces.Add(f);
        var byStart = new Dictionary<int, int>();
        foreach (var f in faces)
            if (!byStart.TryAdd(m.FaceN0[f], f))
                throw new InvalidOperationException($"Твёрдое тело: контур зоны «{m.Zones[zoneId].Name}» ветвится");
        var used = new HashSet<int>();
        var loops = new List<List<int>>();
        foreach (var f0 in faces)
        {
            if (used.Contains(f0)) continue;
            var loop = new List<int>();
            int f = f0;
            while (used.Add(f))
            {
                loop.Add(f);
                if (!byStart.TryGetValue(m.FaceN1[f], out f))
                    throw new InvalidOperationException($"Твёрдое тело: контур зоны «{m.Zones[zoneId].Name}» не замкнут");
            }
            if (f != f0) throw new InvalidOperationException($"Твёрдое тело: контур зоны «{m.Zones[zoneId].Name}» не замкнут");
            loops.Add(loop);
        }
        return loops;
    }

    private static double Distance(Vec2 p, List<(Vec2 A, Vec2 B, double H)> segs)
    {
        double best = double.MaxValue;
        foreach (var (a, b, _) in segs) best = Math.Min(best, SegmentDistance(p, a, b));
        return best;
    }

    private static double SegmentDistance(Vec2 p, Vec2 a, Vec2 b)
    {
        var ab = b - a;
        double l2 = Vec2.Dot(ab, ab);
        double t = l2 > 0 ? Math.Clamp(Vec2.Dot(p - a, ab) / l2, 0, 1) : 0;
        return Vec2.Dist(p, a + ab * t);
    }

    private static bool Inside(Vec2 p, List<Vec2> poly)
    {
        bool inside = false;
        for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
            if ((poly[i].Y > p.Y) != (poly[j].Y > p.Y)
                && p.X < (poly[j].X - poly[i].X) * (p.Y - poly[i].Y) / (poly[j].Y - poly[i].Y) + poly[i].X)
                inside = !inside;
        return inside;
    }
}

/// <summary>Сетка твёрдого тела и пары граней: для граничной грани тела (номер − InternalFaceCount) — грань газа или −1.</summary>
public sealed record SolidMesh(Mesh2D Mesh, int[] FluidFace, Vec2? CavityCenter);
