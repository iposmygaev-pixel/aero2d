using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Design;

/// <summary>
/// Параметры формы тела — «горбы» Хикса–Хенна на верхней и нижней сторонах: смещение узла стенки по нормали
/// Σ aₖ·bₖ(x̂), bₖ(x̂) = sin⁴(π·x̂^(ln 0.5 / ln hₖ)), x̂ — положение вдоль хорды, hₖ — положение максимума горба.
/// Носок и задняя кромка неподвижны. Объёмная сетка следует за стенкой по обратным расстояниям (IDW):
/// δ(x) = Σ wᵢ δᵢ / Σ wᵢ, wᵢ = |x − xᵢ|⁻³ по узлам всех границ (неподвижные границы — с нулевым смещением).
/// Связность сетки не меняется, поэтому решение переносится на новую форму без интерполяции.
/// </summary>
public sealed class ShapeParameterization
{
    public Mesh2D BaseMesh { get; }
    public string Zone { get; }
    /// <summary>Горбов на каждой стороне.</summary>
    public int BumpsPerSide { get; }
    public int Count => 2 * BumpsPerSide;

    /// <summary>Узлы стенки, их внешние (в жидкость) нормали, x̂ и сторона (true — верхняя).</summary>
    public int[] WallNodes { get; }
    public Vec2[] Normals { get; }
    public double[] ChordPosition { get; }
    public bool[] Upper { get; }
    public Vec2 LeadingEdge { get; }
    public Vec2 TrailingEdge { get; }
    public double Chord => (TrailingEdge - LeadingEdge).Length;
    private readonly double[] _peaks;
    private readonly int[] _fixedNodes;

    public ShapeParameterization(Mesh2D mesh, string zone, int bumpsPerSide = 6)
    {
        if (bumpsPerSide < 1 || bumpsPerSide > 30) throw new ArgumentOutOfRangeException(nameof(bumpsPerSide), "Горбов на сторону — от 1 до 30");
        BaseMesh = mesh; Zone = zone; BumpsPerSide = bumpsPerSide;
        var z = mesh.FindZone(zone) ?? throw new InvalidOperationException($"В сетке нет зоны «{zone}»");
        var nrm = new Dictionary<int, Vec2>();
        var boundary = new HashSet<int>();
        for (int f = mesh.InternalFaceCount; f < mesh.FaceCount; f++)
        {
            int a = mesh.FaceN0[f], b = mesh.FaceN1[f];
            if (mesh.FaceZoneId[f] != z.Id) { boundary.Add(a); boundary.Add(b); continue; }
            var n = -mesh.FaceNormal[f]; // наружу из тела, в жидкость
            nrm[a] = nrm.GetValueOrDefault(a) + n; nrm[b] = nrm.GetValueOrDefault(b) + n;
        }
        if (nrm.Count < 8) throw new InvalidOperationException($"Зона «{zone}» слишком мала для параметризации формы");
        WallNodes = nrm.Keys.OrderBy(i => i).ToArray();
        Normals = WallNodes.Select(i => nrm[i] / Math.Max(nrm[i].Length, 1e-300)).ToArray();
        // задняя кромка — самый правый узел, носок — самый далёкий от неё
        var pts = WallNodes.Select(i => mesh.Nodes[i]).ToArray();
        TrailingEdge = pts.MaxBy(p => p.X);
        var te = TrailingEdge;
        LeadingEdge = pts.MaxBy(p => (p - te).Length);
        var ch = TrailingEdge - LeadingEdge; double c2 = Vec2.Dot(ch, ch);
        ChordPosition = pts.Select(p => Math.Clamp(Vec2.Dot(p - LeadingEdge, ch) / c2, 0, 1)).ToArray();
        Upper = pts.Select(p => Vec2.Cross(ch, p - LeadingEdge) > 0).ToArray();
        _peaks = Enumerable.Range(1, bumpsPerSide).Select(k => 0.5 * (1 - Math.Cos(Math.PI * k / (bumpsPerSide + 1)))).ToArray();
        boundary.ExceptWith(WallNodes);
        // неподвижные узлы границ — не больше ~400 (для скорости), равномерной выборкой
        var fixedAll = boundary.OrderBy(i => i).ToArray();
        int step = Math.Max(1, fixedAll.Length / 400);
        _fixedNodes = fixedAll.Where((_, i) => i % step == 0).ToArray();
    }

    /// <summary>Значение горба k (0..BumpsPerSide−1) в точке x̂.</summary>
    public double Bump(int k, double x)
    {
        if (x <= 0 || x >= 1) return 0;
        double e = Math.Log(0.5) / Math.Log(_peaks[k]);
        double s = Math.Sin(Math.PI * Math.Pow(x, e));
        return s * s * s * s;
    }

    /// <summary>Смещения узлов стенки (в долях хорды для aₖ) при параметрах a: первые BumpsPerSide — верх, далее низ.</summary>
    public Vec2[] WallDisplacement(IReadOnlyList<double> a)
    {
        if (a.Count != Count) throw new ArgumentException($"Нужно {Count} параметров формы");
        var d = new Vec2[WallNodes.Length];
        double c = Chord;
        for (int i = 0; i < WallNodes.Length; i++)
        {
            double s = 0;
            int o = Upper[i] ? 0 : BumpsPerSide;
            for (int k = 0; k < BumpsPerSide; k++) s += a[o + k] * Bump(k, ChordPosition[i]);
            d[i] = Normals[i] * (s * c);
        }
        return d;
    }

    /// <summary>Узлы деформированной сетки по смещениям узлов стенки (IDW).</summary>
    public Vec2[] DeformNodes(IReadOnlyList<Vec2> wallDisp)
    {
        var m = BaseMesh;
        var nodes = (Vec2[])m.Nodes.Clone();
        int nw = WallNodes.Length, nfx = _fixedNodes.Length;
        var src = new Vec2[nw + nfx];
        for (int i = 0; i < nw; i++) src[i] = m.Nodes[WallNodes[i]];
        for (int i = 0; i < nfx; i++) src[nw + i] = m.Nodes[_fixedNodes[i]];
        var isWall = new HashSet<int>(WallNodes);
        var isFixed = new HashSet<int>(_fixedNodes);
        Par.For(m.NodeCount, 0, (a, b) =>
        {
            for (int v = a; v < b; v++)
            {
                if (isWall.Contains(v) || isFixed.Contains(v)) continue;
                var p = m.Nodes[v];
                double sw = 0, sx = 0, sy = 0;
                for (int i = 0; i < src.Length; i++)
                {
                    var d = p - src[i];
                    double r2 = d.X * d.X + d.Y * d.Y;
                    double w = 1 / (r2 * Math.Sqrt(r2) + 1e-300);
                    sw += w;
                    if (i < nw) { sx += w * wallDisp[i].X; sy += w * wallDisp[i].Y; }
                }
                nodes[v] = new Vec2(p.X + sx / sw, p.Y + sy / sw);
            }
        }, 256);
        for (int i = 0; i < nw; i++) nodes[WallNodes[i]] = m.Nodes[WallNodes[i]] + wallDisp[i];
        return nodes;
    }

    /// <summary>Узлы сетки при параметрах формы a.</summary>
    public Vec2[] Nodes(IReadOnlyList<double> a) => DeformNodes(WallDisplacement(a));

    /// <summary>Сетка при параметрах формы a.</summary>
    public Mesh2D MeshAt(IReadOnlyList<double> a) => BaseMesh.WithNodes(Nodes(a));

    /// <summary>Наибольшая относительная толщина (толщина / хорда) по узлам стенки при параметрах a.</summary>
    public double MaxThickness(IReadOnlyList<double> a)
    {
        var d = WallDisplacement(a);
        var ch = TrailingEdge - LeadingEdge; double c = ch.Length;
        var ex = ch / c; var ey = new Vec2(-ex.Y, ex.X);
        var up = new List<(double X, double Y)>(); var lo = new List<(double X, double Y)>();
        for (int i = 0; i < WallNodes.Length; i++)
        {
            var p = BaseMesh.Nodes[WallNodes[i]] + d[i] - LeadingEdge;
            (Upper[i] ? up : lo).Add((Vec2.Dot(p, ex) / c, Vec2.Dot(p, ey) / c));
        }
        if (up.Count < 2 || lo.Count < 2) return 0;
        up.Sort(); lo.Sort();
        static double Interp(List<(double X, double Y)> l, double x)
        {
            int i = l.FindIndex(t => t.X >= x);
            if (i <= 0) return i == 0 ? l[0].Y : l[^1].Y;
            var (x0, y0) = l[i - 1]; var (x1, y1) = l[i];
            return x1 > x0 ? y0 + (y1 - y0) * (x - x0) / (x1 - x0) : y0;
        }
        double t = 0;
        for (int k = 1; k < 200; k++) { double x = k / 200.0; t = Math.Max(t, Interp(up, x) - Interp(lo, x)); }
        return t;
    }

    /// <summary>Номера узлов стенки (индексы в <see cref="WallNodes"/>) в порядке обхода: от носка по верхней стороне к задней кромке и по нижней обратно.</summary>
    public int[] ContourOrder() => Enumerable.Range(0, WallNodes.Length)
        .OrderBy(i => Upper[i] ? ChordPosition[i] - 2 : 2 - ChordPosition[i]).ToArray();

    /// <summary>Контур стенки в порядке обхода с текущими смещениями — для показа и переноса в геометрию.</summary>
    public Vec2[] WallPoints(IReadOnlyList<double> a)
    {
        var d = WallDisplacement(a);
        return ContourOrder().Select(i => BaseMesh.Nodes[WallNodes[i]] + d[i]).ToArray();
    }
}
