using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

/// <summary>
/// Сетка для осесимметричной задачи: из сетки во всей плоскости остаётся полуплоскость y ≥ 0, грани на оси y = 0
/// (бывшие внутренние) образуют зону <see cref="AxisZone"/>. Сетка должна иметь линии вдоль оси — так строятся
/// O- и C-сетки вокруг тел, симметричных относительно оси x, и прямоугольная сетка канала.
/// </summary>
public static class AxisCut
{
    public const string AxisZone = "axis";

    public static Mesh2D Cut(Mesh2D m, string axisZone = AxisZone)
    {
        // допуск «на оси» для узла — доля длины самого короткого ребра при нём: генераторы со сглаживанием
        // оставляют узлы линии симметрии в 10⁻⁶ от оси, а у стенки ячейки бывают тоньше 10⁻⁵
        var tolNode = new double[m.NodeCount];
        Array.Fill(tolNode, double.MaxValue);
        foreach (var cell in m.Cells)
            for (int i = 0; i < cell.Length; i++)
            {
                int a = cell[i], b = cell[(i + 1) % cell.Length];
                double len = Vec2.Dist(m.Nodes[a], m.Nodes[b]);
                tolNode[a] = Math.Min(tolNode[a], 1e-3 * len); tolNode[b] = Math.Min(tolNode[b], 1e-3 * len);
            }
        bool OnAxis(int n) => Math.Abs(m.Nodes[n].Y) <= tolNode[n];
        if (Enumerable.Range(0, m.NodeCount).All(n => m.Nodes[n].Y >= -tolNode[n])) return m; // уже в полуплоскости
        var keep = new List<int[]>();
        for (int c = 0; c < m.CellCount; c++)
        {
            var cell = m.Cells[c];
            if (m.CellCenter[c].Y <= 0) continue;
            foreach (int n in cell)
                if (m.Nodes[n].Y < -tolNode[n])
                    throw new InvalidOperationException(
                        "Сетку нельзя разрезать по оси симметрии: ячейки пересекают ось y = 0. Для осесимметричной задачи нужна " +
                        "сетка с линиями вдоль оси: O- или C-сетка вокруг тела, симметричного относительно оси x, канал или импортированная сетка в полуплоскости.");
            keep.Add(cell);
        }
        if (keep.Count == 0) throw new InvalidOperationException("Над осью симметрии нет ячеек сетки.");

        // зоны прежних граничных граней по паре узлов
        var tags = new Dictionary<long, string>();
        for (int f = m.InternalFaceCount; f < m.FaceCount; f++)
            tags[DelaunayMesher.Key(m.FaceN0[f], m.FaceN1[f])] = m.Zones[m.FaceZoneId[f]].Name;

        // перенумерация узлов
        var map = new Dictionary<int, int>(); var nodes = new List<Vec2>();
        var cells = new List<int[]>(keep.Count);
        foreach (var cell in keep)
        {
            var nc = new int[cell.Length];
            for (int i = 0; i < cell.Length; i++)
            {
                if (!map.TryGetValue(cell[i], out int id))
                {
                    id = nodes.Count; map[cell[i]] = id;
                    var p = m.Nodes[cell[i]];
                    nodes.Add(OnAxis(cell[i]) ? new Vec2(p.X, 0) : p); // узлы на оси — точно на y = 0
                }
                nc[i] = id;
            }
            cells.Add(nc);
        }
        var back = new int[nodes.Count];
        foreach (var (o, n) in map) back[n] = o;
        return new Mesh2D(nodes, cells, (a, b) =>
        {
            if (tags.TryGetValue(DelaunayMesher.Key(back[a], back[b]), out var z)) return z;
            return nodes[a].Y == 0 && nodes[b].Y == 0 ? axisZone : null;
        });
    }
}
