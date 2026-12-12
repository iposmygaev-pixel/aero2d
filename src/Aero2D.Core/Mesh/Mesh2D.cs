using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

/// <summary>Зона границы (набор граней с общим именем; тип задаётся в граничных условиях).</summary>
public sealed class FaceZone
{
    public int Id { get; init; }
    public string Name { get; set; } = "";
    public int FaceCount { get; set; }
    public override string ToString() => Name;
}

/// <summary>
/// Неструктурированная сетка конечных объёмов с гранями (как в универсальных CFD-пакетах).
/// Ячейки — многоугольники (треугольники, четырёхугольники, произвольные), узлы обходятся против часовой стрелки.
/// Внутренние грани идут первыми, затем граничные, сгруппированные по зонам.
/// </summary>
public sealed class Mesh2D
{
    /// <summary>Зона граничных граней без имени.</summary>
    public const string DefaultZone = "default";

    public Vec2[] Nodes { get; }
    public int[][] Cells { get; }

    // Грани
    public int[] FaceN0 { get; private set; } = Array.Empty<int>();
    public int[] FaceN1 { get; private set; } = Array.Empty<int>();
    public int[] Owner { get; private set; } = Array.Empty<int>();
    /// <summary>Сосед; -1 для граничной грани.</summary>
    public int[] Neighbour { get; private set; } = Array.Empty<int>();
    /// <summary>Зона граничной грани; -1 для внутренней.</summary>
    public int[] FaceZoneId { get; private set; } = Array.Empty<int>();
    public int InternalFaceCount { get; private set; }
    public List<FaceZone> Zones { get; } = new();

    // Геометрия
    public Vec2[] CellCenter { get; private set; } = Array.Empty<Vec2>();
    public double[] CellArea { get; private set; } = Array.Empty<double>();
    public Vec2[] FaceCenter { get; private set; } = Array.Empty<Vec2>();
    /// <summary>Нормаль грани, умноженная на длину; направлена от Owner к Neighbour (наружу для границы).</summary>
    public Vec2[] FaceNormal { get; private set; } = Array.Empty<Vec2>();
    public double[] FaceLength { get; private set; } = Array.Empty<double>();
    /// <summary>Списки граней каждой ячейки.</summary>
    public int[][] CellFaces { get; private set; } = Array.Empty<int[]>();

    /// <summary>Уровень измельчения ячейки при адаптации (null — исходная сетка, все уровни 0).</summary>
    public int[]? CellLevel { get; set; }
    public int Level(int c) => CellLevel?[c] ?? 0;

    /// <summary>Имена зон граничных рёбер: ключ ребра (DelaunayMesher.Key) → имя зоны.</summary>
    public Dictionary<long, string> BoundaryTags()
    {
        var d = new Dictionary<long, string>();
        for (int f = InternalFaceCount; f < FaceCount; f++) d[DelaunayMesher.Key(FaceN0[f], FaceN1[f])] = Zones[FaceZoneId[f]].Name;
        return d;
    }

    public int CellCount => Cells.Length;
    public int FaceCount => FaceN0.Length;
    public int NodeCount => Nodes.Length;

    /// <param name="boundaryTag">Имя зоны для граничного ребра (n0, n1); null — «default».</param>
    public Mesh2D(IReadOnlyList<Vec2> nodes, IReadOnlyList<int[]> cells, Func<int, int, string?> boundaryTag)
    {
        Nodes = nodes.ToArray();
        Cells = cells.Select(c => (int[])c.Clone()).ToArray();
        // Ориентировать все ячейки против часовой стрелки
        for (int c = 0; c < Cells.Length; c++)
            if (PolygonArea(Cells[c]) < 0) Array.Reverse(Cells[c]);
        BuildFaces(boundaryTag);
        ComputeGeometry();
    }

    private double PolygonArea(int[] cell)
    {
        double a = 0;
        for (int k = 0; k < cell.Length; k++) a += Vec2.Cross(Nodes[cell[k]], Nodes[cell[(k + 1) % cell.Length]]);
        return 0.5 * a;
    }

    private void BuildFaces(Func<int, int, string?> boundaryTag)
    {
        var map = new Dictionary<long, int>();
        var n0 = new List<int>(); var n1 = new List<int>(); var own = new List<int>(); var nei = new List<int>();
        for (int c = 0; c < Cells.Length; c++)
        {
            var cell = Cells[c];
            for (int k = 0; k < cell.Length; k++)
            {
                int a = cell[k], b = cell[(k + 1) % cell.Length];
                long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
                if (map.TryGetValue(key, out int f))
                {
                    if (nei[f] >= 0) throw new InvalidOperationException($"Неманифолдное ребро {a}-{b}");
                    nei[f] = c;
                }
                else
                {
                    map[key] = n0.Count;
                    n0.Add(a); n1.Add(b); own.Add(c); nei.Add(-1);
                }
            }
        }
        // Упорядочить: внутренние, затем граничные по зонам
        var zoneIndex = new Dictionary<string, int>();
        var bzone = new int[n0.Count];
        for (int f = 0; f < n0.Count; f++)
        {
            if (nei[f] >= 0) { bzone[f] = -1; continue; }
            string name = boundaryTag(n0[f], n1[f]) ?? DefaultZone;
            if (!zoneIndex.TryGetValue(name, out int z)) { z = zoneIndex.Count; zoneIndex[name] = z; Zones.Add(new FaceZone { Id = z, Name = name }); }
            bzone[f] = z;
            Zones[z].FaceCount++;
        }
        var order = Enumerable.Range(0, n0.Count).OrderBy(f => bzone[f]).ThenBy(f => f).ToArray();
        int nf = order.Length;
        FaceN0 = new int[nf]; FaceN1 = new int[nf]; Owner = new int[nf]; Neighbour = new int[nf]; FaceZoneId = new int[nf];
        for (int i = 0; i < nf; i++)
        {
            int f = order[i];
            FaceN0[i] = n0[f]; FaceN1[i] = n1[f]; Owner[i] = own[f]; Neighbour[i] = nei[f]; FaceZoneId[i] = bzone[f];
        }
        InternalFaceCount = bzone.Count(z => z < 0);
        var cf = new List<int>[Cells.Length];
        for (int c = 0; c < cf.Length; c++) cf[c] = new List<int>(4);
        for (int f = 0; f < nf; f++) { cf[Owner[f]].Add(f); if (Neighbour[f] >= 0) cf[Neighbour[f]].Add(f); }
        CellFaces = cf.Select(l => l.ToArray()).ToArray();
    }

    private void ComputeGeometry()
    {
        int nc = Cells.Length, nf = FaceN0.Length;
        CellCenter = new Vec2[nc]; CellArea = new double[nc];
        for (int c = 0; c < nc; c++)
        {
            var cell = Cells[c];
            double a = 0, cx = 0, cy = 0;
            var p0 = Nodes[cell[0]];
            for (int k = 1; k < cell.Length - 1; k++)
            {
                var p1 = Nodes[cell[k]]; var p2 = Nodes[cell[k + 1]];
                double t = 0.5 * Vec2.Cross(p1 - p0, p2 - p0);
                a += t; cx += t * (p0.X + p1.X + p2.X) / 3; cy += t * (p0.Y + p1.Y + p2.Y) / 3;
            }
            CellArea[c] = a;
            CellCenter[c] = a != 0 ? new Vec2(cx / a, cy / a) : p0;
        }
        FaceCenter = new Vec2[nf]; FaceNormal = new Vec2[nf]; FaceLength = new double[nf];
        for (int f = 0; f < nf; f++)
        {
            var a = Nodes[FaceN0[f]]; var b = Nodes[FaceN1[f]];
            FaceCenter[f] = (a + b) * 0.5;
            var d = b - a;
            var n = new Vec2(d.Y, -d.X); // правая нормаль
            if (Vec2.Dot(n, FaceCenter[f] - CellCenter[Owner[f]]) < 0) n = -n;
            FaceNormal[f] = n;
            FaceLength[f] = d.Length;
        }
    }

    /// <summary>
    /// Та же сетка (ячейки, грани, зоны и их порядок) с другими координатами узлов — для деформации сетки
    /// при изменении формы тела. Связность общая с исходной сеткой, пересчитывается только геометрия.
    /// </summary>
    public Mesh2D WithNodes(IReadOnlyList<Vec2> nodes)
    {
        if (nodes.Count != NodeCount) throw new ArgumentException("Число узлов должно совпадать");
        return new Mesh2D(this, nodes.ToArray());
    }

    private Mesh2D(Mesh2D src, Vec2[] nodes)
    {
        Nodes = nodes; Cells = src.Cells;
        FaceN0 = src.FaceN0; FaceN1 = src.FaceN1; Owner = src.Owner; Neighbour = src.Neighbour; FaceZoneId = src.FaceZoneId;
        InternalFaceCount = src.InternalFaceCount; CellFaces = src.CellFaces; CellLevel = src.CellLevel;
        foreach (var z in src.Zones) Zones.Add(new FaceZone { Id = z.Id, Name = z.Name, FaceCount = z.FaceCount });
        ComputeGeometry();
    }

    /// <summary>Пересчитать геометрию после изменения координат узлов (<see cref="Nodes"/> меняются на месте).</summary>
    public void UpdateGeometry() => ComputeGeometry();

    public FaceZone? FindZone(string name) => Zones.FirstOrDefault(z => z.Name == name);

    public IEnumerable<int> ZoneFaces(int zoneId)
    {
        for (int f = InternalFaceCount; f < FaceCount; f++) if (FaceZoneId[f] == zoneId) yield return f;
    }

    public (Vec2 Min, Vec2 Max) Bounds()
    {
        double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
        foreach (var p in Nodes) { x0 = Math.Min(x0, p.X); y0 = Math.Min(y0, p.Y); x1 = Math.Max(x1, p.X); y1 = Math.Max(y1, p.Y); }
        return (new(x0, y0), new(x1, y1));
    }

    public double TotalArea => CellArea.Sum();

    /// <summary>Наибольшая незамкнутость ячейки: |Σ n·ℓ| / периметр (для корректной сетки ≈ 0).</summary>
    public double MaxClosureError()
    {
        double worst = 0;
        for (int c = 0; c < CellCount; c++)
        {
            Vec2 sum = Vec2.Zero; double per = 0;
            foreach (int f in CellFaces[c]) { sum += Owner[f] == c ? FaceNormal[f] : -1 * FaceNormal[f]; per += FaceLength[f]; }
            worst = Math.Max(worst, sum.Length / Math.Max(per, 1e-300));
        }
        return worst;
    }

    /// <summary>Переименование зоны (например, после импорта).</summary>
    public void RenameZone(int id, string name) => Zones[id].Name = name;

    public int CountCells(int nodesPerCell) => Cells.Count(c => c.Length == nodesPerCell);
}
