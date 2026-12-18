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
/// Пара периодических зон: грани зоны <see cref="ZoneB"/> — грани зоны <see cref="ZoneA"/>, сдвинутые на
/// <see cref="Translation"/> (шаг решётки). В сетке такие грани внутренние: владелец — ячейка у зоны A, сосед — ячейка
/// у зоны B. <see cref="Faces"/> — номера этих граней, <see cref="NodesB"/> — узлы стороны B (по два на грань: образы
/// FaceN0 и FaceN1).
/// </summary>
public sealed record PeriodicPair(string ZoneA, string ZoneB, Vec2 Translation, int[] Faces, int[] NodesB);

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

    /// <summary>
    /// Сдвиг соседа периодической грани: центр соседней ячейки, видимый со стороны владельца, равен
    /// CellCenter[Neighbour] + FaceShift[f]. null — периодических граней нет (у обычных граней сдвиг нулевой).
    /// </summary>
    public Vec2[]? FaceShift { get; private set; }
    /// <summary>Периодические пары зон (пусто — сетка без периодических границ).</summary>
    public IReadOnlyList<PeriodicPair> Periodic { get; private set; } = Array.Empty<PeriodicPair>();
    public bool IsPeriodic => Periodic.Count > 0;

    /// <summary>Внутренняя грань на периодической границе (соседи — по разные стороны шага решётки).</summary>
    public bool IsPeriodicFace(int f) => FaceShift != null && FaceShift[f].LengthSq > 0;

    /// <summary>Сдвиг, который нужно прибавить к центру ячейки по другую сторону грани f, глядя из ячейки c.</summary>
    public Vec2 NeighbourOffset(int f, int c) => FaceShift == null ? Vec2.Zero : Owner[f] == c ? FaceShift[f] : -1 * FaceShift[f];

    /// <summary>Центр грани f в системе ячейки c (для соседа периодической грани — образ на его стороне).</summary>
    public Vec2 FaceCenterFrom(int f, int c) => FaceShift == null || Owner[f] == c ? FaceCenter[f] : FaceCenter[f] - FaceShift[f];

    /// <summary>Вектор от центра владельца к центру соседа внутренней грани (с учётом периодического сдвига).</summary>
    public Vec2 CenterDelta(int f) => CellCenter[Neighbour[f]] + (FaceShift?[f] ?? Vec2.Zero) - CellCenter[Owner[f]];

    /// <summary>Уровень измельчения ячейки при адаптации (null — исходная сетка, все уровни 0).</summary>
    public int[]? CellLevel { get; set; }
    public int Level(int c) => CellLevel?[c] ?? 0;
    /// <summary>История адаптации для огрубления (null — сетка не адаптировалась или история неизвестна).</summary>
    public RefinementHistory? History { get; set; }

    /// <summary>Имена зон граничных рёбер: ключ ребра (EdgeKey.Of) → имя зоны.</summary>
    public Dictionary<long, string> BoundaryTags()
    {
        var d = EdgeKey.Map<string>();
        foreach (var (zone, edges) in BoundaryZoneEdges())
            foreach (var (a, b) in edges) d[EdgeKey.Of(a, b)] = zone;
        return d;
    }

    /// <summary>
    /// Граничные рёбра по зонам, включая обе стороны периодических пар (для записи сетки в файлы и её пересборки).
    /// </summary>
    public List<(string Zone, List<(int N0, int N1)> Edges)> BoundaryZoneEdges()
    {
        var res = Zones.Select(z => (z.Name, new List<(int, int)>(z.FaceCount))).ToList();
        for (int f = InternalFaceCount; f < FaceCount; f++) res[FaceZoneId[f]].Item2.Add((FaceN0[f], FaceN1[f]));
        foreach (var p in Periodic)
        {
            res.Add((p.ZoneA, p.Faces.Select(f => (FaceN0[f], FaceN1[f])).ToList()));
            // сторона B: нормаль наружу из области — обход в обратную сторону
            res.Add((p.ZoneB, p.Faces.Select((f, i) => (p.NodesB[2 * i + 1], p.NodesB[2 * i])).ToList()));
        }
        return res;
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

    /// <summary>
    /// Грани по рёбрам ячеек за линейное время без хэширования: рёбра раскладываются по меньшему узлу (сортировка
    /// подсчётом), повтор ребра ищется среди немногих рёбер того же узла. Грань получает номер по первому появлению
    /// (в порядке ячеек), затем грани упорядочиваются: внутренние, потом граничные по зонам.
    /// </summary>
    private void BuildFaces(Func<int, int, string?> boundaryTag)
    {
        int nn = Nodes.Length, nc = Cells.Length;
        var start = new int[nn + 1];
        foreach (var cell in Cells)
            for (int k = 0; k < cell.Length; k++)
            {
                int a = cell[k], b = cell[(k + 1) % cell.Length];
                if ((uint)a >= (uint)nn || (uint)b >= (uint)nn) throw new InvalidOperationException($"Номер узла вне диапазона: {a}-{b}");
                start[Math.Min(a, b) + 1]++;
            }
        for (int i = 0; i < nn; i++) start[i + 1] += start[i];
        int total = start[nn];
        var fill = new int[nn]; Array.Copy(start, fill, nn);
        var slotHi = new int[total]; var slotFace = new int[total];
        var n0 = new int[total]; var n1 = new int[total]; var own = new int[total]; var nei = new int[total];
        int nf0 = 0;
        for (int c = 0; c < nc; c++)
        {
            var cell = Cells[c];
            for (int k = 0; k < cell.Length; k++)
            {
                int a = cell[k], b = cell[(k + 1) % cell.Length];
                int lo = Math.Min(a, b), hi = Math.Max(a, b), f = -1;
                for (int q = start[lo]; q < fill[lo]; q++) if (slotHi[q] == hi) { f = slotFace[q]; break; }
                if (f >= 0)
                {
                    if (nei[f] >= 0) throw new InvalidOperationException($"Неманифолдное ребро {a}-{b}");
                    nei[f] = c;
                }
                else
                {
                    slotHi[fill[lo]] = hi; slotFace[fill[lo]++] = nf0;
                    n0[nf0] = a; n1[nf0] = b; own[nf0] = c; nei[nf0] = -1; nf0++;
                }
            }
        }
        // Упорядочить: внутренние, затем граничные по зонам (устойчиво — внутри группы по номеру)
        var zoneIndex = new Dictionary<string, int>();
        var bzone = new int[nf0];
        for (int f = 0; f < nf0; f++)
        {
            if (nei[f] >= 0) { bzone[f] = -1; continue; }
            string name = boundaryTag(n0[f], n1[f]) ?? DefaultZone;
            if (!zoneIndex.TryGetValue(name, out int z)) { z = zoneIndex.Count; zoneIndex[name] = z; Zones.Add(new FaceZone { Id = z, Name = name }); }
            bzone[f] = z;
            Zones[z].FaceCount++;
        }
        var pos = new int[Zones.Count + 2];
        for (int f = 0; f < nf0; f++) pos[bzone[f] + 2]++;
        for (int z = 0; z <= Zones.Count; z++) pos[z + 1] += pos[z];
        InternalFaceCount = pos[1];
        FaceN0 = new int[nf0]; FaceN1 = new int[nf0]; Owner = new int[nf0]; Neighbour = new int[nf0]; FaceZoneId = new int[nf0];
        for (int f = 0; f < nf0; f++)
        {
            int i = pos[bzone[f] + 1]++;
            FaceN0[i] = n0[f]; FaceN1[i] = n1[f]; Owner[i] = own[f]; Neighbour[i] = nei[f]; FaceZoneId[i] = bzone[f];
        }
        var count = new int[nc];
        for (int f = 0; f < nf0; f++) { count[Owner[f]]++; if (Neighbour[f] >= 0) count[Neighbour[f]]++; }
        var cf = new int[nc][];
        for (int c = 0; c < nc; c++) cf[c] = new int[count[c]];
        Array.Clear(count);
        for (int f = 0; f < nf0; f++) { cf[Owner[f]][count[Owner[f]]++] = f; if (Neighbour[f] >= 0) cf[Neighbour[f]][count[Neighbour[f]]++] = f; }
        CellFaces = cf;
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
        if (Periodic.Count > 0)
        {
            // сдвиг — по узлам (после деформации сетки сторона B может сместиться вместе с узлами)
            FaceShift = new Vec2[nf];
            foreach (var p in Periodic)
                for (int i = 0; i < p.Faces.Length; i++)
                {
                    int f = p.Faces[i];
                    var t = (Nodes[p.NodesB[2 * i]] + Nodes[p.NodesB[2 * i + 1]] - Nodes[FaceN0[f]] - Nodes[FaceN1[f]]) * 0.5;
                    FaceShift[f] = -1 * t;
                }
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
        InternalFaceCount = src.InternalFaceCount; CellFaces = src.CellFaces; CellLevel = src.CellLevel; History = src.History;
        Periodic = src.Periodic;
        foreach (var z in src.Zones) Zones.Add(new FaceZone { Id = z.Id, Name = z.Name, FaceCount = z.FaceCount });
        ComputeGeometry();
    }

    /// <summary>
    /// Сетка с периодическими границами: грани зоны A каждой пары сшиваются с гранями зоны B (совпадают после
    /// сдвига на постоянный вектор — шаг решётки) и становятся внутренними. Сдвиг находится по центрам зон, грани
    /// сопоставляются по положению с допуском <paramref name="tolerance"/> (доля размера области или 10⁻³ длины грани).
    /// </summary>
    public Mesh2D WithPeriodic(IReadOnlyList<(string A, string B)> pairs, double tolerance = 1e-7)
        => pairs.Count == 0 ? this : new Mesh2D(this, pairs, tolerance);

    private Mesh2D(Mesh2D src, IReadOnlyList<(string A, string B)> pairs, double tolerance)
    {
        if (src.IsPeriodic) throw new InvalidOperationException("Сетка уже содержит периодические границы");
        Nodes = src.Nodes; Cells = src.Cells; CellLevel = src.CellLevel; History = src.History;
        int nf = src.FaceCount, nInt = src.InternalFaceCount;
        var (bmn, bmx) = src.Bounds();
        double size = Math.Max((bmx - bmn).Length, 1e-300);
        var used = new HashSet<int>();
        var links = new List<(string A, string B, Vec2 T, List<(int Fa, int Fb, int Nb0, int Nb1)> Faces)>();
        foreach (var (a, b) in pairs)
        {
            var za = src.FindZone(a) ?? throw new ArgumentException($"Периодическая пара: зоны «{a}» нет");
            var zb = src.FindZone(b) ?? throw new ArgumentException($"Периодическая пара: зоны «{b}» нет");
            if (za.Id == zb.Id) throw new ArgumentException($"Периодическая пара: зона «{a}» указана дважды");
            if (!used.Add(za.Id) || !used.Add(zb.Id)) throw new ArgumentException($"Зона «{(used.Contains(za.Id) ? a : b)}» уже входит в периодическую пару");
            var fa = src.ZoneFaces(za.Id).ToList(); var fb = src.ZoneFaces(zb.Id).ToList();
            if (fa.Count != fb.Count || fa.Count == 0)
                throw new InvalidOperationException($"Периодические зоны «{a}» ({fa.Count} гр.) и «{b}» ({fb.Count} гр.) не совпадают: разное число граней");
            Vec2 Centroid(List<int> fs)
            {
                Vec2 c = Vec2.Zero; double l = 0;
                foreach (int f in fs) { c += src.FaceCenter[f] * src.FaceLength[f]; l += src.FaceLength[f]; }
                return c / l;
            }
            var t = Centroid(fb) - Centroid(fa);
            double minLen = fa.Min(f => src.FaceLength[f]);
            double tol = Math.Max(tolerance * size, 1e-3 * minLen);
            // сопоставление по сетке корзин размером с самую короткую грань
            double h = Math.Max(minLen, 1e-300);
            var bins = new Dictionary<(long, long), List<int>>();
            (long, long) Bin(Vec2 p) => ((long)Math.Floor(p.X / h), (long)Math.Floor(p.Y / h));
            foreach (int f in fb) { var k = Bin(src.FaceCenter[f]); if (!bins.TryGetValue(k, out var l)) bins[k] = l = new(); l.Add(f); }
            var taken = new HashSet<int>();
            var list = new List<(int, int, int, int)>(fa.Count);
            foreach (int f in fa)
            {
                var target = src.FaceCenter[f] + t;
                var (bx, by) = Bin(target);
                int best = -1; double bestD = tol;
                for (long i = bx - 1; i <= bx + 1; i++)
                    for (long j = by - 1; j <= by + 1; j++)
                        if (bins.TryGetValue((i, j), out var l))
                            foreach (int g in l)
                            {
                                double d = Vec2.Dist(src.FaceCenter[g], target);
                                if (d <= bestD && !taken.Contains(g)) { bestD = d; best = g; }
                            }
                if (best < 0)
                    throw new InvalidOperationException($"Периодические зоны «{a}» и «{b}» не совпадают после сдвига на ({t.X:G4}; {t.Y:G4}): " +
                        $"для грани в ({src.FaceCenter[f].X:G4}; {src.FaceCenter[f].Y:G4}) нет пары");
                if (src.Owner[f] == src.Owner[best])
                    throw new InvalidOperationException($"Периодические зоны «{a}» и «{b}»: ячейка касается обеих — по шагу нужно не меньше двух ячеек");
                taken.Add(best);
                // узлы стороны B, соответствующие FaceN0 и FaceN1 грани A
                var p0 = src.Nodes[src.FaceN0[f]] + t;
                bool direct = Vec2.Dist(src.Nodes[src.FaceN0[best]], p0) <= Vec2.Dist(src.Nodes[src.FaceN1[best]], p0);
                list.Add((f, best, direct ? src.FaceN0[best] : src.FaceN1[best], direct ? src.FaceN1[best] : src.FaceN0[best]));
            }
            links.Add((a, b, t, list));
        }
        // новые зоны — без периодических, с прежним порядком
        var zoneMap = new int[src.Zones.Count];
        foreach (var z in src.Zones)
        {
            if (used.Contains(z.Id)) { zoneMap[z.Id] = -1; continue; }
            zoneMap[z.Id] = Zones.Count;
            Zones.Add(new FaceZone { Id = Zones.Count, Name = z.Name, FaceCount = z.FaceCount });
        }
        int nPer = links.Sum(l => l.Faces.Count);
        int nNew = nf - nPer;
        FaceN0 = new int[nNew]; FaceN1 = new int[nNew]; Owner = new int[nNew]; Neighbour = new int[nNew]; FaceZoneId = new int[nNew];
        for (int f = 0; f < nInt; f++)
        {
            FaceN0[f] = src.FaceN0[f]; FaceN1[f] = src.FaceN1[f]; Owner[f] = src.Owner[f]; Neighbour[f] = src.Neighbour[f]; FaceZoneId[f] = -1;
        }
        int k2 = nInt;
        var periodic = new List<PeriodicPair>();
        foreach (var (a, b, t, faces) in links)
        {
            var ids = new int[faces.Count]; var nb = new int[2 * faces.Count];
            for (int i = 0; i < faces.Count; i++)
            {
                var (fa, fb, n0, n1) = faces[i];
                FaceN0[k2] = src.FaceN0[fa]; FaceN1[k2] = src.FaceN1[fa]; Owner[k2] = src.Owner[fa]; Neighbour[k2] = src.Owner[fb]; FaceZoneId[k2] = -1;
                ids[i] = k2++; nb[2 * i] = n0; nb[2 * i + 1] = n1;
            }
            periodic.Add(new PeriodicPair(a, b, t, ids, nb));
        }
        InternalFaceCount = k2;
        for (int f = nInt; f < nf; f++)
        {
            int z = zoneMap[src.FaceZoneId[f]];
            if (z < 0) continue;
            FaceN0[k2] = src.FaceN0[f]; FaceN1[k2] = src.FaceN1[f]; Owner[k2] = src.Owner[f]; Neighbour[k2] = -1; FaceZoneId[k2] = z; k2++;
        }
        Periodic = periodic;
        var count = new int[Cells.Length];
        for (int f = 0; f < nNew; f++) { count[Owner[f]]++; if (Neighbour[f] >= 0) count[Neighbour[f]]++; }
        var cf = new int[Cells.Length][];
        for (int c = 0; c < cf.Length; c++) cf[c] = new int[count[c]];
        Array.Clear(count);
        for (int f = 0; f < nNew; f++) { cf[Owner[f]][count[Owner[f]]++] = f; if (Neighbour[f] >= 0) cf[Neighbour[f]][count[Neighbour[f]]++] = f; }
        CellFaces = cf;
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
