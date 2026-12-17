using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

/// <summary>
/// h-адаптация сетки: изотропное дробление отмеченных ячеек (треугольник → 4 треугольника, прочие многоугольники →
/// четырёхугольники вокруг центра) с висячими узлами. Ячейка с висячим узлом — многоугольник, поэтому сетка остаётся
/// согласованной для метода конечных объёмов без переходных элементов. Соблюдается баланс 2:1 по уровням соседей.
/// Анизотропный режим: четырёхугольник, у которого задано направление наибольшего изменения поля, делится пополам
/// поперёк этого направления (две ячейки вместо четырёх) — у скачков и слоёв сдвига сетка сгущается только поперёк них.
/// </summary>
public static class MeshAdaptation
{
    public sealed class Result
    {
        public required Mesh2D Mesh { get; init; }
        /// <summary>Исходная ячейка для каждой ячейки новой сетки.</summary>
        public required int[] Parent { get; init; }
        public int Requested { get; init; }
        /// <summary>Сколько ячеек разбито (с учётом баланса 2:1).</summary>
        public int Refined { get; init; }
        /// <summary>Сколько из них разбито пополам (анизотропно).</summary>
        public int Directional { get; init; }
    }

    /// <param name="mark">Ячейки, которые нужно измельчить.</param>
    /// <param name="maxLevel">Максимальный уровень измельчения.</param>
    /// <param name="project">Проекция нового граничного узла на исходную геометрию (зона, точка) → точка; null — без проекции.</param>
    /// <param name="direction">
    /// Направление наибольшего изменения поля в ячейке (анизотропное дробление четырёхугольников) или null — изотропно.
    /// </param>
    public static Result Refine(Mesh2D m, IReadOnlyList<bool> mark, int maxLevel = 4, Func<string, Vec2, Vec2>? project = null,
        Func<int, Vec2?>? direction = null)
    {
        int nc = m.CellCount;
        var refine = new bool[nc];
        int requested = 0;
        for (int c = 0; c < nc; c++) if (mark[c] && m.Level(c) < maxLevel) { refine[c] = true; requested++; }
        // Баланс 2:1: сосед более грубого уровня, чем измельчаемая ячейка, тоже измельчается
        var queue = new Queue<int>(Enumerable.Range(0, nc).Where(c => refine[c]));
        while (queue.Count > 0)
        {
            int c = queue.Dequeue();
            foreach (int f in m.CellFaces[c])
            {
                int nb = m.Owner[f] == c ? m.Neighbour[f] : m.Owner[f];
                if (nb < 0 || refine[nb] || m.Level(nb) >= m.Level(c)) continue;
                refine[nb] = true; queue.Enqueue(nb);
            }
        }

        var hist = m.History;
        var families = new List<RefinementHistory.Family>(hist?.Families ?? Array.Empty<RefinementHistory.Family>());
        var nodes = new List<Vec2>(m.Nodes);
        var tags = m.BoundaryTags();
        var split = EdgeKey.Map<int>();            // ребро (a, b) → новый узел
        var projected = new Dictionary<int, Vec2>();          // исходное положение спроецированных узлов
        var corners = new int[nc][];
        var mode = new int[nc]; // 0 — изотропно, 1 — делятся рёбра 0 и 2, 2 — рёбра 1 и 3
        int directional = 0;

        // 1. Середины рёбер между углами отмеченных ячеек
        for (int c = 0; c < nc; c++)
        {
            if (!refine[c]) continue;
            var cell = m.Cells[c];
            var k = Corners(m.Nodes, cell);
            corners[c] = k;
            if (k.Length == 4 && direction?.Invoke(c) is { } dir) mode[c] = SplitMode(m.Nodes, cell, k, dir);
            if (mode[c] != 0) directional++;
            for (int i = 0; i < k.Length; i++)
            {
                if (mode[c] == 1 && i % 2 == 1 || mode[c] == 2 && i % 2 == 0) continue;
                int i0 = k[i], i1 = k[(i + 1) % k.Length];
                var chain = new List<int>();
                for (int p = i0; ; p = (p + 1) % cell.Length) { chain.Add(cell[p]); if (p == i1) break; }
                Midpoint(chain);
            }
        }

        void Midpoint(List<int> chain)
        {
            int n = chain.Count;
            var cum = new double[n];
            for (int i = 1; i < n; i++) cum[i] = cum[i - 1] + Vec2.Dist(nodes[chain[i - 1]], nodes[chain[i]]);
            double len = cum[n - 1], target = 0.5 * len;
            // промежуточный узел (например, висячий от соседа) уже близок к середине
            for (int i = 1; i < n - 1; i++) if (Math.Abs(cum[i] - target) < 0.05 * len) return;
            int sgm = 0;
            while (sgm < n - 2 && cum[sgm + 1] < target) sgm++;
            int a = chain[sgm], b = chain[sgm + 1];
            long key = DelaunayMesher.Key(a, b);
            if (split.ContainsKey(key)) return;
            double ds = cum[sgm + 1] - cum[sgm];
            double t = ds > 0 ? Math.Clamp((target - cum[sgm]) / ds, 0.25, 0.75) : 0.5;
            var pt = Vec2.Lerp(nodes[a], nodes[b], t);
            int id = nodes.Count;
            if (tags.TryGetValue(key, out var zone))
            {
                if (project != null) { var q = project(zone, pt); if (Vec2.Dist(q, pt) < 0.25 * ds) { projected[id] = pt; pt = q; } }
                tags.Remove(key);
                tags[DelaunayMesher.Key(a, id)] = zone;
                tags[DelaunayMesher.Key(id, b)] = zone;
            }
            nodes.Add(pt);
            split[key] = id;
        }

        // 2. Вставка новых узлов во все ячейки (в том числе соседние неизмельчаемые — висячие узлы)
        var loops = new List<int>[nc];
        for (int c = 0; c < nc; c++)
        {
            var cell = m.Cells[c];
            var l = new List<int>(cell.Length + 4);
            for (int i = 0; i < cell.Length; i++)
            {
                int a = cell[i], b = cell[(i + 1) % cell.Length];
                l.Add(a);
                if (split.TryGetValue(DelaunayMesher.Key(a, b), out int mid)) l.Add(mid);
            }
            loops[c] = l;
        }

        // 3. Дробление
        var outCells = new List<int[]>(nc * 2);
        var parent = new List<int>(nc * 2);
        var level = new List<int>(nc * 2);
        var family = new List<int>(nc * 2);
        int refined = 0;
        for (int c = 0; c < nc; c++)
        {
            var loop = loops[c];
            List<int[]>? kids = refine[c] ? Split(loop, m.Cells[c], corners[c], m.CellCenter[c], mode[c]) : null;
            // Спроецированная на кривую стенку середина может уйти дальше толщины тонкой пристеночной ячейки —
            // тогда дробление повторяется с серединой на прямом ребре (иначе ячейка осталась бы неразбитой
            // с узлами на стенке, которые нельзя убрать огрублением)
            if (kids != null && !kids.All(k => Area(nodes, k) > 0) && projected.Count > 0 && loop.Any(projected.ContainsKey))
            {
                foreach (int nd in loop)
                    if (projected.Remove(nd, out var flat)) nodes[nd] = flat;
                kids = Split(loop, m.Cells[c], corners[c], m.CellCenter[c], mode[c]);
            }
            int fam = hist?.FamilyOf(c) ?? -1;
            if (kids != null && kids.All(k => Area(nodes, k) > 0))
            {
                refined++;
                int id = families.Count;
                families.Add(new RefinementHistory.Family(fam, kids.Count, corners[c].Select(i => m.Cells[c][i]).ToArray()));
                foreach (var k in kids) { outCells.Add(k); parent.Add(c); level.Add(m.Level(c) + 1); family.Add(id); }
            }
            else
            {
                outCells.Add(loop.ToArray()); parent.Add(c); level.Add(m.Level(c)); family.Add(fam);
            }
        }

        List<int[]>? Split(List<int> loop, int[] cell, int[] k, Vec2 center, int md)
        {
            // Положения углов и середин в расширенном контуре
            int n = loop.Count;
            var kPos = k.Select(i => loop.IndexOf(cell[i])).ToArray();
            var mPos = new int[k.Length];
            for (int i = 0; i < k.Length; i++)
            {
                if (md == 1 && i % 2 == 1 || md == 2 && i % 2 == 0) continue;
                int a = kPos[i], b = kPos[(i + 1) % k.Length];
                int len = ((b - a) % n + n) % n;
                // середина — узел цепочки, ближайший к половине длины дуги
                double total = 0; for (int t = 0; t < len; t++) total += Vec2.Dist(nodes[loop[(a + t) % n]], nodes[loop[(a + t + 1) % n]]);
                double s = 0, best = double.MaxValue; int bi = -1;
                for (int t = 1; t < len; t++)
                {
                    s += Vec2.Dist(nodes[loop[(a + t - 1) % n]], nodes[loop[(a + t) % n]]);
                    double d = Math.Abs(s - 0.5 * total);
                    if (d < best) { best = d; bi = (a + t) % n; }
                }
                if (bi < 0) return null; // ребро без середины (не должно случаться)
                mPos[i] = bi;
            }
            List<int> Walk(int from, int to)
            {
                var w = new List<int>();
                for (int p = from; ; p = (p + 1) % n) { w.Add(loop[p]); if (p == to) break; }
                return w;
            }
            var res = new List<int[]>();
            int kc = k.Length;
            if (md != 0)
            {
                // пополам: разрез между серединами противоположных рёбер
                int e0 = md == 1 ? 0 : 1, e2 = e0 + 2;
                res.Add(Walk(mPos[e0], mPos[e2]).ToArray());
                res.Add(Walk(mPos[e2], mPos[e0]).ToArray());
            }
            else if (kc == 3)
            {
                for (int i = 0; i < 3; i++) res.Add(Walk(mPos[(i + 2) % 3], mPos[i]).ToArray());
                res.Add(new[] { loop[mPos[0]], loop[mPos[1]], loop[mPos[2]] });
            }
            else
            {
                int ci = nodes.Count; nodes.Add(center);
                for (int i = 0; i < kc; i++) { var w = Walk(mPos[(i - 1 + kc) % kc], mPos[i]); w.Add(ci); res.Add(w.ToArray()); }
            }
            return res;
        }

        // Неудачная проекция (вывернутая ячейка у границы) — вернуть узел на прямое ребро
        if (projected.Count > 0)
        {
            var touched = new Dictionary<int, List<int>>();
            for (int c = 0; c < outCells.Count; c++)
                foreach (int nd in outCells[c]) if (projected.ContainsKey(nd)) { if (!touched.TryGetValue(nd, out var l)) touched[nd] = l = new(); l.Add(c); }
            foreach (var (nd, cl) in touched)
                if (cl.Any(c => Area(nodes, outCells[c]) <= 0)) nodes[nd] = projected[nd];
        }

        // Удалить неиспользуемые узлы (центры несостоявшихся разбиений)
        var mesh = Assemble(nodes, outCells, tags, level, family, families, hist?.OriginalNodeCount ?? m.NodeCount);
        return new Result { Mesh = mesh, Parent = parent.ToArray(), Requested = requested, Refined = refined, Directional = directional };
    }

    /// <summary>
    /// Сетка из списка ячеек: неиспользуемые узлы удаляются с сохранением порядка остальных (узлы исходной сетки
    /// остаются первыми и с прежними номерами), граничные зоны — по ключам рёбер, история семей сжимается.
    /// </summary>
    private static Mesh2D Assemble(List<Vec2> nodes, List<int[]> outCells, Dictionary<long, string> tags, List<int> level,
        List<int> family, List<RefinementHistory.Family> families, int originalNodes)
    {
        var isUsed = new bool[nodes.Count];
        foreach (var cell in outCells) foreach (int o in cell) isUsed[o] = true;
        var used = new int[nodes.Count];
        var finalNodes = new List<Vec2>(nodes.Count);
        for (int i = 0; i < nodes.Count; i++) { used[i] = isUsed[i] ? finalNodes.Count : -1; if (isUsed[i]) finalNodes.Add(nodes[i]); }
        foreach (var cell in outCells) for (int i = 0; i < cell.Length; i++) cell[i] = used[cell[i]];
        var finalTags = EdgeKey.Map<string>();
        foreach (var (key, z) in tags)
        {
            int a = (int)(key >> 32), b = (int)(key & 0xffffffff);
            if (a < used.Length && b < used.Length && used[a] >= 0 && used[b] >= 0) finalTags[DelaunayMesher.Key(used[a], used[b])] = z;
        }
        // узлы исходной сетки используются всегда, поэтому их номера не меняются
        int orig = Math.Min(originalNodes, finalNodes.Count);
        return new Mesh2D(finalNodes, outCells, (a, b) => finalTags.TryGetValue(DelaunayMesher.Key(a, b), out var z) ? z : null)
        {
            CellLevel = level.ToArray(),
            History = RefinementHistory.Compact(orig, family.ToArray(), families, used),
        };
    }

    public sealed class CoarsenResult
    {
        public required Mesh2D Mesh { get; init; }
        /// <summary>Ячейки исходной сетки, из которых состоит каждая ячейка новой (одна — ячейка не менялась).</summary>
        public required int[][] Sources { get; init; }
        /// <summary>Сколько семей слито (сколько родительских ячеек восстановлено).</summary>
        public int Merged { get; init; }
        /// <summary>Сколько семей было отмечено целиком, но не слито (баланс 2:1 или геометрия).</summary>
        public int Blocked { get; init; }
    }

    /// <summary>
    /// Огрубление: дети одной родительской ячейки (семья в <see cref="Mesh2D.History"/>), если все они отмечены и ни один
    /// не измельчён дальше, сливаются обратно в родителя. Баланс 2:1 сохраняется: семья не сливается, если у неё есть
    /// сосед на два уровня мельче после слияния. Лишние узлы (середины рёбер, центр, спроецированные на стенку узлы)
    /// удаляются, если они больше не угол ни одной ячейки; узлы исходной сетки остаются всегда. Повторное огрубление
    /// всех ячеек возвращает исходную сетку.
    /// </summary>
    public static CoarsenResult Coarsen(Mesh2D m, IReadOnlyList<bool> mark)
    {
        int nc = m.CellCount;
        var hist = m.History;
        CoarsenResult Same() => new() { Mesh = m, Sources = Enumerable.Range(0, nc).Select(c => new[] { c }).ToArray() };
        if (hist == null) return Same();
        var groups = new Dictionary<int, List<int>>();
        for (int c = 0; c < nc; c++)
        {
            int f = hist.FamilyOf(c);
            if (f < 0) continue;
            if (!groups.TryGetValue(f, out var l)) groups[f] = l = new List<int>();
            l.Add(c);
        }
        var merging = new int[nc]; Array.Fill(merging, -1);
        var cand = new List<int>();
        int marked = 0;
        foreach (var (f, cells) in groups)
        {
            if (cells.Count != hist.Families[f].Size || !cells.All(c => mark[c])) continue;
            int lv = m.Level(cells[0]);
            if (lv < 1 || cells.Any(c => m.Level(c) != lv)) continue;
            marked++;
            cand.Add(f);
            foreach (int c in cells) merging[c] = f;
        }
        // баланс 2:1 после слияния: уровень соседа (с учётом его слияния) не выше уровня детей
        for (bool changed = true; changed;)
        {
            changed = false;
            foreach (int f in cand)
            {
                var cells = groups[f];
                if (merging[cells[0]] != f) continue;
                int lv = m.Level(cells[0]);
                bool ok = true;
                foreach (int c in cells)
                    foreach (int fc in m.CellFaces[c])
                    {
                        int nb = m.Owner[fc] == c ? m.Neighbour[fc] : m.Owner[fc];
                        if (nb < 0 || merging[nb] == f) continue;
                        if (m.Level(nb) - (merging[nb] >= 0 ? 1 : 0) > lv) { ok = false; break; }
                    }
                if (!ok) { foreach (int c in cells) merging[c] = -1; changed = true; }
            }
        }
        // контуры слитых ячеек: рёбра детей без пар встречных
        var merged = new Dictionary<int, int[]>();
        foreach (int f in cand)
        {
            var cells = groups[f];
            if (merging[cells[0]] != f) continue;
            var loop = UnionLoop(cells.Select(c => m.Cells[c]));
            if (loop == null) { foreach (int c in cells) merging[c] = -1; continue; }
            merged[f] = loop;
        }
        if (merged.Count == 0) return new CoarsenResult { Mesh = m, Sources = Same().Sources, Blocked = marked };

        var outCells = new List<int[]>(nc);
        var sources = new List<int[]>(nc);
        var level = new List<int>(nc);
        var family = new List<int>(nc);
        var mergedFamily = new List<int>(); // семья слитой ячейки (по номеру в outCells) или −1
        var done = new HashSet<int>();
        for (int c = 0; c < nc; c++)
        {
            int f = merging[c];
            if (f < 0)
            {
                outCells.Add((int[])m.Cells[c].Clone()); sources.Add(new[] { c }); level.Add(m.Level(c)); family.Add(hist.FamilyOf(c)); mergedFamily.Add(-1);
                continue;
            }
            if (!done.Add(f)) continue;
            outCells.Add(merged[f]); sources.Add(groups[f].ToArray()); level.Add(m.Level(c) - 1); family.Add(hist.Families[f].Parent); mergedFamily.Add(f);
        }

        // Лишние узлы слитых ячеек: не угол ни одной ячейки, где они встречаются, и не стык разных граничных зон
        var tags = m.BoundaryTags();
        var users = new Dictionary<int, List<int>>();
        for (int i = 0; i < outCells.Count; i++)
        {
            if (mergedFamily[i] < 0) continue;
            foreach (int nd in outCells[i]) if (nd >= hist.OriginalNodeCount && !users.ContainsKey(nd)) users[nd] = new List<int>();
        }
        for (int i = 0; i < outCells.Count; i++)
            foreach (int nd in outCells[i]) if (users.TryGetValue(nd, out var l)) l.Add(i);
        var nodes = new List<Vec2>(m.Nodes);
        var remove = new HashSet<int>();
        foreach (var (nd, cellsUsing) in users)
        {
            bool keep = false;
            foreach (int i in cellsUsing)
            {
                var cell = outCells[i];
                int f = mergedFamily[i];
                if (f >= 0) { if (hist.Families[f].Corners.Contains(nd)) { keep = true; break; } }
                else
                {
                    int pos = Array.IndexOf(cell, nd);
                    if (Corners(nodes, cell).Contains(pos)) { keep = true; break; }
                }
                // стык зон: соседние по контуру граничные рёбра с разными зонами
                int k = Array.IndexOf(cell, nd), n = cell.Length;
                tags.TryGetValue(DelaunayMesher.Key(cell[(k - 1 + n) % n], nd), out var z0);
                tags.TryGetValue(DelaunayMesher.Key(nd, cell[(k + 1) % n]), out var z1);
                if (z0 != null && z1 != null && z0 != z1) { keep = true; break; }
            }
            if (!keep) remove.Add(nd);
        }
        if (remove.Count > 0)
            for (int i = 0; i < outCells.Count; i++)
            {
                var cell = outCells[i];
                if (!cell.Any(remove.Contains)) continue;
                var kept = new List<int>(cell.Length);
                int n = cell.Length;
                int start = Array.FindIndex(cell, nd => !remove.Contains(nd));
                if (start < 0) continue;
                for (int t = 0; t < n; t++)
                {
                    int a = cell[(start + t) % n];
                    if (remove.Contains(a)) continue;
                    kept.Add(a);
                    // граничная зона ребра к следующему оставшемуся узлу — по первому отрезку
                    int nx = cell[(start + t + 1) % n];
                    if (!remove.Contains(nx)) continue;
                    int u = t + 1;
                    while (remove.Contains(cell[(start + u) % n])) u++;
                    int b = cell[(start + u) % n];
                    if (tags.TryGetValue(DelaunayMesher.Key(a, nx), out var z)) tags[DelaunayMesher.Key(a, b)] = z;
                }
                outCells[i] = kept.ToArray();
            }
        var mesh = Assemble(nodes, outCells, tags, level, family, new List<RefinementHistory.Family>(hist.Families), hist.OriginalNodeCount);
        return new CoarsenResult { Mesh = mesh, Sources = sources.ToArray(), Merged = merged.Count, Blocked = marked - merged.Count };
    }

    /// <summary>
    /// Контур объединения многоугольников (против часовой стрелки): рёбра, у которых нет встречного ребра
    /// в другом многоугольнике, сцепленные в цикл. null — объединение не односвязно.
    /// </summary>
    private static int[]? UnionLoop(IEnumerable<int[]> cells)
    {
        var edges = new HashSet<long>();
        var list = new List<(int A, int B)>();
        foreach (var c in cells)
            for (int i = 0; i < c.Length; i++) { int a = c[i], b = c[(i + 1) % c.Length]; list.Add((a, b)); edges.Add(((long)a << 32) | (uint)b); }
        var next = new Dictionary<int, int>();
        foreach (var (a, b) in list)
        {
            if (edges.Contains(((long)b << 32) | (uint)a)) continue;
            if (!next.TryAdd(a, b)) return null;
        }
        if (next.Count < 3) return null;
        var loop = new List<int>(next.Count);
        int s0 = next.Keys.First(), p = s0;
        do
        {
            loop.Add(p);
            if (!next.TryGetValue(p, out p) || loop.Count > next.Count) return null;
        } while (p != s0);
        return loop.Count == next.Count ? loop.ToArray() : null;
    }

    /// <summary>Перенос поля на огрублённую сетку: среднее по площади детей (консервативно).</summary>
    public static double[] TransferCoarsened(Mesh2D old, CoarsenResult r, double[] w, int nvar)
    {
        var res = new double[r.Mesh.CellCount * nvar];
        for (int c = 0; c < r.Sources.Length; c++)
        {
            double area = 0;
            foreach (int s in r.Sources[c])
            {
                double a = old.CellArea[s];
                area += a;
                for (int k = 0; k < nvar; k++) res[c * nvar + k] += a * w[s * nvar + k];
            }
            for (int k = 0; k < nvar; k++) res[c * nvar + k] /= area;
        }
        return res;
    }

    /// <summary>
    /// Режим дробления четырёхугольника по направлению изменения поля: если оно почти вдоль рёбер 0 и 2
    /// (|cos| ≥ 0.85 и заметно больше, чем у рёбер 1 и 3), делятся рёбра 0 и 2; наоборот — рёбра 1 и 3; иначе изотропно.
    /// </summary>
    private static int SplitMode(IReadOnlyList<Vec2> nodes, int[] cell, int[] k, Vec2 dir)
    {
        if (dir.Length <= 0) return 0;
        var d = dir / dir.Length;
        Vec2 E(int i) { var e = nodes[cell[k[(i + 1) % 4]]] - nodes[cell[k[i]]]; return e / Math.Max(e.Length, 1e-300); }
        double c0 = 0.5 * (Math.Abs(Vec2.Dot(d, E(0))) + Math.Abs(Vec2.Dot(d, E(2))));
        double c1 = 0.5 * (Math.Abs(Vec2.Dot(d, E(1))) + Math.Abs(Vec2.Dot(d, E(3))));
        if (c0 >= 0.85 && c0 > c1 + 0.3) return 1;
        if (c1 >= 0.85 && c1 > c0 + 0.3) return 2;
        return 0;
    }

    /// <summary>Индексы угловых узлов ячейки (узлы на прямой между соседями — висячие, не углы).</summary>
    public static int[] Corners(IReadOnlyList<Vec2> nodes, int[] cell)
    {
        int n = cell.Length;
        var k = new List<int>(n);
        for (int i = 0; i < n; i++)
        {
            var a = nodes[cell[(i - 1 + n) % n]]; var p = nodes[cell[i]]; var b = nodes[cell[(i + 1) % n]];
            var u = p - a; var v = b - p;
            double cr = Vec2.Cross(u, v), dt = Vec2.Dot(u, v);
            if (dt > 0 && Math.Abs(cr) <= 1e-6 * u.Length * v.Length) continue;
            k.Add(i);
        }
        if (k.Count < 3) return Enumerable.Range(0, n).ToArray();
        return k.ToArray();
    }

    private static double Area(List<Vec2> nodes, int[] c)
    {
        double a = 0;
        for (int i = 0; i < c.Length; i++) a += Vec2.Cross(nodes[c[i]], nodes[c[(i + 1) % c.Length]]);
        return 0.5 * a;
    }

    /// <summary>
    /// Перенос поля на измельчённую сетку: линейная реконструкция внутри исходной ячейки по МНК-градиенту
    /// с ограничителем Барта (значения в дочерних ячейках не выходят за пределы соседей). Консервативен:
    /// сумма по дочерним ячейкам площадь·значение равна исходной (центр масс родителя — центр масс детей).
    /// Если состояние в какой-либо дочерней ячейке недопустимо (<paramref name="admissible"/>), для всех детей
    /// этой ячейки берётся значение родителя (тоже консервативно).
    /// </summary>
    public static double[] Transfer(Mesh2D old, Result r, double[] w, int nvar, Func<double[], bool>? admissible = null)
    {
        var m = r.Mesh;
        int nc = old.CellCount;
        var grad = new double[nc * nvar * 2];
        var phi = new double[nc * nvar];
        for (int c = 0; c < nc; c++)
        {
            double sxx = 0, sxy = 0, syy = 0;
            var nb = Neighbours(old, c);
            foreach (int q in nb) { var d = old.CellCenter[q] - old.CellCenter[c]; double wt = 1 / d.LengthSq; sxx += wt * d.X * d.X; sxy += wt * d.X * d.Y; syy += wt * d.Y * d.Y; }
            double det = sxx * syy - sxy * sxy;
            for (int k = 0; k < nvar; k++)
            {
                double bx = 0, by = 0, mn = w[c * nvar + k], mx = mn;
                foreach (int q in nb)
                {
                    var d = old.CellCenter[q] - old.CellCenter[c]; double wt = 1 / d.LengthSq;
                    double dv = w[q * nvar + k] - w[c * nvar + k];
                    bx += wt * d.X * dv; by += wt * d.Y * dv;
                    mn = Math.Min(mn, w[q * nvar + k]); mx = Math.Max(mx, w[q * nvar + k]);
                }
                double gx = 0, gy = 0;
                if (Math.Abs(det) > 1e-300 * (sxx * syy + 1e-300)) { gx = (syy * bx - sxy * by) / det; gy = (sxx * by - sxy * bx) / det; }
                grad[(c * nvar + k) * 2] = gx; grad[(c * nvar + k) * 2 + 1] = gy;
                // Ограничитель Барта по вершинам исходной ячейки
                double lim = 1, wc = w[c * nvar + k];
                foreach (int nd in old.Cells[c])
                {
                    var d = old.Nodes[nd] - old.CellCenter[c];
                    double dv = gx * d.X + gy * d.Y;
                    if (dv > 1e-300) lim = Math.Min(lim, (mx - wc) / dv);
                    else if (dv < -1e-300) lim = Math.Min(lim, (mn - wc) / dv);
                }
                phi[c * nvar + k] = Math.Max(0, lim);
            }
        }
        var res = new double[m.CellCount * nvar];
        var bad = new bool[nc];
        var tmp = new double[nvar];
        for (int c = 0; c < m.CellCount; c++)
        {
            int p = r.Parent[c];
            var d = m.CellCenter[c] - old.CellCenter[p];
            for (int k = 0; k < nvar; k++)
            {
                int i = p * nvar + k;
                res[c * nvar + k] = tmp[k] = w[i] + phi[i] * (grad[i * 2] * d.X + grad[i * 2 + 1] * d.Y);
            }
            if (admissible != null && !admissible(tmp)) bad[p] = true;
        }
        if (admissible != null)
            for (int c = 0; c < m.CellCount; c++)
                if (bad[r.Parent[c]]) Array.Copy(w, r.Parent[c] * nvar, res, c * nvar, nvar);
        return res;
    }

    private static List<int> Neighbours(Mesh2D m, int c)
    {
        var l = new List<int>(m.CellFaces[c].Length);
        foreach (int f in m.CellFaces[c])
        {
            int q = m.Owner[f] == c ? m.Neighbour[f] : m.Owner[f];
            if (q >= 0) l.Add(q);
        }
        return l;
    }
}
