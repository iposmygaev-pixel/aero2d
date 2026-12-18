using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

/// <summary>
/// Треугольная сетка Делоне с восстановлением границ и уточнением по Рапперту:
/// вставка Боуэра–Уотсона, сегменты границы не пересекаются, качество по мин. углу и функции размера.
/// </summary>
public sealed class DelaunayMesher
{
    // ---- данные триангуляции ----
    private readonly List<Vec2> _p = new();
    private readonly List<int> _v = new();   // 3 вершины на треугольник (против ч.с.)
    private readonly List<int> _adj = new(); // сосед через ребро (v[k], v[k+1])
    private readonly List<bool> _alive = new();
    private readonly List<sbyte> _in = new(); // 1 — в области, 0 — вне, -1 — не определено
    private readonly Stack<int> _free = new();
    private int _last;

    // ---- сегменты ----
    private sealed class Seg
    {
        public int A, B, Orig; public string Zone = "";
        /// <summary>Периодический двойник: делится вместе с этим сегментом (точки сторон совпадают после сдвига).</summary>
        public Seg? Partner;
        public bool Dead;
    }
    private readonly List<Seg> _segs = new();
    private readonly Dictionary<long, Seg> _segByKey = EdgeKey.Map<Seg>();
    private bool _walls;

    private readonly List<Polyline> _outer = new();
    private readonly List<Polyline> _holes = new();

    public Func<Vec2, double> SizeFunction { get; set; } = _ => double.MaxValue;
    /// <summary>Минимальный угол треугольника, градусы (до ~30).</summary>
    public double MinAngleDeg { get; set; } = 25;
    /// <summary>Сегменты и рёбра короче этого не дробятся (защита от зацикливания у острых углов).</summary>
    public double MinLength { get; set; } = 1e-6;
    public int MaxPoints { get; set; } = 400_000;
    public int SmoothingPasses { get; set; } = 3;


    /// <summary>Добавить замкнутый контур. outer = true — внешняя граница, иначе — отверстие (тело).</summary>
    /// <param name="zones">Имя зоны для каждого сегмента i (точки i → i+1).</param>
    public void AddLoop(Polyline loop, bool outer, Func<int, string> zones)
    {
        (outer ? _outer : _holes).Add(loop);
        int baseIdx = _boundaryPts.Count;
        for (int i = 0; i < loop.Points.Count; i++) _boundaryPts.Add(loop.Points[i]);
        for (int i = 0; i < loop.Points.Count; i++)
            _pendingSegs.Add((baseIdx + i, baseIdx + (i + 1) % loop.Points.Count, zones(i)));
    }

    private readonly List<Vec2> _boundaryPts = new();
    private readonly List<(int, int, string)> _pendingSegs = new();
    private readonly List<(int, int)> _pendingLinks = new();

    /// <summary>
    /// Связать два сегмента (номера — в порядке добавления по всем контурам) как периодические: сегмент b — копия a,
    /// сдвинутая на постоянный вектор. При дроблении оба делятся пополам одновременно, и узлы сторон совпадают
    /// после сдвига — грани сшиваются в периодические.
    /// </summary>
    public void LinkSegments(int a, int b) => _pendingLinks.Add((a, b));

    public sealed class Result
    {
        public List<Vec2> Nodes = new();
        public List<int[]> Triangles = new();
        public Dictionary<long, string> BoundaryTags = EdgeKey.Map<string>();
        /// <summary>Для каждого исходного сегмента — цепочка узлов (после дробления), от A к B.</summary>
        public List<int[]> SegmentChains = new();
    }

    public Result Generate()
    {
        var (mn, mx) = BoundsOf(_boundaryPts);
        var c = (mn + mx) * 0.5; double r = Math.Max(mx.X - mn.X, mx.Y - mn.Y) * 20 + 1;
        AddPoint(c + new Vec2(-r * 1.8, -r)); AddPoint(c + new Vec2(r * 1.8, -r)); AddPoint(c + new Vec2(0, r * 2));
        NewTri(0, 1, 2, -1, -1, -1, -1);
        _last = 0;
        var map = new int[_boundaryPts.Count];
        for (int i = 0; i < _boundaryPts.Count; i++) map[i] = InsertPoint(_boundaryPts[i]); // совпадающие точки сливаются
        int origId = 0;
        var created = new List<Seg>(_pendingSegs.Count);
        foreach (var (a, b, z) in _pendingSegs)
        {
            var s = new Seg { A = map[a], B = map[b], Zone = z, Orig = origId++ };
            _segs.Add(s); _segByKey[Key(s.A, s.B)] = s; created.Add(s);
        }
        foreach (var (a, b) in _pendingLinks) { created[a].Partner = created[b]; created[b].Partner = created[a]; }
        // 1. Восстановление границ (конформная триангуляция Делоне)
        _walls = false;
        _segs.RemoveAll(s => s.A == s.B); // нулевые отрезки (повторяющиеся точки контура)
        foreach (var k in _segByKey.Where(kv => kv.Value.A == kv.Value.B).Select(kv => kv.Key).ToList()) _segByKey.Remove(k);
        for (int pass = 0; ; pass++)
        {
            var edges = EdgeSet();
            var missing = _segs.Where(s => !edges.Contains(Key(s.A, s.B))).ToList();
            if (missing.Count == 0) break;
            if (pass == 60 || _p.Count > MaxPoints)
                throw new InvalidOperationException("Не удалось восстановить границы: контуры пересекаются или касаются друг друга");
            foreach (var s in missing) if (!s.Dead) SplitSegment(s);
        }
        // 2. Определение треугольников области
        for (int t = 0; t < _alive.Count; t++) if (_alive[t]) _in[t] = (sbyte)(Inside(Centroid(t)) ? 1 : 0);
        _walls = true;
        // 3. Уточнение
        double B = 1.0 / (2 * Math.Sin(MinAngleDeg * Math.PI / 180));
        var queue = new Queue<int>();
        for (int t = 0; t < _alive.Count; t++) if (_alive[t] && _in[t] == 1) queue.Enqueue(t);
        int guard = 0;
        while (queue.Count > 0 && _p.Count < MaxPoints && guard++ < 20 * MaxPoints)
        {
            int t = queue.Dequeue();
            if (!_alive[t] || _in[t] != 1) continue;
            int a = _v[3 * t], b = _v[3 * t + 1], cc = _v[3 * t + 2];
            var pa = _p[a]; var pb = _p[b]; var pc = _p[cc];
            var cen = Circumcenter(pa, pb, pc);
            double R = Vec2.Dist(cen, pa);
            double lmin = Math.Min(Vec2.Dist(pa, pb), Math.Min(Vec2.Dist(pb, pc), Vec2.Dist(pc, pa)));
            var g = (pa + pb + pc) / 3;
            double h = SizeFunction(g);
            bool tooBig = R > h / Math.Sqrt(3) * 1.15;
            bool badShape = R / lmin > B && lmin > MinLength * 2;
            if (!tooBig && !badShape) continue;
            // Посягательство на сегменты
            var enc = Encroached(cen);
            if (enc.Count > 0)
            {
                bool any = false;
                foreach (var s in enc)
                    if (!s.Dead && Vec2.Dist(_p[s.A], _p[s.B]) > 2 * MinLength) { SplitSegment(s, queue); any = true; }
                if (any && _alive[t]) queue.Enqueue(t);
                continue;
            }
            int loc = Locate(cen);
            if (loc < 0 || _in[loc] != 1) continue;
            InsertPoint(cen, queue, loc);
            if (_alive[t]) queue.Enqueue(t);
        }
        // 4. Сборка результата
        var res = new Result();
        var remap = new int[_p.Count]; Array.Fill(remap, -1);
        for (int t = 0; t < _alive.Count; t++)
        {
            if (!_alive[t] || _in[t] != 1) continue;
            var tri = new int[3];
            for (int k = 0; k < 3; k++)
            {
                int v = _v[3 * t + k];
                if (remap[v] < 0) { remap[v] = res.Nodes.Count; res.Nodes.Add(_p[v]); }
                tri[k] = remap[v];
            }
            res.Triangles.Add(tri);
        }
        foreach (var s in _segs) if (remap[s.A] >= 0 && remap[s.B] >= 0) res.BoundaryTags[Key(remap[s.A], remap[s.B])] = s.Zone;
        // Цепочки исходных сегментов
        // (у нулевого отрезка — один узел, чтобы номера цепочек совпадали с номерами исходных отрезков)
        var byOrig = _segs.ToLookup(s => s.Orig);
        for (int k = 0; k < _pendingSegs.Count; k++)
        {
            var (ia, ib, _) = _pendingSegs[k];
            var A = _boundaryPts[ia]; var Bp = _boundaryPts[ib]; var d = Bp - A;
            var nodesOn = byOrig[k].Any()
                ? byOrig[k].SelectMany(s => new[] { s.A, s.B }).Distinct().OrderBy(v => Vec2.Dot(_p[v] - A, d)).Select(v => remap[v]).ToArray()
                : new[] { remap[map[ia]] };
            res.SegmentChains.Add(nodesOn);
        }
        Smooth(res);
        return res;
    }

    private void Smooth(Result res)
    {
        if (SmoothingPasses <= 0) return;
        int n = res.Nodes.Count;
        var fixedNode = new bool[n];
        foreach (var k in res.BoundaryTags.Keys) { fixedNode[(int)(k >> 32)] = true; fixedNode[(int)(k & 0xffffffff)] = true; }
        var nbr = new List<int>[n];
        for (int i = 0; i < n; i++) nbr[i] = new List<int>(6);
        var nodeTris = new List<int>[n];
        for (int i = 0; i < n; i++) nodeTris[i] = new List<int>(6);
        for (int t = 0; t < res.Triangles.Count; t++)
        {
            var tr = res.Triangles[t];
            for (int k = 0; k < 3; k++)
            {
                int a = tr[k], b = tr[(k + 1) % 3];
                if (!nbr[a].Contains(b)) nbr[a].Add(b);
                if (!nbr[b].Contains(a)) nbr[b].Add(a);
                nodeTris[a].Add(t);
            }
        }
        for (int pass = 0; pass < SmoothingPasses; pass++)
            for (int i = 0; i < n; i++)
            {
                if (fixedNode[i] || nbr[i].Count == 0) continue;
                var old = res.Nodes[i];
                var avg = Vec2.Zero; foreach (var j in nbr[i]) avg += res.Nodes[j];
                avg /= nbr[i].Count;
                res.Nodes[i] = avg;
                // Откат при вывороте ячейки
                foreach (var t in nodeTris[i])
                {
                    var tr = res.Triangles[t];
                    if (Vec2.Cross(res.Nodes[tr[1]] - res.Nodes[tr[0]], res.Nodes[tr[2]] - res.Nodes[tr[0]]) <= 0) { res.Nodes[i] = old; break; }
                }
            }
    }

    // ================= ядро Боуэра–Уотсона =================

    private int AddPoint(Vec2 p) { _p.Add(p); return _p.Count - 1; }

    private int NewTri(int a, int b, int c, int na, int nb, int nc, sbyte inside)
    {
        int t;
        if (_free.Count > 0)
        {
            t = _free.Pop();
            _v[3 * t] = a; _v[3 * t + 1] = b; _v[3 * t + 2] = c;
            _adj[3 * t] = na; _adj[3 * t + 1] = nb; _adj[3 * t + 2] = nc;
            _alive[t] = true; _in[t] = inside;
        }
        else
        {
            t = _alive.Count;
            _v.Add(a); _v.Add(b); _v.Add(c); _adj.Add(na); _adj.Add(nb); _adj.Add(nc); _alive.Add(true); _in.Add(inside);
        }
        return t;
    }

    private static double Orient(Vec2 a, Vec2 b, Vec2 c) => Vec2.Cross(b - a, c - a);

    private static bool InCircle(Vec2 a, Vec2 b, Vec2 c, Vec2 d)
    {
        double adx = a.X - d.X, ady = a.Y - d.Y, bdx = b.X - d.X, bdy = b.Y - d.Y, cdx = c.X - d.X, cdy = c.Y - d.Y;
        double det = (adx * adx + ady * ady) * (bdx * cdy - cdx * bdy)
                   - (bdx * bdx + bdy * bdy) * (adx * cdy - cdx * ady)
                   + (cdx * cdx + cdy * cdy) * (adx * bdy - bdx * ady);
        return det > 0;
    }

    private int Locate(Vec2 p, int start = -1)
    {
        int t = start >= 0 && _alive[start] ? start : (_alive[_last] ? _last : _alive.IndexOf(true));
        var rnd = 0;
        int prev = -1;
        for (int steps = 0; steps < 1_000_000; steps++)
        {
            bool moved = false;
            for (int kk = 0; kk < 3; kk++)
            {
                int k = (kk + rnd) % 3;
                int nt = _adj[3 * t + k];
                // ребро, через которое пришли, не проверяется: точка на нём (с ошибкой округления по обе стороны)
                // иначе гоняла бы поиск между двумя треугольниками
                if (nt >= 0 && nt == prev) continue;
                int a = _v[3 * t + k], b = _v[3 * t + (k + 1) % 3];
                if (Orient(_p[a], _p[b], p) < 0)
                {
                    if (nt < 0) return -1;
                    prev = t; t = nt; moved = true; break;
                }
            }
            rnd = (rnd + 1) % 3;
            if (!moved) return t;
        }
        return -1;
    }

    private int InsertPoint(Vec2 p, Queue<int>? queue = null, int hint = -1)
    {
        int t0 = Locate(p, hint);
        if (t0 < 0) throw new InvalidOperationException("Точка вне триангуляции");
        // Совпадающая вершина?
        for (int k = 0; k < 3; k++) if (Vec2.Dist(_p[_v[3 * t0 + k]], p) < 1e-14) return _v[3 * t0 + k];
        int pi = AddPoint(p);
        var cavity = new HashSet<int> { t0 };
        var stack = new Stack<int>(); stack.Push(t0);
        while (stack.Count > 0)
        {
            int t = stack.Pop();
            for (int k = 0; k < 3; k++)
            {
                int nt = _adj[3 * t + k];
                if (nt < 0 || cavity.Contains(nt)) continue;
                if (_walls && _segByKey.ContainsKey(Key(_v[3 * t + k], _v[3 * t + (k + 1) % 3]))) continue;
                if (InCircle(_p[_v[3 * nt]], _p[_v[3 * nt + 1]], _p[_v[3 * nt + 2]], p)) { cavity.Add(nt); stack.Push(nt); }
            }
        }
        // Граница полости
        var bnd = new List<(int a, int b, int outT, sbyte inside)>();
        foreach (var t in cavity)
            for (int k = 0; k < 3; k++)
            {
                int nt = _adj[3 * t + k];
                if (nt >= 0 && cavity.Contains(nt)) continue;
                bnd.Add((_v[3 * t + k], _v[3 * t + (k + 1) % 3], nt, _in[t]));
            }
        foreach (var t in cavity) { _alive[t] = false; _free.Push(t); }
        var byStart = new Dictionary<int, int>();
        var created = new List<int>(bnd.Count);
        foreach (var (a, b, outT, inside) in bnd)
        {
            int nt = NewTri(a, b, pi, outT, -1, -1, inside);
            created.Add(nt);
            byStart[a] = nt;
            if (outT >= 0)
                for (int k = 0; k < 3; k++)
                    if (_v[3 * outT + k] == b && _v[3 * outT + (k + 1) % 3] == a) { _adj[3 * outT + k] = nt; break; }
        }
        foreach (var nt in created)
        {
            int b = _v[3 * nt + 1], a = _v[3 * nt];
            _adj[3 * nt + 1] = byStart.TryGetValue(b, out var tb) ? tb : -1; // ребро (b, p)
            // ребро (p, a): треугольник, у которого b == a, т.е. (x, a, p)
        }
        var byEnd = new Dictionary<int, int>();
        foreach (var nt in created) byEnd[_v[3 * nt + 1]] = nt;
        foreach (var nt in created) _adj[3 * nt + 2] = byEnd.TryGetValue(_v[3 * nt], out var ta) ? ta : -1;
        _last = created[0];
        if (queue != null) foreach (var nt in created) if (_in[nt] == 1) queue.Enqueue(nt);
        return pi;
    }

    private void SplitSegment(Seg s, Queue<int>? queue = null)
    {
        var partner = s.Partner;
        var t = partner != null ? (_p[partner.A] + _p[partner.B] - _p[s.A] - _p[s.B]) * 0.5 : Vec2.Zero;
        var (s1, s2) = SplitOne(s, queue);
        if (partner == null || partner.Dead) return;
        var (p1, p2) = SplitOne(partner, queue);
        // половины-двойники: середина половины после сдвига совпадает с серединой двойника
        var m1 = (_p[s1.A] + _p[s1.B]) * 0.5 + t;
        bool direct = Vec2.Dist(m1, (_p[p1.A] + _p[p1.B]) * 0.5) <= Vec2.Dist(m1, (_p[p2.A] + _p[p2.B]) * 0.5);
        var (q1, q2) = direct ? (p1, p2) : (p2, p1);
        s1.Partner = q1; q1.Partner = s1; s2.Partner = q2; q2.Partner = s2;
    }

    private (Seg, Seg) SplitOne(Seg s, Queue<int>? queue)
    {
        var a = _p[s.A]; var b = _p[s.B];
        var m = (a + b) * 0.5;
        _segByKey.Remove(Key(s.A, s.B));
        _segs.Remove(s);
        s.Dead = true;
        int mi = InsertPoint(m, queue);
        var s1 = new Seg { A = s.A, B = mi, Zone = s.Zone, Orig = s.Orig };
        var s2 = new Seg { A = mi, B = s.B, Zone = s.Zone, Orig = s.Orig };
        _segs.Add(s1); _segs.Add(s2);
        _segByKey[Key(s1.A, s1.B)] = s1; _segByKey[Key(s2.A, s2.B)] = s2;
        return (s1, s2);
    }

    private List<Seg> Encroached(Vec2 q)
    {
        var list = new List<Seg>();
        foreach (var s in _segs)
        {
            var a = _p[s.A]; var b = _p[s.B];
            if (Vec2.Dot(a - q, b - q) < 0) list.Add(s);
        }
        return list;
    }

    private HashSet<long> EdgeSet()
    {
        var set = EdgeKey.Set();
        for (int t = 0; t < _alive.Count; t++)
            if (_alive[t]) for (int k = 0; k < 3; k++) set.Add(Key(_v[3 * t + k], _v[3 * t + (k + 1) % 3]));
        return set;
    }

    private Vec2 Centroid(int t) => (_p[_v[3 * t]] + _p[_v[3 * t + 1]] + _p[_v[3 * t + 2]]) / 3;

    private bool Inside(Vec2 p)
    {
        bool inOuter = _outer.Count == 0 || _outer.Any(o => o.Contains(p));
        return inOuter && !_holes.Any(h => h.Contains(p));
    }

    public static Vec2 Circumcenter(Vec2 a, Vec2 b, Vec2 c)
    {
        double d = 2 * (a.X * (b.Y - c.Y) + b.X * (c.Y - a.Y) + c.X * (a.Y - b.Y));
        if (Math.Abs(d) < 1e-300) return (a + b + c) / 3;
        double a2 = a.LengthSq, b2 = b.LengthSq, c2 = c.LengthSq;
        return new Vec2((a2 * (b.Y - c.Y) + b2 * (c.Y - a.Y) + c2 * (a.Y - b.Y)) / d,
                        (a2 * (c.X - b.X) + b2 * (a.X - c.X) + c2 * (b.X - a.X)) / d);
    }

    private static (Vec2, Vec2) BoundsOf(List<Vec2> pts)
    {
        double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
        foreach (var p in pts) { x0 = Math.Min(x0, p.X); y0 = Math.Min(y0, p.Y); x1 = Math.Max(x1, p.X); y1 = Math.Max(y1, p.Y); }
        return (new(x0, y0), new(x1, y1));
    }

    public static long Key(int a, int b) => EdgeKey.Of(a, b);
}
