using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>Критерий адаптации сетки.</summary>
public enum AdaptCriterion
{
    /// <summary>Скачок величины между соседними ячейками (градиент × размер).</summary>
    Gradient,
    /// <summary>Скачки уплотнения: перепад давления в зонах сжатия.</summary>
    Shock,
    /// <summary>Все ячейки в прямоугольной области.</summary>
    Region,
    /// <summary>Ячейки у граничной зоны (несколько слоёв).</summary>
    Boundary,
}

public sealed class AdaptSettings
{
    public AdaptCriterion Criterion { get; set; } = AdaptCriterion.Gradient;
    /// <summary>Величина для градиентного критерия.</summary>
    public FieldKind Field { get; set; } = FieldKind.Mach;
    /// <summary>Доля ячеек с наибольшим индикатором, которые измельчаются (если порог не задан).</summary>
    public double RefineFraction { get; set; } = 0.1;
    /// <summary>Порог нормированного (0…1) индикатора; 0 — отбор по доле ячеек.</summary>
    public double Threshold { get; set; } = 0;
    public int MaxLevel { get; set; } = 3;
    /// <summary>Минимальный размер ячейки (√площади), м; 0 — без ограничения.</summary>
    public double MinCellSize { get; set; } = 0;
    public int MaxCells { get; set; } = 300_000;
    /// <summary>Не отмечать сильно вытянутые ячейки (пристеночные слои); 0 — без ограничения.</summary>
    public double MaxAspectRatio { get; set; } = 20;
    public Vec2 RegionMin { get; set; } = new(-0.2, -0.5);
    public Vec2 RegionMax { get; set; } = new(1.5, 0.5);
    public string Zone { get; set; } = "wall";
    public int ZoneLayers { get; set; } = 3;
    /// <summary>
    /// Анизотропное дробление (критерии «градиент» и «скачки»): четырёхугольник делится пополам поперёк направления
    /// наибольшего изменения величины, если оно близко к направлению его рёбер; иначе — на четыре.
    /// </summary>
    public bool Anisotropic { get; set; }
    /// <summary>Новые узлы на стенках тел проецируются на исходную геометрию.</summary>
    public bool ProjectToGeometry { get; set; } = true;
    /// <summary>
    /// Огрублять: дети одной ячейки, у которых индикатор не выше <see cref="CoarsenBelow"/> (у критериев «область»
    /// и «зона» — вне области), сливаются обратно, если их не нужно измельчать.
    /// </summary>
    public bool Coarsen { get; set; }
    /// <summary>Порог нормированного индикатора (0…1) для огрубления.</summary>
    public double CoarsenBelow { get; set; } = 0.02;
}

public sealed class AdaptReport
{
    public int CellsBefore, CellsAfter, Marked, Refined, Directional, MaxLevel, Coarsened;
    public bool SolutionTransferred;
    public override string ToString() =>
        $"Адаптация: отмечено {Marked}, разбито {Refined} (с балансом 2:1{(Directional > 0 ? $"; пополам — {Directional}" : "")})" +
        (Coarsened > 0 ? $", слито {Coarsened}" : "") + $", ячеек {CellsBefore} → {CellsAfter}, макс. уровень {MaxLevel}" +
        (SolutionTransferred ? "; решение перенесено" : "");
}

/// <summary>Адаптация сетки проекта по решению или по области, с переносом решения.</summary>
public static class Adaptation
{
    public static bool NeedsSolution(AdaptCriterion c) => c is AdaptCriterion.Gradient or AdaptCriterion.Shock;

    /// <summary>Индикатор (0…1) в ячейках.</summary>
    public static double[] Indicator(Mesh2D m, FvSolver? s, AdaptSettings a)
    {
        int nc = m.CellCount;
        var e = new double[nc];
        switch (a.Criterion)
        {
            case AdaptCriterion.Gradient:
            {
                if (s == null) throw new InvalidOperationException("Для адаптации по градиенту нужно решение");
                var v = Fields.CellValues(m, s, a.Field);
                double range = v.Max() - v.Min();
                if (range <= 0) return e;
                for (int f = 0; f < m.InternalFaceCount; f++)
                {
                    int o = m.Owner[f], n = m.Neighbour[f];
                    double d = Math.Abs(v[n] - v[o]) / range;
                    e[o] = Math.Max(e[o], d); e[n] = Math.Max(e[n], d);
                }
                break;
            }
            case AdaptCriterion.Shock:
            {
                if (s == null) throw new InvalidOperationException("Для адаптации по скачкам нужно решение");
                for (int f = 0; f < m.InternalFaceCount; f++)
                {
                    int o = m.Owner[f], n = m.Neighbour[f];
                    double po = s.Pressure(o), pn = s.Pressure(n);
                    var dx = m.CellCenter[n] - m.CellCenter[o];
                    // сжатие: давление растёт вниз по потоку
                    if ((pn - po) * Vec2.Dot(s.Velocity(o) + s.Velocity(n), dx) <= 0) continue;
                    double d = Math.Abs(pn - po) / Math.Max(Math.Min(po, pn), 1e-300);
                    e[o] = Math.Max(e[o], d); e[n] = Math.Max(e[n], d);
                }
                double mx = e.Max();
                if (mx > 0) for (int c = 0; c < nc; c++) e[c] /= mx;
                break;
            }
            case AdaptCriterion.Region:
            {
                var (lo, hi) = (a.RegionMin, a.RegionMax);
                for (int c = 0; c < nc; c++)
                {
                    var p = m.CellCenter[c];
                    if (p.X >= Math.Min(lo.X, hi.X) && p.X <= Math.Max(lo.X, hi.X) && p.Y >= Math.Min(lo.Y, hi.Y) && p.Y <= Math.Max(lo.Y, hi.Y)) e[c] = 1;
                }
                break;
            }
            case AdaptCriterion.Boundary:
            {
                var z = m.FindZone(a.Zone) ?? throw new InvalidOperationException($"Нет граничной зоны «{a.Zone}»");
                var front = m.ZoneFaces(z.Id).Select(f => m.Owner[f]).Distinct().ToList();
                foreach (int c in front) e[c] = 1;
                for (int layer = 1; layer < Math.Max(1, a.ZoneLayers); layer++)
                {
                    var next = new List<int>();
                    foreach (int c in front)
                        foreach (int f in m.CellFaces[c])
                        {
                            int q = m.Owner[f] == c ? m.Neighbour[f] : m.Owner[f];
                            if (q >= 0 && e[q] == 0) { e[q] = 1; next.Add(q); }
                        }
                    front = next;
                }
                break;
            }
        }
        return e;
    }

    /// <summary>
    /// Направление наибольшего изменения величины критерия в ячейках (градиент по разностям с соседями,
    /// Σ Δv·d/|d|²): для «градиента» — выбранная величина, для «скачков» — давление.
    /// </summary>
    public static Vec2?[] Directions(Mesh2D m, FvSolver s, AdaptSettings a)
    {
        int nc = m.CellCount;
        var v = a.Criterion == AdaptCriterion.Shock ? Enumerable.Range(0, nc).Select(s.Pressure).ToArray() : Fields.CellValues(m, s, a.Field);
        var g = new Vec2[nc];
        for (int f = 0; f < m.InternalFaceCount; f++)
        {
            int o = m.Owner[f], n = m.Neighbour[f];
            var d = m.CellCenter[n] - m.CellCenter[o];
            double l2 = d.LengthSq;
            if (l2 <= 0) continue;
            var t = d * ((v[n] - v[o]) / l2);
            g[o] += t; g[n] += t;
        }
        return g.Select(x => x.Length > 0 ? (Vec2?)x : null).ToArray();
    }

    /// <summary>Отбор ячеек для измельчения по индикатору с учётом ограничений.</summary>
    public static bool[] Mark(Mesh2D m, double[] e, AdaptSettings a)
    {
        int nc = m.CellCount;
        var mark = new bool[nc];
        var q = a.MaxAspectRatio > 0 ? MeshQuality.Analyze(m) : null;
        bool Eligible(int c) =>
            m.Level(c) < a.MaxLevel && e[c] > 0
            && (a.MinCellSize <= 0 || Math.Sqrt(m.CellArea[c]) >= 2 * a.MinCellSize)
            && (q == null || q.CellAspectRatio[c] <= a.MaxAspectRatio);
        var cand = Enumerable.Range(0, nc).Where(Eligible).ToList();
        int budget = Math.Max(0, (a.MaxCells - nc) / 3);
        IEnumerable<int> chosen;
        if (a.Criterion is AdaptCriterion.Region or AdaptCriterion.Boundary) chosen = cand;
        else if (a.Threshold > 0) chosen = cand.Where(c => e[c] >= a.Threshold);
        else
        {
            double emax = cand.Count > 0 ? cand.Max(c => e[c]) : 0;
            int count = (int)Math.Ceiling(Math.Clamp(a.RefineFraction, 0, 1) * nc);
            chosen = cand.Where(c => e[c] > 1e-3 * emax).OrderByDescending(c => e[c]).Take(count);
        }
        foreach (int c in chosen.OrderByDescending(c => e[c]).Take(budget)) mark[c] = true;
        return mark;
    }

    /// <summary>Проекция на поверхности тел проекта (плотный контур исходной геометрии).</summary>
    public static Func<string, Vec2, Vec2>? Projector(Project p)
    {
        if (p.MeshKind is MeshKind.Imported or MeshKind.Channel) return null;
        var curves = new Dictionary<string, List<Vec2[]>>();
        foreach (var b in p.Bodies)
        {
            var spec = new BodySpec
            {
                Name = b.Name, Zone = b.Zone, Source = b.Source, NacaCode = b.NacaCode, Points = b.Points, Chord = b.Chord,
                AspectRatio = b.AspectRatio, AngleDeg = b.AngleDeg, OffsetX = b.OffsetX, OffsetY = b.OffsetY,
                PointsPerSide = b.Source == BodySource.Points ? b.PointsPerSide : Math.Max(b.PointsPerSide, 1500),
            };
            var pts = spec.Build().Points.ToArray();
            if (!curves.TryGetValue(b.Zone, out var l)) curves[b.Zone] = l = new();
            l.Add(pts);
        }
        if (curves.Count == 0) return null;
        return (zone, pt) =>
        {
            if (!curves.TryGetValue(zone, out var list)) return pt;
            Vec2 best = pt; double bd = double.MaxValue;
            foreach (var c in list)
                for (int i = 0; i < c.Length; i++)
                {
                    var a = c[i]; var b = c[(i + 1) % c.Length];
                    var d = b - a; double t = d.LengthSq > 0 ? Math.Clamp(Vec2.Dot(pt - a, d) / d.LengthSq, 0, 1) : 0;
                    var q = a + d * t; double dist = Vec2.Dist(q, pt);
                    if (dist < bd) { bd = dist; best = q; }
                }
            return best;
        };
    }

    /// <summary>
    /// Адаптировать сетку проекта; текущее решение переносится на новую сетку. С огрублением сначала сливаются
    /// семьи с малым индикатором (решение — средним по площади), затем дробятся отмеченные ячейки.
    /// </summary>
    public static AdaptReport Adapt(Project p, AdaptSettings? settings = null)
    {
        var a = settings ?? p.Adaptation;
        var m0 = p.Mesh ?? throw new InvalidOperationException("Сначала постройте сетку");
        if (m0.IsPeriodic) throw new InvalidOperationException("Адаптация сетки с периодическими границами (решётка профилей) не поддерживается: измельчите сетку параметрами генератора");
        var s = p.Solver != null && p.Solver.Mesh == m0 ? p.Solver : null;
        if (NeedsSolution(a.Criterion) && s == null) throw new InvalidOperationException("Для этого критерия нужно решение: выполните расчёт");
        var e = Indicator(m0, s, a);
        var mark0 = Mark(m0, e, a);
        var dirs0 = a.Anisotropic && s != null && NeedsSolution(a.Criterion) ? Directions(m0, s, a) : null;
        var state = s?.ExportState();
        var m = m0;
        bool[] mark = mark0;
        Vec2?[]? dirs = dirs0;
        int coarsened = 0;
        if (a.Coarsen && m0.History != null)
        {
            double below = a.Criterion is AdaptCriterion.Region or AdaptCriterion.Boundary ? 0 : Math.Max(0, a.CoarsenBelow);
            var cm = new bool[m0.CellCount];
            for (int c = 0; c < cm.Length; c++) cm[c] = !mark0[c] && e[c] <= below;
            var cr = MeshAdaptation.Coarsen(m0, cm);
            if (cr.Merged > 0)
            {
                coarsened = cr.Merged;
                if (state != null) state = MeshAdaptation.TransferCoarsened(m0, cr, state, s!.NVar);
                m = cr.Mesh;
                // отметки и направления — у неслитых ячеек (слитые не отмечены по построению)
                mark = cr.Sources.Select(src => src.Length == 1 && mark0[src[0]]).ToArray();
                dirs = dirs0 == null ? null : cr.Sources.Select(src => src.Length == 1 ? dirs0[src[0]] : null).ToArray();
            }
        }
        var r = MeshAdaptation.Refine(m, mark, a.MaxLevel, a.ProjectToGeometry ? Projector(p) : null, dirs == null ? null : c => dirs[c]);
        var rep = new AdaptReport
        {
            CellsBefore = m0.CellCount, CellsAfter = r.Mesh.CellCount, Marked = r.Requested, Refined = r.Refined, Directional = r.Directional,
            MaxLevel = r.Mesh.CellLevel?.DefaultIfEmpty().Max() ?? 0, Coarsened = coarsened,
        };
        p.Mesh = r.Mesh;
        p.Solver = null;
        if (s != null)
        {
            var ns = new FvSolver(r.Mesh, p.Setup);
            ns.Initialize();
            ns.ImportState(MeshAdaptation.Transfer(m, r, state!, s.NVar, w => s.IsAdmissible(w)));
            p.Solver = ns;
            rep.SolutionTransferred = true;
        }
        return rep;
    }

    /// <summary>
    /// Вернуть исходную сетку: огрублять все семьи, пока есть что сливать. Решение переносится средним по площади.
    /// Возвращает число слитых семей; 0 — сетка не адаптировалась или история адаптации неизвестна.
    /// </summary>
    public static int Unrefine(Project p)
    {
        var m0 = p.Mesh ?? throw new InvalidOperationException("Сначала постройте сетку");
        var s = p.Solver != null && p.Solver.Mesh == m0 ? p.Solver : null;
        var state = s?.ExportState();
        var m = m0;
        int total = 0;
        while (m.History != null)
        {
            var cr = MeshAdaptation.Coarsen(m, Enumerable.Repeat(true, m.CellCount).ToArray());
            if (cr.Merged == 0) break;
            if (state != null) state = MeshAdaptation.TransferCoarsened(m, cr, state, s!.NVar);
            m = cr.Mesh; total += cr.Merged;
        }
        if (total == 0) return 0;
        if (m.CellLevel is { } lv && lv.All(l => l == 0) && m.History is { } h && h.Families.Count == 0) { m.CellLevel = null; m.History = null; }
        p.Mesh = m;
        p.Solver = null;
        if (s != null)
        {
            var ns = new FvSolver(m, p.Setup);
            ns.Initialize();
            ns.ImportState(state!);
            p.Solver = ns;
        }
        return total;
    }
}
