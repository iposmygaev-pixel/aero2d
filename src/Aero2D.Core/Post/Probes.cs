using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>Зонд: точка и выражение, значение которого записывается во время расчёта.</summary>
public sealed class ProbeSpec
{
    public string Name { get; set; } = "";
    public double X { get; set; }
    public double Y { get; set; }
    /// <summary>Выражение калькулятора полей (по умолчанию — давление).</summary>
    public string Expression { get; set; } = "p";

    public ProbeSpec() { }
    public ProbeSpec(string name, double x, double y, string expression = "p") { Name = name; X = x; Y = y; Expression = expression; }

    public Vec2 Point => new(X, Y);

    internal bool SameAs(ProbeSpec o) => Name == o.Name && X == o.X && Y == o.Y && Expression == o.Expression;
    internal ProbeSpec Copy() => new(Name, X, Y, Expression);
}

/// <summary>История зонда: по итерациям (стационарный расчёт) или по физическому времени (нестационарный).</summary>
public sealed class ProbeTrace
{
    public ProbeSpec Spec { get; }
    /// <summary>Итерация или время, с.</summary>
    public List<double> X { get; } = new();
    public List<double> Values { get; } = new();
    /// <summary>История по физическому времени (иначе — по итерациям).</summary>
    public bool ByTime { get; internal set; }
    /// <summary>Ячейка, в которой лежит точка (−1 — точка вне области).</summary>
    public int Cell { get; internal set; } = -1;
    /// <summary>Ошибка выражения (тогда значения не пишутся).</summary>
    public string? Error { get; internal set; }

    internal ProbeTrace(ProbeSpec spec) { Spec = spec; }

    public double Last => Values.Count > 0 ? Values[^1] : double.NaN;

    internal void Clear() { X.Clear(); Values.Clear(); }
}

/// <summary>
/// Запись зондов решателя: после каждой итерации стационарного расчёта и после каждого шага по времени нестационарного.
/// Значение в точке — линейная реконструкция из ячейки, содержащей точку, с градиентом МНК по её соседям (точна для
/// линейного поля), ограниченная диапазоном значений в этих ячейках. Набор зондов берётся из постановки
/// (<see cref="FlowSetup.Probes"/>) и сверяется при каждой записи: добавленный во время расчёта зонд начинает писать
/// сразу, у неизменённых история сохраняется.
/// </summary>
public sealed class ProbeMonitor
{
    private readonly List<ProbeTrace> _traces = new();
    private FieldSampler? _sampler;
    private int[][] _stencil = Array.Empty<int[]>();
    private FieldExpression?[] _expr = Array.Empty<FieldExpression?>();
    private string _customKey = "";
    private CustomField[] _custom = Array.Empty<CustomField>();

    public IReadOnlyList<ProbeTrace> Traces => _traces;

    public ProbeTrace? Find(string name) => _traces.FirstOrDefault(t => string.Equals(t.Spec.Name, name, StringComparison.OrdinalIgnoreCase));

    /// <summary>Очистить истории (новая инициализация).</summary>
    public void Clear() { foreach (var t in _traces) t.Clear(); }

    /// <summary>
    /// Истории зондов в CSV (разделитель «;»): первая колонка — итерация или время, далее по колонке на зонд
    /// («имя: выражение»); пусто, где зонд в этой точке истории не писал.
    /// </summary>
    public string ToCsv()
    {
        var ci = System.Globalization.CultureInfo.InvariantCulture;
        var traces = _traces.ToArray();
        bool byTime = traces.Any(t => t.ByTime && t.Values.Count > 0);
        var xs = new SortedSet<double>();
        foreach (var t in traces) foreach (var x in t.X) xs.Add(x);
        var sb = new System.Text.StringBuilder(byTime ? "t" : "iter");
        foreach (var t in traces) sb.Append(';').Append(t.Spec.Name).Append(": ").Append(t.Spec.Expression.Replace(';', ','));
        sb.Append('\n');
        var idx = new int[traces.Length];
        foreach (var x in xs)
        {
            sb.Append(x.ToString("G10", ci));
            for (int i = 0; i < traces.Length; i++)
            {
                sb.Append(';');
                var t = traces[i];
                while (idx[i] < t.X.Count && t.X[idx[i]] < x) idx[i]++;
                if (idx[i] < t.X.Count && t.X[idx[i]] == x) sb.Append(t.Values[idx[i]].ToString("G10", ci));
            }
            sb.Append('\n');
        }
        return sb.ToString();
    }

    /// <summary>Сверить набор зондов с постановкой; true — что-то изменилось.</summary>
    internal bool Sync(FvSolver s)
    {
        // снимки: список зондов и полей могут править из интерфейса во время расчёта
        var specs = s.Setup.Probes.ToArray();
        var custom = s.Setup.CustomFields.ToArray();
        string customKey = string.Join("\u0001", custom.Select(c => c.Name + "=" + c.Expression));
        bool same = specs.Length == _traces.Count && customKey == _customKey && _sampler?.Mesh == s.Mesh;
        for (int i = 0; same && i < specs.Length; i++) same = specs[i].SameAs(_traces[i].Spec);
        if (same) return false;
        _customKey = customKey;
        _custom = custom.Select(c => new CustomField(c.Name, c.Expression, c.Unit)).ToArray();
        var old = _traces.ToList();
        _traces.Clear();
        if (specs.Length > 0 && _sampler?.Mesh != s.Mesh) _sampler = new FieldSampler(s.Mesh);
        _stencil = new int[specs.Length][];
        _expr = new FieldExpression?[specs.Length];
        for (int i = 0; i < specs.Length; i++)
        {
            var sp = specs[i];
            var keep = old.FirstOrDefault(t => t.Spec.SameAs(sp) && _sampler?.Mesh == s.Mesh);
            var tr = keep ?? new ProbeTrace(sp.Copy());
            tr.Error = null;
            try { _expr[i] = FieldExpression.Parse(sp.Expression, nm => custom.Any(c => string.Equals(c.Name, nm, StringComparison.OrdinalIgnoreCase))); }
            catch (FormatException e) { tr.Error = e.Message; }
            int c = _sampler!.Locate(sp.Point);
            tr.Cell = c;
            _stencil[i] = c < 0 ? Array.Empty<int>() : Stencil(s.Mesh, c);
            _traces.Add(tr);
        }
        return true;
    }

    /// <summary>Ячейка и её соседи по граням.</summary>
    internal static int[] Stencil(Mesh2D m, int c)
    {
        var l = new List<int> { c };
        foreach (int f in m.CellFaces[c])
        {
            int nb = m.Owner[f] == c ? m.Neighbour[f] : m.Owner[f];
            if (nb >= 0 && !m.IsPeriodicFace(f) && !l.Contains(nb)) l.Add(nb);
        }
        return l.ToArray();
    }

    /// <summary>Записать значения зондов в точке истории x (итерация или время).</summary>
    internal void Record(FvSolver s, double x, bool byTime)
    {
        if (s.Setup.Probes.Count == 0 && _traces.Count == 0) return;
        Sync(s);
        for (int i = 0; i < _traces.Count; i++)
        {
            var tr = _traces[i];
            if (tr.ByTime != byTime) { tr.Clear(); tr.ByTime = byTime; }
            if (_expr[i] == null || _stencil[i].Length == 0) continue; // ошибка в выражении или точка вне области
            double v;
            try { v = Value(s, _expr[i]!, _stencil[i], tr.Spec.Point, _custom); }
            catch (InvalidOperationException e) { tr.Error = e.Message; continue; }
            tr.X.Add(x); tr.Values.Add(v);
        }
    }

    /// <summary>Значение выражения в точке по ячейке и её соседям (NaN — точка вне области).</summary>
    public static double Value(FvSolver s, FieldExpression e, int[] stencil, Vec2 p, IReadOnlyList<CustomField>? custom = null)
    {
        if (stencil.Length == 0) return double.NaN;
        var ctx = new FieldContext(s.Mesh, s, custom ?? s.Setup.CustomFields, stencil);
        return PointValue(s.Mesh, stencil, e.Evaluate(ctx), p);
    }

    /// <summary>
    /// Линейная реконструкция в точке p: значение ячейки stencil[0] плюс МНК-градиент по соседям (веса 1/|d|²),
    /// ограниченная диапазоном значений шаблона. <paramref name="v"/> — значения в ячейках шаблона по порядку.
    /// </summary>
    public static double PointValue(Mesh2D m, int[] stencil, IReadOnlyList<double> v, Vec2 p)
    {
        if (stencil.Length == 0) return double.NaN;
        int c = stencil[0];
        var xc = m.CellCenter[c];
        if (stencil.Length < 3) return v[0];
        double a = 0, b = 0, cc = 0, rx = 0, ry = 0, lo = v[0], hi = v[0];
        for (int i = 1; i < stencil.Length; i++)
        {
            var d = m.CellCenter[stencil[i]] - xc;
            double w = 1 / Math.Max(d.LengthSq, 1e-300), dv = v[i] - v[0];
            a += w * d.X * d.X; b += w * d.X * d.Y; cc += w * d.Y * d.Y;
            rx += w * d.X * dv; ry += w * d.Y * dv;
            lo = Math.Min(lo, v[i]); hi = Math.Max(hi, v[i]);
        }
        double det = a * cc - b * b;
        if (!(Math.Abs(det) > 1e-12 * (a * cc + 1e-300))) return v[0];
        double gx = (cc * rx - b * ry) / det, gy = (a * ry - b * rx) / det;
        var r = p - xc;
        return Math.Clamp(v[0] + gx * r.X + gy * r.Y, lo, hi);
    }

    /// <summary>Значение поля, заданного во всех ячейках, в точке p ячейки c (линейная реконструкция по соседям).</summary>
    public static double PointValue(Mesh2D m, int c, double[] cellValues, Vec2 p)
    {
        if (c < 0) return double.NaN;
        var st = Stencil(m, c);
        var v = new double[st.Length];
        for (int i = 0; i < st.Length; i++) v[i] = cellValues[st[i]];
        return PointValue(m, st, v, p);
    }

    /// <summary>Значение выражения в произвольной точке текущего решения (без записи истории).</summary>
    public static double ValueAt(FvSolver s, string expression, Vec2 p, FieldSampler? sampler = null)
    {
        var custom = s.Setup.CustomFields;
        var e = FieldExpression.Parse(expression, nm => custom.Any(c => string.Equals(c.Name, nm, StringComparison.OrdinalIgnoreCase)));
        sampler ??= new FieldSampler(s.Mesh);
        int c = sampler.Locate(p);
        return c < 0 ? double.NaN : Value(s, e, Stencil(s.Mesh, c), p);
    }
}
