using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Post;

/// <summary>
/// Выборка поля в произвольной точке: поиск ячейки и интерполяция узловых значений координатами среднего значения
/// (mean value coordinates). Интерполяция непрерывна через общие рёбра ячеек и точна в узлах.
/// <para>Поиск — «прыжок и обход» (Mücke, Saias, Zhu, 1996): от ячейки-подсказки или от ячейки-представителя корзины
/// равномерной сетки — переход через грань, за которой лежит точка, пока точка не окажется внутри. На сетках со
/// сгущением к стенке корзина у тела содержит тысячи ячеек, и перебор корзины (теперь — только запасной путь, если
/// обход упёрся в границу области) был основной стоимостью поиска.</para>
/// </summary>
public sealed class FieldSampler
{
    public Mesh2D Mesh { get; }
    private readonly Vec2 _min;
    private readonly double _dx, _dy;
    private readonly int _nx, _ny;
    private readonly List<int>[] _bins;
    /// <summary>Начало обхода для корзины: ячейка корзины с центром ближе всего к центру корзины (−1 — пустая).</summary>
    private readonly int[] _binStart;
    private readonly int[][] _cellNeighbours;
    /// <summary>Наибольшее число шагов обхода (дальше — перебор корзины).</summary>
    private readonly int _maxWalk;

    public FieldSampler(Mesh2D m)
    {
        Mesh = m;
        var (mn, mx) = m.Bounds();
        _min = mn;
        int n = Math.Max(1, (int)Math.Sqrt(m.CellCount));
        double w = Math.Max(mx.X - mn.X, 1e-12), h = Math.Max(mx.Y - mn.Y, 1e-12);
        _nx = Math.Max(1, (int)Math.Round(n * Math.Sqrt(w / h)));
        _ny = Math.Max(1, (int)Math.Round(n * Math.Sqrt(h / w)));
        _dx = w / _nx * (1 + 1e-9); _dy = h / _ny * (1 + 1e-9);
        _bins = new List<int>[_nx * _ny];
        for (int c = 0; c < m.CellCount; c++)
        {
            double x0 = double.MaxValue, x1 = double.MinValue, y0 = double.MaxValue, y1 = double.MinValue;
            foreach (int k in m.Cells[c])
            {
                var p = m.Nodes[k];
                x0 = Math.Min(x0, p.X); x1 = Math.Max(x1, p.X); y0 = Math.Min(y0, p.Y); y1 = Math.Max(y1, p.Y);
            }
            int i0 = Bx(x0), i1 = Bx(x1), j0 = By(y0), j1 = By(y1);
            for (int j = j0; j <= j1; j++)
                for (int i = i0; i <= i1; i++)
                    (_bins[j * _nx + i] ??= new List<int>()).Add(c);
        }
        _binStart = new int[_bins.Length];
        for (int b = 0; b < _bins.Length; b++)
        {
            _binStart[b] = -1;
            if (_bins[b] == null) continue;
            var center = new Vec2(_min.X + (b % _nx + 0.5) * _dx, _min.Y + (b / _nx + 0.5) * _dy);
            double best = double.MaxValue;
            foreach (int c in _bins[b])
            {
                double d = (m.CellCenter[c] - center).LengthSq;
                if (d < best) { best = d; _binStart[b] = c; }
            }
        }
        _maxWalk = 64 + 4 * (int)Math.Sqrt(m.CellCount);
        _cellNeighbours = new int[m.CellCount][];
        for (int c = 0; c < m.CellCount; c++)
        {
            var list = new List<int>(m.CellFaces[c].Length);
            foreach (int f in m.CellFaces[c])
            {
                if (f >= m.InternalFaceCount || m.IsPeriodicFace(f)) continue;
                list.Add(m.Owner[f] == c ? m.Neighbour[f] : m.Owner[f]);
            }
            _cellNeighbours[c] = list.ToArray();
        }
    }

    private int Bx(double x) => Math.Clamp((int)((x - _min.X) / _dx), 0, _nx - 1);
    private int By(double y) => Math.Clamp((int)((y - _min.Y) / _dy), 0, _ny - 1);

    /// <summary>Ячейка, содержащая точку (−1 — вне расчётной области). hint — ячейка предыдущего поиска.</summary>
    public int Locate(Vec2 p, int hint = -1)
    {
        if (hint >= 0 && hint < Mesh.CellCount)
        {
            if (Inside(hint, p)) return hint;
            foreach (int nb in _cellNeighbours[hint]) if (Inside(nb, p)) return nb;
        }
        if (p.X < _min.X || p.Y < _min.Y || p.X > _min.X + _dx * _nx || p.Y > _min.Y + _dy * _ny) return -1;
        int b = By(p.Y) * _nx + Bx(p.X);
        var bin = _bins[b];
        if (bin == null) return -1;
        // обход от подсказки (точка ушла недалеко), затем от представителя корзины
        if (hint >= 0 && hint < Mesh.CellCount && Walk(hint, p) is var c1 && c1 >= 0) return c1;
        if (Walk(_binStart[b], p) is var c2 && c2 >= 0) return c2;
        foreach (int c in bin) if (Inside(c, p)) return c;
        return -1;
    }

    /// <summary>
    /// Обход от ячейки c к точке p: переход через грань, по внешнюю сторону которой лежит точка (грани перебираются
    /// с циклическим сдвигом — обход не зацикливается на невыпуклых конфигурациях). −1 — упёрлись в границу области
    /// или исчерпали шаги.
    /// </summary>
    private int Walk(int c, Vec2 p)
    {
        var m = Mesh;
        for (int step = 0; step < _maxWalk; step++)
        {
            var faces = m.CellFaces[c];
            int next = -1, nf = faces.Length;
            bool outside = false;
            for (int kk = 0; kk < nf; kk++)
            {
                int f = faces[(kk + step) % nf];
                bool own = m.Owner[f] == c;
                var n = own ? m.FaceNormal[f] : -m.FaceNormal[f];
                if (Vec2.Dot(n, p - m.FaceCenterFrom(f, c)) <= 0) continue;
                outside = true;
                int nb = own ? m.Neighbour[f] : m.Owner[f];
                if (nb >= 0 && !m.IsPeriodicFace(f)) { next = nb; break; }
            }
            if (!outside) return Inside(c, p) ? c : -1;
            if (next < 0) return -1;
            c = next;
        }
        return -1;
    }

    /// <summary>Точка внутри многоугольника ячейки (правило чётности пересечений; граница включается).</summary>
    public bool Inside(int c, Vec2 p)
    {
        var cell = Mesh.Cells[c];
        var nodes = Mesh.Nodes;
        bool inside = false;
        for (int i = 0, j = cell.Length - 1; i < cell.Length; j = i++)
        {
            var a = nodes[cell[i]]; var b = nodes[cell[j]];
            // точка на ребре
            var ab = b - a; var ap = p - a;
            double cr = Vec2.Cross(ab, ap), len2 = ab.LengthSq;
            if (Math.Abs(cr) <= 1e-12 * len2 && Vec2.Dot(ap, ab) >= 0 && Vec2.Dot(ap, ab) <= len2) return true;
            if ((a.Y > p.Y) != (b.Y > p.Y) && p.X < (b.X - a.X) * (p.Y - a.Y) / (b.Y - a.Y) + a.X) inside = !inside;
        }
        return inside;
    }

    /// <summary>Веса узлов ячейки c в точке p (координаты среднего значения Флоатера), сумма = 1.</summary>
    public void Weights(int c, Vec2 p, double[] w)
    {
        var cell = Mesh.Cells[c];
        int n = cell.Length;
        var nodes = Mesh.Nodes;
        Span<double> r = stackalloc double[n];
        Span<double> t = stackalloc double[n];
        for (int i = 0; i < n; i++)
        {
            var s = nodes[cell[i]] - p;
            r[i] = s.Length;
            if (r[i] < 1e-14) { for (int k = 0; k < n; k++) w[k] = k == i ? 1 : 0; return; }
        }
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            var si = nodes[cell[i]] - p; var sj = nodes[cell[j]] - p;
            double cr = Vec2.Cross(si, sj), d = Vec2.Dot(si, sj);
            if (Math.Abs(cr) <= 1e-12 * r[i] * r[j] && d < 0)
            {
                // на ребре i–j: линейная интерполяция
                for (int k = 0; k < n; k++) w[k] = 0;
                w[i] = r[j] / (r[i] + r[j]); w[j] = r[i] / (r[i] + r[j]);
                return;
            }
            t[i] = cr / (r[i] * r[j] + d); // tg(α_i / 2)
        }
        double sum = 0;
        for (int i = 0; i < n; i++)
        {
            int im = (i + n - 1) % n;
            w[i] = (t[im] + t[i]) / r[i];
            sum += w[i];
        }
        for (int i = 0; i < n; i++) w[i] /= sum;
    }

    /// <summary>Значение узлового поля в точке (NaN — вне области).</summary>
    public double Interpolate(double[] nodeValues, Vec2 p, ref int hint)
    {
        int c = Locate(p, hint);
        if (c < 0) return double.NaN;
        hint = c;
        var cell = Mesh.Cells[c];
        var w = new double[cell.Length];
        Weights(c, p, w);
        double v = 0;
        for (int i = 0; i < cell.Length; i++) v += w[i] * nodeValues[cell[i]];
        return v;
    }

    /// <summary>Значения поля вдоль отрезка a–b в n точках: (расстояние от a, точка, значение; NaN вне области).</summary>
    public List<(double S, Vec2 P, double V)> SampleLine(double[] nodeValues, Vec2 a, Vec2 b, int n)
    {
        n = Math.Max(2, n);
        var res = new List<(double, Vec2, double)>(n);
        int hint = -1;
        double len = Vec2.Dist(a, b);
        for (int i = 0; i < n; i++)
        {
            double s = i / (n - 1.0);
            var p = Vec2.Lerp(a, b, s);
            res.Add((s * len, p, Interpolate(nodeValues, p, ref hint)));
        }
        return res;
    }

    /// <summary>
    /// Линия тока через точку seed: интегрирование узлового поля скорости (u, v) методом Рунге–Кутты 2-го порядка
    /// с шагом stepFactor размера ячейки, вперёд и назад. Останов: выход из области, точка застоя, maxSteps.
    /// </summary>
    public Vec2[] Streamline(double[] u, double[] v, Vec2 seed, int maxSteps = 4000, double stepFactor = 0.3)
    {
        int c0 = Locate(seed);
        if (c0 < 0) return Array.Empty<Vec2>();
        var back = Trace(u, v, seed, c0, -1, maxSteps, stepFactor);
        var fwd = Trace(u, v, seed, c0, +1, maxSteps, stepFactor);
        back.Reverse();
        back.Add(seed);
        back.AddRange(fwd);
        return back.ToArray();
    }

    private List<Vec2> Trace(double[] u, double[] v, Vec2 p, int c, double dir, int maxSteps, double stepFactor)
    {
        var pts = new List<Vec2>();
        double[] w = new double[16];
        Vec2 Vel(int cell, Vec2 x)
        {
            var nodes = Mesh.Cells[cell];
            if (w.Length < nodes.Length) w = new double[nodes.Length];
            Weights(cell, x, w);
            double a = 0, b = 0;
            for (int i = 0; i < nodes.Length; i++) { a += w[i] * u[nodes[i]]; b += w[i] * v[nodes[i]]; }
            return new Vec2(a, b) * dir;
        }
        double vref = 0;
        for (int step = 0; step < maxSteps; step++)
        {
            var v1 = Vel(c, p);
            double sp = v1.Length;
            vref = Math.Max(vref, sp);
            if (sp < 1e-6 * Math.Max(vref, 1e-30) || sp == 0) break;
            double h = stepFactor * Math.Sqrt(Mesh.CellArea[c]) / sp;
            var mid = p + v1 * (0.5 * h);
            int cm = Locate(mid, c);
            if (cm < 0) break;
            var v2 = Vel(cm, mid);
            var q = p + v2 * h;
            int cq = Locate(q, cm);
            if (cq < 0) break;
            p = q; c = cq;
            pts.Add(p);
        }
        return pts;
    }
}

/// <summary>Отрезок выборки: концы и число точек.</summary>
public sealed class LineProbeSettings
{
    public double X1 { get; set; } = -0.5;
    public double Y1 { get; set; } = 0.1;
    public double X2 { get; set; } = 2;
    public double Y2 { get; set; } = 0.1;
    public int Points { get; set; } = 200;
    public Vec2 A => new(X1, Y1);
    public Vec2 B => new(X2, Y2);
}

/// <summary>Линии тока: точки старта равномерно на отрезке (гребёнке).</summary>
public sealed class StreamlineSettings
{
    public double X1 { get; set; } = -0.5;
    public double Y1 { get; set; } = -0.4;
    public double X2 { get; set; } = -0.5;
    public double Y2 { get; set; } = 0.4;
    public int Count { get; set; } = 21;
    public Vec2 A => new(X1, Y1);
    public Vec2 B => new(X2, Y2);
}
