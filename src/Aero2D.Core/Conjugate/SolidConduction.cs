using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Conjugate;

/// <summary>
/// Стационарная теплопроводность в твёрдом теле (метод конечных объёмов, двухточечный поток по граням):
/// ∇·(λ∇T) + q_v = 0, на стенке полости — заданная температура или поток, на границе с газом — сопряжение.
/// <para>
/// Сопряжение по грани газа f с частями s (грань газа при построении сетки тела могла раздробиться):
/// температура стенки T_w одна на грань f и находится из баланса потоков
/// k_d·L_f·(T_w − T_г) = Σ b_s·(T_s − T_w), b_s = λ·l_s/d_s, k_d — проводимость пристенной ячейки газа:
/// T_w = (a·T_г + Σ b_s·T_s)/(a + Σ b_s), a = k_d·L_f. Для газа это условие Робена с H = Σ b_s/L_f и
/// T_внеш = Σ b_s·T_s/Σ b_s — потоки газа и тела равны в точности. Матрица тела симметрична и положительно
/// определена, система решается методом сопряжённых градиентов с предобусловливателем Якоби.
/// </para>
/// </summary>
public sealed class SolidConduction
{
    public SolidZone Settings { get; }
    public SolidMesh Solid { get; }
    public Mesh2D Mesh => Solid.Mesh;
    /// <summary>Температура в центрах ячеек тела, К.</summary>
    public double[] T { get; }
    public double Conductivity { get; }
    /// <summary>Площадь сечения тела, м².</summary>
    public double Area { get; }
    /// <summary>Грани газа, сопряжённые с телом (по возрастанию).</summary>
    public int[] FluidFaces { get; }
    /// <summary>Итераций метода сопряжённых градиентов на последнем решении.</summary>
    public int LastIterations { get; private set; }

    private readonly int _nc;
    private readonly int[] _owner, _nbr;
    private readonly double[] _g;          // проводимость внутренних граней λ·L/d
    private readonly double[] _bFace;      // b_s граничных граней (сопряжение и полость)
    private readonly int[][] _groups;      // по номеру в FluidFaces — граничные грани тела (номера граней сетки)
    private readonly double[] _wallT;      // текущая T_w по группам
    private readonly double[] _groupA;     // a = k_d·L_f по группам (последнее решение)
    private readonly double[] _groupTg;    // T_г по группам

    public SolidConduction(SolidMesh solid, SolidZone settings, double initialTemperature)
    {
        Solid = solid; Settings = settings;
        var m = solid.Mesh;
        _nc = m.CellCount;
        Conductivity = settings.EffectiveConductivity;
        T = new double[_nc];
        Array.Fill(T, initialTemperature);
        Area = m.CellArea.Sum();
        int ni = m.InternalFaceCount;
        _owner = m.Owner; _nbr = m.Neighbour;
        _g = new double[ni];
        for (int f = 0; f < ni; f++)
        {
            var n = m.FaceNormal[f] / m.FaceLength[f];
            double d = Math.Max(Math.Abs(Vec2.Dot(m.CellCenter[m.Neighbour[f]] - m.CellCenter[m.Owner[f]], n)), 1e-14);
            _g[f] = Conductivity * m.FaceLength[f] / d;
        }
        _bFace = new double[m.FaceCount - ni];
        for (int f = ni; f < m.FaceCount; f++)
        {
            var n = m.FaceNormal[f] / m.FaceLength[f];
            double d = Math.Max(Math.Abs(Vec2.Dot(m.FaceCenter[f] - m.CellCenter[m.Owner[f]], n)), 1e-14);
            _bFace[f - ni] = Conductivity * m.FaceLength[f] / d;
        }
        var groups = new SortedDictionary<int, List<int>>();
        for (int f = ni; f < m.FaceCount; f++)
        {
            int ff = solid.FluidFace[f - ni];
            if (ff < 0) continue;
            if (!groups.TryGetValue(ff, out var l)) groups[ff] = l = new List<int>();
            l.Add(f);
        }
        FluidFaces = groups.Keys.ToArray();
        _groups = groups.Values.Select(l => l.ToArray()).ToArray();
        _wallT = new double[FluidFaces.Length];
        Array.Fill(_wallT, initialTemperature);
        _groupA = new double[FluidFaces.Length];
        _groupTg = new double[FluidFaces.Length];
        Array.Fill(_groupTg, initialTemperature);
    }

    /// <summary>Объёмная плотность источника, Вт/м³.</summary>
    public double SourceDensity => Area > 0 ? Settings.HeatSource / Area : 0;

    private bool IsCavity(int f) => Mesh.Zones[Mesh.FaceZoneId[f]].Name == SolidMesher.CavityZone;

    /// <summary>
    /// Решить задачу теплопроводности при заданном состоянии газа: для каждой сопряжённой грани газа (по номеру в
    /// <see cref="FluidFaces"/>) — температура пристенной ячейки и проводимость k_d = λ_г/d, Вт/(м²·К).
    /// </summary>
    public void Solve(ReadOnlySpan<double> gasTemperature, ReadOnlySpan<double> gasConductance, double tolerance = 1e-10)
    {
        var m = Mesh;
        int ni = m.InternalFaceCount;
        // матрица в строках-словарях: диагональ и соседи
        var diag = new double[_nc];
        var rhs = new double[_nc];
        var off = new Dictionary<int, double>[_nc];
        for (int c = 0; c < _nc; c++) off[c] = new Dictionary<int, double>(4);
        void Add(int r, int c, double v)
        {
            if (r == c) { diag[r] += v; return; }
            off[r][c] = off[r].TryGetValue(c, out var o) ? o + v : v;
        }
        for (int f = 0; f < ni; f++)
        {
            int a = _owner[f], b = _nbr[f]; double g = _g[f];
            Add(a, a, g); Add(b, b, g); Add(a, b, -g); Add(b, a, -g);
        }
        double qv = SourceDensity;
        for (int c = 0; c < _nc; c++) rhs[c] += qv * m.CellArea[c];
        for (int f = ni; f < m.FaceCount; f++)
        {
            if (!IsCavity(f)) continue;
            int c = _owner[f];
            if (Settings.CavityCondition == CavityCondition.Temperature)
            {
                double b = _bFace[f - ni];
                diag[c] += b; rhs[c] += b * Settings.CavityTemperature;
            }
            else rhs[c] += Settings.CavityHeatFlux * m.FaceLength[f];
        }
        for (int gi = 0; gi < _groups.Length; gi++)
        {
            var faces = _groups[gi];
            double a = Math.Max(gasConductance[gi], 0) * FluidLength(gi);
            _groupA[gi] = a; _groupTg[gi] = gasTemperature[gi];
            double sb = 0;
            foreach (var f in faces) sb += _bFace[f - ni];
            double D = a + sb;
            if (D <= 0) continue;
            foreach (var fs in faces)
            {
                double bs = _bFace[fs - ni]; int cs = _owner[fs];
                diag[cs] += bs;
                rhs[cs] += bs * a * gasTemperature[gi] / D;
                foreach (var fj in faces) Add(cs, _owner[fj], -bs * _bFace[fj - ni] / D);
            }
        }
        // CSR
        var rowPtr = new int[_nc + 1];
        for (int c = 0; c < _nc; c++) rowPtr[c + 1] = rowPtr[c] + off[c].Count;
        var col = new int[rowPtr[_nc]]; var val = new double[rowPtr[_nc]];
        for (int c = 0; c < _nc; c++)
        {
            int k = rowPtr[c];
            foreach (var (j, v) in off[c]) { col[k] = j; val[k] = v; k++; }
        }
        LastIterations = Pcg(diag, rowPtr, col, val, rhs, T, tolerance);
        UpdateWallTemperatures();
    }

    private double[]? _fluidLength;
    /// <summary>Длины граней газа задаются извне (сетка газа): по номеру в <see cref="FluidFaces"/>.</summary>
    public void SetFluidLengths(double[] lengths) => _fluidLength = lengths;
    private double FluidLength(int gi) => _fluidLength?[gi] ?? _groups[gi].Sum(f => Mesh.FaceLength[f]);

    private void UpdateWallTemperatures()
    {
        int ni = Mesh.InternalFaceCount;
        for (int gi = 0; gi < _groups.Length; gi++)
        {
            double sb = 0, sbt = 0;
            foreach (var f in _groups[gi]) { double b = _bFace[f - ni]; sb += b; sbt += b * T[_owner[f]]; }
            double D = _groupA[gi] + sb;
            _wallT[gi] = D > 0 ? (_groupA[gi] * _groupTg[gi] + sbt) / D : _groupTg[gi];
        }
    }

    /// <summary>
    /// Условие Робена для грани газа (по номеру в <see cref="FluidFaces"/>) по текущей температуре тела:
    /// H = Σ b_s/L_f, Вт/(м²·К), и T_внеш = Σ b_s·T_s/Σ b_s.
    /// </summary>
    public (double H, double TExt) Robin(int gi)
    {
        int ni = Mesh.InternalFaceCount;
        double sb = 0, sbt = 0;
        foreach (var f in _groups[gi]) { double b = _bFace[f - ni]; sb += b; sbt += b * T[_owner[f]]; }
        return (sb / FluidLength(gi), sbt / sb);
    }

    /// <summary>Температура поверхности по граням газа (последнее решение), К.</summary>
    public IReadOnlyList<double> WallTemperatures => _wallT;

    /// <summary>Тепловой поток из тела в газ через границу, Вт/м (по последнему решению).</summary>
    public double InterfaceHeat()
    {
        int ni = Mesh.InternalFaceCount;
        double q = 0;
        for (int gi = 0; gi < _groups.Length; gi++)
            foreach (var f in _groups[gi]) q += _bFace[f - ni] * (T[_owner[f]] - _wallT[gi]);
        return q;
    }

    /// <summary>Тепловой поток из полости в тело, Вт/м.</summary>
    public double CavityHeat()
    {
        if (!Settings.Cavity) return 0;
        int ni = Mesh.InternalFaceCount;
        double q = 0;
        for (int f = ni; f < Mesh.FaceCount; f++)
        {
            if (!IsCavity(f)) continue;
            q += Settings.CavityCondition == CavityCondition.Temperature
                ? _bFace[f - ni] * (Settings.CavityTemperature - T[_owner[f]])
                : Settings.CavityHeatFlux * Mesh.FaceLength[f];
        }
        return q;
    }

    /// <summary>Наименьшая, наибольшая и средняя по площади температура тела, К.</summary>
    public (double Min, double Max, double Mean) Range()
    {
        double mn = double.MaxValue, mx = double.MinValue, s = 0;
        for (int c = 0; c < _nc; c++) { mn = Math.Min(mn, T[c]); mx = Math.Max(mx, T[c]); s += T[c] * Mesh.CellArea[c]; }
        return (mn, mx, s / Area);
    }

    /// <summary>Значения в узлах (среднее по ячейкам вокруг, на границе — температура стенки) — для изолиний.</summary>
    public double[] NodeValues()
    {
        var m = Mesh;
        var sum = new double[m.NodeCount]; var w = new double[m.NodeCount];
        for (int c = 0; c < _nc; c++)
            foreach (var n in m.Cells[c]) { sum[n] += T[c] * m.CellArea[c]; w[n] += m.CellArea[c]; }
        var res = new double[m.NodeCount];
        for (int n = 0; n < res.Length; n++) res[n] = w[n] > 0 ? sum[n] / w[n] : double.NaN;
        // граничные узлы — по температуре стенки (сопряжение) или полости
        var bs = new double[m.NodeCount]; var bw = new double[m.NodeCount];
        int ni = m.InternalFaceCount;
        for (int gi = 0; gi < _groups.Length; gi++)
            foreach (var f in _groups[gi])
            {
                bs[m.FaceN0[f]] += _wallT[gi]; bw[m.FaceN0[f]]++;
                bs[m.FaceN1[f]] += _wallT[gi]; bw[m.FaceN1[f]]++;
            }
        if (Settings.Cavity && Settings.CavityCondition == CavityCondition.Temperature)
            for (int f = ni; f < m.FaceCount; f++)
                if (IsCavity(f))
                {
                    bs[m.FaceN0[f]] += Settings.CavityTemperature; bw[m.FaceN0[f]]++;
                    bs[m.FaceN1[f]] += Settings.CavityTemperature; bw[m.FaceN1[f]]++;
                }
        for (int n = 0; n < res.Length; n++) if (bw[n] > 0) res[n] = bs[n] / bw[n];
        return res;
    }

    /// <summary>Сопряжённые градиенты с предобусловливателем Якоби; x — начальное приближение и результат.</summary>
    internal static int Pcg(double[] diag, int[] rowPtr, int[] col, double[] val, double[] b, double[] x, double tol)
    {
        int n = diag.Length;
        var r = new double[n]; var z = new double[n]; var p = new double[n]; var q = new double[n];
        void Mul(double[] v, double[] res)
        {
            for (int i = 0; i < n; i++)
            {
                double s = diag[i] * v[i];
                for (int k = rowPtr[i]; k < rowPtr[i + 1]; k++) s += val[k] * v[col[k]];
                res[i] = s;
            }
        }
        Mul(x, q);
        double bn = 0;
        for (int i = 0; i < n; i++) { r[i] = b[i] - q[i]; bn += b[i] * b[i]; }
        // масштаб: правая часть или вклад диагонали (у тела без источника правая часть — от граничных условий)
        double scale = Math.Sqrt(bn);
        if (scale == 0) { for (int i = 0; i < n; i++) scale = Math.Max(scale, Math.Abs(diag[i] * x[i])); }
        if (scale == 0) return 0;
        double rz = 0;
        for (int i = 0; i < n; i++) { z[i] = r[i] / diag[i]; p[i] = z[i]; rz += r[i] * z[i]; }
        int it = 0;
        for (; it < 20 * n + 100; it++)
        {
            double rn = 0;
            for (int i = 0; i < n; i++) rn += r[i] * r[i];
            if (Math.Sqrt(rn) <= tol * scale) break;
            Mul(p, q);
            double pq = 0;
            for (int i = 0; i < n; i++) pq += p[i] * q[i];
            if (pq <= 0) break;
            double alpha = rz / pq;
            for (int i = 0; i < n; i++) { x[i] += alpha * p[i]; r[i] -= alpha * q[i]; }
            double rz1 = 0;
            for (int i = 0; i < n; i++) { z[i] = r[i] / diag[i]; rz1 += r[i] * z[i]; }
            double beta = rz1 / rz; rz = rz1;
            for (int i = 0; i < n; i++) p[i] = z[i] + beta * p[i];
        }
        return it;
    }
}
