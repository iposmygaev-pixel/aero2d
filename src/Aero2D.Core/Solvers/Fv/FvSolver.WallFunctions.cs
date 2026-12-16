using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

// Конечно-объёмный решатель: пристенные функции.
//
// Трение. На гранях стенок с прилипанием турбулентная вязкость грани равна μ_w − μ, где μ_w = μ·R/u⁺² — эффективная
// вязкость по закону стенки Сполдинга (R = ρu_t·y/μ, u_t — касательная скорость в центре пристенной ячейки, y — его
// расстояние до стенки). Двухточечный вязкий поток μ_w·u_t/y тогда равен τ_w по закону стенки, а теплопроводность
// (μ/Pr + μt/Prt)·cp — по аналогии Рейнольдса. В подслое μ_w = μ: пристенные функции не мешают на мелкой сетке.
//
// Градиенты. В МНК-градиенте пристенной ячейки скорость на стенке заменяется «скольжением» u_t − u_τ·y⁺/(dy⁺/du⁺):
// разность с ячейкой, делённая на y, равна du/dy закона стенки в центре ячейки. Иначе завихренность у стенки
// (u_t/y вместо u_τ/(κy)) завышена в κu⁺ ≈ 6 раз, а с ней — порождение турбулентности в пристенной ячейке.
//
// Турбулентность. SA: ν̃ = 0 на стенке (логарифмический слой ν̃ = κu_τy — решение самой модели). SST и k-ε: нулевой
// поток k, ω, ε через стенку; ω или ε в пристенной ячейке задаётся законом стенки — строка невязки этой переменной
// заменяется на C·(φ − φ_w)·V (в сходимости φ = φ_w точно, C влияет только на обусловленность).
public sealed partial class FvSolver
{
    /// <summary>Пристенные функции действуют (турбулентное течение, см. <see cref="FlowSetup.WallFunctionsActive"/>).</summary>
    public bool WallFunctions => _wf;

    private bool _wf;
    private int[] _wfFaces = Array.Empty<int>();       // граничные грани стенок с прилипанием
    private double[] _wfY = Array.Empty<double>();     // расстояние центра пристенной ячейки до грани [b]
    private double[] _wfMut = Array.Empty<double>();   // μ_w − μ на грани [b] (0 у остальных граней)
    private double[] _wfUtau = Array.Empty<double>();  // u_τ по закону стенки [b]
    private double[]? _qbG;                            // граничные состояния для градиентов (со скольжением у стенок)
    private int[] _wfCells = Array.Empty<int>();       // пристенные ячейки
    private int[][] _wfCellFaces = Array.Empty<int[]>();

    private void SetupWallFunctions()
    {
        if (Turbulence == null || !_viscous || !Setup.WallFunctionsActive) return;
        int nInt = Mesh.InternalFaceCount, nb = _nf - nInt;
        var faces = new List<int>();
        var byCell = new Dictionary<int, List<int>>();
        _wfY = new double[nb];
        for (int f = nInt; f < _nf; f++)
        {
            if (!_zone[Mesh.FaceZoneId[f]].IsNoSlipWall) continue;
            faces.Add(f);
            int c = Mesh.Owner[f];
            var n = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
            _wfY[f - nInt] = Math.Max(Math.Abs(Vec2.Dot(Mesh.CellCenter[c] - Mesh.FaceCenter[f], n)), 1e-14);
            if (!byCell.TryGetValue(c, out var l)) byCell[c] = l = new List<int>();
            l.Add(f);
        }
        if (faces.Count == 0) return;
        _wf = true;
        _wfFaces = faces.ToArray();
        _wfMut = new double[nb]; _wfUtau = new double[nb];
        _qbG = new double[_qb.Length];
        _wfCells = byCell.Keys.OrderBy(c => c).ToArray();
        _wfCellFaces = _wfCells.Select(c => byCell[c].ToArray()).ToArray();
    }

    /// <summary>Турбулентная вязкость граничной грани: μ_w − μ у стенок при пристенных функциях, иначе 0.</summary>
    private double BoundaryEddyViscosity(int f) => _wf ? _wfMut[f - Mesh.InternalFaceCount] : 0;

    /// <summary>
    /// По граничным состояниям <see cref="_qb"/> и текущему полю: μ_w, u_τ на гранях стенок и состояния для градиентов.
    /// Вызывается в начале расчёта невязки (и возмущённой — тогда по возмущённому полю).
    /// </summary>
    private void UpdateWallFunctions()
    {
        int nInt = Mesh.InternalFaceCount, nv = NVar;
        var qbG = _qbG!;
        Array.Copy(_qb, qbG, _qb.Length);
        foreach (int f in _wfFaces)
        {
            int b = f - nInt, c = Mesh.Owner[f], o = b * nv;
            var n = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
            double y = _wfY[b];
            var q = Q.AsSpan(c * nv, nv);
            double u = q[1] - _qb[o + 1], v = q[2] - _qb[o + 2];
            double vn = u * n.X + v * n.Y;
            double tx = u - vn * n.X, ty = v - vn * n.Y;
            double ut = Math.Sqrt(tx * tx + ty * ty);
            double mu = Mu[c];
            var (muW, utau, slip) = WallLawAt(q, mu, ut, y);
            _wfMut[b] = muW - mu;
            _wfUtau[b] = utau;
            if (ut > 0)
            {
                qbG[o + 1] = _qb[o + 1] + tx / ut * slip;
                qbG[o + 2] = _qb[o + 2] + ty / ut * slip;
            }
        }
    }

    /// <summary>
    /// Закон стенки для пристенной ячейки с примитивными переменными q (μ — молекулярная вязкость, u_t — касательная
    /// скорость относительно стенки, y — расстояние до неё): эффективная вязкость стенки μ_w, скорость трения u_τ
    /// и скорость «скольжения» для градиента u_t − y·(du/dy)_закон стенки.
    /// Скорость трения — по скорости (Сполдинг: R = u_t·y/ν → u⁺, u_τ = u_t/u⁺), для всех моделей.
    /// </summary>
    private (double MuW, double UTau, double Slip) WallLawAt(ReadOnlySpan<double> q, double mu, double ut, double y)
    {
        double rho = Flow.Density(q);
        double r = rho * ut * y / mu;
        if (!(r > 1e-10)) return (mu, Math.Sqrt(mu * ut / (rho * y)), 0);
        double up = WallLaw.UPlus(r), yp = r / up, utau = ut / up;
        return (Math.Max(mu * r / (up * up), mu), utau, Math.Clamp(ut - utau * yp / WallLaw.DyPlusDuPlus(up), 0, ut));
    }

    /// <summary>
    /// Строки невязки ω (SST) или ε (k-ε) пристенных ячеек: C·(φ − φ_w)·V, φ_w — значение по закону стенки (среднее
    /// по стенкам ячейки), C = |u|/y + (ν + νt)/y² — не меньше характерных частот конвекции и диффузии в ячейке.
    /// </summary>
    private void ApplyWallFunctionRows()
    {
        int e = Turbulence!.WallFunctionEquation;
        if (e < 0) return;
        int nv = NVar, k = _nFlow + e, nInt = Mesh.InternalFaceCount;
        for (int i = 0; i < _wfCells.Length; i++)
        {
            int c = _wfCells[i];
            var q = Q.AsSpan(c * nv, nv);
            double rho = Flow.Density(q), nu = Mu[c] / rho;
            double target = 0, y = double.MaxValue;
            foreach (int f in _wfCellFaces[i])
            {
                int b = f - nInt;
                target += Turbulence.WallFunctionValue(q[_nFlow..], nu, _wfY[b], _wfUtau[b]);
                y = Math.Min(y, _wfY[b]);
            }
            target /= _wfCellFaces[i].Length;
            double speed = Math.Sqrt(q[1] * q[1] + q[2] * q[2]);
            double rate = speed / y + (nu + MuT[c] / rho) / (y * y);
            Residual[c * nv + k] = Flow.ScalarCarrier(q) * rate * (q[k] - target) * CellVolume[c];
            SourceJacobian[c * _nTurb + e] = rate;
        }
    }

    /// <summary>
    /// Начальные ω или ε пристенных ячеек — по закону стенки для начального поля (иначе строки невязки этих ячеек на
    /// первых итерациях на порядки больше остальных и задают нормировку невязки уравнения).
    /// </summary>
    private bool InitializeWallFunctionCells()
    {
        if (!_wf || Turbulence!.WallFunctionEquation < 0) return false;
        ComputeBoundaryStates();
        int e = Turbulence.WallFunctionEquation, nv = NVar, nInt = Mesh.InternalFaceCount;
        Span<double> w = stackalloc double[nv];
        for (int i = 0; i < _wfCells.Length; i++)
        {
            int c = _wfCells[i];
            var q = Q.AsSpan(c * nv, nv);
            double nu = Mu[c] / Flow.Density(q), target = 0;
            foreach (int f in _wfCellFaces[i])
                target += Turbulence.WallFunctionValue(q[_nFlow..], nu, _wfY[f - nInt], _wfUtau[f - nInt]);
            q[_nFlow + e] = target / _wfCellFaces[i].Length;
            PrimToCons(q, w);
            w.CopyTo(W.AsSpan(c * nv, nv));
        }
        return true;
    }

    /// <summary>
    /// Эффективная вязкость стенки для грани f по состоянию q пристенной ячейки (μ — её молекулярная вязкость):
    /// μ_w по закону стенки при пристенных функциях, иначе μ.
    /// </summary>
    private double WallViscosity(int f, ReadOnlySpan<double> q, double mu, double ut, double y) =>
        _wf && _zone[Mesh.FaceZoneId[f]].IsNoSlipWall && mu > 0 ? WallLawAt(q, mu, ut, y).MuW : mu;
}
