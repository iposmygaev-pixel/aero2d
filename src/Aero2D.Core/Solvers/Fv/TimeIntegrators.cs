namespace Aero2D.Core.Solvers;

/// <summary>
/// Шаг по псевдовремени. Вызывается после вычисления невязки <see cref="FvSolver.Residual"/> и локальных шагов
/// <see cref="FvSolver.TimeStep"/>; обновляет W и Q (через <see cref="FvSolver.ApplyUpdate"/> или напрямую).
/// Новая схема реализует этот интерфейс и регистрируется в <see cref="TimeIntegrators"/>.
/// </summary>
public interface ITimeIntegrator
{
    void Step(FvSolver s, bool secondOrder);
}

public static class TimeIntegrators
{
    private static readonly Dictionary<TimeScheme, Func<ITimeIntegrator>> Registry = new()
    {
        [TimeScheme.ImplicitGmres] = () => new NewtonKrylovIntegrator(),
        [TimeScheme.ImplicitLuSgs] = () => new LuSgsIntegrator(),
        [TimeScheme.ExplicitRungeKutta] = () => new RungeKuttaIntegrator(),
    };

    public static void Register(TimeScheme kind, Func<ITimeIntegrator> factory) => Registry[kind] = factory;

    public static ITimeIntegrator Create(TimeScheme kind) =>
        Registry.TryGetValue(kind, out var f) ? f() : throw new NotSupportedException($"Схема {kind} не поддерживается");
}

/// <summary>Явная 4-стадийная схема Рунге–Кутты (Джеймсон) с локальным шагом.</summary>
public sealed class RungeKuttaIntegrator : ITimeIntegrator
{
    private static readonly double[] Alpha = { 0.25, 1.0 / 3.0, 0.5, 1.0 };

    public void Step(FvSolver s, bool second)
    {
        int nv = s.NVar, nc = s.Mesh.CellCount, nf = s.Flow.NFlow;
        var W = s.W; var Q = s.Q; var res = s.Residual; var dt = s.TimeStep;
        var w0 = (double[])W.Clone();
        Span<double> q = stackalloc double[nv];
        for (int st = 0; st < 4; st++)
        {
            if (st > 0) s.ComputeResidual(second);
            for (int c = 0; c < nc; c++)
            {
                double f = Alpha[st] * dt[c] / s.CellVolume[c];
                for (int k = 0; k < nv; k++) W[c * nv + k] = w0[c * nv + k] - f * res[c * nv + k];
                for (int k = nf; k < nv; k++) if (s.Turbulence!.IsPositive(k - nf) && W[c * nv + k] < 0) W[c * nv + k] = 0;
                s.ConsToPrim(W.AsSpan(c * nv, nv), q);
                if (!s.Flow.IsAdmissible(q)) { for (int k = 0; k < nv; k++) W[c * nv + k] = w0[c * nv + k]; s.ConsToPrim(W.AsSpan(c * nv, nv), q); }
                for (int k = 0; k < nv; k++) Q[c * nv + k] = q[k];
            }
            if (st < 3) s.UpdateViscosity();
        }
    }
}

/// <summary>Матрично-свободный LU-SGS с несколькими симметричными проходами Гаусса–Зейделя.</summary>
public sealed class LuSgsIntegrator : ITimeIntegrator
{
    public void Step(FvSolver s, bool second)
    {
        var mesh = s.Mesh;
        int nv = s.NVar, nc = mesh.CellCount, nfc = mesh.FaceCount, nfl = s.Flow.NFlow, nt = nv - nfl;
        var dW = new double[nc * nv];
        var D = new double[nc];
        for (int c = 0; c < nc; c++) D[c] = s.CellVolume[c] / s.TimeStep[c];
        for (int f = 0; f < nfc; f++)
        {
            double l = s.FaceSpectralRadius[f] * s.FaceArea[f];
            D[mesh.Owner[f]] += l;
            if (mesh.Neighbour[f] >= 0) D[mesh.Neighbour[f]] += l;
        }
        Span<double> q0 = stackalloc double[nv], w1 = stackalloc double[nv], q1 = stackalloc double[nv];
        Span<double> f0 = stackalloc double[nv], f1 = stackalloc double[nv], acc = stackalloc double[nv];
        var res = s.Residual; var srcJac = s.SourceJacobian;

        int sweeps = Math.Max(1, s.Setup.Controls.ImplicitSweeps);
        for (int sw = 0; sw < sweeps; sw++)
        {
            for (int dir = 0; dir < 2; dir++)
            {
                for (int ii = 0; ii < nc; ii++)
                {
                    int c = dir == 0 ? ii : nc - 1 - ii;
                    for (int k = 0; k < nv; k++) acc[k] = -res[c * nv + k];
                    foreach (int f in mesh.CellFaces[c])
                    {
                        int nb = mesh.Owner[f] == c ? mesh.Neighbour[f] : mesh.Owner[f];
                        if (nb < 0) continue;
                        // в самом первом прямом проходе верхние соседи ещё нулевые
                        if (sw == 0 && dir == 0 && nb > c) continue;
                        OffDiag(s, c, nb, f, dW, q0, w1, q1, f0, f1, acc);
                    }
                    for (int k = 0; k < nv; k++)
                    {
                        double dd = D[c] + (k >= nfl ? srcJac[c * nt + (k - nfl)] * s.CellVolume[c] : 0);
                        dW[c * nv + k] = acc[k] / dd;
                    }
                }
            }
        }
        s.ApplyUpdate(dW, s.Setup.Controls.UnderRelaxation);
    }

    /// <summary>acc -= [0.5 ΔF_nb(ΔW_nb)·n ℓ − λ'ℓ ΔW_nb] (n — наружу из c).</summary>
    private static void OffDiag(FvSolver s, int c, int nb, int f, double[] dW, Span<double> q0, Span<double> w1, Span<double> q1,
        Span<double> f0, Span<double> f1, Span<double> acc)
    {
        var mesh = s.Mesh;
        int nv = s.NVar;
        var n = mesh.FaceNormal[f]; double len = mesh.FaceLength[f];
        double nx = n.X / len, ny = n.Y / len;
        if (mesh.Owner[f] != c) { nx = -nx; ny = -ny; }
        for (int k = 0; k < nv; k++) { q0[k] = s.Q[nb * nv + k]; w1[k] = s.W[nb * nv + k] + dW[nb * nv + k]; }
        s.ConsToPrim(w1, q1);
        if (!s.Flow.IsAdmissible(q1)) for (int k = 0; k < nv; k++) q1[k] = q0[k];
        s.PhysicalFlux(q0, nx, ny, f0); s.PhysicalFlux(q1, nx, ny, f1);
        double lam = s.FaceSpectralRadius[f];
        for (int k = 0; k < nv; k++)
            acc[k] -= (0.5 * (f1[k] - f0[k]) - lam * dW[nb * nv + k]) * s.FaceArea[f];
    }
}

/// <summary>
/// Неявная схема Ньютона–Крылова: якобиан первого порядка (конечные разности по граням, включая
/// двухточечный вязкий поток), ILU(k), GMRES с правым предобуславливанием.
/// </summary>
public sealed class NewtonKrylovIntegrator : ITimeIntegrator
{
    private BlockSparse? _jac;
    /// <summary>Матрица последнего шага (якобиан первого порядка с псевдовременным членом), для диагностики.</summary>
    public BlockSparse? Jacobian => _jac;
    private AggregationMultigrid? _mg;
    private double[]? _dF;
    private readonly System.Diagnostics.Stopwatch _sw = new();
    /// <summary>Число граней в пачке параллельного дифференцирования потоков.</summary>
    private const int Batch = 8192;
    // грани каждой ячейки по возрастанию номера и указатель на первую ещё не сложенную
    private int[][]? _rowFaces; private int[]? _rowPtr;

    public void Step(FvSolver s, bool second)
    {
        var mesh = s.Mesh;
        int nv = s.NVar, nc = mesh.CellCount;
        if (_jac == null || _jac.N != nc || _jac.B != nv)
        {
            var nbrs = new int[nc][];
            for (int c = 0; c < nc; c++)
                nbrs[c] = mesh.CellFaces[c].Select(f => mesh.Owner[f] == c ? mesh.Neighbour[f] : mesh.Owner[f]).Where(x => x >= 0).Distinct().ToArray();
            _jac = new BlockSparse(nc, nv, nbrs, Aero2D.Core.Mesh.Partition.ForPreconditioner(mesh),
                s.LineOrderingActive ? Aero2D.Core.Mesh.CellOrdering.ForPreconditioner(mesh, s.FreestreamDirection) : null);
            _mg = null;
        }
        var J = _jac;
        J.Threads = s.Threads;
        var ctl = s.Setup.Controls;
        _sw.Restart();
        _pt = PseudoTimeBlocks(s);
        // предобуславливатель прошлого шага годится, пока CFL на максимуме и GMRES сходится (оператор — точный безматричный)
        bool reuse = ctl.MatrixFree && second && _secondLast && _age < ctl.PreconditionerReuse - 1
            && s.Cfl >= ctl.CflMax && _cflLast >= ctl.CflMax && s.LastLinearResidual < 0.5;
        _secondLast = second; _cflLast = s.Cfl;
        if (reuse) { _age++; PreconditionerReuses++; }
        else { _age = 0; AssemblePreconditioner(s, J); }
        s.Timing[1] += _sw.Elapsed.TotalMilliseconds; _sw.Restart();
        SolveAndUpdate(s, J, second);
    }

    private int _age;
    private bool _secondLast;
    private double _cflLast;
    /// <summary>Число шагов, на которых предобуславливатель взят с предыдущего шага.</summary>
    public int PreconditionerReuses { get; private set; }

    /// <summary>
    /// Заполнение ILU снижено до ILU(0) до конца расчёта: GMRES с ILU(k) разрушился (нечисловая поправка или рост
    /// невязки системы — множители неполного разложения с заполнением неустойчивы на этой матрице).
    /// </summary>
    public bool FillReduced { get; private set; }

    /// <summary>Якобиан первого порядка с псевдовременным членом и его ILU(k) (или многосеточный цикл).</summary>
    private void AssemblePreconditioner(FvSolver s, BlockSparse J)
    {
        var mesh = s.Mesh;
        int nv = s.NVar, nn = nv * nv, nc = mesh.CellCount, nfl = s.Flow.NFlow, nt = nv - nfl;
        var W = s.W; var wScale = s.ConservativeScales; var srcJac = s.SourceJacobian;
        J.Clear();
        for (int c = 0; c < nc; c++) for (int k = 0; k < nv; k++)
        {
            double d = (k >= nfl ? srcJac[c * nt + (k - nfl)] * s.CellVolume[c] : 0);
            if (_pt == null || k >= nfl) d += s.CellVolume[c] / s.TimeStep[c];
            J.AddDiagScalar(c, k, d);
        }
        if (_pt != null)
        {
            // псевдовременной член с предобусловливанием: блок течения (A/Δτ)·Γ·M⁻¹
            var blk = new double[nn]; int fb = nfl * nfl;
            for (int c = 0; c < nc; c++)
            {
                Array.Clear(blk);
                for (int i = 0; i < nfl; i++) for (int j = 0; j < nfl; j++) blk[i * nv + j] = _pt[c * fb + i * nfl + j];
                J.Add(c, c, blk, 1);
            }
        }
        if (s.FrameActive && s.Frame.OmegaZ != 0)
        {
            // источник подвижной системы −Ω×ρu: ∂R₁/∂W₂ = −AΩ, ∂R₂/∂W₁ = AΩ
            var blk = new double[nn];
            blk[1 * nv + 2] = -s.Frame.OmegaZ; blk[2 * nv + 1] = s.Frame.OmegaZ;
            for (int c = 0; c < nc; c++) J.Add(c, c, blk, s.CellVolume[c]);
        }
        if (s.Flow is IncompressibleFlowModel { HasBuoyancy: true } inc)
        {
            // плавучесть: ∂R_u/∂T = β·g_x·V, ∂R_v/∂T = β·g_y·V — связь импульса с температурой в предобусловливателе
            var blk = new double[nn];
            blk[1 * nv + 3] = inc.GravityExpansion.X; blk[2 * nv + 3] = inc.GravityExpansion.Y;
            for (int c = 0; c < nc; c++) J.Add(c, c, blk, s.CellVolume[c]);
        }
        if (s.Axisymmetric)
        {
            // источник давления в уравнении радиального импульса: −A·∂p/∂W (у оси сравним с потоками)
            var blk = new double[nn];
            for (int c = 0; c < nc; c++) { s.AxisymmetricSourceJacobian(c, blk); J.Add(c, c, blk, 1); }
        }
        // Производные потоков считаются параллельно пачками граней, затем прибавляются к блокам
        // последовательно в порядке номеров граней — матрица не зависит от числа потоков.
        int nf = mesh.FaceCount, batch = Math.Min(nf, Batch);
        if (_rowFaces == null || _rowFaces.Length != nc)
            _rowFaces = Enumerable.Range(0, nc).Select(c => mesh.CellFaces[c].OrderBy(f => f).ToArray()).ToArray();
        if (_rowPtr == null || _rowPtr.Length != nc) _rowPtr = new int[nc]; else Array.Clear(_rowPtr);
        if (_dF == null || _dF.Length < batch * 2 * nn) _dF = new double[batch * 2 * nn];
        var dF = _dF;
        for (int f0 = 0; f0 < nf; f0 += batch)
        {
            int f1 = Math.Min(nf, f0 + batch), fBase = f0;
            Par.For(f1 - f0, s.Threads, (a, b) =>
            {
                Span<double> wL = stackalloc double[nv], wR = stackalloc double[nv], F0 = stackalloc double[nv], F1 = stackalloc double[nv];
                Span<double> qL = stackalloc double[nv], qR = stackalloc double[nv];
                for (int f = fBase + a; f < fBase + b; f++)
                {
                    int cL = mesh.Owner[f], cR = mesh.Neighbour[f];
                    var dFL = dF.AsSpan((f - fBase) * 2 * nn, nn); var dFR = dF.AsSpan((f - fBase) * 2 * nn + nn, nn);
                    for (int k = 0; k < nv; k++) { wL[k] = W[cL * nv + k]; wR[k] = cR >= 0 ? W[cR * nv + k] : 0; }
                    s.FaceFluxFirstOrder(f, wL, wR, F0, qL, qR);
                    for (int m = 0; m < nv; m++)
                    {
                        double h = 1e-7 * Math.Max(Math.Abs(wL[m]), wScale[m]);
                        double save = wL[m]; wL[m] += h;
                        s.FaceFluxFirstOrder(f, wL, wR, F1, qL, qR);
                        wL[m] = save;
                        for (int k = 0; k < nv; k++) dFL[k * nv + m] = (F1[k] - F0[k]) / h;
                        if (cR >= 0)
                        {
                            h = 1e-7 * Math.Max(Math.Abs(wR[m]), wScale[m]);
                            save = wR[m]; wR[m] += h;
                            s.FaceFluxFirstOrder(f, wL, wR, F1, qL, qR);
                            wR[m] = save;
                            for (int k = 0; k < nv; k++) dFR[k * nv + m] = (F1[k] - F0[k]) / h;
                        }
                    }
                }
            }, 64);
            // сложение по строкам матрицы параллельно: в каждой строке грани идут по возрастанию номера,
            // как при последовательном сложении — сумма в каждом блоке та же и не зависит от числа потоков
            int fEnd = f1, fb0 = f0;
            Par.For(nc, s.Threads, (a, b) =>
            {
                for (int c = a; c < b; c++)
                {
                    var rf = _rowFaces![c]; int k = _rowPtr![c];
                    for (; k < rf.Length && rf[k] < fEnd; k++)
                    {
                        int f = rf[k], cL = mesh.Owner[f], cR = mesh.Neighbour[f];
                        double len = s.FaceArea[f];
                        var dFL = dF.AsSpan((f - fb0) * 2 * nn, nn); var dFR = dF.AsSpan((f - fb0) * 2 * nn + nn, nn);
                        if (c == cL) { J.Add(cL, cL, dFL, len); if (cR >= 0) J.Add(cL, cR, dFR, len); }
                        else { J.Add(cR, cL, dFL, -len); J.Add(cR, cR, dFR, -len); }
                    }
                    _rowPtr[c] = k;
                }
            }, 256);
        }
        s.Timing[0] += _sw.Elapsed.TotalMilliseconds; _sw.Restart();
        if (s.Setup.Controls.Multigrid)
        {
            _mg ??= new AggregationMultigrid(mesh, J);
            _mg.Update();
            J.Preconditioner = _mg.Apply;
        }
        else
        {
            int fill = FillReduced ? 0 : s.Setup.Controls.IluFillFor(s.NVar > s.Flow.NFlow);
            if (!FillReduced && AutoFillRaise(s)) fill = 1;
            J.FillLevel = fill;
            J.FactorIlu(); J.Preconditioner = null;
        }
    }

    private double[]? _rhs, _dW;

    /// <summary>Невязка уравнений течения, ниже которой «Авто» с турбулентностью переходит на ILU(1).</summary>
    public const double AutoFillResidual = 0.05;
    /// <summary>Доля наибольшего CFL, после которой «Авто» с турбулентностью переходит на ILU(1).</summary>
    public const double AutoFillCflShare = 0.2;
    /// <summary>Итерация, с которой «Авто» с моделью турбулентности перешёл на ILU(1), или −1.</summary>
    public int FillRaisedAt { get; private set; } = -1;

    /// <summary>
    /// «Авто» с моделью турбулентности (стационарный расчёт): ILU(0), пока идёт переходный этап, затем ILU(1).
    /// С самого начала ILU(1) меняет путь установления (k-ω SST при слабой турбулентности набегающего потока
    /// остаётся ламинарным, k-ε отклоняет шаги и сбрасывает CFL). После перехода — невязка уравнений течения
    /// ниже <see cref="AutoFillResidual"/> и CFL не меньше <see cref="AutoFillCflShare"/> от наибольшего —
    /// ILU(1) снижает невязку линейной системы за те же итерации GMRES на порядок сильнее, и метод Ньютона
    /// сходится быстрее. Переход однократный, до нового начала расчёта.
    /// </summary>
    private bool AutoFillRaise(FvSolver s)
    {
        var ctl = s.Setup.Controls;
        if (ctl.PreconditionerFill != IluFillLevel.Auto || s.NVar == s.Flow.NFlow || !s.IsSteady) { FillRaisedAt = -1; return false; }
        if (s.ResidualHistory.Count == 0 || s.Iteration < FillRaisedAt) FillRaisedAt = -1; // расчёт начат заново
        if (FillRaisedAt >= 0) return true;
        if (s.ResidualHistory.Count == 0 || s.Cfl < AutoFillCflShare * ctl.CflMax) return false;
        var h = s.ResidualHistory[^1];
        for (int k = 0; k < Math.Min(s.Flow.NFlow, h.Length); k++) if (!(h[k] < AutoFillResidual)) return false;
        FillRaisedAt = s.Iteration;
        return true;
    }

    private void SolveAndUpdate(FvSolver s, BlockSparse J, bool second)
    {
        var res = s.Residual;
        int n = res.Length;
        if (_rhs == null || _rhs.Length != n) { _rhs = new double[n]; _dW = new double[n]; }
        var rhs = _rhs; var dW = _dW!;
        Par.For(n, s.Threads, (a, b) => { for (int i = a; i < b; i++) { rhs[i] = -res[i]; dW[i] = 0; } }, 8192);
        var ctl = s.Setup.Controls;
        if (ctl.MatrixFree && second)
            s.LastLinearIterations = J.Gmres(rhs, dW, ctl.GmresRestart, ctl.GmresMaxIterations, ctl.GmresTolerance,
                (v, y) => MatrixFreeProduct(s, v, y));
        else
            s.LastLinearIterations = J.Gmres(rhs, dW, ctl.GmresRestart, ctl.GmresMaxIterations, ctl.GmresTolerance);
        s.LastLinearResidual = J.LastRelativeResidual;
        // разрушение предобуславливателя (неустойчивые множители ILU) даёт нечисловую поправку: шаг пропускается,
        // невязка системы считается несниженной — CFL уменьшится
        bool broken = !double.IsFinite(s.LastLinearResidual) || dW.Any(x => !double.IsFinite(x));
        if (broken)
        {
            Array.Clear(dW);
            s.LastLinearResidual = 1;
        }
        // GMRES не увеличивает невязку системы; её рост — признак неустойчивых множителей ILU(k): дальше ILU(0)
        if (J.FillLevel > 0 && J.Preconditioner == null && (broken || J.LastRelativeResidual > 2)) FillReduced = true;
        s.Timing[2] += _sw.Elapsed.TotalMilliseconds; _sw.Restart();
        s.ApplyUpdate(dW, ctl.UnderRelaxation);
    }

    private double[]? _rp, _invScale, _part;
    /// <summary>Блоки псевдовременного члена (A/Δτ)·Γ·M⁻¹ по ячейкам (NFlow×NFlow) или null — без предобусловливания.</summary>
    private double[]? _pt;

    /// <summary>
    /// Предобусловливание по малым числам Маха (только стационарный расчёт сжимаемого течения): опорная скорость
    /// U_r = min(c, max(|V|, V∞)). Установившееся решение не меняется — меняется путь к нему по псевдовремени:
    /// акустические и конвективные волны распространяются с близкими скоростями, и система для GMRES лучше обусловлена.
    /// </summary>
    private double[]? PseudoTimeBlocks(FvSolver s)
    {
        if (!s.LowMachActive) return null;
        var mesh = s.Mesh;
        int nv = s.NVar, nc = mesh.CellCount, nfl = s.Flow.NFlow, fb = nfl * nfl;
        var pt = _pt != null && _pt.Length == nc * fb ? _pt : new double[nc * fb];
        bool any = false;
        Par.For(nc, s.Threads, (c0, c1) =>
        {
            Span<double> m = stackalloc double[fb];
            for (int c = c0; c < c1; c++)
            {
                var q = s.Q.AsSpan(c * nv, nv);
                double d = s.CellVolume[c] / s.TimeStep[c];
                if (!s.Flow.PseudoTimeMatrix(q, s.LowMachReferenceSpeed(c), m)) { m.Clear(); for (int i = 0; i < nfl; i++) m[i * nfl + i] = 1; }
                else any = true;
                for (int i = 0; i < fb; i++) pt[c * fb + i] = d * m[i];
            }
        }, 1024);
        return any ? pt : null;
    }

    /// <summary>y = (A/Δt)·v + [R(W + εv) − R(W)]/ε — умножение на якобиан полной (второго порядка) невязки.</summary>
    private void MatrixFreeProduct(FvSolver s, double[] v, double[] y)
    {
        var mesh = s.Mesh;
        int nv = s.NVar, nc = mesh.CellCount;
        var scale = s.ConservativeScales;
        if (_invScale == null || _invScale.Length != nv) _invScale = new double[nv];
        for (int k = 0; k < nv; k++) _invScale[k] = 1 / scale[k];
        var inv = _invScale;
        int np = (nc + 4095) / 4096;
        if (_part == null || _part.Length != np) _part = new double[np];
        var part = _part;
        Par.For(np, s.Threads, (p0, p1) =>
        {
            for (int p = p0; p < p1; p++)
            {
                double m = 0;
                for (int c = p * 4096, ce = Math.Min(nc, (p + 1) * 4096); c < ce; c++)
                    for (int k = 0, i = c * nv; k < nv; k++, i++) m = Math.Max(m, Math.Abs(v[i]) * inv[k]);
                part[p] = m;
            }
        }, 1);
        double vmax = 0;
        foreach (var m in part) vmax = Math.Max(vmax, m);
        if (vmax == 0) { Array.Clear(y); return; }
        double eps = 1e-6 / vmax; // возмущение ~1e-6 от масштаба переменной
        _rp ??= new double[nc * nv];
        if (_rp.Length != nc * nv) _rp = new double[nc * nv];
        s.PerturbedResidual(v, eps, true, _rp);
        var r0 = s.Residual; var rp = _rp; var pt = _pt; int nfl = s.Flow.NFlow;
        Par.For(nc, s.Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                double d = s.CellVolume[c] / s.TimeStep[c];
                for (int k = 0; k < nv; k++)
                {
                    int i = c * nv + k;
                    y[i] = d * v[i] + (rp[i] - r0[i]) / eps;
                }
                if (pt != null)
                    for (int k = 0; k < nfl; k++)
                    {
                        double a = -d * v[c * nv + k];
                        for (int j = 0; j < nfl; j++) a += pt[c * nfl * nfl + k * nfl + j] * v[c * nv + j];
                        y[c * nv + k] += a;
                    }
            }
        }, 2048);
    }
}
