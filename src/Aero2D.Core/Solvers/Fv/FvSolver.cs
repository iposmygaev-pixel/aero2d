using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

/// <summary>Аэродинамические коэффициенты на итерации.</summary>
public sealed record ForceCoefficients(double Cl, double Cd, double Cm, double CdPressure, double CdViscous, double Fx, double Fy);

/// <summary>
/// Конечно-объёмный решатель с центрированными в ячейках переменными на произвольных многоугольных сетках.
/// <para>Ядро отвечает только за пространственную дискретизацию: МНК-градиенты, ограничитель, реконструкцию,
/// сборку невязки по граням и локальный шаг. Физика и численные методы подключаются как компоненты:</para>
/// <list type="bullet">
/// <item><see cref="IFlowModel"/> — уравнения течения (сжимаемый газ, искусственная сжимаемость);</item>
/// <item><see cref="ITurbulenceModel"/> — дополнительные уравнения турбулентности (Спаларт–Аллмарас);</item>
/// <item><see cref="IFluxScheme"/> — невязкий численный поток (Роу, Русанов);</item>
/// <item><see cref="IBoundaryHandler"/> — граничные условия;</item>
/// <item><see cref="ITimeIntegrator"/> — шаг по псевдовремени (Ньютон–Крылов, LU-SGS, Рунге–Кутта).</item>
/// </list>
/// Вектор переменных ячейки: [переменные течения (NFlow) | переменные турбулентности (NEq)].
/// </summary>
public sealed partial class FvSolver
{
    public Mesh2D Mesh { get; }
    public FlowSetup Setup { get; }
    public IFlowModel Flow { get; }
    public ITurbulenceModel? Turbulence { get; }
    public IFluxScheme FluxScheme { get; }
    public ITimeIntegrator Integrator { get; }

    /// <summary>Число уравнений (и примитивных переменных).</summary>
    public int NVar { get; }
    private readonly int _nc, _nf, _nFlow, _nTurb;
    private readonly bool _viscous;

    /// <summary>Консервативные переменные [cell * NVar + k].</summary>
    public double[] W { get; private set; }
    /// <summary>Примитивные переменные (состав определяет модель течения) [cell * NVar + k].</summary>
    public double[] Q { get; private set; }
    /// <summary>Молекулярная вязкость в ячейках (0 для невязкого течения).</summary>
    public double[] Mu { get; private set; }
    /// <summary>Турбулентная вязкость в ячейках.</summary>
    public double[] MuT { get; private set; }
    public double[] WallDistance { get; }
    /// <summary>Градиенты примитивных переменных [(cell * NVar + k) * 2 + d].</summary>
    public double[] Gradients { get; private set; }
    /// <summary>Невязка (интеграл потоков минус источники) [cell * NVar + k].</summary>
    public double[] Residual { get; private set; }
    /// <summary>Локальный шаг по псевдовремени.</summary>
    public double[] TimeStep { get; }
    /// <summary>Спектральный радиус (λc/2 + λv) на гранях — для неявных схем.</summary>
    public double[] FaceSpectralRadius { get; private set; }
    /// <summary>Диагональ якобиана источников турбулентности на единицу площади [cell * NEq + e].</summary>
    public double[] SourceJacobian { get; private set; }
    /// <summary>Масштабы консервативных переменных.</summary>
    public double[] ConservativeScales { get; }

    private readonly double[] _lim;
    private readonly double[] _qb;      // примитивы на граничных гранях [(f - nInt) * NVar + k]
    private readonly double[] _lsA, _lsB, _lsC; // МНК: обратная 2x2 [a b; b c]
    private readonly IBoundaryHandler[] _zone;
    private readonly BoundaryContext _bctx;
    private readonly double[] _qFree;
    /// <summary>Скорость набегающего потока (опорная для предобусловливания по малым числам Маха).</summary>
    public double FreestreamSpeed { get; }
    /// <summary>Направление набегающего потока (null — нет набегающего потока).</summary>
    public Vec2? FreestreamDirection { get; }
    private readonly double[] _qScale;

    public int Iteration { get; private set; }
    public double Cfl { get; private set; }
    public List<double[]> ResidualHistory { get; } = new();
    public List<ForceCoefficients> ForceHistory { get; } = new();
    private readonly double[] _resNorm;
    private readonly double[] _faceFlux; // F·ℓ на гранях [f * NVar + k]
    private readonly int[][] _cellFacesSorted; // грани ячейки по возрастанию номера (порядок суммирования как в последовательном цикле)

    /// <summary>Число потоков (0 — все ядра); берётся из параметров управления, результат от него не зависит.</summary>
    public int Threads => Setup.Controls.Threads;
    private int _normCount;
    public string[] EquationNames { get; }
    public int LastLinearIterations { get; set; }
    /// <summary>Относительная невязка линейной системы после последнего шага (NaN — неявный решатель Крылова не использовался).</summary>
    public double LastLinearResidual { get; set; } = double.NaN;
    /// <summary>Профиль времени, мс: якобиан, ILU, GMRES, невязка.</summary>
    public double[] Timing { get; } = new double[4];

    public FvSolver(Mesh2D mesh, FlowSetup setup)
    {
        Mesh = mesh; Setup = setup;
        _nc = mesh.CellCount; _nf = mesh.FaceCount;
        _viscous = setup.Viscous != ViscousModel.Inviscid;

        var free = setup.Boundaries.FirstOrDefault(b => b.Type == BcType.PressureFarfield)
                ?? setup.Boundaries.FirstOrDefault(b => b.Type is BcType.VelocityInlet or BcType.SupersonicInlet or BcType.PressureInlet or BcType.MassFlowInlet)
                ?? setup.Boundaries.FirstOrDefault(b => b.WallSpeed != 0)
                ?? setup.Boundaries.FirstOrDefault()
                ?? throw new InvalidOperationException("Не заданы граничные условия");
        // Замкнутая область с подвижной стенкой (каверна): масштабы — по скорости стенки, начальное поле — покой
        bool movingWallRef = free.Type == BcType.Wall && free.WallSpeed != 0;
        if (movingWallRef)
        {
            var r = free.Clone();
            r.Type = BcType.VelocityInlet; r.Velocity = Math.Abs(free.WallSpeed); r.FlowAngleDeg = free.WallAngleDeg;
            r.Mach = 0; // без набегающего потока
            free = r;
        }
        Flow = FlowModels.Create(setup, free);
        Turbulence = TurbulenceModels.Create(setup);
        FluxScheme = Flow.CreateFluxScheme(setup.Methods.Flux);
        Integrator = TimeIntegrators.Create(setup.Controls.TimeScheme);
        _nFlow = Flow.NFlow; _nTurb = Turbulence?.NEq ?? 0;
        NVar = _nFlow + _nTurb;
        EquationNames = Flow.EquationNames.Concat(Turbulence?.EquationNames ?? Array.Empty<string>()).ToArray();

        W = new double[_nc * NVar]; Q = new double[_nc * NVar];
        Mu = new double[_nc]; MuT = new double[_nc];
        Gradients = new double[_nc * NVar * 2]; _lim = new double[_nc * NVar];
        Residual = new double[_nc * NVar]; TimeStep = new double[_nc];
        FaceSpectralRadius = new double[_nf];
        _qb = new double[(_nf - mesh.InternalFaceCount) * NVar];
        SourceJacobian = new double[_nc * Math.Max(_nTurb, 1)];
        _resNorm = new double[NVar];
        _faceFlux = new double[_nf * NVar];
        _cellFacesSorted = new int[_nc][];
        for (int c = 0; c < _nc; c++) { var a = mesh.CellFaces[c].ToArray(); Array.Sort(a); _cellFacesSorted[c] = a; }

        _bctx = new BoundaryContext(Flow, Turbulence, _viscous);
        _zone = new IBoundaryHandler[mesh.Zones.Count];
        foreach (var z in mesh.Zones)
        {
            var bc = setup.Bc(z.Name) ?? throw new InvalidOperationException($"Не задано граничное условие для зоны «{z.Name}»");
            _zone[z.Id] = BoundaryHandlers.Create(bc, _bctx);
        }

        if (setup.Motion.Enabled) CheckMotionSupported();
        _qFree = _bctx.Freestream(free);
        _qScale = new double[NVar];
        ConservativeScales = new double[NVar];
        Flow.Scales(_qFree, _qScale, ConservativeScales);
        FreestreamSpeed = Math.Sqrt(_qFree[1] * _qFree[1] + _qFree[2] * _qFree[2]);
        FreestreamDirection = FreestreamSpeed > 0 ? new Vec2(_qFree[1], _qFree[2]) / FreestreamSpeed : null;
        if (movingWallRef) { _qFree[1] = 0; _qFree[2] = 0; }
        if (Turbulence != null)
        {
            Turbulence.Scales(_qFree.AsSpan(_nFlow), _qScale.AsSpan(_nFlow));
            double carrier = Flow.ScalarCarrier(_qFree);
            for (int k = _nFlow; k < NVar; k++) ConservativeScales[k] = carrier * _qScale[k];
        }
        _lsA = new double[_nc]; _lsB = new double[_nc]; _lsC = new double[_nc];
        BuildLeastSquares();
        WallDistance = ComputeWallDistance();
        Cfl = setup.Controls.Cfl;
        Initialize();
    }

    /// <summary>Обработчик ГУ для зоны.</summary>
    public IBoundaryHandler ZoneHandler(int zoneId) => _zone[zoneId];
    public BoundaryCondition ZoneBc(int zoneId) => _zone[zoneId].Condition;

    // ================= перевод переменных (течение + турбулентность) =================

    public void PrimToCons(ReadOnlySpan<double> q, Span<double> w)
    {
        Flow.PrimToCons(q, w);
        if (_nTurb == 0) return;
        double r = Flow.ScalarCarrier(q);
        for (int k = _nFlow; k < NVar; k++) w[k] = r * q[k];
    }

    public void ConsToPrim(ReadOnlySpan<double> w, Span<double> q)
    {
        Flow.ConsToPrim(w, q);
        if (_nTurb == 0) return;
        double r = Flow.ScalarCarrier(q);
        for (int k = _nFlow; k < NVar; k++) q[k] = w[k] / r;
    }

    /// <summary>Физический поток всех уравнений (скаляры переносятся со скоростью течения).</summary>
    public void PhysicalFlux(ReadOnlySpan<double> q, double nx, double ny, Span<double> f)
    {
        Flow.PhysicalFlux(q, nx, ny, f);
        if (_nTurb == 0) return;
        double vn = q[1] * nx + q[2] * ny;
        double m = Flow.ScalarCarrier(q) * vn;
        for (int k = _nFlow; k < NVar; k++) f[k] = m * q[k];
    }

    private void NumericalFlux(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> F)
    {
        FluxScheme.Flux(Flow, qL, qR, nx, ny, F);
        if (_nTurb == 0) return;
        // Скаляры переносятся противопоточно по массовому (объёмному) потоку
        double m = Flow.MassFlux(F);
        for (int k = _nFlow; k < NVar; k++) F[k] = m * (m >= 0 ? qL[k] : qR[k]);
    }

    // ================= состояние =================

    public void Initialize()
    {
        Span<double> w = stackalloc double[NVar];
        PrimToCons(_qFree, w);
        for (int c = 0; c < _nc; c++)
            for (int k = 0; k < NVar; k++) { W[c * NVar + k] = w[k]; Q[c * NVar + k] = _qFree[k]; }
        Iteration = 0; ResidualHistory.Clear(); ForceHistory.Clear(); ResetTime();
        Array.Clear(_resNorm); _normCount = 0; Cfl = Setup.Controls.Cfl; _prevResSum = double.NaN;
        ForgetLastStep();
        UpdateViscosity();
        InitializeNearWall();
    }

    /// <summary>Инициализация заданным полем скорости (например, потенциальным из панельного метода).</summary>
    public void InitializeVelocity(Func<Vec2, Vec2> velocity)
    {
        Span<double> q = stackalloc double[NVar]; Span<double> w = stackalloc double[NVar];
        for (int c = 0; c < _nc; c++)
        {
            for (int k = 0; k < NVar; k++) q[k] = _qFree[k];
            var V = velocity(Mesh.CellCenter[c]);
            q[1] = V.X; q[2] = V.Y;
            PrimToCons(q, w);
            for (int k = 0; k < NVar; k++) { W[c * NVar + k] = w[k]; Q[c * NVar + k] = q[k]; }
        }
        ForgetLastStep();
        UpdateViscosity();
        InitializeNearWall();
    }

    /// <summary>
    /// Начальное поле турбулентности у стенок по аналитическому пристенному решению модели (для k-ω — ω = 6ν/(β₁d²)):
    /// иначе ω за первые десятки итераций растёт от значения набегающего потока на 8–10 порядков, а течение
    /// у стенки всё это время рассчитывается с неверной турбулентной вязкостью.
    /// </summary>
    private void InitializeNearWall()
    {
        if (Turbulence == null) return;
        bool changed = false;
        Span<double> q = stackalloc double[NVar]; Span<double> w = stackalloc double[NVar];
        for (int c = 0; c < _nc; c++)
        {
            var qc = Q.AsSpan(c * NVar, NVar);
            qc.CopyTo(q);
            double nu = Mu[c] / Flow.Density(q);
            if (!Turbulence.InitialValue(q[_nFlow..], nu, WallDistance[c])) continue;
            PrimToCons(q, w);
            q.CopyTo(qc); w.CopyTo(W.AsSpan(c * NVar, NVar));
            changed = true;
        }
        if (changed) UpdateViscosity();
    }

    /// <summary>Пересчитать μ и μt по текущим примитивным переменным.</summary>
    public void UpdateViscosity()
    {
        if (!_perturbing) Turbulence?.Commit();
        Par.For(_nc, Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                var q = Q.AsSpan(c * NVar, NVar);
                double mu = Flow.LaminarViscosity(q);
                Mu[c] = _viscous ? mu : 0;
                if (Turbulence != null) MuT[c] = Turbulence.EddyViscosity(c, Flow.Density(q), mu, q[_nFlow..]);
            }
        }, 1024);
    }

    // ================= итерация =================

    private void ComputeTimeSteps()
    {
        Array.Clear(TimeStep);
        var sum = new double[_nc];
        for (int f = 0; f < _nf; f++)
        {
            double l = FaceSpectralRadius[f] * 2 * Mesh.FaceLength[f]; // ≈ (λc + 2λv)ℓ
            sum[Mesh.Owner[f]] += l;
            if (Mesh.Neighbour[f] >= 0) sum[Mesh.Neighbour[f]] += l;
        }
        if (LowMachActive) LowMachTimeStepSums(sum);
        for (int c = 0; c < _nc; c++) TimeStep[c] = Cfl * Mesh.CellArea[c] / Math.Max(sum[c], 1e-300);
        if (_wn != null)
            for (int c = 0; c < _nc; c++) TimeStep[c] = 1 / (1 / TimeStep[c] + _c0 / _dtPhys);
    }

    /// <summary>
    /// Предобусловливание по малым числам Маха действует: неявная схема Ньютона–Крылова, стационарный расчёт
    /// сжимаемого течения с набегающим потоком.
    /// </summary>
    public bool LowMachActive => Setup.Controls.LowMachPreconditioning && Integrator is NewtonKrylovIntegrator
        && _wn == null && Flow.IsCompressible && FreestreamSpeed > 0 && FreestreamMach < LowMachLimit;

    /// <summary>
    /// Порядок ILU(0) по линиям и потоку — только при M∞ &lt; <see cref="LowMachLimit"/> (несжимаемый решатель — всегда):
    /// на трансзвуке со скачками путь сходимости с ним оказывался хуже, чем с порядком по подобластям.
    /// </summary>
    public bool LineOrderingActive => Setup.Controls.LineOrdering && FreestreamMach < LowMachLimit;

    /// <summary>Предобусловливание малых M и порядок по линиям включаются при числе Маха набегающего потока ниже этого значения.</summary>
    public const double LowMachLimit = 0.5;

    /// <summary>Число Маха набегающего потока (0 — несжимаемый решатель или нет набегающего потока).</summary>
    public double FreestreamMach => Flow.IsCompressible && _qFree[0] > 0 && _qFree[3] > 0
        ? FreestreamSpeed / Math.Sqrt(Setup.Material.Gamma * _qFree[3] / _qFree[0]) : 0;

    /// <summary>Опорная скорость предобусловливания в ячейке: max(|V|, V∞) (не больше скорости звука — в модели).</summary>
    public double LowMachReferenceSpeed(int c)
    {
        double u = Q[c * NVar + 1], v = Q[c * NVar + 2];
        return Math.Max(Math.Sqrt(u * u + v * v), FreestreamSpeed);
    }

    /// <summary>Суммы (λ′c + 2λv)ℓ по граням ячеек с предобусловленным конвективным радиусом.</summary>
    private void LowMachTimeStepSums(double[] sum)
    {
        Array.Clear(sum);
        int nv = NVar;
        for (int f = 0; f < _nf; f++)
        {
            int cL = Mesh.Owner[f], cR = Mesh.Neighbour[f];
            var n = Mesh.FaceNormal[f]; double len = Mesh.FaceLength[f];
            double nx = n.X / len, ny = n.Y / len;
            double lam = Flow.PreconditionedSpectralRadius(Q.AsSpan(cL * nv, nv), nx, ny, LowMachReferenceSpeed(cL));
            if (cR >= 0) lam = Math.Max(lam, Flow.PreconditionedSpectralRadius(Q.AsSpan(cR * nv, nv), nx, ny, LowMachReferenceSpeed(cR)));
            double l = (lam + (_viscous ? 2 * ViscousLambda(f, cL, cR) : 0)) * len;
            sum[cL] += l;
            if (cR >= 0) sum[cR] += l;
        }
    }

    /// <summary>Одна итерация. Возвращает нормированные невязки.</summary>
    public double[] Iterate()
    {
        bool second = Setup.Methods.Order == SpatialOrder.Second && Iteration >= Setup.Controls.FirstOrderIterations;
        var swr = System.Diagnostics.Stopwatch.StartNew();
        UpdateWallViscosity();
        ComputeResidual(second);
        Timing[3] += swr.Elapsed.TotalMilliseconds;
        var scaled = ScaledResidual();
        if (ShouldRejectLastStep(scaled, second))
        {
            // Отклонение шага (псевдовременная продолжаемость с защитой): невязка после шага выросла слишком сильно —
            // возврат к состоянию до шага и повтор с меньшим CFL. Расходящееся решение не принимается.
            Array.Copy(_wBackup!, W, W.Length);
            for (int c = 0; c < _nc; c++) ConsToPrim(W.AsSpan(c * NVar, NVar), Q.AsSpan(c * NVar, NVar));
            UpdateViscosity();
            UpdateWallViscosity();
            ComputeResidual(second);
            scaled = ScaledResidual();
            Cfl = Math.Max(Setup.Controls.Cfl * 0.1, Cfl * RejectCflFactor);
            _cflCeiling = Cfl;
            RejectedSteps++;
        }
        else if (ShouldRollBack(scaled, second))
        {
            // Откат к лучшему состоянию: невязка медленно (по шагам меньше чем в RejectGrowth раз), но далеко ушла
            // вверх от наименьшей — расчёт расходится. Возврат к состоянию с наименьшей невязкой и CFL вчетверо меньше,
            // чем тогда.
            Array.Copy(_wBest!, W, W.Length);
            for (int c = 0; c < _nc; c++) ConsToPrim(W.AsSpan(c * NVar, NVar), Q.AsSpan(c * NVar, NVar));
            UpdateViscosity();
            UpdateWallViscosity();
            ComputeResidual(second);
            scaled = ScaledResidual();
            Cfl = Math.Max(Setup.Controls.Cfl * 0.1, _bestCfl * RejectCflFactor);
            _bestCfl = Cfl;
            // опорный уровень — фактическая невязка восстановленного состояния: повторный откат возможен,
            // только если расчёт снова уйдёт от него вверх
            _bestSum = FlowResidualSum(scaled);
            _cflCeiling = Cfl;
            RollBacks++;
        }
        RememberBest(scaled, second);
        ComputeTimeSteps();
        if (RejectionActive)
        {
            _wBackup ??= new double[W.Length];
            Array.Copy(W, _wBackup, W.Length);
            _backupSecond = second;
            _backupDiscretization = _discretization;
        }

        Integrator.Step(this, second);
        UpdateViscosity();
        Iteration++;
        AdaptCfl(scaled);
        ResidualHistory.Add(scaled);
        ForceHistory.Add(Forces());
        UpdateLimiterFreeze(scaled, second);
        return scaled;
    }

    /// <summary>Нормы невязок, масштабированные по максимуму первых 5 итераций.</summary>
    private double[] ScaledResidual()
    {
        int nv = NVar;
        var rms = new double[nv];
        for (int c = 0; c < _nc; c++) for (int k = 0; k < nv; k++) rms[k] += Residual[c * nv + k] * Residual[c * nv + k];
        for (int k = 0; k < nv; k++) rms[k] = Math.Sqrt(rms[k] / _nc);
        if (_normCount < 5) { for (int k = 0; k < nv; k++) _resNorm[k] = Math.Max(_resNorm[k], rms[k]); _normCount++; }
        var scaled = new double[nv];
        for (int k = 0; k < nv; k++) scaled[k] = _resNorm[k] > 0 ? rms[k] / _resNorm[k] : 0;
        return scaled;
    }

    /// <summary>Во сколько раз может вырасти суммарная невязка за шаг, прежде чем шаг будет отклонён.</summary>
    public const double RejectGrowth = 3;
    /// <summary>Множитель CFL после отклонённого шага.</summary>
    public const double RejectCflFactor = 0.25;
    /// <summary>Число отклонённых шагов (защита псевдовременного метода).</summary>
    public int RejectedSteps { get; private set; }
    private double[]? _wBackup;
    private bool _backupSecond;
    private int _backupDiscretization;
    /// <summary>Временный потолок CFL после отклонения шага: растёт на 2 % за итерацию до наибольшего.</summary>
    private double _cflCeiling = double.PositiveInfinity;

    /// <summary>Отклонение шагов — для стационарного неявного расчёта (Ньютон–Крылов) после первых итераций.</summary>
    private bool RejectionActive => Integrator is NewtonKrylovIntegrator && _wn == null && _normCount >= 5;

    /// <summary>Поле задано извне — предыдущий шаг не с чем сравнивать.</summary>
    private void ForgetLastStep() { _wBackup = null; _wBest = null; _cflCeiling = double.PositiveInfinity; UnfreezeLimiter(); }

    // ---------- откат к лучшему состоянию ----------
    /// <summary>Во сколько раз сумма невязок уравнений течения может превысить наименьшую, прежде чем расчёт откатится к лучшему состоянию.</summary>
    public const double RollBackGrowth = 10;
    /// <summary>
    /// Откат — только если сумма невязок течения к тому же выше начального уровня (невязки нормированы на первые итерации):
    /// физический переходный процесс (развитие турбулентности в пограничном слое, сход вихря) поднимает невязку
    /// на порядки над минимумом, но не выше начальной; расходящийся расчёт уходит выше неё.
    /// </summary>
    public const double RollBackLevel = 1;
    /// <summary>Число откатов к лучшему состоянию.</summary>
    public int RollBacks { get; private set; }
    private double[]? _wBest;
    private double _bestSum, _bestCfl;
    private bool _bestSecond;
    /// <summary>Номер дискретизации: меняется при заморозке и размораживании ограничителя (невязки до и после несравнимы).</summary>
    private int _discretization, _bestDiscretization;

    private bool ShouldRollBack(double[] scaled, bool second)
    {
        if (!RejectionActive || _wBest == null || second != _bestSecond || _bestDiscretization != _discretization) return false;
        double sum = FlowResidualSum(scaled);
        return !double.IsFinite(sum) || (sum > RollBackGrowth * _bestSum && sum > RollBackLevel);
    }

    /// <summary>Запомнить состояние, если его невязка наименьшая с начала расчёта (или с перехода ко второму порядку).</summary>
    private void RememberBest(double[] scaled, bool second)
    {
        if (!RejectionActive) return;
        double sum = FlowResidualSum(scaled);
        if (!double.IsFinite(sum)) return;
        if (_wBest != null && second == _bestSecond && _bestDiscretization == _discretization && sum >= _bestSum) return;
        _wBest ??= new double[W.Length];
        Array.Copy(W, _wBest, W.Length);
        _bestSum = sum; _bestCfl = Cfl; _bestSecond = second; _bestDiscretization = _discretization;
    }

    // ---------- заморозка ограничителя ----------
    /// <summary>Окно (итераций), за которое проверяется застой невязки перед заморозкой ограничителя.</summary>
    public const int FreezeWindow = 50;
    /// <summary>Заморозка допускается, когда невязки уравнений течения ниже этого уровня.</summary>
    public const double FreezeBelow = 1e-2;
    /// <summary>Застой: наименьшая невязка второй половины окна не ниже этой доли наименьшей невязки первой половины.</summary>
    public const double FreezeStallRatio = 0.5;
    /// <summary>Застой: за окно невязка колеблется не больше чем в столько раз (плато, а не сильные колебания).</summary>
    public const double FreezeSpread = 3;

    private bool _limiterFrozen;
    private double _freezeLevel, _freezeAllowedBelow = FreezeBelow;
    private int _guardsAtFreeze;
    private int _freezeCheckFrom;

    /// <summary>Ограничитель заморожен: его значения в ячейках не пересчитываются (невязка дифференцируема, Ньютон сходится).</summary>
    public bool LimiterFrozen => _limiterFrozen;
    /// <summary>Итерация, на которой ограничитель был заморожен последний раз (−1 — не замораживался).</summary>
    public int LimiterFrozenAt { get; private set; } = -1;

    private void UnfreezeLimiter()
    {
        if (_limiterFrozen) _discretization++;
        _limiterFrozen = false; _freezeCheckFrom = Iteration; _freezeAllowedBelow = FreezeBelow;
    }

    /// <summary>
    /// Ограничитель (Венкатакришнан, Барт) — недифференцируемая функция решения: у скачков его значения «переключаются»
    /// от итерации к итерации, и невязка застывает на уровне 1e-3…1e-2, хотя линейная система решается точно.
    /// При застое в стационарном расчёте второго порядка значения ограничителя фиксируются: дискретизация становится
    /// гладкой, и метод Ньютона сходится до машинной точности. Если невязка затем выросла в 100 раз (сменился режим
    /// течения), ограничитель снова пересчитывается.
    /// </summary>
    private void UpdateLimiterFreeze(double[] scaled, bool second)
    {
        bool allowed = Setup.Methods.FreezeLimiter && second && _wn == null && Setup.Methods.Limiter != LimiterKind.None;
        if (!allowed) { if (_limiterFrozen) UnfreezeLimiter(); return; }
        double r = FlowResidualMax(scaled);
        if (_limiterFrozen)
        {
            // замороженная дискретизация неустойчива (ограничитель зафиксирован далеко от решения): снова пересчитывать,
            // следующая заморозка — только на порядок ниже
            if (!double.IsFinite(r) || r > 10 * _freezeLevel || RejectedSteps + RollBacks > _guardsAtFreeze)
            {
                double level = _freezeLevel;
                UnfreezeLimiter();
                _freezeAllowedBelow = 0.1 * level;
            }
            return;
        }
        int n = ResidualHistory.Count;
        if (!(r < _freezeAllowedBelow) || Iteration - Math.Max(_freezeCheckFrom, Setup.Controls.FirstOrderIterations) < FreezeWindow || n < FreezeWindow) return;
        // застой — плато: за окно невязка колеблется не больше чем в FreezeSpread раз и вторая половина окна
        // не ниже половины первой (медленная, но идущая сходимость или сильные колебания — не застой)
        double lo = double.MaxValue, hi = 0, loFirst = double.MaxValue, loSecond = double.MaxValue;
        for (int i = n - FreezeWindow; i < n; i++)
        {
            double x = FlowResidualMax(ResidualHistory[i]);
            lo = Math.Min(lo, x); hi = Math.Max(hi, x);
            if (i < n - FreezeWindow / 2) loFirst = Math.Min(loFirst, x); else loSecond = Math.Min(loSecond, x);
        }
        if (hi <= FreezeSpread * lo && loSecond >= FreezeStallRatio * loFirst)
        {
            _limiterFrozen = true; _discretization++; _freezeLevel = r; LimiterFrozenAt = Iteration; _guardsAtFreeze = RejectedSteps + RollBacks;
        }
    }

    /// <summary>
    /// Сумма невязок уравнений течения. Невязки уравнений турбулентности нормированы по однородному начальному полю
    /// и при развитии турбулентности законно растут на порядки — для обнаружения расхождения они не годятся.
    /// </summary>
    private double FlowResidualSum(double[] scaled)
    {
        double r = 0;
        for (int k = 0; k < Math.Min(_nFlow, scaled.Length); k++) r += scaled[k];
        return r;
    }

    private double FlowResidualMax(double[] scaled)
    {
        double r = 0;
        for (int k = 0; k < Math.Min(_nFlow, scaled.Length); k++) r = Math.Max(r, scaled[k]);
        return r;
    }

    private bool ShouldRejectLastStep(double[] scaled, bool second)
    {
        if (!RejectionActive || _wBackup == null || second != _backupSecond || _backupDiscretization != _discretization
            || double.IsNaN(_prevResSum)) return false;
        double sum = 0;
        foreach (var x in scaled) sum += x;
        return !double.IsFinite(sum) || sum > RejectGrowth * _prevResSum;
    }

    private double _prevResSum = double.NaN;

    /// <summary>
    /// Адаптивный CFL: рост с множителем CflRamp, пока невязка не растёт; при росте суммарной невязки
    /// более чем в 1.5 раза за итерацию CFL уменьшается вдвое (не ниже начального/10).
    /// Для метода Ньютона–Крылова CFL ограничивается и сходимостью линейного решателя: если GMRES почти не снизил
    /// невязку системы (меньше чем на 10 %), шаг слишком велик для предобуславливателя (поправка получается почти
    /// нулевой и расчёт «замерзает») — CFL уменьшается.
    /// </summary>
    private void AdaptCfl(double[] scaled)
    {
        double sum = 0;
        foreach (var x in scaled) sum += x;
        var ctl = Setup.Controls;
        double lin = LastLinearResidual;
        if (!double.IsNaN(_prevResSum) && sum > 1.5 * _prevResSum)
            Cfl = Math.Max(ctl.Cfl * 0.1, Cfl * 0.5);
        else if (lin > 0.9)
            Cfl = Math.Max(ctl.Cfl * 0.1, Cfl * 0.7);
        else
        {
            if (!double.IsPositiveInfinity(_cflCeiling)) _cflCeiling = _cflCeiling >= ctl.CflMax ? double.PositiveInfinity : _cflCeiling * 1.02;
            Cfl = Math.Min(Math.Min(ctl.CflMax, _cflCeiling), Cfl * ctl.CflRamp);
        }
        _prevResSum = sum;
    }

    /// <summary>W += a·ΔW с защитой допустимости состояния и ограничением приращений турбулентности.</summary>
    public void ApplyUpdate(double[] dW, double relax)
    {
        int nv = NVar;
        Span<double> w = stackalloc double[nv]; Span<double> q = stackalloc double[nv];
        Span<double> dt = stackalloc double[Math.Max(_nTurb, 1)];
        for (int c = 0; c < _nc; c++)
        {
            var wc = W.AsSpan(c * nv, nv); var dwc = dW.AsSpan(c * nv, nv);
            double a = Flow.UpdateRelaxation(wc, dwc, relax);
            for (int e = 0; e < _nTurb; e++)
                dt[e] = Turbulence!.ClampIncrement(e, wc[_nFlow + e], dwc[_nFlow + e], ConservativeScales[_nFlow + e]);
            for (int attempt = 0; attempt < 6; attempt++)
            {
                for (int k = 0; k < nv; k++) w[k] = wc[k] + a * dwc[k];
                for (int e = 0; e < _nTurb; e++)
                {
                    double v = wc[_nFlow + e] + a * dt[e];
                    w[_nFlow + e] = Turbulence!.IsPositive(e) ? Math.Max(0, v) : v;
                }
                ConsToPrim(w, q);
                if (Flow.IsAdmissible(q)) break;
                a *= 0.5;
                if (attempt == 5) { a = 0; wc.CopyTo(w); ConsToPrim(w, q); }
            }
            for (int k = 0; k < nv; k++) { W[c * nv + k] = w[k]; Q[c * nv + k] = q[k]; }
        }
    }

    /// <summary>Запуск итераций до сходимости или исчерпания числа итераций.</summary>
    public bool Run(int maxIterations, Func<int, double[], bool>? callback = null, CancellationToken ct = default)
    {
        StopReason = null;
        _wn = null; _wnm1 = null; // стационарный расчёт: без производной по физическому времени
        for (int i = 0; i < maxIterations; i++)
        {
            if (ct.IsCancellationRequested) return false;
            var r = Iterate();
            if (!r.All(double.IsFinite) || W.Any(x => !double.IsFinite(x)))
                throw new InvalidOperationException("Решение разошлось. Уменьшите CFL (максимальный) или начните с первого порядка.");
            if (callback != null && !callback(Iteration, r)) return false;
            if (Iteration > 10 && r.All(x => x < Setup.ConvergenceCriterion)) { StopReason = "невязки"; return true; }
            if (ForcesConverged()) { StopReason = "силы"; return true; }
        }
        return false;
    }

    /// <summary>По какому критерию сошёлся последний <see cref="Run"/>: «невязки» или «силы» (null — не сошёлся).</summary>
    public string? StopReason { get; private set; }

    /// <summary>
    /// Размах Cl и Cd за последние ForceWindow итераций мал относительно их величины.
    /// Нижние пороги масштаба (0.1 для Cl, 0.05 для Cd) не дают критерию стать недостижимо жёстким
    /// при малых коэффициентах: при допуске 1e-3 размах Cd до 0.5 каунта считается установившимся.
    /// Дополнительно невязки уравнений течения должны снизиться хотя бы в 20 раз: иначе неподвижные силы могут
    /// означать не установление, а остановку решателя (поправки близки к нулю, поле не меняется).
    /// </summary>
    public bool ForcesConverged()
    {
        double tol = Setup.ForceTolerance;
        int w = Math.Max(10, Setup.ForceWindow);
        if (tol <= 0 || ForceHistory.Count < w || Iteration < Setup.Controls.FirstOrderIterations + w) return false;
        if (ResidualHistory.Count > 0)
            for (int k = 0; k < Math.Min(_nFlow, ResidualHistory[^1].Length); k++)
                if (ResidualHistory[^1][k] > 0.05) return false;
        double clMin = double.MaxValue, clMax = double.MinValue, cdMin = double.MaxValue, cdMax = double.MinValue;
        for (int i = ForceHistory.Count - w; i < ForceHistory.Count; i++)
        {
            var f = ForceHistory[i];
            clMin = Math.Min(clMin, f.Cl); clMax = Math.Max(clMax, f.Cl);
            cdMin = Math.Min(cdMin, f.Cd); cdMax = Math.Max(cdMax, f.Cd);
        }
        var last = ForceHistory[^1];
        return clMax - clMin <= tol * Math.Max(Math.Abs(last.Cl), 0.1)
            && cdMax - cdMin <= tol * Math.Max(Math.Abs(last.Cd), 0.05);
    }
}
