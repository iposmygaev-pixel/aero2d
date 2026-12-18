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
    /// <summary>
    /// «Площадь» грани для потоков: длина, в осесимметричной постановке — длина·r центра грани (на 1 радиан).
    /// </summary>
    public double[] FaceArea { get; }
    /// <summary>«Объём» ячейки: площадь, в осесимметричной постановке — площадь·r центра ячейки (на 1 радиан).</summary>
    public double[] CellVolume { get; }
    /// <summary>Осесимметричная постановка (ось — y = 0).</summary>
    public bool Axisymmetric { get; }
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
    public List<double[]> ResidualHistory { get; } = new();
    public List<ForceCoefficients> ForceHistory { get; } = new();
    /// <summary>Зонды: история выражений в точках (см. <see cref="FlowSetup.Probes"/>).</summary>
    public Post.ProbeMonitor Probes { get; } = new();
    private readonly double[] _resNorm;
    // нижняя граница нормы невязки: 1e-8 от характерного потока через грань (иначе точное начальное поле нормируется на шум округления)
    private readonly double[] _resFloor;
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
        var problems = setup.Validate(mesh.Zones.Select(z => z.Name));
        if (problems.Count > 0)
            throw new InvalidOperationException("Ошибки в постановке задачи:\n  " + string.Join("\n  ", problems));
        _nc = mesh.CellCount; _nf = mesh.FaceCount;
        _viscous = setup.Viscous != ViscousModel.Inviscid;
        Axisymmetric = setup.Axisymmetric;
        FaceArea = new double[_nf]; CellVolume = new double[_nc];
        for (int f = 0; f < _nf; f++) FaceArea[f] = mesh.FaceLength[f] * (Axisymmetric ? Math.Max(mesh.FaceCenter[f].Y, 0) : 1);
        for (int c = 0; c < _nc; c++) CellVolume[c] = mesh.CellArea[c] * (Axisymmetric ? mesh.CellCenter[c].Y : 1);
        if (Axisymmetric) CheckAxisymmetricMesh(mesh);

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
        _buoyancy = Flow is IncompressibleFlowModel { HasBuoyancy: true } inc ? inc : null;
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
            // стенка с твёрдым телом: тепловое условие задаётся по граням (сопряжение), состояние на стенке — как у теплообмена наружу
            if (bc.Type == BcType.Wall && setup.Solids.Any(sz => sz.Enabled && sz.Zone == z.Name))
            {
                bc = bc.Clone();
                bc.Thermal = WallThermal.Convection;
            }
            _zone[z.Id] = BoundaryHandlers.Create(bc, _bctx);
        }

        if (setup.BodyMoves) CheckMotionSupported();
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
        double hMean = 0;
        for (int f = 0; f < _nf; f++) hMean += Mesh.FaceLength[f];
        hMean /= Math.Max(_nf, 1);
        _resFloor = new double[NVar];
        for (int k = 0; k < NVar; k++) _resFloor[k] = 1e-8 * Math.Abs(ConservativeScales[k]) * _qScale[1] * hMean;
        BuoyancyResidualFloor();
        _lsA = new double[_nc]; _lsB = new double[_nc]; _lsC = new double[_nc];
        BuildLeastSquares();
        WallDistance = ComputeWallDistance();
        Turbulence?.Attach(this);
        SetupWallFunctions();
        PseudoTime = new PseudoTimeController(this);
        CreateFarfieldVortex();
        Initialize();
    }

    /// <summary>Доля силы плавучести β·|g|·ΔT·V̄, ниже которой не опускается норма невязки импульса (см. <see cref="BuoyancyResidualFloor"/>).</summary>
    public const double BuoyancyNormShare = 0.25;

    /// <summary>
    /// Естественная конвекция начинается из покоя при T = T₀: на первых итерациях невязки импульса и неразрывности
    /// почти нулевые, и нормы по ним малы. Течение разгоняется — нормированные невязки растут в десятки раз выше
    /// «начальных», и контроллер псевдовремени принял бы развитие течения за расходимость (откаты до конца расчёта).
    /// Нормы импульса — не меньше доли силы плавучести в средней ячейке β·|g|·ΔT·V̄, неразрывности — та же
    /// величина, умноженная на √β (связь импульса и давления в волне искусственной сжимаемости).
    /// </summary>
    private void BuoyancyResidualFloor()
    {
        if (_buoyancy is not { } inc) return;
        double vMean = 0;
        for (int c = 0; c < _nc; c++) vMean += CellVolume[c];
        vMean /= Math.Max(_nc, 1);
        double fm = BuoyancyNormShare * inc.GravityExpansion.Length * Setup.BuoyancyTemperatures().DeltaT * vMean;
        _resFloor[1] = Math.Max(_resFloor[1], fm);
        _resFloor[2] = Math.Max(_resFloor[2], fm);
        _resFloor[0] = Math.Max(_resFloor[0], Math.Sqrt(inc.Beta) * fm);
    }

    /// <summary>Модель несжимаемой жидкости с плавучестью или null — плавучести нет.</summary>
    private readonly IncompressibleFlowModel? _buoyancy;

    private PointVortex? _vortex;

    /// <summary>Поправка дальнего поля на циркуляцию включена (см. <see cref="SolutionMethods.FarfieldVortex"/>).</summary>
    public bool FarfieldVortexActive => _vortex != null;
    /// <summary>Циркуляция вихря дальнего поля, м²/с (0 — без поправки).</summary>
    public double FarfieldCirculation => _vortex?.Circulation ?? 0;

    /// <summary>
    /// Вихрь дальнего поля: плоский расчёт без движения тела, с дозвуковым (или несжимаемым) набегающим потоком,
    /// стенкой и дальним полем. В несжимаемом решателе с плавучестью поправки нет (циркуляция не связана с подъёмной силой),
    /// в решётке (периодические границы) — тоже: поле одиночного вихря не периодично.
    /// </summary>
    private void CreateFarfieldVortex()
    {
        if (!Setup.Methods.FarfieldVortex || Axisymmetric || Setup.BodyMoves || FreestreamSpeed <= 0 || Mesh.IsPeriodic) return;
        if (FreestreamMach >= 0.95 || _buoyancy != null) return;
        var farfields = _zone.OfType<FarfieldBoundary>().ToList();
        if (farfields.Count == 0 || !_zone.Any(h => h.IsWall)) return;
        _vortex = Flow.IsCompressible
            ? new PointVortex(_qFree, Setup.Material.Gamma, Setup.Reference.MomentCenter)
            : PointVortex.Incompressible(_qFree, Setup.Reference.MomentCenter);
        foreach (var h in farfields) h.Vortex = _vortex;
    }

    /// <summary>Циркуляция по последней подъёмной силе: Γ = L′/(ρ∞V∞). В нестационарном расчёте поправка выключена.</summary>
    private void UpdateFarfieldVortex()
    {
        if (_vortex == null) return;
        if (!IsSteady || ForceHistory.Count == 0) { _vortex.Circulation = 0; return; }
        var rf = Setup.Reference;
        double cl = ForceHistory[^1].Cl;
        if (!double.IsFinite(cl) || Math.Abs(cl) > 20) { _vortex.Circulation = 0; return; }
        _vortex.Center = rf.MomentCenter;
        _vortex.Circulation = cl * rf.DynamicPressure * rf.Area / (Flow.Density(_qFree) * FreestreamSpeed);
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
        Iteration = 0; ResidualHistory.Clear(); ForceHistory.Clear(); Probes.Clear(); ResetTime();
        if (_vortex != null) _vortex.Circulation = 0;
        Array.Clear(_resNorm); _normCount = 0;
        PseudoTime.Reset();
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
        if (InitializeWallFunctionCells()) UpdateViscosity();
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
        // суммы (λc + 2λv)ℓ по граням накапливаются прямо в TimeStep (без временного массива на каждой итерации)
        var sum = TimeStep;
        if (LowMachActive) LowMachTimeStepSums(sum);
        else
        {
            Array.Clear(sum);
            for (int f = 0; f < _nf; f++)
            {
                double l = FaceSpectralRadius[f] * 2 * FaceArea[f];
                sum[Mesh.Owner[f]] += l;
                if (Mesh.Neighbour[f] >= 0) sum[Mesh.Neighbour[f]] += l;
            }
        }
        for (int c = 0; c < _nc; c++) TimeStep[c] = Cfl * CellVolume[c] / Math.Max(sum[c], 1e-300);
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

    /// <summary>Примитивная переменная <paramref name="k"/> набегающего потока.</summary>
    public double FreestreamValue(int k) => _qFree[k];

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
            double l = (lam + (_viscous ? 2 * ViscousLambda(f, cL, cR) : 0)) * FaceArea[f];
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
        UpdateFarfieldVortex();
        UpdateConjugate();
        ComputeResidual(second);
        Timing[3] += swr.Elapsed.TotalMilliseconds;
        var scaled = PseudoTime.BeforeStep(ScaledResidual(), second);
        ComputeTimeSteps();

        Integrator.Step(this, second);
        UpdateViscosity();
        Iteration++;
        ResidualHistory.Add(scaled);
        ForceHistory.Add(Forces());
        if (!IsUnsteady) Probes.Record(this, Iteration, byTime: false);
        PseudoTime.AfterStep(scaled, second);
        return scaled;
    }

    /// <summary>Нормы невязок, масштабированные по максимуму первых 5 итераций.</summary>
    private double[] ScaledResidual()
    {
        int nv = NVar;
        var rms = new double[nv];
        for (int c = 0; c < _nc; c++) for (int k = 0; k < nv; k++) rms[k] += Residual[c * nv + k] * Residual[c * nv + k];
        for (int k = 0; k < nv; k++) rms[k] = Math.Sqrt(rms[k] / _nc);
        if (_normCount < 5) { for (int k = 0; k < nv; k++) _resNorm[k] = Math.Max(_resNorm[k], Math.Max(rms[k], _resFloor[k])); _normCount++; }
        var scaled = new double[nv];
        for (int k = 0; k < nv; k++) scaled[k] = _resNorm[k] > 0 ? rms[k] / _resNorm[k] : 0;
        return scaled;
    }

    /// <summary>Управление псевдовременем: CFL, отклонение шага, откат, заморозка ограничителя.</summary>
    public PseudoTimeController PseudoTime { get; }
    public double Cfl => PseudoTime.Cfl;
    /// <summary>Число отклонённых шагов (защита псевдовременного метода).</summary>
    public int RejectedSteps => PseudoTime.RejectedSteps;
    /// <summary>Число откатов к лучшему состоянию.</summary>
    public int RollBacks => PseudoTime.RollBacks;
    /// <summary>Ограничитель заморожен (см. <see cref="PseudoTimeController"/>).</summary>
    public bool LimiterFrozen => PseudoTime.LimiterFrozen;
    /// <summary>Итерация, на которой ограничитель был заморожен последний раз (−1 — не замораживался).</summary>
    public int LimiterFrozenAt => PseudoTime.LimiterFrozenAt;
    public const double RejectGrowth = PseudoTimeController.RejectGrowth;
    public const double RollBackGrowth = PseudoTimeController.RollBackGrowth;

    /// <summary>Стационарный расчёт (нет производной по физическому времени).</summary>
    internal bool IsSteady => _wn == null;
    /// <summary>Нормы невязок уже определены (первые итерации пройдены).</summary>
    internal bool NormsReady => _normCount >= 5;

    /// <summary>Восстановить сохранённое поле, пересчитать вязкость и невязку; возвращает нормированные невязки.</summary>
    internal double[] RestoreState(double[] w, bool second)
    {
        Array.Copy(w, W, W.Length);
        for (int c = 0; c < _nc; c++) ConsToPrim(W.AsSpan(c * NVar, NVar), Q.AsSpan(c * NVar, NVar));
        UpdateViscosity();
        UpdateWallViscosity();
        ComputeResidual(second);
        return ScaledResidual();
    }

    /// <summary>Поле задано извне — предыдущий шаг не с чем сравнивать.</summary>
    private void ForgetLastStep() => PseudoTime.Forget();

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
