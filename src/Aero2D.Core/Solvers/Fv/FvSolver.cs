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
public sealed class FvSolver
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
    public double[] W { get; }
    /// <summary>Примитивные переменные (состав определяет модель течения) [cell * NVar + k].</summary>
    public double[] Q { get; }
    /// <summary>Молекулярная вязкость в ячейках (0 для невязкого течения).</summary>
    public double[] Mu { get; }
    /// <summary>Турбулентная вязкость в ячейках.</summary>
    public double[] MuT { get; }
    public double[] WallDistance { get; }
    /// <summary>Градиенты примитивных переменных [(cell * NVar + k) * 2 + d].</summary>
    public double[] Gradients { get; }
    /// <summary>Невязка (интеграл потоков минус источники) [cell * NVar + k].</summary>
    public double[] Residual { get; }
    /// <summary>Локальный шаг по псевдовремени.</summary>
    public double[] TimeStep { get; }
    /// <summary>Спектральный радиус (λc/2 + λv) на гранях — для неявных схем.</summary>
    public double[] FaceSpectralRadius { get; }
    /// <summary>Диагональ якобиана источников турбулентности на единицу площади [cell * NEq + e].</summary>
    public double[] SourceJacobian { get; }
    /// <summary>Масштабы консервативных переменных.</summary>
    public double[] ConservativeScales { get; }

    private readonly double[] _lim;
    private readonly double[] _qb;      // примитивы на граничных гранях [(f - nInt) * NVar + k]
    private readonly double[] _lsA, _lsB, _lsC; // МНК: обратная 2x2 [a b; b c]
    private readonly IBoundaryHandler[] _zone;
    private readonly BoundaryContext _bctx;
    private readonly double[] _qFree;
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
    /// <summary>Профиль времени, мс: якобиан, ILU, GMRES, невязка.</summary>
    public double[] Timing { get; } = new double[4];

    public FvSolver(Mesh2D mesh, FlowSetup setup)
    {
        Mesh = mesh; Setup = setup;
        _nc = mesh.CellCount; _nf = mesh.FaceCount;
        _viscous = setup.Viscous != ViscousModel.Inviscid;

        var free = setup.Boundaries.FirstOrDefault(b => b.Type == BcType.PressureFarfield)
                ?? setup.Boundaries.FirstOrDefault(b => b.Type is BcType.VelocityInlet or BcType.SupersonicInlet or BcType.PressureInlet)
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

        _qFree = _bctx.Freestream(free);
        _qScale = new double[NVar];
        ConservativeScales = new double[NVar];
        Flow.Scales(_qFree, _qScale, ConservativeScales);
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
        UpdateViscosity();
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
        UpdateViscosity();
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

    // ================= геометрические заготовки =================

    private void BuildLeastSquares()
    {
        for (int c = 0; c < _nc; c++)
        {
            double a = 0, b = 0, cc = 0;
            foreach (int f in Mesh.CellFaces[c])
            {
                var d = NeighbourPoint(c, f) - Mesh.CellCenter[c];
                double w = LsWeight(d);
                a += w * d.X * d.X; b += w * d.X * d.Y; cc += w * d.Y * d.Y;
            }
            double det = a * cc - b * b;
            if (Math.Abs(det) < 1e-300) det = 1e-300;
            _lsA[c] = cc / det; _lsB[c] = -b / det; _lsC[c] = a / det;
        }
    }

    /// <summary>
    /// Вес МНК-градиента 1/|d|. Вес 1/|d|² на сильно вытянутых ячейках (след C-сетки, удлинение ~10³)
    /// усиливает ошибки градиента при реконструкции на дальние грани и приводит к срыву сходимости.
    /// </summary>
    private static double LsWeight(Vec2 d) => 1.0 / Math.Sqrt(Math.Max(d.LengthSq, 1e-300));

    private Vec2 NeighbourPoint(int c, int f)
    {
        int nb = Mesh.Owner[f] == c ? Mesh.Neighbour[f] : Mesh.Owner[f];
        return nb >= 0 ? Mesh.CellCenter[nb] : Mesh.FaceCenter[f];
    }

    /// <summary>Расстояние до ближайшей стенки с прилипанием (перебором по граням стенок).</summary>
    private double[] ComputeWallDistance()
    {
        var d = new double[_nc];
        var segs = new List<(Vec2, Vec2)>();
        for (int f = Mesh.InternalFaceCount; f < _nf; f++)
            if (_zone[Mesh.FaceZoneId[f]].IsNoSlipWall) segs.Add((Mesh.Nodes[Mesh.FaceN0[f]], Mesh.Nodes[Mesh.FaceN1[f]]));
        Parallel.For(0, _nc, Par.Options(Threads), c =>
        {
            var p = Mesh.CellCenter[c];
            double best = double.MaxValue;
            foreach (var (a, b) in segs)
            {
                var ab = b - a; double t = Math.Clamp(Vec2.Dot(p - a, ab) / Math.Max(ab.LengthSq, 1e-300), 0, 1);
                best = Math.Min(best, (a + ab * t - p).LengthSq);
            }
            d[c] = segs.Count > 0 ? Math.Sqrt(best) : 1e10;
        });
        return d;
    }

    // ================= граничные состояния =================

    private void BoundaryState(int f, ReadOnlySpan<double> qi, Span<double> qb)
    {
        var h = _zone[Mesh.FaceZoneId[f]];
        var n = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
        h.State(n, qi, qb);
        if (Turbulence != null && _viscous && h.IsNoSlipWall)
        {
            int c = Mesh.Owner[f];
            double d = Math.Max(Math.Abs(Vec2.Dot(Mesh.CellCenter[c] - Mesh.FaceCenter[f], n)), 1e-14);
            // ν на стенке фиксируется на итерацию: иначе значение ω на стенке (∝ ν/d²) даёт в якобиане
            // огромные производные по плотности пристенной ячейки и портит предобуславливатель
            int b = f - Mesh.InternalFaceCount;
            double nu = _wallNu != null && _wallNu[b] > 0 ? _wallNu[b] : Flow.LaminarViscosity(qi) / Flow.Density(qi);
            Turbulence.WallValue(qb[_nFlow..], nu, d);
        }
    }

    private double[]? _wallNu;

    /// <summary>Кинематическая вязкость в пристенных ячейках (для значений турбулентности на стенке).</summary>
    private void UpdateWallViscosity()
    {
        if (Turbulence == null || !_viscous) return;
        int nInt = Mesh.InternalFaceCount;
        _wallNu ??= new double[_nf - nInt];
        for (int f = nInt; f < _nf; f++)
        {
            int c = Mesh.Owner[f];
            var q = Q.AsSpan(c * NVar, NVar);
            _wallNu[f - nInt] = Flow.LaminarViscosity(q) / Flow.Density(q);
        }
    }

    private void ComputeBoundaryStates()
    {
        int nInt = Mesh.InternalFaceCount;
        Span<double> qb = stackalloc double[NVar];
        for (int f = nInt; f < _nf; f++)
        {
            int c = Mesh.Owner[f];
            BoundaryState(f, Q.AsSpan(c * NVar, NVar), qb);
            qb.CopyTo(_qb.AsSpan((f - nInt) * NVar, NVar));
        }
    }

    private double NeighbourValue(int c, int f, int k)
    {
        int nb = Mesh.Owner[f] == c ? Mesh.Neighbour[f] : Mesh.Owner[f];
        return nb >= 0 ? Q[nb * NVar + k] : _qb[(f - Mesh.InternalFaceCount) * NVar + k];
    }

    // ================= градиенты, ограничитель, реконструкция =================

    private void ComputeGradients(bool limit, bool freezeLimiter = false)
    {
        int nv = NVar;
        var limiter = Setup.Methods.Limiter;
        double venK = Setup.Methods.VenkatK;
        Parallel.For(0, _nc, Par.Options(Threads), c =>
        {
            Span<double> bx = stackalloc double[nv]; Span<double> by = stackalloc double[nv];
            Span<double> qmin = stackalloc double[nv]; Span<double> qmax = stackalloc double[nv];
            bx.Clear(); by.Clear();
            for (int k = 0; k < nv; k++) { qmin[k] = qmax[k] = Q[c * nv + k]; }
            var xc = Mesh.CellCenter[c];
            foreach (int f in Mesh.CellFaces[c])
            {
                var d = NeighbourPoint(c, f) - xc;
                double w = LsWeight(d);
                for (int k = 0; k < nv; k++)
                {
                    double qn = NeighbourValue(c, f, k);
                    double dq = qn - Q[c * nv + k];
                    bx[k] += w * d.X * dq; by[k] += w * d.Y * dq;
                    if (qn < qmin[k]) qmin[k] = qn; if (qn > qmax[k]) qmax[k] = qn;
                }
            }
            for (int k = 0; k < nv; k++)
            {
                double gx = _lsA[c] * bx[k] + _lsB[c] * by[k];
                double gy = _lsB[c] * bx[k] + _lsC[c] * by[k];
                Gradients[(c * nv + k) * 2] = gx; Gradients[(c * nv + k) * 2 + 1] = gy;
                if (freezeLimiter) continue;
                if (!limit || limiter == LimiterKind.None) { _lim[c * nv + k] = 1; continue; }
                double phi = 1;
                double q0 = Q[c * nv + k];
                double h = Math.Sqrt(Math.Abs(Mesh.CellArea[c]));
                double eps2 = Math.Pow(venK * h, 3);
                // нормировка eps2 на характерный масштаб переменной (по набегающему потоку)
                eps2 *= _qScale[k] * _qScale[k];
                foreach (int f in Mesh.CellFaces[c])
                {
                    var df = Mesh.FaceCenter[f] - xc;
                    double d2 = gx * df.X + gy * df.Y;
                    if (Math.Abs(d2) < 1e-300) continue;
                    double dmax = (d2 > 0 ? qmax[k] : qmin[k]) - q0;
                    double p;
                    if (limiter == LimiterKind.Barth) p = Math.Min(1, dmax / d2);
                    else p = Math.Min(1, (dmax * dmax + eps2 + 2 * d2 * dmax) / (dmax * dmax + 2 * d2 * d2 + d2 * dmax + eps2));
                    phi = Math.Min(phi, Math.Max(0, p));
                }
                _lim[c * nv + k] = phi;
            }
        });
    }

    private void Reconstruct(int c, Vec2 at, bool second, Span<double> q)
    {
        int nv = NVar;
        var d = at - Mesh.CellCenter[c];
        bool turbSecond = Setup.Methods.TurbulenceOrder == SpatialOrder.Second;
        for (int k = 0; k < nv; k++)
        {
            q[k] = Q[c * nv + k];
            bool so = second && (k < _nFlow || turbSecond);
            if (so)
            {
                int gi = (c * nv + k) * 2;
                q[k] += _lim[c * nv + k] * (Gradients[gi] * d.X + Gradients[gi + 1] * d.Y);
            }
        }
        // защита от недопустимых состояний (отрицательные плотность/давление) и отрицательных скаляров
        if (!Flow.IsAdmissible(q)) for (int k = 0; k < nv; k++) q[k] = Q[c * nv + k];
        for (int k = _nFlow; k < nv; k++) if (Turbulence!.IsPositive(k - _nFlow) && q[k] < 0) q[k] = 0;
    }

    // ================= невязка =================

    /// <summary>Невязка по текущему полю (с градиентами, ГУ и источниками).</summary>
    /// <param name="freezeLimiter">Не пересчитывать ограничитель (для дифференцирования невязки).</param>
    public void ComputeResidual(bool second, bool freezeLimiter = false)
    {
        int nv = NVar;
        Array.Clear(Residual);
        ComputeBoundaryStates();
        ComputeGradients(second, freezeLimiter);
        // 1) потоки по граням — параллельно (каждая грань пишет только своё)
        Par.For(_nf, Threads, (f0, f1) =>
        {
            Span<double> qL = stackalloc double[nv]; Span<double> qR = stackalloc double[nv]; Span<double> F = stackalloc double[nv];
            Span<double> Fv = stackalloc double[nv];
            for (int f = f0; f < f1; f++) FaceResidualFlux(f, second, qL, qR, F, Fv);
        }, 256);
        // 2) сборка по ячейкам — параллельно, грани ячейки в порядке возрастания номера
        Par.For(_nc, Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                int o = c * nv;
                foreach (int f in _cellFacesSorted[c])
                {
                    int fo = f * nv;
                    if (Mesh.Owner[f] == c) for (int k = 0; k < nv; k++) Residual[o + k] += _faceFlux[fo + k];
                    else for (int k = 0; k < nv; k++) Residual[o + k] -= _faceFlux[fo + k];
                }
            }
        }, 512);
        Turbulence?.AddSources(this, Residual, SourceJacobian);
        if (_wn != null) AddPhysicalTimeTerm();
    }

    private void FaceResidualFlux(int f, bool second, Span<double> qL, Span<double> qR, Span<double> F, Span<double> Fv)
    {
        int nv = NVar;
        int cL = Mesh.Owner[f], cR = Mesh.Neighbour[f];
        var nrm = Mesh.FaceNormal[f]; double len = Mesh.FaceLength[f];
        double nx = nrm.X / len, ny = nrm.Y / len;
        Reconstruct(cL, Mesh.FaceCenter[f], second, qL);
        IBoundaryHandler? bh = null;
        if (cR >= 0) Reconstruct(cR, Mesh.FaceCenter[f], second, qR);
        else
        {
            bh = _zone[Mesh.FaceZoneId[f]];
            BoundaryState(f, qL, qR);
        }
        if (bh is { Impermeable: true }) ImpermeableFlux(qL, nx, ny, F);
        else NumericalFlux(qL, qR, nx, ny, F);

        if (_viscous && (bh == null || bh.HasViscousFlux))
        {
            ViscousFlux(f, cL, cR, nx, ny, bh, Fv);
            for (int k = 0; k < nv; k++) F[k] -= Fv[k];
        }
        // λ' для неявной части
        double lamC = Math.Max(Flow.SpectralRadius(qL, nx, ny), Flow.SpectralRadius(qR, nx, ny));
        FaceSpectralRadius[f] = 0.5 * lamC + (_viscous ? ViscousLambda(f, cL, cR) : 0);
        for (int k = 0; k < nv; k++)
        {
            double fk = F[k] * len;
            _faceFlux[f * nv + k] = fk;
        }
    }

    // ================= нестационарный расчёт (двойной шаг по времени) =================

    private double[]? _wn, _wnm1;
    private double _dtPhys, _c0, _c1, _c2;

    /// <summary>Физическое время, с.</summary>
    public double PhysicalTime { get; private set; }
    /// <summary>Номер выполненного шага по физическому времени.</summary>
    public int TimeStepIndex { get; private set; }
    /// <summary>История сил по физическому времени: (t, силы, число внутренних итераций).</summary>
    public List<(double Time, ForceCoefficients Forces, int Inner)> TimeHistory { get; } = new();
    /// <summary>Идёт нестационарный расчёт (в невязку входит производная по физическому времени).</summary>
    public bool IsUnsteady => _wn != null;

    /// <summary>
    /// Слагаемое A·(c0·W + c1·Wⁿ + c2·Wⁿ⁻¹)/Δt. Для несжимаемой модели (искусственная сжимаемость)
    /// уравнение неразрывности производной по физическому времени не содержит.
    /// </summary>
    private void AddPhysicalTimeTerm()
    {
        int nv = NVar, k0 = Flow.IsCompressible ? 0 : 1;
        for (int c = 0; c < _nc; c++)
        {
            double a = Mesh.CellArea[c] / _dtPhys;
            for (int k = k0; k < nv; k++)
            {
                int i = c * nv + k;
                double t = _c0 * W[i] + _c1 * _wn![i] + (_c2 != 0 ? _c2 * _wnm1![i] : 0);
                Residual[i] += a * t;
            }
        }
    }

    /// <summary>
    /// Один шаг по физическому времени: внутренние итерации по псевдовремени до уменьшения невязки
    /// в 1/InnerTolerance раз или до InnerIterations. Возвращает число внутренних итераций.
    /// </summary>
    public int AdvanceTime(CancellationToken ct = default)
    {
        var u = Setup.Unsteady;
        _dtPhys = u.TimeStep;
        if (_wn == null) { _wn = (double[])W.Clone(); }
        else
        {
            _wnm1 ??= new double[W.Length];
            Array.Copy(_wn, _wnm1, W.Length);
            Array.Copy(W, _wn, W.Length);
        }
        bool bdf2 = u.Order == TimeOrder.SecondOrder && TimeStepIndex > 0;
        if (!bdf2) { _c0 = 1; _c1 = -1; _c2 = 0; }
        else { _c0 = 1.5; _c1 = -2; _c2 = 0.5; }
        _prevResSum = double.NaN;
        double first = double.NaN;
        int it = 0;
        for (; it < Math.Max(1, u.InnerIterations); it++)
        {
            if (ct.IsCancellationRequested) break;
            var r = Iterate();
            if (!r.All(double.IsFinite) || W.Any(x => !double.IsFinite(x)))
                throw new InvalidOperationException("Решение разошлось. Уменьшите шаг по времени или CFL.");
            double sum = 0; foreach (var x in r) sum += x;
            if (double.IsNaN(first)) first = sum;
            else if (sum <= u.InnerTolerance * first) { it++; break; }
        }
        TimeStepIndex++;
        PhysicalTime += _dtPhys;
        TimeHistory.Add((PhysicalTime, Forces(), it));
        return it;
    }

    /// <summary>Нестационарный расчёт на steps шагов по времени. callback(шаг, время) → false — остановка.</summary>
    public bool RunUnsteady(int steps, Func<int, double, bool>? callback = null, CancellationToken ct = default)
    {
        for (int n = 0; n < steps; n++)
        {
            if (ct.IsCancellationRequested) return false;
            AdvanceTime(ct);
            if (callback != null && !callback(TimeStepIndex, PhysicalTime)) return false;
        }
        return true;
    }

    /// <summary>Сбросить нестационарное состояние (следующий шаг начнётся с BDF1 от текущего поля).</summary>
    public void ResetTime()
    {
        _wn = null; _wnm1 = null; PhysicalTime = 0; TimeStepIndex = 0; TimeHistory.Clear();
    }

    private bool _perturbing;
    private double[]? _saveW, _saveQ, _saveMu, _saveMuT, _saveRes, _saveLam, _saveSrc, _saveGrad;

    /// <summary>
    /// Невязка в точке W + ε·v при замороженном ограничителе (для безматричного умножения на якобиан).
    /// Состояние решателя (W, Q, μ, невязка) после вызова восстанавливается.
    /// </summary>
    public void PerturbedResidual(double[] v, double eps, bool second, double[] result)
    {
        int n = W.Length;
        _saveW ??= new double[n]; _saveQ ??= new double[n]; _saveRes ??= new double[n];
        _saveMu ??= new double[_nc]; _saveMuT ??= new double[_nc];
        _saveLam ??= new double[_nf]; _saveSrc ??= new double[SourceJacobian.Length];
        _saveGrad ??= new double[Gradients.Length];
        Par.Copy(Threads, (W, _saveW), (Q, _saveQ), (Residual, _saveRes), (Mu, _saveMu), (MuT, _saveMuT),
            (FaceSpectralRadius, _saveLam), (SourceJacobian, _saveSrc), (Gradients, _saveGrad));
        Par.For(n, Threads, (i0, i1) => { for (int i = i0; i < i1; i++) W[i] += eps * v[i]; }, 8192);
        _perturbing = true;
        Parallel.For(0, _nc, Par.Options(Threads), c =>
        {
            Span<double> q = stackalloc double[NVar];
            ConsToPrim(W.AsSpan(c * NVar, NVar), q);
            q.CopyTo(Q.AsSpan(c * NVar, NVar));
        });
        UpdateViscosity();
        ComputeResidual(second, freezeLimiter: true);
        _perturbing = false;
        Array.Copy(Residual, result, n);
        Par.Copy(Threads, (_saveW, W), (_saveQ, Q), (_saveRes, Residual), (_saveMu, Mu), (_saveMuT, MuT),
            (_saveLam, FaceSpectralRadius), (_saveSrc, SourceJacobian), (_saveGrad, Gradients));
    }

    /// <summary>Поток через непроницаемую грань: только давление.</summary>
    private void ImpermeableFlux(ReadOnlySpan<double> q, double nx, double ny, Span<double> F)
    {
        F.Clear();
        double p = Flow.MomentumPressure(q);
        F[1] = p * nx; F[2] = p * ny;
    }

    private double ViscousLambda(int f, int cL, int cR)
    {
        var d = (cR >= 0 ? Mesh.CellCenter[cR] : Mesh.FaceCenter[f]) - Mesh.CellCenter[cL];
        double dist = Math.Abs(Vec2.Dot(d, Mesh.FaceNormal[f])) / Mesh.FaceLength[f];
        dist = Math.Max(dist, 1e-12);
        double mu = Mu[cL] + MuT[cL], rho = Flow.Density(Q.AsSpan(cL * NVar, NVar));
        if (cR >= 0) { mu = 0.5 * (mu + Mu[cR] + MuT[cR]); rho = 0.5 * (rho + Flow.Density(Q.AsSpan(cR * NVar, NVar))); }
        return Flow.ViscousLambdaFactor * mu / (rho * dist);
    }

    /// <summary>Вязкий поток: градиенты на грани (среднее + поправка вдоль линии центров), затем модели.</summary>
    private void ViscousFlux(int f, int cL, int cR, double nx, double ny, IBoundaryHandler? bh, Span<double> Fv)
    {
        int nv = NVar;
        var xL = Mesh.CellCenter[cL];
        var xR = cR >= 0 ? Mesh.CellCenter[cR] : Mesh.FaceCenter[f];
        var dv = xR - xL; double dl = dv.Length; var e = dv / dl;
        Span<double> gx = stackalloc double[nv], gy = stackalloc double[nv], qf = stackalloc double[nv];
        int bOff = (f - Mesh.InternalFaceCount) * nv;
        for (int k = 0; k < nv; k++)
        {
            double val = cR >= 0 ? Q[cR * nv + k] : _qb[bOff + k];
            double ax = Gradients[(cL * nv + k) * 2], ay = Gradients[(cL * nv + k) * 2 + 1];
            if (cR >= 0) { ax = 0.5 * (ax + Gradients[(cR * nv + k) * 2]); ay = 0.5 * (ay + Gradients[(cR * nv + k) * 2 + 1]); }
            double dphi = (val - Q[cL * nv + k]) / dl;
            double corr = dphi - (ax * e.X + ay * e.Y);
            gx[k] = ax + corr * e.X; gy[k] = ay + corr * e.Y;
            qf[k] = 0.5 * (Q[cL * nv + k] + val);
        }
        double mu = cR >= 0 ? 0.5 * (Mu[cL] + Mu[cR]) : Mu[cL];
        double mut = cR >= 0 ? 0.5 * (MuT[cL] + MuT[cR]) : 0;
        Flow.ViscousFlux(new ViscousFace(qf, gx, gy, nx, ny, mu, mut, bh is { Adiabatic: true } && bh.IsWall), Fv);
        if (Turbulence != null)
            Turbulence.DiffusionFlux(Flow, cL, cR, Flow.Density(qf), mu, mut, qf[_nFlow..], gx[_nFlow..], gy[_nFlow..], nx, ny, Fv[_nFlow..]);
    }

    // ================= поток первого порядка (для якобиана) =================

    /// <summary>Поток первого порядка через грань по консервативным переменным (невязкий + двухточечный вязкий, с учётом ГУ).</summary>
    public void FaceFluxFirstOrder(int f, ReadOnlySpan<double> wL, ReadOnlySpan<double> wR, Span<double> F,
        Span<double> qL, Span<double> qR)
    {
        var nrm = Mesh.FaceNormal[f]; double len = Mesh.FaceLength[f];
        double nx = nrm.X / len, ny = nrm.Y / len;
        ConsToPrim(wL, qL);
        int cR = Mesh.Neighbour[f];
        IBoundaryHandler? bh = null;
        if (cR >= 0) { ConsToPrim(wR, qR); NumericalFlux(qL, qR, nx, ny, F); }
        else
        {
            bh = _zone[Mesh.FaceZoneId[f]];
            if (bh.Impermeable) ImpermeableFlux(qL, nx, ny, F);
            else { BoundaryState(f, qL, qR); NumericalFlux(qL, qR, nx, ny, F); }
        }
        if (!_viscous) return;
        if (bh != null)
        {
            if (!bh.HasViscousFlux) return;
            BoundaryState(f, qL, qR); // состояние на грани для вязкого потока
        }
        Span<double> fv = stackalloc double[NVar];
        CompactViscousFlux(f, qL, qR, bh, fv);
        for (int k = 0; k < NVar; k++) F[k] -= fv[k];
    }

    private void CompactViscousFlux(int f, ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, IBoundaryHandler? bh, Span<double> Fv)
    {
        int cL = Mesh.Owner[f], cR = Mesh.Neighbour[f];
        var nrm = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
        var dv = (cR >= 0 ? Mesh.CellCenter[cR] : Mesh.FaceCenter[f]) - Mesh.CellCenter[cL];
        double dn = Math.Max(Math.Abs(Vec2.Dot(dv, nrm)), 1e-14);
        double mu = cR >= 0 ? 0.5 * (Mu[cL] + Mu[cR]) : Mu[cL];
        double mut = cR >= 0 ? 0.5 * (MuT[cL] + MuT[cR]) : 0;
        Flow.CompactViscousFlux(qL, qR, nrm.X, nrm.Y, dn, mu, mut, bh is { Adiabatic: true } && bh.IsWall, Fv);
        if (Turbulence != null)
        {
            double rf = 0.5 * (Flow.Density(qL) + Flow.Density(qR));
            Turbulence.CompactDiffusionFlux(Flow, cL, cR, rf, mu, mut, qL[_nFlow..], qR[_nFlow..], dn, Fv[_nFlow..]);
        }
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
        for (int c = 0; c < _nc; c++) TimeStep[c] = Cfl * Mesh.CellArea[c] / Math.Max(sum[c], 1e-300);
        if (_wn != null)
            for (int c = 0; c < _nc; c++) TimeStep[c] = 1 / (1 / TimeStep[c] + _c0 / _dtPhys);
    }

    /// <summary>Одна итерация. Возвращает нормированные невязки.</summary>
    public double[] Iterate()
    {
        int nv = NVar;
        bool second = Setup.Methods.Order == SpatialOrder.Second && Iteration >= Setup.Controls.FirstOrderIterations;
        var swr = System.Diagnostics.Stopwatch.StartNew();
        UpdateWallViscosity();
        ComputeResidual(second);
        Timing[3] += swr.Elapsed.TotalMilliseconds;
        ComputeTimeSteps();

        // Нормы невязок (масштабирование по максимуму первых 5 итераций)
        var rms = new double[nv];
        for (int c = 0; c < _nc; c++) for (int k = 0; k < nv; k++) rms[k] += Residual[c * nv + k] * Residual[c * nv + k];
        for (int k = 0; k < nv; k++) rms[k] = Math.Sqrt(rms[k] / _nc);
        if (_normCount < 5) { for (int k = 0; k < nv; k++) _resNorm[k] = Math.Max(_resNorm[k], rms[k]); _normCount++; }
        var scaled = new double[nv];
        for (int k = 0; k < nv; k++) scaled[k] = _resNorm[k] > 0 ? rms[k] / _resNorm[k] : 0;

        Integrator.Step(this, second);
        UpdateViscosity();
        Iteration++;
        AdaptCfl(scaled);
        ResidualHistory.Add(scaled);
        ForceHistory.Add(Forces());
        return scaled;
    }

    private double _prevResSum = double.NaN;

    /// <summary>
    /// Адаптивный CFL: рост с множителем CflRamp, пока невязка не растёт; при росте суммарной невязки
    /// более чем в 1.5 раза за итерацию CFL уменьшается вдвое (не ниже начального/10).
    /// </summary>
    private void AdaptCfl(double[] scaled)
    {
        double sum = 0;
        foreach (var x in scaled) sum += x;
        var ctl = Setup.Controls;
        if (!double.IsNaN(_prevResSum) && sum > 1.5 * _prevResSum)
            Cfl = Math.Max(ctl.Cfl * 0.1, Cfl * 0.5);
        else
            Cfl = Math.Min(ctl.CflMax, Cfl * ctl.CflRamp);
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
    /// </summary>
    public bool ForcesConverged()
    {
        double tol = Setup.ForceTolerance;
        int w = Math.Max(10, Setup.ForceWindow);
        if (tol <= 0 || ForceHistory.Count < w || Iteration < Setup.Controls.FirstOrderIterations + w) return false;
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

    // ================= силы =================

    public ForceCoefficients Forces()
    {
        var zones = Setup.ForceZones.Count > 0
            ? Setup.ForceZones.ToHashSet()
            : Mesh.Zones.Where(z => _zone[z.Id].IsWall).Select(z => z.Name).ToHashSet();
        var rf = Setup.Reference;
        double px = 0, py = 0, vx = 0, vy = 0, mz = 0;
        int nv = NVar;
        for (int f = Mesh.InternalFaceCount; f < _nf; f++)
        {
            if (!zones.Contains(Mesh.Zones[Mesh.FaceZoneId[f]].Name)) continue;
            int c = Mesh.Owner[f];
            var n = Mesh.FaceNormal[f]; // наружу из жидкости — в тело
            double p = Pressure(c);
            double dp = p - rf.Pressure;
            double fx = dp * n.X, fy = dp * n.Y;
            double tx = 0, ty = 0;
            if (_viscous && !_zone[Mesh.FaceZoneId[f]].Condition.SlipWall)
            {
                // τ_w ≈ μ (u_wall − u_c)/d по касательной; сила трения на тело направлена по потоку
                double len = Mesh.FaceLength[f];
                var nn = n / len;
                double d = Math.Abs(Vec2.Dot(Mesh.CellCenter[c] - Mesh.FaceCenter[f], nn));
                var uw = _zone[Mesh.FaceZoneId[f]].Condition.WallVelocity;
                double u = Q[c * nv + 1] - uw.X, v = Q[c * nv + 2] - uw.Y;
                double vn = u * nn.X + v * nn.Y;
                double ut = u - vn * nn.X, vt = v - vn * nn.Y;
                double mu = Mu[c];
                tx = mu * ut / d * len; ty = mu * vt / d * len;
            }
            px += fx; py += fy; vx += tx; vy += ty;
            var r = Mesh.FaceCenter[f] - rf.MomentCenter;
            mz += r.X * (fy + ty) - r.Y * (fx + tx);
        }
        double q = rf.DynamicPressure * rf.Area;
        double a = rf.FlowAngleDeg * Math.PI / 180;
        double ca = Math.Cos(a), sa = Math.Sin(a);
        double Fx = px + vx, Fy = py + vy;
        double drag = Fx * ca + Fy * sa, lift = -Fx * sa + Fy * ca;
        double dragP = px * ca + py * sa, dragV = vx * ca + vy * sa;
        return new ForceCoefficients(lift / q, drag / q, -mz / (q * rf.Length), dragP / q, dragV / q, Fx, Fy);
    }

    // ================= поля для постобработки =================

    private ReadOnlySpan<double> Cell(int c) => Q.AsSpan(c * NVar, NVar);
    public double Pressure(int c) => Flow.Pressure(Cell(c));
    public double Density(int c) => Flow.Density(Cell(c));
    public Vec2 Velocity(int c) => new(Q[c * NVar + 1], Q[c * NVar + 2]);
    public double TemperatureAt(int c) => Flow.Temperature(Cell(c));
    public double Mach(int c) => Flow.Mach(Cell(c));
    public double Vorticity(int c) => Gradients[(c * NVar + 2) * 2] - Gradients[(c * NVar + 1) * 2 + 1];
    /// <summary>Первая переменная турбулентности (ν̃ для модели SA), 0 — без турбулентности.</summary>
    public double NuTilde(int c) => _nTurb > 0 ? Q[c * NVar + _nFlow] : 0;
    public bool IsCompressible => Flow.IsCompressible;

    /// <summary>Допустимое состояние ячейки: конечные значения, ρ &gt; 0, p &gt; 0 (сжимаемый), турбулентные переменные ≥ 0.</summary>
    public bool IsAdmissible(ReadOnlySpan<double> w)
    {
        Span<double> q = stackalloc double[NVar];
        foreach (var v in w) if (!double.IsFinite(v)) return false;
        ConsToPrim(w, q);
        foreach (var v in q) if (!double.IsFinite(v)) return false;
        if (Flow.Density(q) <= 0) return false;
        if (Flow.IsCompressible && Flow.Pressure(q) <= 0) return false;
        for (int k = _nFlow; k < NVar; k++) if (q[k] < 0) return false;
        return true;
    }
    public bool HasTurbulence => _nTurb > 0;

    /// <summary>Переменная модели турбулентности по имени уравнения (0, если её нет).</summary>
    public double TurbulenceVariable(int c, string name)
    {
        if (Turbulence == null) return 0;
        int e = Array.IndexOf(Turbulence.EquationNames, name);
        return e < 0 ? 0 : Q[c * NVar + _nFlow + e];
    }

    /// <summary>Касательное напряжение на стенке и y+ для граничной грани.</summary>
    public (double TauW, double YPlus) WallShear(int f)
    {
        int c = Mesh.Owner[f]; var nn = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
        double d = Math.Abs(Vec2.Dot(Mesh.CellCenter[c] - Mesh.FaceCenter[f], nn));
        var V = Velocity(c) - _zone[Mesh.FaceZoneId[f]].Condition.WallVelocity; double vn = Vec2.Dot(V, nn);
        double ut = (V - nn * vn).Length;
        double tau = Mu[c] * ut / Math.Max(d, 1e-300);
        double rho = Density(c);
        double utau = Math.Sqrt(tau / rho);
        double nu = Math.Max(Mu[c], 1e-300) / rho;
        return (tau, utau * d / nu);
    }

    /// <summary>Сохранение/восстановление полей (данные решения).</summary>
    public double[] ExportState() => (double[])W.Clone();

    public void ImportState(double[] w)
    {
        if (w.Length != W.Length) throw new ArgumentException("Размер данных не совпадает с сеткой");
        Array.Copy(w, W, w.Length);
        Span<double> q = stackalloc double[NVar];
        for (int c = 0; c < _nc; c++) { ConsToPrim(W.AsSpan(c * NVar, NVar), q); for (int k = 0; k < NVar; k++) Q[c * NVar + k] = q[k]; }
        UpdateViscosity();
    }
}
