using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

/// <summary>Аэродинамические коэффициенты на итерации.</summary>
public sealed record ForceCoefficients(double Cl, double Cd, double Cm, double CdPressure, double CdViscous, double Fx, double Fy);

/// <summary>
/// Конечно-объёмный решатель с центрированными в ячейках переменными на произвольных многоугольных сетках.
/// Сжимаемый режим: консервативные (ρ, ρu, ρv, ρE[, ρν̃]); несжимаемый — искусственная сжимаемость (P = p/ρ, u, v[, ν̃]).
/// Невязкий поток — Роу или Русанов, второй порядок — МНК-градиенты + ограничитель,
/// интегрирование по псевдовремени — неявный матрично-свободный LU-SGS с локальным шагом.
/// </summary>
public sealed class FvSolver
{
    // Константы модели Спаларта–Аллмараса
    private const double Cb1 = 0.1355, Cb2 = 0.622, SigmaSa = 2.0 / 3.0, Kappa = 0.41, Cw2 = 0.3, Cw3 = 2.0, Cv1 = 7.1;
    private static readonly double Cw1 = Cb1 / (Kappa * Kappa) + (1 + Cb2) / SigmaSa;

    public Mesh2D Mesh { get; }
    public FlowSetup Setup { get; }

    private readonly bool _comp, _sa;
    /// <summary>Число уравнений (и примитивных переменных).</summary>
    public int NVar { get; }
    private readonly int _nc, _nf;
    private readonly double _gamma, _R;
    private readonly double _rhoInc;

    /// <summary>Консервативные переменные [cell * NVar + k].</summary>
    public double[] W { get; }
    /// <summary>Примитивные: сжимаемый (ρ, u, v, p[, ν̃]); несжимаемый (P=p/ρ, u, v[, ν̃]).</summary>
    public double[] Q { get; }
    public double[] Mu { get; }
    public double[] MuT { get; }
    public double[] WallDistance { get; }
    private readonly double[] _grad;  // [(cell*NVar + k)*2 + d]
    private readonly double[] _lim;
    private readonly double[] _res;
    private readonly double[] _dt;
    private readonly double[] _lamFace; // λ' на гранях для LU-SGS
    private readonly double[] _qb;      // примитивы на граничных гранях [(f - nInt) * NVar + k]
    private readonly double[] _srcJac;  // диагональ якобиана источника (на ед. площади)

    // МНК-матрицы
    private readonly double[] _lsA, _lsB, _lsC; // обратная 2x2: [a b; b c]

    private readonly BoundaryCondition?[] _zoneBc;
    private readonly BoundaryCondition _free;
    private readonly double[] _qFree;
    private readonly double _beta; // искусственная сжимаемость
    private readonly double[] _qScale; // масштабы переменных для ограничителя
    private readonly double[] _wScale;

    public int Iteration { get; private set; }
    public double Cfl { get; private set; }
    public List<double[]> ResidualHistory { get; } = new();
    public List<ForceCoefficients> ForceHistory { get; } = new();
    private readonly double[] _resNorm;
    private int _normCount;
    public string[] EquationNames { get; }

    public FvSolver(Mesh2D mesh, FlowSetup setup)
    {
        Mesh = mesh; Setup = setup;
        _comp = setup.Solver == SolverKind.DensityBased;
        _sa = setup.Viscous == ViscousModel.SpalartAllmaras;
        NVar = (_comp ? 4 : 3) + (_sa ? 1 : 0);
        _nc = mesh.CellCount; _nf = mesh.FaceCount;
        _gamma = setup.Material.Gamma; _R = setup.Material.R;
        _rhoInc = setup.Material.Density;
        W = new double[_nc * NVar]; Q = new double[_nc * NVar];
        Mu = new double[_nc]; MuT = new double[_nc];
        _grad = new double[_nc * NVar * 2]; _lim = new double[_nc * NVar];
        _res = new double[_nc * NVar]; _dt = new double[_nc];
        _lamFace = new double[_nf];
        _qb = new double[(_nf - mesh.InternalFaceCount) * NVar];
        _srcJac = new double[_nc];
        _resNorm = new double[NVar];
        EquationNames = _comp
            ? (_sa ? new[] { "continuity", "x-velocity", "y-velocity", "energy", "nut" } : new[] { "continuity", "x-velocity", "y-velocity", "energy" })
            : (_sa ? new[] { "continuity", "x-velocity", "y-velocity", "nut" } : new[] { "continuity", "x-velocity", "y-velocity" });

        _zoneBc = new BoundaryCondition?[mesh.Zones.Count];
        foreach (var z in mesh.Zones) _zoneBc[z.Id] = setup.Bc(z.Name);
        for (int z = 0; z < _zoneBc.Length; z++)
            if (_zoneBc[z] == null) throw new InvalidOperationException($"Не задано граничное условие для зоны «{mesh.Zones[z].Name}»");

        _free = setup.Boundaries.FirstOrDefault(b => b.Type == BcType.PressureFarfield)
             ?? setup.Boundaries.FirstOrDefault(b => b.Type == BcType.VelocityInlet)
             ?? setup.Boundaries.First();
        _qFree = FreestreamPrim(_free);
        double uref = Math.Max(Math.Abs(_comp ? 0 : _free.Velocity), 1e-3);
        _beta = setup.Controls.ArtificialCompressibility * uref * uref;

        _qScale = new double[NVar];
        double vref = Math.Max(Math.Sqrt(_qFree[1] * _qFree[1] + _qFree[2] * _qFree[2]), 1e-3);
        if (_comp)
        {
            double cref = Math.Sqrt(_gamma * _qFree[3] / _qFree[0]);
            vref = Math.Max(vref, 0.1 * cref);
            _qScale[0] = _qFree[0]; _qScale[1] = _qScale[2] = vref; _qScale[3] = _qFree[3] * 0.1 + _qFree[0] * vref * vref;
        }
        else { _qScale[0] = vref * vref; _qScale[1] = _qScale[2] = vref; }
        if (_sa) _qScale[NVar - 1] = Math.Max(_qFree[NVar - 1], 1e-10) * 10;
        // масштабы консервативных переменных (шаг конечных разностей в якобиане)
        _wScale = new double[NVar];
        if (_comp)
        {
            _wScale[0] = _qFree[0]; _wScale[1] = _wScale[2] = _qFree[0] * _qScale[1];
            _wScale[3] = _qFree[3] / (_gamma - 1) + 0.5 * _qFree[0] * _qScale[1] * _qScale[1];
            if (_sa) _wScale[4] = _qFree[0] * _qScale[4];
        }
        else for (int k = 0; k < NVar; k++) _wScale[k] = _qScale[k];
        _lsA = new double[_nc]; _lsB = new double[_nc]; _lsC = new double[_nc];
        BuildLeastSquares();
        WallDistance = ComputeWallDistance();
        Cfl = setup.Controls.Cfl;
        Initialize();
    }

    // ================= состояние =================

    private double[] FreestreamPrim(BoundaryCondition bc)
    {
        var q = new double[NVar];
        var dir = bc.Direction;
        if (_comp)
        {
            double rho = bc.Pressure / (_R * bc.Temperature);
            double c = Math.Sqrt(_gamma * _R * bc.Temperature);
            double V = bc.Type == BcType.VelocityInlet ? bc.Velocity : bc.Type == BcType.PressureFarfield ? bc.Mach * c : 0;
            q[0] = rho; q[1] = V * dir.X; q[2] = V * dir.Y; q[3] = bc.Pressure;
            if (_sa) q[4] = SaInlet(bc, Setup.Material.Mu(bc.Temperature) / rho);
        }
        else
        {
            double V = bc.Type is BcType.VelocityInlet or BcType.PressureFarfield ? bc.Velocity : 0;
            q[0] = bc.Type == BcType.PressureOutlet ? bc.Pressure / _rhoInc : (bc.Type == BcType.PressureFarfield ? bc.Pressure / _rhoInc : 0);
            q[1] = V * dir.X; q[2] = V * dir.Y;
            if (_sa) q[3] = SaInlet(bc, Setup.Material.Viscosity / _rhoInc);
        }
        return q;
    }

    /// <summary>ν̃ по отношению μt/μ: решаем ν̃·fv1(ν̃/ν) = ratio·ν.</summary>
    private static double SaInlet(BoundaryCondition bc, double nu)
    {
        double target = bc.TurbViscosityRatio, chi = Math.Max(target, 1e-3);
        for (int it = 0; it < 50; it++)
        {
            double c3 = chi * chi * chi, fv1 = c3 / (c3 + Cv1 * Cv1 * Cv1);
            double f = chi * fv1 - target;
            double df = fv1 + chi * (3 * chi * chi * Cv1 * Cv1 * Cv1) / Math.Pow(c3 + Cv1 * Cv1 * Cv1, 2);
            chi = Math.Max(1e-6, chi - f / df);
        }
        return chi * nu;
    }

    private void PrimToCons(ReadOnlySpan<double> q, Span<double> w)
    {
        if (_comp)
        {
            double r = q[0], u = q[1], v = q[2], p = q[3];
            w[0] = r; w[1] = r * u; w[2] = r * v; w[3] = p / (_gamma - 1) + 0.5 * r * (u * u + v * v);
            if (_sa) w[4] = r * q[4];
        }
        else for (int k = 0; k < NVar; k++) w[k] = q[k];
    }

    private void ConsToPrim(ReadOnlySpan<double> w, Span<double> q)
    {
        if (_comp)
        {
            double r = w[0], u = w[1] / r, v = w[2] / r;
            q[0] = r; q[1] = u; q[2] = v; q[3] = (_gamma - 1) * (w[3] - 0.5 * r * (u * u + v * v));
            if (_sa) q[4] = w[4] / r;
        }
        else for (int k = 0; k < NVar; k++) q[k] = w[k];
    }

    public void Initialize()
    {
        Span<double> w = stackalloc double[NVar];
        PrimToCons(_qFree, w);
        for (int c = 0; c < _nc; c++)
            for (int k = 0; k < NVar; k++) { W[c * NVar + k] = w[k]; Q[c * NVar + k] = _qFree[k]; }
        Iteration = 0; ResidualHistory.Clear(); ForceHistory.Clear();
        Array.Clear(_resNorm); _normCount = 0; Cfl = Setup.Controls.Cfl;
        UpdateViscosity();
    }

    /// <summary>Инициализация потенциальным/заданным полем скорости (например, из панельного метода).</summary>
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

    private double Temperature(int c) => _comp ? Q[c * NVar + 3] / (Q[c * NVar] * _R) : 288.15;

    private void UpdateViscosity()
    {
        for (int c = 0; c < _nc; c++)
        {
            double mu = _comp ? Setup.Material.Mu(Temperature(c)) : Setup.Material.Viscosity;
            Mu[c] = Setup.Viscous == ViscousModel.Inviscid ? 0 : mu;
            if (_sa)
            {
                double rho = _comp ? Q[c * NVar] : _rhoInc;
                double nut = Math.Max(Q[c * NVar + NVar - 1], 0);
                double chi = nut * rho / mu, c3 = chi * chi * chi;
                MuT[c] = rho * nut * c3 / (c3 + Cv1 * Cv1 * Cv1);
            }
        }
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

    private double[] ComputeWallDistance()
    {
        var d = new double[_nc];
        var segs = new List<(Vec2, Vec2)>();
        for (int f = Mesh.InternalFaceCount; f < _nf; f++)
        {
            var bc = _zoneBc[Mesh.FaceZoneId[f]]!;
            if (bc.Type == BcType.Wall && !bc.SlipWall) segs.Add((Mesh.Nodes[Mesh.FaceN0[f]], Mesh.Nodes[Mesh.FaceN1[f]]));
        }
        Parallel.For(0, _nc, c =>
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

    /// <summary>Примитивное состояние на граничной грани по значениям в прилегающей ячейке.</summary>
    private void BoundaryState(int f, ReadOnlySpan<double> qi, Span<double> qb)
    {
        var bc = _zoneBc[Mesh.FaceZoneId[f]]!;
        var n = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
        for (int k = 0; k < NVar; k++) qb[k] = qi[k];
        switch (bc.Type)
        {
            case BcType.Wall when !bc.SlipWall && Setup.Viscous != ViscousModel.Inviscid:
                qb[1] = 0; qb[2] = 0;
                if (_comp && !double.IsNaN(bc.WallTemperature)) qb[0] = qi[3] / (_R * bc.WallTemperature);
                if (_sa) qb[NVar - 1] = 0;
                break;
            case BcType.Wall:
            case BcType.Symmetry:
            {
                double vn = qi[1] * n.X + qi[2] * n.Y;
                qb[1] = qi[1] - vn * n.X; qb[2] = qi[2] - vn * n.Y;
                break;
            }
            case BcType.VelocityInlet:
            {
                var qf = FreestreamPrim(bc);
                qb[1] = qf[1]; qb[2] = qf[2];
                if (_comp) qb[0] = qi[3] / (_R * bc.Temperature); // p изнутри, T задана
                if (_sa) qb[NVar - 1] = qf[NVar - 1];
                break;
            }
            case BcType.PressureOutlet:
            {
                if (_comp)
                {
                    double c = Math.Sqrt(_gamma * qi[3] / qi[0]);
                    double vn = qi[1] * n.X + qi[2] * n.Y;
                    if (vn < c) { qb[3] = bc.Pressure; qb[0] = qi[0] * Math.Pow(bc.Pressure / qi[3], 1 / _gamma); }
                }
                else qb[0] = bc.Pressure / _rhoInc;
                if (_sa && (qi[1] * n.X + qi[2] * n.Y) < 0) qb[NVar - 1] = FreestreamPrim(bc)[NVar - 1];
                break;
            }
            case BcType.PressureFarfield:
                if (_comp) FarfieldRiemann(bc, n, qi, qb);
                else
                {
                    var qf = FreestreamPrim(bc);
                    double vnf = qf[1] * n.X + qf[2] * n.Y;
                    if (vnf < 0) { qb[1] = qf[1]; qb[2] = qf[2]; if (_sa) qb[NVar - 1] = qf[NVar - 1]; }
                    else qb[0] = qf[0];
                }
                break;
        }
    }

    private void FarfieldRiemann(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        var qf = FreestreamPrim(bc);
        double g = _gamma;
        double ci = Math.Sqrt(g * qi[3] / qi[0]), cf = Math.Sqrt(g * qf[3] / qf[0]);
        double vni = qi[1] * n.X + qi[2] * n.Y, vnf = qf[1] * n.X + qf[2] * n.Y;
        double machN = vnf / cf;
        if (machN <= -1) { for (int k = 0; k < NVar; k++) qb[k] = qf[k]; return; }  // сверхзвуковой вход
        if (machN >= 1) { for (int k = 0; k < NVar; k++) qb[k] = qi[k]; return; }   // сверхзвуковой выход
        double rp = vni + 2 * ci / (g - 1), rm = vnf - 2 * cf / (g - 1);
        double vn = 0.5 * (rp + rm), c = 0.25 * (g - 1) * (rp - rm);
        ReadOnlySpan<double> src = vn > 0 ? qi : qf;
        double s = src[3] / Math.Pow(src[0], g);
        double rho = Math.Pow(c * c / (g * s), 1 / (g - 1));
        double ut = src[1] - (src[1] * n.X + src[2] * n.Y) * n.X, vt = src[2] - (src[1] * n.X + src[2] * n.Y) * n.Y;
        qb[0] = rho; qb[1] = ut + vn * n.X; qb[2] = vt + vn * n.Y; qb[3] = rho * c * c / g;
        if (_sa) qb[4] = src[4];
    }

    // ================= потоки =================

    private void PhysicalFlux(ReadOnlySpan<double> q, double nx, double ny, Span<double> F)
    {
        if (_comp)
        {
            double r = q[0], u = q[1], v = q[2], p = q[3];
            double vn = u * nx + v * ny;
            double E = p / (_gamma - 1) + 0.5 * r * (u * u + v * v);
            F[0] = r * vn; F[1] = r * u * vn + p * nx; F[2] = r * v * vn + p * ny; F[3] = (E + p) * vn;
            if (_sa) F[4] = r * vn * q[4];
        }
        else
        {
            double P = q[0], u = q[1], v = q[2], vn = u * nx + v * ny;
            F[0] = _beta * vn; F[1] = u * vn + P * nx; F[2] = v * vn + P * ny;
            if (_sa) F[3] = vn * q[3];
        }
    }

    private double SpectralRadius(ReadOnlySpan<double> q, double nx, double ny)
    {
        double vn = q[1] * nx + q[2] * ny;
        if (_comp) return Math.Abs(vn) + Math.Sqrt(_gamma * Math.Max(q[3], 1e-30) / Math.Max(q[0], 1e-30));
        return Math.Abs(vn) + Math.Sqrt(vn * vn + _beta);
    }

    private void NumericalFlux(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> F)
    {
        if (_comp && Setup.Methods.Flux == FluxScheme.Roe) RoeFlux(qL, qR, nx, ny, F);
        else if (!_comp && Setup.Methods.Flux == FluxScheme.Roe) AcRoeFlux(qL, qR, nx, ny, F);
        else Rusanov(qL, qR, nx, ny, F);
        if (_sa)
        {
            // Скаляр ν̃ переносится противопоточно по массовому (объёмному) потоку
            int k = NVar - 1;
            double m = _comp ? F[0] : F[0] / _beta;
            F[k] = m * (m >= 0 ? qL[k] : qR[k]);
        }
    }

    private void Rusanov(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> F)
    {
        Span<double> fl = stackalloc double[NVar], fr = stackalloc double[NVar], wl = stackalloc double[NVar], wr = stackalloc double[NVar];
        PhysicalFlux(qL, nx, ny, fl); PhysicalFlux(qR, nx, ny, fr);
        PrimToCons(qL, wl); PrimToCons(qR, wr);
        double lam = Math.Max(SpectralRadius(qL, nx, ny), SpectralRadius(qR, nx, ny));
        for (int k = 0; k < NVar; k++) F[k] = 0.5 * (fl[k] + fr[k]) - 0.5 * lam * (wr[k] - wl[k]);
    }

    private void RoeFlux(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> F)
    {
        double g = _gamma;
        double rL = qL[0], uL = qL[1], vL = qL[2], pL = qL[3];
        double rR = qR[0], uR = qR[1], vR = qR[2], pR = qR[3];
        double HL = g / (g - 1) * pL / rL + 0.5 * (uL * uL + vL * vL);
        double HR = g / (g - 1) * pR / rR + 0.5 * (uR * uR + vR * vR);
        double sL = Math.Sqrt(rL), sR = Math.Sqrt(rR), sw = 1 / (sL + sR);
        double r = sL * sR, u = (sL * uL + sR * uR) * sw, v = (sL * vL + sR * vR) * sw, H = (sL * HL + sR * HR) * sw;
        double q2 = u * u + v * v;
        double c = Math.Sqrt(Math.Max((g - 1) * (H - 0.5 * q2), 1e-12));
        double vn = u * nx + v * ny, vt = -u * ny + v * nx;
        double vnL = uL * nx + vL * ny, vnR = uR * nx + vR * ny;
        double dp = pR - pL, dr = rR - rL, dvn = vnR - vnL, dvt = (-uR * ny + vR * nx) - (-uL * ny + vL * nx);
        double l1 = Math.Abs(vn - c), l2 = Math.Abs(vn), l3 = Math.Abs(vn + c);
        double delta = 0.1 * c; // энтропийная поправка Хартена
        if (l1 < delta) l1 = (l1 * l1 + delta * delta) / (2 * delta);
        if (l3 < delta) l3 = (l3 * l3 + delta * delta) / (2 * delta);
        double a1 = (dp - r * c * dvn) / (2 * c * c), a2 = dr - dp / (c * c), a3 = (dp + r * c * dvn) / (2 * c * c);
        double d0 = l1 * a1 + l2 * a2 + l3 * a3;
        double d1 = l1 * a1 * (u - c * nx) + l2 * (a2 * u - r * dvt * ny) + l3 * a3 * (u + c * nx);
        double d2 = l1 * a1 * (v - c * ny) + l2 * (a2 * v + r * dvt * nx) + l3 * a3 * (v + c * ny);
        double d3 = l1 * a1 * (H - c * vn) + l2 * (a2 * 0.5 * q2 + r * dvt * vt) + l3 * a3 * (H + c * vn);
        F[0] = 0.5 * (rL * vnL + rR * vnR - d0);
        F[1] = 0.5 * (rL * uL * vnL + pL * nx + rR * uR * vnR + pR * nx - d1);
        F[2] = 0.5 * (rL * vL * vnL + pL * ny + rR * vR * vnR + pR * ny - d2);
        F[3] = 0.5 * (rL * HL * vnL + rR * HR * vnR - d3);
    }

    /// <summary>Поток типа Роу для искусственной сжимаемости: |A| по формуле Сильвестра.</summary>
    private void AcRoeFlux(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> F)
    {
        double u = 0.5 * (qL[1] + qR[1]), v = 0.5 * (qL[2] + qR[2]);
        double vn = u * nx + v * ny, c = Math.Sqrt(vn * vn + _beta);
        Span<double> A = stackalloc double[9];
        A[0] = 0; A[1] = _beta * nx; A[2] = _beta * ny;
        A[3] = nx; A[4] = vn + u * nx; A[5] = u * ny;
        A[6] = ny; A[7] = v * nx; A[8] = vn + v * ny;
        Span<double> lam = stackalloc double[3]; lam[0] = vn; lam[1] = vn + c; lam[2] = vn - c;
        Span<double> dW = stackalloc double[3];
        for (int k = 0; k < 3; k++) dW[k] = qR[k] - qL[k];
        // |A| dW = Σ_k |λ_k| Π_{j≠k} (A - λ_j I) dW / (λ_k - λ_j)
        Span<double> acc = stackalloc double[3]; acc.Clear();
        Span<double> t = stackalloc double[3]; Span<double> t2 = stackalloc double[3];
        for (int k = 0; k < 3; k++)
        {
            dW.CopyTo(t);
            double den = 1;
            for (int j = 0; j < 3; j++)
            {
                if (j == k) continue;
                for (int r = 0; r < 3; r++) t2[r] = A[3 * r] * t[0] + A[3 * r + 1] * t[1] + A[3 * r + 2] * t[2] - lam[j] * t[r];
                t2.CopyTo(t);
                den *= lam[k] - lam[j];
            }
            double s = Math.Abs(lam[k]) / den;
            for (int r = 0; r < 3; r++) acc[r] += s * t[r];
        }
        Span<double> fl = stackalloc double[NVar], fr = stackalloc double[NVar];
        PhysicalFlux(qL, nx, ny, fl); PhysicalFlux(qR, nx, ny, fr);
        for (int k = 0; k < 3; k++) F[k] = 0.5 * (fl[k] + fr[k] - acc[k]);
    }

    // ================= градиенты и ограничитель =================

    private void ComputeBoundaryStates()
    {
        int nInt = Mesh.InternalFaceCount;
        Span<double> qi = stackalloc double[NVar]; Span<double> qb = stackalloc double[NVar];
        for (int f = nInt; f < _nf; f++)
        {
            int c = Mesh.Owner[f];
            for (int k = 0; k < NVar; k++) qi[k] = Q[c * NVar + k];
            BoundaryState(f, qi, qb);
            for (int k = 0; k < NVar; k++) _qb[(f - nInt) * NVar + k] = qb[k];
        }
    }

    private double NeighbourValue(int c, int f, int k)
    {
        int nb = Mesh.Owner[f] == c ? Mesh.Neighbour[f] : Mesh.Owner[f];
        return nb >= 0 ? Q[nb * NVar + k] : _qb[(f - Mesh.InternalFaceCount) * NVar + k];
    }

    private void ComputeGradients(bool limit)
    {
        int nv = NVar;
        Parallel.For(0, _nc, c =>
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
                _grad[(c * nv + k) * 2] = gx; _grad[(c * nv + k) * 2 + 1] = gy;
                if (!limit || Setup.Methods.Limiter == LimiterKind.None) { _lim[c * nv + k] = 1; continue; }
                double phi = 1;
                double q0 = Q[c * nv + k];
                double h = Math.Sqrt(Math.Abs(Mesh.CellArea[c]));
                double eps2 = Math.Pow(Setup.Methods.VenkatK * h, 3);
                // нормировка eps2 на характерный масштаб переменной (по набегающему потоку)
                eps2 *= _qScale[k] * _qScale[k];
                foreach (int f in Mesh.CellFaces[c])
                {
                    var df = Mesh.FaceCenter[f] - xc;
                    double d2 = gx * df.X + gy * df.Y;
                    if (Math.Abs(d2) < 1e-300) continue;
                    double dmax = (d2 > 0 ? qmax[k] : qmin[k]) - q0;
                    double p;
                    if (Setup.Methods.Limiter == LimiterKind.Barth) p = Math.Min(1, dmax / d2);
                    else
                    {
                        p = Math.Min(1, (dmax * dmax + eps2 + 2 * d2 * dmax) / (dmax * dmax + 2 * d2 * d2 + d2 * dmax + eps2));
                    }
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
        for (int k = 0; k < nv; k++)
        {
            q[k] = Q[c * nv + k];
            bool so = second && (!_sa || k != nv - 1 || Setup.Methods.TurbulenceOrder == SpatialOrder.Second);
            if (so)
            {
                int gi = (c * nv + k) * 2;
                q[k] += _lim[c * nv + k] * (_grad[gi] * d.X + _grad[gi + 1] * d.Y);
            }
        }
        // защита от отрицательных плотности/давления/ν̃
        if (_comp && (q[0] <= 0 || q[3] <= 0)) for (int k = 0; k < nv; k++) q[k] = Q[c * nv + k];
        if (_sa && q[nv - 1] < 0) q[nv - 1] = 0;
    }

    // ================= невязка =================

    private void ComputeResidual(bool second)
    {
        int nv = NVar, nInt = Mesh.InternalFaceCount;
        Array.Clear(_res);
        ComputeBoundaryStates();
        ComputeGradients(second);
        bool viscous = Setup.Viscous != ViscousModel.Inviscid;
        Span<double> qL = stackalloc double[nv]; Span<double> qR = stackalloc double[nv]; Span<double> F = stackalloc double[nv];
        Span<double> Fv = stackalloc double[nv];
        for (int f = 0; f < _nf; f++)
        {
            int cL = Mesh.Owner[f], cR = Mesh.Neighbour[f];
            var nrm = Mesh.FaceNormal[f]; double len = Mesh.FaceLength[f];
            double nx = nrm.X / len, ny = nrm.Y / len;
            Reconstruct(cL, Mesh.FaceCenter[f], second, qL);
            BoundaryCondition? bc = null;
            if (cR >= 0) Reconstruct(cR, Mesh.FaceCenter[f], second, qR);
            else
            {
                bc = _zoneBc[Mesh.FaceZoneId[f]]!;
                BoundaryState(f, qL, qR);
            }
            if (bc != null && bc.Type is BcType.Wall or BcType.Symmetry)
            {
                // Непроницаемая стенка: только давление
                F.Clear();
                double p = _comp ? qL[3] : qL[0];
                F[1] = p * nx; F[2] = p * ny;
            }
            else NumericalFlux(qL, qR, nx, ny, F);

            if (viscous && !(bc != null && (bc.Type == BcType.Symmetry || (bc.Type == BcType.Wall && bc.SlipWall))))
            {
                ViscousFlux(f, cL, cR, nx, ny, Fv);
                for (int k = 0; k < nv; k++) F[k] -= Fv[k];
            }
            // λ' для неявной части
            double lamC = Math.Max(SpectralRadius(qL, nx, ny), SpectralRadius(qR, nx, ny));
            _lamFace[f] = 0.5 * lamC + (viscous ? ViscousLambda(f, cL, cR) : 0);
            for (int k = 0; k < nv; k++)
            {
                double fk = F[k] * len;
                _res[cL * nv + k] += fk;
                if (cR >= 0) _res[cR * nv + k] -= fk;
            }
        }
        if (_sa) AddSaSources();
    }

    private double ViscousLambda(int f, int cL, int cR)
    {
        var d = (cR >= 0 ? Mesh.CellCenter[cR] : Mesh.FaceCenter[f]) - Mesh.CellCenter[cL];
        double dist = Math.Abs(Vec2.Dot(d, Mesh.FaceNormal[f])) / Mesh.FaceLength[f];
        dist = Math.Max(dist, 1e-12);
        double mu = Mu[cL] + MuT[cL], rho = _comp ? Q[cL * NVar] : _rhoInc;
        if (cR >= 0) { mu = 0.5 * (mu + Mu[cR] + MuT[cR]); rho = _comp ? 0.5 * (rho + Q[cR * NVar]) : _rhoInc; }
        double fac = _comp ? Math.Max(4.0 / 3.0, _gamma / Setup.Material.Prandtl) : 1.0;
        return fac * mu / (rho * dist);
    }

    private void ViscousFlux(int f, int cL, int cR, double nx, double ny, Span<double> Fv)
    {
        int nv = NVar;
        Fv.Clear();
        var xL = Mesh.CellCenter[cL];
        var xR = cR >= 0 ? Mesh.CellCenter[cR] : Mesh.FaceCenter[f];
        var dv = xR - xL; double dl = dv.Length; var e = dv / dl;
        // Значения справа
        double Val(int k) => cR >= 0 ? Q[cR * nv + k] : _qb[(f - Mesh.InternalFaceCount) * nv + k];
        double GradX(int c, int k) => _grad[(c * nv + k) * 2];
        double GradY(int c, int k) => _grad[(c * nv + k) * 2 + 1];
        // Градиент на грани с поправкой вдоль линии центров
        (double gx, double gy) FaceGrad(int k)
        {
            double ax = GradX(cL, k), ay = GradY(cL, k);
            if (cR >= 0) { ax = 0.5 * (ax + GradX(cR, k)); ay = 0.5 * (ay + GradY(cR, k)); }
            double dphi = (Val(k) - Q[cL * nv + k]) / dl;
            double corr = dphi - (ax * e.X + ay * e.Y);
            return (ax + corr * e.X, ay + corr * e.Y);
        }
        var (ux, uy) = FaceGrad(1);
        var (vx, vy) = FaceGrad(2);
        double mu = cR >= 0 ? 0.5 * (Mu[cL] + Mu[cR]) : Mu[cL];
        double mut = cR >= 0 ? 0.5 * (MuT[cL] + MuT[cR]) : 0;
        double uf = 0.5 * (Q[cL * nv + 1] + Val(1)), vf = 0.5 * (Q[cL * nv + 2] + Val(2));
        if (_comp)
        {
            double me = mu + mut, div = ux + vy;
            double txx = me * (2 * ux - 2.0 / 3.0 * div), tyy = me * (2 * vy - 2.0 / 3.0 * div), txy = me * (uy + vx);
            // ∇T из ∇p и ∇ρ: T = p/(ρR)
            var (rx, ry) = FaceGrad(0); var (px, py) = FaceGrad(3);
            double rf = 0.5 * (Q[cL * nv] + Val(0)), pf = 0.5 * (Q[cL * nv + 3] + Val(3));
            double Tf = pf / (rf * _R);
            double Tx = (px - Tf * _R * rx) / (rf * _R), Ty = (py - Tf * _R * ry) / (rf * _R);
            var bc = cR < 0 ? _zoneBc[Mesh.FaceZoneId[f]] : null;
            double k = Setup.Material.Cp * (mu / Setup.Material.Prandtl + mut / Setup.Material.TurbulentPrandtl);
            double qn = k * (Tx * nx + Ty * ny);
            if (bc is { Type: BcType.Wall } && double.IsNaN(bc.WallTemperature)) qn = 0; // адиабатическая стенка
            double sx = txx * nx + txy * ny, sy = txy * nx + tyy * ny;
            Fv[1] = sx; Fv[2] = sy; Fv[3] = uf * sx + vf * sy + qn;
            if (_sa)
            {
                var (nux, nuy) = FaceGrad(4);
                double nut = 0.5 * (Q[cL * nv + 4] + Val(4));
                Fv[4] = (mu + rf * Math.Max(nut, 0)) / SigmaSa * (nux * nx + nuy * ny);
            }
        }
        else
        {
            double nue = (mu + mut) / _rhoInc;
            Fv[1] = nue * (2 * ux * nx + (uy + vx) * ny);
            Fv[2] = nue * ((uy + vx) * nx + 2 * vy * ny);
            if (_sa)
            {
                var (nux, nuy) = FaceGrad(3);
                double nut = 0.5 * (Q[cL * nv + 3] + Val(3));
                Fv[3] = (mu / _rhoInc + Math.Max(nut, 0)) / SigmaSa * (nux * nx + nuy * ny);
            }
        }
    }

    private void AddSaSources()
    {
        int nv = NVar, k = nv - 1;
        for (int c = 0; c < _nc; c++)
        {
            double rho = _comp ? Q[c * nv] : _rhoInc;
            double nu = (_comp ? Mu[c] : Setup.Material.Viscosity) / rho;
            double nut = Math.Max(Q[c * nv + k], 0);
            double d = Math.Max(WallDistance[c], 1e-10);
            double uy = _grad[(c * nv + 1) * 2 + 1], vx = _grad[(c * nv + 2) * 2];
            double omega = Math.Abs(vx - uy);
            double chi = nut / nu, c3 = chi * chi * chi;
            double fv1 = c3 / (c3 + Cv1 * Cv1 * Cv1), fv2 = 1 - chi / (1 + chi * fv1);
            double kd2 = Kappa * Kappa * d * d;
            double S = Math.Max(omega + nut / kd2 * fv2, 0.3 * omega);
            double r = S > 0 ? Math.Min(nut / (S * kd2), 10) : 10;
            double g = r + Cw2 * (Math.Pow(r, 6) - r);
            double fw = g * Math.Pow((1 + Math.Pow(Cw3, 6)) / (Math.Pow(g, 6) + Math.Pow(Cw3, 6)), 1.0 / 6);
            double prod = Cb1 * S * nut;
            double dest = Cw1 * fw * (nut / d) * (nut / d);
            double gx = _grad[(c * nv + k) * 2], gy = _grad[(c * nv + k) * 2 + 1];
            double cross = Cb2 / SigmaSa * (gx * gx + gy * gy);
            double src = rho * (prod - dest + cross);
            _res[c * nv + k] -= src * Mesh.CellArea[c];
            // Неявная часть: производная уничтожения
            _srcJac[c] = 2 * Cw1 * fw * nut / (d * d);
        }
    }

    // ================= шаг по псевдовремени =================

    private void ComputeTimeSteps()
    {
        Array.Clear(_dt);
        var sum = new double[_nc];
        for (int f = 0; f < _nf; f++)
        {
            double l = _lamFace[f] * 2 * Mesh.FaceLength[f]; // ≈ (λc + 2λv)ℓ
            sum[Mesh.Owner[f]] += l;
            if (Mesh.Neighbour[f] >= 0) sum[Mesh.Neighbour[f]] += l;
        }
        for (int c = 0; c < _nc; c++) _dt[c] = Cfl * Mesh.CellArea[c] / Math.Max(sum[c], 1e-300);
    }

    /// <summary>Одна итерация. Возвращает нормированные невязки.</summary>
    public double[] Iterate()
    {
        int nv = NVar;
        bool second = Setup.Methods.Order == SpatialOrder.Second && Iteration >= Setup.Controls.FirstOrderIterations;
        var swr = System.Diagnostics.Stopwatch.StartNew();
        ComputeResidual(second);
        Timing[3] += swr.Elapsed.TotalMilliseconds;
        ComputeTimeSteps();

        // Нормы невязок (масштабирование по максимуму первых 5 итераций)
        var rms = new double[nv];
        for (int c = 0; c < _nc; c++) for (int k = 0; k < nv; k++) rms[k] += _res[c * nv + k] * _res[c * nv + k];
        for (int k = 0; k < nv; k++) rms[k] = Math.Sqrt(rms[k] / _nc);
        if (_normCount < 5) { for (int k = 0; k < nv; k++) _resNorm[k] = Math.Max(_resNorm[k], rms[k]); _normCount++; }
        var scaled = new double[nv];
        for (int k = 0; k < nv; k++) scaled[k] = _resNorm[k] > 0 ? rms[k] / _resNorm[k] : 0;

        if (Setup.Controls.TimeScheme == TimeScheme.ImplicitGmres) NewtonKrylov();
        else if (Setup.Controls.TimeScheme == TimeScheme.ImplicitLuSgs) LuSgs();
        else ExplicitRk(second);
        UpdateViscosity();
        Iteration++;
        Cfl = Math.Min(Setup.Controls.CflMax, Cfl * Setup.Controls.CflRamp);
        ResidualHistory.Add(scaled);
        ForceHistory.Add(Forces());
        return scaled;
    }

    /// <summary>Явная 4-стадийная схема Рунге–Кутты (Джеймсон) с локальным шагом.</summary>
    private void ExplicitRk(bool second)
    {
        int nv = NVar;
        var w0 = (double[])W.Clone();
        double[] alpha = { 0.25, 1.0 / 3.0, 0.5, 1.0 };
        Span<double> q = stackalloc double[nv];
        for (int st = 0; st < 4; st++)
        {
            if (st > 0) ComputeResidual(second);
            for (int c = 0; c < _nc; c++)
            {
                double f = alpha[st] * _dt[c] / Mesh.CellArea[c];
                for (int k = 0; k < nv; k++) W[c * nv + k] = w0[c * nv + k] - f * _res[c * nv + k];
                if (_sa && W[c * nv + nv - 1] < 0) W[c * nv + nv - 1] = 0;
                ConsToPrim(W.AsSpan(c * nv, nv), q);
                if (_comp && (q[0] <= 0 || q[3] <= 0)) { for (int k = 0; k < nv; k++) W[c * nv + k] = w0[c * nv + k]; ConsToPrim(W.AsSpan(c * nv, nv), q); }
                for (int k = 0; k < nv; k++) Q[c * nv + k] = q[k];
            }
            if (st < 3) UpdateViscosity();
        }
    }

    private void LuSgs()
    {
        int nv = NVar;
        var dW = new double[_nc * nv];
        var D = new double[_nc];
        for (int c = 0; c < _nc; c++) D[c] = Mesh.CellArea[c] / _dt[c];
        for (int f = 0; f < _nf; f++)
        {
            double l = _lamFace[f] * Mesh.FaceLength[f];
            D[Mesh.Owner[f]] += l;
            if (Mesh.Neighbour[f] >= 0) D[Mesh.Neighbour[f]] += l;
        }
        Span<double> q0 = stackalloc double[nv], w1 = stackalloc double[nv], q1 = stackalloc double[nv];
        Span<double> f0 = stackalloc double[nv], f1 = stackalloc double[nv], acc = stackalloc double[nv];
        double relax = Setup.Controls.UnderRelaxation;

        // Симметричные проходы Гаусса–Зейделя (первый проход — классический LU-SGS)
        int sweeps = Math.Max(1, Setup.Controls.ImplicitSweeps);
        for (int sw = 0; sw < sweeps; sw++)
        {
            for (int dir = 0; dir < 2; dir++)
            {
                for (int ii = 0; ii < _nc; ii++)
                {
                    int c = dir == 0 ? ii : _nc - 1 - ii;
                    for (int k = 0; k < nv; k++) acc[k] = -_res[c * nv + k];
                    foreach (int f in Mesh.CellFaces[c])
                    {
                        int nb = Mesh.Owner[f] == c ? Mesh.Neighbour[f] : Mesh.Owner[f];
                        if (nb < 0) continue;
                        // в самом первом прямом проходе верхние соседи ещё нулевые
                        if (sw == 0 && dir == 0 && nb > c) continue;
                        OffDiag(c, nb, f, dW, q0, w1, q1, f0, f1, acc);
                    }
                    for (int k = 0; k < nv; k++)
                    {
                        double dd = D[c] + (_sa && k == nv - 1 ? _srcJac[c] * Mesh.CellArea[c] : 0);
                        dW[c * nv + k] = acc[k] / dd;
                    }
                }
            }
        }
        ApplyUpdate(dW, relax);
    }

    /// <summary>W += a·ΔW с защитой положительности плотности, давления и ν̃.</summary>
    private void ApplyUpdate(double[] dW, double relax)
    {
        int nv = NVar;
        Span<double> w = stackalloc double[nv]; Span<double> q = stackalloc double[nv];
        for (int c = 0; c < _nc; c++)
        {
            double a = relax;
            // ограничение относительного изменения плотности и давления (≤ 50% за итерацию)
            if (_comp)
            {
                double r0 = W[c * nv], dr = dW[c * nv];
                if (Math.Abs(dr) > 0.5 * r0) a = Math.Min(a, 0.5 * r0 / Math.Abs(dr));
            }
            double dnt = dW[c * nv + nv - 1];
            if (_sa)
            {
                // ν̃ меняется не более чем в 1.5 раза за итерацию (уравнение турбулентности жёсткое)
                double cur = W[c * nv + nv - 1], floor = _wScale[nv - 1] * 0.01;
                double lim = 0.5 * Math.Max(cur, floor);
                dnt = Math.Clamp(dnt, -lim * 1.5, lim);
            }
            for (int attempt = 0; attempt < 6; attempt++)
            {
                for (int k = 0; k < nv; k++) w[k] = W[c * nv + k] + a * dW[c * nv + k];
                if (_sa) w[nv - 1] = Math.Max(0, W[c * nv + nv - 1] + a * dnt);
                ConsToPrim(w, q);
                if (!_comp || (q[0] > 0 && q[3] > 0)) break;
                a *= 0.5;
                if (attempt == 5) { a = 0; for (int k = 0; k < nv; k++) w[k] = W[c * nv + k]; ConsToPrim(w, q); }
            }
            for (int k = 0; k < nv; k++) { W[c * nv + k] = w[k]; Q[c * nv + k] = q[k]; }
        }
    }

    // ================= неявная схема Ньютона–Крылова =================

    private BlockSparse? _jac;
    public int LastLinearIterations { get; private set; }

    /// <summary>Невязкий поток первого порядка на грани по консервативным переменным (с учётом ГУ).</summary>
    private void FaceFluxFirstOrder(int f, ReadOnlySpan<double> wL, ReadOnlySpan<double> wR, Span<double> F,
        Span<double> qL, Span<double> qR)
    {
        FaceFluxInviscid1(f, wL, wR, F, qL, qR);
        if (Setup.Viscous == ViscousModel.Inviscid) return;
        int cR = Mesh.Neighbour[f];
        if (cR < 0)
        {
            var bc = _zoneBc[Mesh.FaceZoneId[f]]!;
            if (bc.Type == BcType.Symmetry || (bc.Type == BcType.Wall && bc.SlipWall)) return;
            BoundaryState(f, qL, qR); // состояние на грани для вязкого потока
        }
        Span<double> fv = stackalloc double[NVar];
        CompactViscousFlux(f, qL, qR, fv);
        for (int k = 0; k < NVar; k++) F[k] -= fv[k];
    }

    /// <summary>Двухточечная (тонкослойная) аппроксимация вязкого потока — для якобиана.</summary>
    private void CompactViscousFlux(int f, ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, Span<double> Fv)
    {
        int nv = NVar, cL = Mesh.Owner[f], cR = Mesh.Neighbour[f];
        Fv.Clear();
        var nrm = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
        var dv = (cR >= 0 ? Mesh.CellCenter[cR] : Mesh.FaceCenter[f]) - Mesh.CellCenter[cL];
        double dn = Math.Max(Math.Abs(Vec2.Dot(dv, nrm)), 1e-14);
        double mu = cR >= 0 ? 0.5 * (Mu[cL] + Mu[cR]) : Mu[cL];
        double mut = cR >= 0 ? 0.5 * (MuT[cL] + MuT[cR]) : 0;
        double nx = nrm.X, ny = nrm.Y;
        double du = (qR[1] - qL[1]) / dn, dvv = (qR[2] - qL[2]) / dn;
        double ux = du * nx, uy = du * ny, vx = dvv * nx, vy = dvv * ny;
        double uf = 0.5 * (qL[1] + qR[1]), vf = 0.5 * (qL[2] + qR[2]);
        if (_comp)
        {
            double me = mu + mut, div = ux + vy;
            double txx = me * (2 * ux - 2.0 / 3.0 * div), tyy = me * (2 * vy - 2.0 / 3.0 * div), txy = me * (uy + vx);
            double sx = txx * nx + txy * ny, sy = txy * nx + tyy * ny;
            double TL = qL[3] / (qL[0] * _R), TR = qR[3] / (qR[0] * _R);
            double k = Setup.Material.Cp * (mu / Setup.Material.Prandtl + mut / Setup.Material.TurbulentPrandtl);
            double qn = k * (TR - TL) / dn;
            if (cR < 0 && _zoneBc[Mesh.FaceZoneId[f]] is { Type: BcType.Wall } wb && double.IsNaN(wb.WallTemperature)) qn = 0;
            Fv[1] = sx; Fv[2] = sy; Fv[3] = uf * sx + vf * sy + qn;
            if (_sa)
            {
                double rf = 0.5 * (qL[0] + qR[0]), nut = Math.Max(0.5 * (qL[4] + qR[4]), 0);
                Fv[4] = (mu + rf * nut) / SigmaSa * (qR[4] - qL[4]) / dn;
            }
        }
        else
        {
            double nue = (mu + mut) / _rhoInc;
            Fv[1] = nue * (2 * ux * nx + (uy + vx) * ny);
            Fv[2] = nue * ((uy + vx) * nx + 2 * vy * ny);
            if (_sa)
            {
                double nut = Math.Max(0.5 * (qL[3] + qR[3]), 0);
                Fv[3] = (mu / _rhoInc + nut) / SigmaSa * (qR[3] - qL[3]) / dn;
            }
        }
    }

    private void FaceFluxInviscid1(int f, ReadOnlySpan<double> wL, ReadOnlySpan<double> wR, Span<double> F,
        Span<double> qL, Span<double> qR)
    {
        var nrm = Mesh.FaceNormal[f]; double len = Mesh.FaceLength[f];
        double nx = nrm.X / len, ny = nrm.Y / len;
        ConsToPrim(wL, qL);
        int cR = Mesh.Neighbour[f];
        if (cR >= 0) { ConsToPrim(wR, qR); NumericalFlux(qL, qR, nx, ny, F); return; }
        var bc = _zoneBc[Mesh.FaceZoneId[f]]!;
        if (bc.Type is BcType.Wall or BcType.Symmetry)
        {
            F.Clear();
            double p = _comp ? qL[3] : qL[0];
            F[1] = p * nx; F[2] = p * ny;
            return;
        }
        BoundaryState(f, qL, qR);
        NumericalFlux(qL, qR, nx, ny, F);
    }

    private void NewtonKrylov()
    {
        int nv = NVar, nn = nv * nv;
        if (_jac == null)
        {
            var nbrs = new int[_nc][];
            for (int c = 0; c < _nc; c++)
                nbrs[c] = Mesh.CellFaces[c].Select(f => Mesh.Owner[f] == c ? Mesh.Neighbour[f] : Mesh.Owner[f]).Where(x => x >= 0).Distinct().ToArray();
            _jac = new BlockSparse(_nc, nv, nbrs);
        }
        var J = _jac;
        _sw.Restart();
        J.Clear();
        for (int c = 0; c < _nc; c++) for (int k = 0; k < nv; k++)
            J.AddDiagScalar(c, k, Mesh.CellArea[c] / _dt[c] + (_sa && k == nv - 1 ? _srcJac[c] * Mesh.CellArea[c] : 0));
        bool viscous = Setup.Viscous != ViscousModel.Inviscid;
        var dFL = new double[nn]; var dFR = new double[nn];
        Span<double> wL = stackalloc double[nv], wR = stackalloc double[nv], F0 = stackalloc double[nv], F1 = stackalloc double[nv];
        Span<double> qL = stackalloc double[nv], qR = stackalloc double[nv];
        for (int f = 0; f < _nf; f++)
        {
            int cL = Mesh.Owner[f], cR = Mesh.Neighbour[f];
            double len = Mesh.FaceLength[f];
            for (int k = 0; k < nv; k++) { wL[k] = W[cL * nv + k]; wR[k] = cR >= 0 ? W[cR * nv + k] : 0; }
            FaceFluxFirstOrder(f, wL, wR, F0, qL, qR);
            for (int m = 0; m < nv; m++)
            {
                double h = 1e-7 * Math.Max(Math.Abs(wL[m]), _wScale[m]);
                double save = wL[m]; wL[m] += h;
                FaceFluxFirstOrder(f, wL, wR, F1, qL, qR);
                wL[m] = save;
                for (int k = 0; k < nv; k++) dFL[k * nv + m] = (F1[k] - F0[k]) / h;
                if (cR >= 0)
                {
                    h = 1e-7 * Math.Max(Math.Abs(wR[m]), _wScale[m]);
                    save = wR[m]; wR[m] += h;
                    FaceFluxFirstOrder(f, wL, wR, F1, qL, qR);
                    wR[m] = save;
                    for (int k = 0; k < nv; k++) dFR[k * nv + m] = (F1[k] - F0[k]) / h;
                }
            }
            J.Add(cL, cL, dFL, len);
            if (cR >= 0)
            {
                J.Add(cL, cR, dFR, len);
                J.Add(cR, cL, dFL, -len);
                J.Add(cR, cR, dFR, -len);
            }
        }
        Timing[0] += _sw.Elapsed.TotalMilliseconds; _sw.Restart();
        J.FactorIlu0();
        Timing[1] += _sw.Elapsed.TotalMilliseconds; _sw.Restart();
        var rhs = new double[_nc * nv];
        for (int i = 0; i < rhs.Length; i++) rhs[i] = -_res[i];
        var dW = new double[_nc * nv];
        LastLinearIterations = J.Gmres(rhs, dW, Setup.Controls.GmresRestart, Setup.Controls.GmresMaxIterations, Setup.Controls.GmresTolerance);
        Timing[2] += _sw.Elapsed.TotalMilliseconds; _sw.Restart();
        ApplyUpdate(dW, Setup.Controls.UnderRelaxation);
    }

    private readonly System.Diagnostics.Stopwatch _sw = new();
    /// <summary>Профиль времени, мс: якобиан, ILU, GMRES, невязка.</summary>
    public double[] Timing { get; } = new double[4];

    /// <summary>acc -= [0.5 ΔF_nb(ΔW_nb)·n ℓ − λ'ℓ ΔW_nb] (n — наружу из c).</summary>
    private void OffDiag(int c, int nb, int f, double[] dW, Span<double> q0, Span<double> w1, Span<double> q1,
        Span<double> f0, Span<double> f1, Span<double> acc)
    {
        int nv = NVar;
        var n = Mesh.FaceNormal[f]; double len = Mesh.FaceLength[f];
        double nx = n.X / len, ny = n.Y / len;
        if (Mesh.Owner[f] != c) { nx = -nx; ny = -ny; }
        for (int k = 0; k < nv; k++) { q0[k] = Q[nb * nv + k]; w1[k] = W[nb * nv + k] + dW[nb * nv + k]; }
        ConsToPrim(w1, q1);
        if (_comp && (q1[0] <= 0 || q1[3] <= 0)) for (int k = 0; k < nv; k++) q1[k] = q0[k];
        PhysicalFlux(q0, nx, ny, f0); PhysicalFlux(q1, nx, ny, f1);
        double lam = _lamFace[f];
        for (int k = 0; k < nv; k++)
            acc[k] -= (0.5 * (f1[k] - f0[k]) - lam * dW[nb * nv + k]) * len;
    }

    // ================= силы =================

    public ForceCoefficients Forces()
    {
        var zones = Setup.ForceZones.Count > 0
            ? Setup.ForceZones.ToHashSet()
            : Mesh.Zones.Where(z => _zoneBc[z.Id]!.Type == BcType.Wall).Select(z => z.Name).ToHashSet();
        var rf = Setup.Reference;
        double px = 0, py = 0, vx = 0, vy = 0, mz = 0;
        bool viscous = Setup.Viscous != ViscousModel.Inviscid;
        int nv = NVar;
        for (int f = Mesh.InternalFaceCount; f < _nf; f++)
        {
            if (!zones.Contains(Mesh.Zones[Mesh.FaceZoneId[f]].Name)) continue;
            int c = Mesh.Owner[f];
            var n = Mesh.FaceNormal[f]; // наружу из жидкости — в тело
            double p = _comp ? Q[c * nv + 3] : Q[c * nv] * _rhoInc;
            double dp = p - rf.Pressure;
            double fx = dp * n.X, fy = dp * n.Y;
            double tx = 0, ty = 0;
            var bc = _zoneBc[Mesh.FaceZoneId[f]]!;
            if (viscous && !bc.SlipWall)
            {
                // τ_w ≈ μ (u_wall − u_c)/d по касательной
                double len = Mesh.FaceLength[f];
                var nn = n / len;
                double d = Math.Abs(Vec2.Dot(Mesh.CellCenter[c] - Mesh.FaceCenter[f], nn));
                double u = Q[c * nv + 1], v = Q[c * nv + 2];
                double vn = u * nn.X + v * nn.Y;
                double ut = u - vn * nn.X, vt = v - vn * nn.Y;
                double mu = Mu[c];
                // сила трения на тело направлена по потоку: τ = μ V_t / d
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

    public double Pressure(int c) => _comp ? Q[c * NVar + 3] : Q[c * NVar] * _rhoInc;
    public double Density(int c) => _comp ? Q[c * NVar] : _rhoInc;
    public Vec2 Velocity(int c) => new(Q[c * NVar + 1], Q[c * NVar + 2]);
    public double TemperatureAt(int c) => Temperature(c);
    public double Mach(int c) => _comp ? Velocity(c).Length / Math.Sqrt(_gamma * Pressure(c) / Density(c)) : 0;
    public double Vorticity(int c) => _grad[(c * NVar + 2) * 2] - _grad[(c * NVar + 1) * 2 + 1];
    public double NuTilde(int c) => _sa ? Q[c * NVar + NVar - 1] : 0;
    public bool IsCompressible => _comp;
    public bool HasTurbulence => _sa;
    public BoundaryCondition ZoneBc(int zoneId) => _zoneBc[zoneId]!;

    /// <summary>Касательное напряжение на стенке и y+ для граничной грани.</summary>
    public (double TauW, double YPlus) WallShear(int f)
    {
        int c = Mesh.Owner[f]; var nn = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
        double d = Math.Abs(Vec2.Dot(Mesh.CellCenter[c] - Mesh.FaceCenter[f], nn));
        var V = Velocity(c); double vn = Vec2.Dot(V, nn);
        double ut = (V - nn * vn).Length;
        double tau = Mu[c] * ut / Math.Max(d, 1e-300);
        double rho = Density(c);
        double utau = Math.Sqrt(tau / rho);
        double nu = Math.Max(Mu[c], 1e-300) / rho;
        return (tau, utau * d / nu);
    }

    /// <summary>Запуск итераций до сходимости или исчерпания числа итераций.</summary>
    public bool Run(int maxIterations, Func<int, double[], bool>? callback = null, CancellationToken ct = default)
    {
        for (int i = 0; i < maxIterations; i++)
        {
            if (ct.IsCancellationRequested) return false;
            var r = Iterate();
            if (r.Any(double.IsNaN)) throw new InvalidOperationException("Решение разошлось (NaN). Уменьшите CFL.");
            if (callback != null && !callback(Iteration, r)) return false;
            if (Iteration > 10 && r.All(x => x < Setup.ConvergenceCriterion)) return true;
        }
        return false;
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
