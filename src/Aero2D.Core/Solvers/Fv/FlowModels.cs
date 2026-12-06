using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

/// <summary>
/// Модель осреднённого течения (набор уравнений): переменные, перевод примитивные ↔ консервативные,
/// физический поток, спектральный радиус, вязкие потоки, характеристические граничные состояния.
/// Переменные турбулентности добавляются после переменных течения и обрабатываются <see cref="ITurbulenceModel"/>.
/// Новая модель (например, реагирующий газ) реализует этот интерфейс и регистрируется в <see cref="FlowModels"/>.
/// </summary>
public interface IFlowModel
{
    bool IsCompressible { get; }
    /// <summary>Число уравнений течения (без турбулентности).</summary>
    int NFlow { get; }
    string[] EquationNames { get; }

    double Density(ReadOnlySpan<double> q);
    double Pressure(ReadOnlySpan<double> q);
    /// <summary>Давление в уравнении импульса (для несжимаемой модели — кинематическое p/ρ).</summary>
    double MomentumPressure(ReadOnlySpan<double> q);
    double Temperature(ReadOnlySpan<double> q);
    /// <summary>Число Маха (для несжимаемой модели — 0).</summary>
    double Mach(ReadOnlySpan<double> q);
    /// <summary>Множитель консервативной формы переносимых скаляров: ρ (сжимаемая) или 1 (несжимаемая).</summary>
    double ScalarCarrier(ReadOnlySpan<double> q);
    /// <summary>Допустимость состояния (положительность ρ, p и т. п.).</summary>
    bool IsAdmissible(ReadOnlySpan<double> q);

    void PrimToCons(ReadOnlySpan<double> q, Span<double> w);
    void ConsToPrim(ReadOnlySpan<double> w, Span<double> q);
    void PhysicalFlux(ReadOnlySpan<double> q, double nx, double ny, Span<double> f);
    double SpectralRadius(ReadOnlySpan<double> q, double nx, double ny);
    /// <summary>Массовый (объёмный) поток по вектору численного потока — для противопоточного переноса скаляров.</summary>
    double MassFlux(ReadOnlySpan<double> f);
    IFluxScheme CreateFluxScheme(FluxScheme kind);

    /// <summary>Молекулярная вязкость μ.</summary>
    double LaminarViscosity(ReadOnlySpan<double> q);
    /// <summary>Множитель вязкого спектрального радиуса.</summary>
    double ViscousLambdaFactor { get; }
    /// <summary>Вязкий поток по градиентам на грани (второй порядок).</summary>
    void ViscousFlux(in ViscousFace face, Span<double> fv);
    /// <summary>Двухточечная аппроксимация вязкого потока (для якобиана).</summary>
    void CompactViscousFlux(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, double dn,
        double mu, double mut, bool adiabatic, Span<double> fv);

    /// <summary>Примитивные переменные течения в набегающем потоке/на входе по ГУ.</summary>
    void Freestream(BoundaryCondition bc, Span<double> q);
    /// <summary>Кинематическая вязкость набегающего потока (для турбулентных величин на входе).</summary>
    double FreestreamKinematicViscosity(BoundaryCondition bc);
    /// <summary>Масштабы примитивных и консервативных переменных (ограничитель, шаг конечных разностей).</summary>
    void Scales(ReadOnlySpan<double> qFree, Span<double> qScale, Span<double> wScale);
    /// <summary>Ограничение шага обновления (доля 0..1) из соображений устойчивости.</summary>
    double UpdateRelaxation(ReadOnlySpan<double> w, ReadOnlySpan<double> dw, double relax);

    // --- граничные состояния (только переменные течения) ---
    /// <summary>Дальнее поле. Возвращает true, если грань — вход (скаляры берутся из набегающего потока).</summary>
    bool FarfieldState(ReadOnlySpan<double> qFree, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb);
    void VelocityInletState(BoundaryCondition bc, ReadOnlySpan<double> qFree, ReadOnlySpan<double> qi, Span<double> qb);
    void PressureOutletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb);
    void NoSlipWallState(BoundaryCondition bc, ReadOnlySpan<double> qi, Span<double> qb);
    /// <summary>Вход по полному давлению: статическое давление изнутри, скорость — по разности полного и статического.</summary>
    void PressureInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb);
    /// <summary>Вход по массовому расходу: давление изнутри, скорость — из заданной плотности потока массы.</summary>
    void MassFlowInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb);
}

/// <summary>Скорость на входе по массовому расходу.</summary>
public static class MassFlowVelocity
{
    /// <summary>
    /// Сжимаемый газ: G = ρV, ρ = p/(RT), T = T0 − V²/(2cp) ⇒ (G·R/(2cp))·V² + p·V − G·R·T0 = 0 (положительный корень).
    /// </summary>
    public static double Compressible(double g, double p, double t0, double r, double gamma)
    {
        if (g <= 0) return 0;
        double cp = gamma * r / (gamma - 1), a = g * r / (2 * cp), c = g * r * t0;
        // устойчивая к сокращению форма корня: V = 2c / (p + √(p² + 4ac))
        return 2 * c / (p + Math.Sqrt(p * p + 4 * a * c));
    }

    /// <summary>Направление скорости (внутрь области) и множитель, переводящий нормальный расход в полный по направлению.</summary>
    public static (Vec2 Dir, double Scale) Direction(BoundaryCondition bc, Vec2 n)
    {
        var dir = bc.Direction;
        double cos = -Vec2.Dot(dir, n);
        if (cos < 0.1) return (-n, 1); // направление не внутрь — по нормали
        return (dir, 1 / cos);
    }
}

/// <summary>Данные для вязкого потока на грани: средние значения, градиенты всех переменных, вязкости.</summary>
public readonly ref struct ViscousFace
{
    public readonly ReadOnlySpan<double> Q, Gx, Gy;
    public readonly double Nx, Ny, Mu, MuT;
    public readonly bool Adiabatic;

    public ViscousFace(ReadOnlySpan<double> q, ReadOnlySpan<double> gx, ReadOnlySpan<double> gy,
        double nx, double ny, double mu, double mut, bool adiabatic)
    {
        Q = q; Gx = gx; Gy = gy; Nx = nx; Ny = ny; Mu = mu; MuT = mut; Adiabatic = adiabatic;
    }
}

/// <summary>Реестр моделей течения.</summary>
/// <summary>Реестр моделей течения (по типу решателя).</summary>
public static class FlowModels
{
    private static readonly Dictionary<SolverKind, Func<FlowSetup, BoundaryCondition, IFlowModel>> Registry = new()
    {
        [SolverKind.DensityBased] = (s, free) => new CompressibleFlowModel(s.Material, s.Methods.LowMachCorrection,
            free.Type == BcType.PressureFarfield ? free.Mach : 0.3),
        [SolverKind.PressureBasedIncompressible] = (s, free) => new IncompressibleFlowModel(s, free),
    };

    /// <summary>Зарегистрировать (или заменить) модель течения.</summary>
    public static void Register(SolverKind kind, Func<FlowSetup, BoundaryCondition, IFlowModel> factory) => Registry[kind] = factory;

    public static IFlowModel Create(FlowSetup setup, BoundaryCondition free) =>
        Registry.TryGetValue(setup.Solver, out var f) ? f(setup, free)
            : throw new NotSupportedException($"Решатель {setup.Solver} не поддерживается");
}

// =====================================================================================
// Сжимаемый совершенный газ: q = (ρ, u, v, p), w = (ρ, ρu, ρv, ρE)
// =====================================================================================

public sealed class CompressibleFlowModel : IFlowModel
{
    private readonly Material _mat;
    private readonly double _g, _R;

    private readonly bool _lowMach;
    private readonly double _machInf;
    public CompressibleFlowModel(Material mat, bool lowMachCorrection = false, double machInf = 0.3)
    {
        _mat = mat; _g = mat.Gamma; _R = mat.R; _lowMach = lowMachCorrection; _machInf = machInf;
    }

    public bool IsCompressible => true;
    public int NFlow => 4;
    public string[] EquationNames { get; } = { "continuity", "x-velocity", "y-velocity", "energy" };
    public double Gamma => _g;

    public double Density(ReadOnlySpan<double> q) => q[0];
    public double Pressure(ReadOnlySpan<double> q) => q[3];
    public double MomentumPressure(ReadOnlySpan<double> q) => q[3];
    public double Temperature(ReadOnlySpan<double> q) => q[3] / (q[0] * _R);
    public double Mach(ReadOnlySpan<double> q) => Math.Sqrt(q[1] * q[1] + q[2] * q[2]) / Math.Sqrt(_g * q[3] / q[0]);
    public double ScalarCarrier(ReadOnlySpan<double> q) => q[0];
    public bool IsAdmissible(ReadOnlySpan<double> q) => q[0] > 0 && q[3] > 0;

    public void PrimToCons(ReadOnlySpan<double> q, Span<double> w)
    {
        double r = q[0], u = q[1], v = q[2], p = q[3];
        w[0] = r; w[1] = r * u; w[2] = r * v; w[3] = p / (_g - 1) + 0.5 * r * (u * u + v * v);
    }

    public void ConsToPrim(ReadOnlySpan<double> w, Span<double> q)
    {
        double r = w[0], u = w[1] / r, v = w[2] / r;
        q[0] = r; q[1] = u; q[2] = v; q[3] = (_g - 1) * (w[3] - 0.5 * r * (u * u + v * v));
    }

    public void PhysicalFlux(ReadOnlySpan<double> q, double nx, double ny, Span<double> F)
    {
        double r = q[0], u = q[1], v = q[2], p = q[3];
        double vn = u * nx + v * ny;
        double E = p / (_g - 1) + 0.5 * r * (u * u + v * v);
        F[0] = r * vn; F[1] = r * u * vn + p * nx; F[2] = r * v * vn + p * ny; F[3] = (E + p) * vn;
    }

    public double SpectralRadius(ReadOnlySpan<double> q, double nx, double ny)
    {
        double vn = q[1] * nx + q[2] * ny;
        return Math.Abs(vn) + Math.Sqrt(_g * Math.Max(q[3], 1e-30) / Math.Max(q[0], 1e-30));
    }

    public double MassFlux(ReadOnlySpan<double> f) => f[0];

    public IFluxScheme CreateFluxScheme(FluxScheme kind) => kind switch
    {
        FluxScheme.Roe => new RoeFlux(_g, _lowMach),
        FluxScheme.Rusanov => new RusanovFlux(),
        FluxScheme.AusmPlusUp => new AusmPlusUpFlux(_g, _machInf),
        FluxScheme.Hllc => new HllcFlux(_g),
        _ => throw new NotSupportedException($"Схема {kind} не поддерживается сжимаемой моделью"),
    };

    public double LaminarViscosity(ReadOnlySpan<double> q) => _mat.Mu(Temperature(q));
    public double ViscousLambdaFactor => Math.Max(4.0 / 3.0, _g / _mat.Prandtl);

    public void ViscousFlux(in ViscousFace f, Span<double> Fv)
    {
        double ux = f.Gx[1], uy = f.Gy[1], vx = f.Gx[2], vy = f.Gy[2];
        double nx = f.Nx, ny = f.Ny, mu = f.Mu, mut = f.MuT;
        double uf = f.Q[1], vf = f.Q[2];
        double me = mu + mut, div = ux + vy;
        double txx = me * (2 * ux - 2.0 / 3.0 * div), tyy = me * (2 * vy - 2.0 / 3.0 * div), txy = me * (uy + vx);
        // ∇T из ∇p и ∇ρ: T = p/(ρR)
        double rx = f.Gx[0], ry = f.Gy[0], px = f.Gx[3], py = f.Gy[3];
        double rf = f.Q[0], pf = f.Q[3];
        double Tf = pf / (rf * _R);
        double Tx = (px - Tf * _R * rx) / (rf * _R), Ty = (py - Tf * _R * ry) / (rf * _R);
        double k = _mat.Cp * (mu / _mat.Prandtl + mut / _mat.TurbulentPrandtl);
        double qn = k * (Tx * nx + Ty * ny);
        if (f.Adiabatic) qn = 0;
        double sx = txx * nx + txy * ny, sy = txy * nx + tyy * ny;
        Fv[0] = 0; Fv[1] = sx; Fv[2] = sy; Fv[3] = uf * sx + vf * sy + qn;
    }

    public void CompactViscousFlux(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, double dn,
        double mu, double mut, bool adiabatic, Span<double> Fv)
    {
        double du = (qR[1] - qL[1]) / dn, dvv = (qR[2] - qL[2]) / dn;
        double ux = du * nx, uy = du * ny, vx = dvv * nx, vy = dvv * ny;
        double uf = 0.5 * (qL[1] + qR[1]), vf = 0.5 * (qL[2] + qR[2]);
        double me = mu + mut, div = ux + vy;
        double txx = me * (2 * ux - 2.0 / 3.0 * div), tyy = me * (2 * vy - 2.0 / 3.0 * div), txy = me * (uy + vx);
        double sx = txx * nx + txy * ny, sy = txy * nx + tyy * ny;
        double TL = qL[3] / (qL[0] * _R), TR = qR[3] / (qR[0] * _R);
        double k = _mat.Cp * (mu / _mat.Prandtl + mut / _mat.TurbulentPrandtl);
        double qn = k * (TR - TL) / dn;
        if (adiabatic) qn = 0;
        Fv[0] = 0; Fv[1] = sx; Fv[2] = sy; Fv[3] = uf * sx + vf * sy + qn;
    }

    public void Freestream(BoundaryCondition bc, Span<double> q)
    {
        var dir = bc.Direction;
        double rho = bc.Pressure / (_R * bc.Temperature);
        double c = Math.Sqrt(_g * _R * bc.Temperature);
        double V = bc.Type == BcType.VelocityInlet ? bc.Velocity : bc.Type is BcType.PressureFarfield or BcType.SupersonicInlet ? bc.Mach * c : 0;
        q[0] = rho; q[1] = V * dir.X; q[2] = V * dir.Y; q[3] = bc.Pressure;
        if (bc.Type == BcType.PressureInlet)
        {
            double pr = Math.Min(bc.Pressure / bc.TotalPressure, 1);
            double m2 = 2 / (_g - 1) * (Math.Pow(pr, -(_g - 1) / _g) - 1), T = bc.TotalTemperature / (1 + 0.5 * (_g - 1) * m2);
            double Vi = Math.Sqrt(m2 * _g * _R * T);
            q[0] = bc.Pressure / (_R * T); q[1] = Vi * dir.X; q[2] = Vi * dir.Y;
        }
        if (bc.Type == BcType.MassFlowInlet)
        {
            double Vi = MassFlowVelocity.Compressible(bc.MassFlux, bc.Pressure, bc.TotalTemperature, _R, _g);
            double T = bc.TotalTemperature - Vi * Vi * (_g - 1) / (2 * _g * _R);
            q[0] = bc.Pressure / (_R * T); q[1] = Vi * dir.X; q[2] = Vi * dir.Y;
        }
    }

    public double FreestreamKinematicViscosity(BoundaryCondition bc) =>
        _mat.Mu(bc.Temperature) / (bc.Pressure / (_R * bc.Temperature));

    public void Scales(ReadOnlySpan<double> qf, Span<double> qs, Span<double> ws)
    {
        double vref = Math.Max(Math.Sqrt(qf[1] * qf[1] + qf[2] * qf[2]), 1e-3);
        double cref = Math.Sqrt(_g * qf[3] / qf[0]);
        vref = Math.Max(vref, 0.1 * cref);
        qs[0] = qf[0]; qs[1] = qs[2] = vref; qs[3] = qf[3] * 0.1 + qf[0] * vref * vref;
        ws[0] = qf[0]; ws[1] = ws[2] = qf[0] * qs[1];
        ws[3] = qf[3] / (_g - 1) + 0.5 * qf[0] * qs[1] * qs[1];
    }

    /// <summary>Относительное изменение плотности за итерацию не более 50%.</summary>
    public double UpdateRelaxation(ReadOnlySpan<double> w, ReadOnlySpan<double> dw, double a)
    {
        double r0 = w[0], dr = dw[0];
        if (Math.Abs(dr) > 0.5 * r0) a = Math.Min(a, 0.5 * r0 / Math.Abs(dr));
        return a;
    }

    /// <summary>Характеристическое условие по инвариантам Римана.</summary>
    public bool FarfieldState(ReadOnlySpan<double> qf, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double g = _g;
        double ci = Math.Sqrt(g * qi[3] / qi[0]), cf = Math.Sqrt(g * qf[3] / qf[0]);
        double vni = qi[1] * n.X + qi[2] * n.Y, vnf = qf[1] * n.X + qf[2] * n.Y;
        double machN = vnf / cf;
        if (machN <= -1) { for (int k = 0; k < 4; k++) qb[k] = qf[k]; return true; }  // сверхзвуковой вход
        if (machN >= 1) { for (int k = 0; k < 4; k++) qb[k] = qi[k]; return false; }  // сверхзвуковой выход
        double rp = vni + 2 * ci / (g - 1), rm = vnf - 2 * cf / (g - 1);
        double vn = 0.5 * (rp + rm), c = 0.25 * (g - 1) * (rp - rm);
        ReadOnlySpan<double> src = vn > 0 ? qi : qf;
        double s = src[3] / Math.Pow(src[0], g);
        double rho = Math.Pow(c * c / (g * s), 1 / (g - 1));
        double ut = src[1] - (src[1] * n.X + src[2] * n.Y) * n.X, vt = src[2] - (src[1] * n.X + src[2] * n.Y) * n.Y;
        qb[0] = rho; qb[1] = ut + vn * n.X; qb[2] = vt + vn * n.Y; qb[3] = rho * c * c / g;
        return !(vn > 0);
    }

    /// <summary>Скорость и температура заданы, давление — изнутри.</summary>
    public void VelocityInletState(BoundaryCondition bc, ReadOnlySpan<double> qf, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qb[1] = qf[1]; qb[2] = qf[2];
        qb[0] = qi[3] / (_R * bc.Temperature);
    }

    /// <summary>Дозвуковой выход: задано статическое давление, плотность — по изэнтропе.</summary>
    public void PressureOutletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double c = Math.Sqrt(_g * qi[3] / qi[0]);
        double vn = qi[1] * n.X + qi[2] * n.Y;
        if (vn < c) { qb[3] = bc.Pressure; qb[0] = qi[0] * Math.Pow(bc.Pressure / qi[3], 1 / _g); }
    }

    public void NoSlipWallState(BoundaryCondition bc, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qb[1] = 0; qb[2] = 0;
        if (!double.IsNaN(bc.WallTemperature)) qb[0] = qi[3] / (_R * bc.WallTemperature);
    }

    /// <summary>
    /// Дозвуковой вход: p — изнутри (не выше p0), число Маха из изэнтропы p/p0, T = T0/(1 + (γ−1)/2·M²),
    /// скорость направлена по углу потока.
    /// </summary>
    public void PressureInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double g = _g, p0 = bc.TotalPressure, T0 = bc.TotalTemperature;
        double p = Math.Min(qi[3], p0);
        double m2 = 2 / (g - 1) * (Math.Pow(p / p0, -(g - 1) / g) - 1);
        double T = T0 / (1 + 0.5 * (g - 1) * m2);
        double V = Math.Sqrt(m2 * g * _R * T);
        var dir = bc.Direction;
        if (Vec2.Dot(dir, n) > 0) dir = -n; // направление должно быть внутрь области
        qb[0] = p / (_R * T); qb[1] = V * dir.X; qb[2] = V * dir.Y; qb[3] = p;
    }

    /// <summary>
    /// Дозвуковой вход по расходу: p — изнутри, T0 задана; модуль скорости — из G·(1/cos) = ρV при T = T0 − V²/(2cp).
    /// Заданный расход — нормальная к границе составляющая.
    /// </summary>
    public void MassFlowInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        var (dir, scale) = MassFlowVelocity.Direction(bc, n);
        double p = qi[3];
        double V = MassFlowVelocity.Compressible(bc.MassFlux * scale, p, bc.TotalTemperature, _R, _g);
        double T = bc.TotalTemperature - V * V * (_g - 1) / (2 * _g * _R);
        qb[0] = p / (_R * T); qb[1] = V * dir.X; qb[2] = V * dir.Y; qb[3] = p;
    }
}

// =====================================================================================
// Несжимаемая жидкость, метод искусственной сжимаемости Чорина: q = w = (P = p/ρ, u, v)
// =====================================================================================

public sealed class IncompressibleFlowModel : IFlowModel
{
    private readonly Material _mat;
    private readonly double _rho, _beta;

    public IncompressibleFlowModel(FlowSetup setup, BoundaryCondition free)
    {
        _mat = setup.Material; _rho = setup.Material.Density;
        double uref = Math.Max(Math.Abs(free.Velocity), 1e-3);
        _beta = setup.Controls.ArtificialCompressibility * uref * uref;
    }

    /// <summary>Параметр искусственной сжимаемости β, м²/с².</summary>
    public double Beta => _beta;
    public bool IsCompressible => false;
    public int NFlow => 3;
    public string[] EquationNames { get; } = { "continuity", "x-velocity", "y-velocity" };

    public double Density(ReadOnlySpan<double> q) => _rho;
    public double Pressure(ReadOnlySpan<double> q) => q[0] * _rho;
    public double MomentumPressure(ReadOnlySpan<double> q) => q[0];
    public double Temperature(ReadOnlySpan<double> q) => 288.15;
    public double Mach(ReadOnlySpan<double> q) => 0;
    public double ScalarCarrier(ReadOnlySpan<double> q) => 1;
    public bool IsAdmissible(ReadOnlySpan<double> q) => true;

    public void PrimToCons(ReadOnlySpan<double> q, Span<double> w) { w[0] = q[0]; w[1] = q[1]; w[2] = q[2]; }
    public void ConsToPrim(ReadOnlySpan<double> w, Span<double> q) { q[0] = w[0]; q[1] = w[1]; q[2] = w[2]; }

    public void PhysicalFlux(ReadOnlySpan<double> q, double nx, double ny, Span<double> F)
    {
        double P = q[0], u = q[1], v = q[2], vn = u * nx + v * ny;
        F[0] = _beta * vn; F[1] = u * vn + P * nx; F[2] = v * vn + P * ny;
    }

    public double SpectralRadius(ReadOnlySpan<double> q, double nx, double ny)
    {
        double vn = q[1] * nx + q[2] * ny;
        return Math.Abs(vn) + Math.Sqrt(vn * vn + _beta);
    }

    public double MassFlux(ReadOnlySpan<double> f) => f[0] / _beta;

    public IFluxScheme CreateFluxScheme(FluxScheme kind) => kind switch
    {
        FluxScheme.Roe => new ArtificialCompressibilityRoeFlux(_beta),
        FluxScheme.Rusanov => new RusanovFlux(),
        // AUSM+-up и HLLC построены для сжимаемого газа; для искусственной сжимаемости — поток типа Роу
        FluxScheme.AusmPlusUp or FluxScheme.Hllc => new ArtificialCompressibilityRoeFlux(_beta),
        _ => throw new NotSupportedException($"Схема {kind} не поддерживается несжимаемой моделью"),
    };

    public double LaminarViscosity(ReadOnlySpan<double> q) => _mat.Viscosity;
    public double ViscousLambdaFactor => 1.0;

    public void ViscousFlux(in ViscousFace f, Span<double> Fv)
    {
        double ux = f.Gx[1], uy = f.Gy[1], vx = f.Gx[2], vy = f.Gy[2];
        double nue = (f.Mu + f.MuT) / _rho;
        Fv[0] = 0;
        Fv[1] = nue * (2 * ux * f.Nx + (uy + vx) * f.Ny);
        Fv[2] = nue * ((uy + vx) * f.Nx + 2 * vy * f.Ny);
    }

    public void CompactViscousFlux(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, double dn,
        double mu, double mut, bool adiabatic, Span<double> Fv)
    {
        double du = (qR[1] - qL[1]) / dn, dvv = (qR[2] - qL[2]) / dn;
        double ux = du * nx, uy = du * ny, vx = dvv * nx, vy = dvv * ny;
        double nue = (mu + mut) / _rho;
        Fv[0] = 0;
        Fv[1] = nue * (2 * ux * nx + (uy + vx) * ny);
        Fv[2] = nue * ((uy + vx) * nx + 2 * vy * ny);
    }

    public void Freestream(BoundaryCondition bc, Span<double> q)
    {
        var dir = bc.Direction;
        double V = bc.Type is BcType.VelocityInlet or BcType.PressureFarfield or BcType.SupersonicInlet ? bc.Velocity : 0;
        q[0] = bc.Type is BcType.PressureOutlet or BcType.PressureFarfield ? bc.Pressure / _rho : 0;
        if (bc.Type == BcType.PressureInlet)
        {
            double P = bc.Pressure / _rho, P0 = bc.TotalPressure / _rho;
            V = Math.Sqrt(Math.Max(2 * (P0 - P), 0));
            q[0] = P;
        }
        if (bc.Type == BcType.MassFlowInlet) { V = bc.MassFlux / _rho; q[0] = bc.Pressure / _rho; }
        q[1] = V * dir.X; q[2] = V * dir.Y;
    }

    public double FreestreamKinematicViscosity(BoundaryCondition bc) => _mat.Viscosity / _rho;

    public void Scales(ReadOnlySpan<double> qf, Span<double> qs, Span<double> ws)
    {
        double vref = Math.Max(Math.Sqrt(qf[1] * qf[1] + qf[2] * qf[2]), 1e-3);
        qs[0] = vref * vref; qs[1] = qs[2] = vref;
        for (int k = 0; k < 3; k++) ws[k] = qs[k];
    }

    public double UpdateRelaxation(ReadOnlySpan<double> w, ReadOnlySpan<double> dw, double relax) => relax;

    /// <summary>Вход: скорость из набегающего потока, давление изнутри; выход: давление задано.</summary>
    public bool FarfieldState(ReadOnlySpan<double> qf, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double vnf = qf[1] * n.X + qf[2] * n.Y;
        if (vnf < 0) { qb[1] = qf[1]; qb[2] = qf[2]; return true; }
        qb[0] = qf[0];
        return false;
    }

    public void VelocityInletState(BoundaryCondition bc, ReadOnlySpan<double> qf, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qb[1] = qf[1]; qb[2] = qf[2];
    }

    public void PressureOutletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb) =>
        qb[0] = bc.Pressure / _rho;

    public void NoSlipWallState(BoundaryCondition bc, ReadOnlySpan<double> qi, Span<double> qb) { qb[1] = 0; qb[2] = 0; }

    /// <summary>Вход по полному давлению: P изнутри, |V| = √(2(P0 − P)) по направлению потока (уравнение Бернулли).</summary>
    public void PressureInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double P0 = bc.TotalPressure / _rho, P = Math.Min(qi[0], P0);
        double V = Math.Sqrt(2 * (P0 - P));
        var dir = bc.Direction;
        if (Vec2.Dot(dir, n) > 0) dir = -n;
        qb[0] = P; qb[1] = V * dir.X; qb[2] = V * dir.Y;
    }

    /// <summary>Вход по расходу: P изнутри, |V| = G/ρ (нормальная составляющая равна заданной).</summary>
    public void MassFlowInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        var (dir, scale) = MassFlowVelocity.Direction(bc, n);
        double V = bc.MassFlux * scale / _rho;
        qb[1] = V * dir.X; qb[2] = V * dir.Y;
    }
}
