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
        double mu, double mut, WallHeat heat, Span<double> fv);

    /// <summary>Примитивные переменные течения в набегающем потоке/на входе по ГУ.</summary>
    void Freestream(BoundaryCondition bc, Span<double> q);
    /// <summary>Кинематическая вязкость набегающего потока (для турбулентных величин на входе).</summary>
    double FreestreamKinematicViscosity(BoundaryCondition bc);
    /// <summary>Масштабы примитивных и консервативных переменных (ограничитель, шаг конечных разностей).</summary>
    void Scales(ReadOnlySpan<double> qFree, Span<double> qScale, Span<double> wScale);
    /// <summary>
    /// Матрица псевдовременного члена в консервативных переменных (размер NFlow×NFlow, по строкам) с предобусловливанием
    /// для малых чисел Маха: Γ·(∂W/∂Q)⁻¹, где Γ — матрица Вайсса–Смита с опорной скоростью <paramref name="uRef"/>.
    /// false — предобусловливание не требуется (единичная матрица).
    /// </summary>
    bool PseudoTimeMatrix(ReadOnlySpan<double> q, double uRef, Span<double> m) => false;
    /// <summary>Спектральный радиус предобусловленной системы (для шага по псевдовремени); без предобусловливания — обычный.</summary>
    double PreconditionedSpectralRadius(ReadOnlySpan<double> q, double nx, double ny, double uRef) => SpectralRadius(q, nx, ny);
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

/// <summary>Как считается тепловой поток через грань.</summary>
public enum WallHeatMode
{
    /// <summary>По градиенту температуры (внутренние грани, изотермическая стенка, проницаемые границы).</summary>
    Computed,
    /// <summary>Заданный поток (теплоизоляция — ноль).</summary>
    Fixed,
    /// <summary>Теплопередача от внешней среды: q = h·(T_внеш − T_w) (условие Робена).</summary>
    Robin,
}

/// <summary>
/// Тепловое условие на граничной грани. <see cref="Q"/> — поток из стенки в газ, Вт/м² (Fixed);
/// <see cref="H"/>, <see cref="TExt"/> — коэффициент теплопередачи и внешняя температура (Robin).
/// </summary>
public readonly record struct WallHeat(WallHeatMode Mode, double Q = 0, double H = 0, double TExt = 0)
{
    public static readonly WallHeat Computed = new(WallHeatMode.Computed);
    public static readonly WallHeat Zero = new(WallHeatMode.Fixed);

    /// <summary>
    /// Поток из стенки в газ по температуре пристенной ячейки <paramref name="tInner"/> и проводимости
    /// k/dn между центром ячейки и стенкой. Для Robin температура стенки исключена: T_w = (kd·T_i + h·T_внеш)/(kd + h).
    /// </summary>
    public double Flux(double tInner, double kOverDn) => Mode switch
    {
        WallHeatMode.Fixed => Q,
        WallHeatMode.Robin => H * kOverDn / (kOverDn + H) * (TExt - tInner),
        _ => double.NaN,
    };
}

/// <summary>Данные для вязкого потока на грани: средние значения, градиенты всех переменных, вязкости.</summary>
public readonly ref struct ViscousFace
{
    public readonly ReadOnlySpan<double> Q, Gx, Gy;
    public readonly double Nx, Ny, Mu, MuT;
    /// <summary>Тепловое условие (для граничных граней стенок), иначе <see cref="WallHeat.Computed"/>.</summary>
    public readonly WallHeat Heat;
    /// <summary>Примитивные переменные пристенной ячейки и расстояние от её центра до грани (для условия Робена).</summary>
    public readonly ReadOnlySpan<double> QInner;
    public readonly double Dn;
    /// <summary>Радиус центра грани в осесимметричной постановке (0 — плоская задача): ∇·u дополняется v/r.</summary>
    public readonly double Radius;

    public ViscousFace(ReadOnlySpan<double> q, ReadOnlySpan<double> gx, ReadOnlySpan<double> gy,
        double nx, double ny, double mu, double mut, WallHeat heat, ReadOnlySpan<double> qInner = default, double dn = 0, double radius = 0)
    {
        Q = q; Gx = gx; Gy = gy; Nx = nx; Ny = ny; Mu = mu; MuT = mut; Heat = heat; QInner = qInner; Dn = dn; Radius = radius;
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
