using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

/// <summary>Тип решателя.</summary>
public enum SolverKind
{
    /// <summary>Сжимаемый, на основе плотности (Эйлер / Навье–Стокс / RANS), неявный LU-SGS.</summary>
    DensityBased,
    /// <summary>Несжимаемый (метод искусственной сжимаемости), неявный LU-SGS.</summary>
    PressureBasedIncompressible,
}

public enum ViscousModel { Inviscid, Laminar, SpalartAllmaras }

public enum FluxScheme { Roe, Rusanov }

public enum SpatialOrder { First, Second }

public enum TimeScheme { ImplicitGmres, ImplicitLuSgs, ExplicitRungeKutta }

public enum LimiterKind { None, Venkatakrishnan, Barth }

public enum BcType
{
    Wall,
    PressureFarfield,
    VelocityInlet,
    PressureOutlet,
    Symmetry,
    /// <summary>Внутренняя поверхность (не используется на внешних гранях).</summary>
    Interior,
}

public enum ViscosityLaw { Constant, Sutherland }

/// <summary>Материал (газ или несжимаемая жидкость).</summary>
public sealed class Material
{
    public string Name { get; set; } = "air";
    public double Gamma { get; set; } = 1.4;
    /// <summary>Газовая постоянная, Дж/(кг·К).</summary>
    public double R { get; set; } = 287.05;
    public ViscosityLaw ViscosityLaw { get; set; } = ViscosityLaw.Sutherland;
    /// <summary>Динамическая вязкость (Па·с) для закона Constant и опорная μ0 для Сазерленда.</summary>
    public double Viscosity { get; set; } = 1.7894e-5;
    public double SutherlandT0 { get; set; } = 273.11;
    public double SutherlandS { get; set; } = 110.56;
    public double SutherlandMu0 { get; set; } = 1.716e-5;
    public double Prandtl { get; set; } = 0.72;
    public double TurbulentPrandtl { get; set; } = 0.9;
    /// <summary>Плотность для несжимаемого решателя, кг/м³.</summary>
    public double Density { get; set; } = 1.225;

    public double Cp => Gamma * R / (Gamma - 1);

    public double Mu(double T) => ViscosityLaw == ViscosityLaw.Constant
        ? Viscosity
        : SutherlandMu0 * Math.Pow(T / SutherlandT0, 1.5) * (SutherlandT0 + SutherlandS) / (T + SutherlandS);
}

/// <summary>Граничное условие на зоне граней.</summary>
public sealed class BoundaryCondition
{
    public string Zone { get; set; } = "";
    public BcType Type { get; set; } = BcType.Wall;
    /// <summary>Число Маха (дальнее поле).</summary>
    public double Mach { get; set; } = 0.5;
    /// <summary>Статическое давление, Па (избыточное для несжимаемого).</summary>
    public double Pressure { get; set; } = 101325;
    /// <summary>Статическая температура, К.</summary>
    public double Temperature { get; set; } = 288.15;
    /// <summary>Модуль скорости, м/с (вход по скорости).</summary>
    public double Velocity { get; set; } = 10;
    /// <summary>Направление потока (угол к оси x), градусы.</summary>
    public double FlowAngleDeg { get; set; } = 0;
    /// <summary>Отношение турбулентной вязкости μt/μ на входе.</summary>
    public double TurbViscosityRatio { get; set; } = 3;
    /// <summary>Скольжение для стенки (true — стенка без трения).</summary>
    public bool SlipWall { get; set; } = false;
    /// <summary>Изотермическая стенка: температура, К; NaN — адиабатическая.</summary>
    public double WallTemperature { get; set; } = double.NaN;

    public Vec2 Direction => new(Math.Cos(FlowAngleDeg * Math.PI / 180), Math.Sin(FlowAngleDeg * Math.PI / 180));

    public BoundaryCondition Clone() => (BoundaryCondition)MemberwiseClone();
}

/// <summary>Опорные величины для коэффициентов (аналог Reference Values).</summary>
public sealed class ReferenceValues
{
    public double Area { get; set; } = 1;   // для 2D — хорда × 1 м
    public double Length { get; set; } = 1;
    public double Velocity { get; set; } = 170;
    public double Density { get; set; } = 1.225;
    public double Pressure { get; set; } = 101325;
    public Vec2 MomentCenter { get; set; } = new(0.25, 0);
    /// <summary>Направление подъёмной силы — перпендикуляр к потоку, угол потока, градусы.</summary>
    public double FlowAngleDeg { get; set; } = 0;
    public double DynamicPressure => 0.5 * Density * Velocity * Velocity;
}

/// <summary>Методы решения (аналог Solution Methods).</summary>
public sealed class SolutionMethods
{
    public FluxScheme Flux { get; set; } = FluxScheme.Roe;
    public SpatialOrder Order { get; set; } = SpatialOrder.Second;
    public LimiterKind Limiter { get; set; } = LimiterKind.Venkatakrishnan;
    public double VenkatK { get; set; } = 5;
    /// <summary>Поправка схемы Роу для малых чисел Маха (Рипер): без неё при M &lt; 0.3 завышается сопротивление давления.</summary>
    public bool LowMachCorrection { get; set; } = true;
    /// <summary>Порядок для уравнения турбулентности.</summary>
    public SpatialOrder TurbulenceOrder { get; set; } = SpatialOrder.First;
}

/// <summary>Параметры управления (аналог Solution Controls).</summary>
public sealed class SolutionControls
{
    public TimeScheme TimeScheme { get; set; } = TimeScheme.ImplicitGmres;
    public int GmresRestart { get; set; } = 30;
    public int GmresMaxIterations { get; set; } = 30;
    public double GmresTolerance { get; set; } = 0.05;
    /// <summary>
    /// Безматричный Ньютон–Крылов: GMRES умножает на точный якобиан второго порядка (конечные разности невязки),
    /// якобиан первого порядка — только предобуславливатель. Устойчивее при большом CFL, особенно на треугольных сетках.
    /// </summary>
    public bool MatrixFree { get; set; } = true;
    /// <summary>Число симметричных проходов Гаусса–Зейделя неявной схемы.</summary>
    public int ImplicitSweeps { get; set; } = 4;
    public double Cfl { get; set; } = 5;
    public double CflMax { get; set; } = 50;
    /// <summary>Множитель роста CFL за итерацию.</summary>
    public double CflRamp { get; set; } = 1.05;
    /// <summary>Число итераций первого порядка перед переходом ко второму.</summary>
    public int FirstOrderIterations { get; set; } = 50;
    /// <summary>Коэффициент искусственной сжимаемости β/U² (несжимаемый решатель).</summary>
    public double ArtificialCompressibility { get; set; } = 3;
    /// <summary>Нижняя релаксация (0..1] шага по псевдовремени.</summary>
    public double UnderRelaxation { get; set; } = 1.0;
}

/// <summary>Полная постановка задачи.</summary>
public sealed class FlowSetup
{
    public SolverKind Solver { get; set; } = SolverKind.DensityBased;
    public ViscousModel Viscous { get; set; } = ViscousModel.Inviscid;
    public Material Material { get; set; } = new();
    public List<BoundaryCondition> Boundaries { get; set; } = new();
    public ReferenceValues Reference { get; set; } = new();
    public SolutionMethods Methods { get; set; } = new();
    public SolutionControls Controls { get; set; } = new();
    /// <summary>Критерий сходимости по нормированным невязкам.</summary>
    public double ConvergenceCriterion { get; set; } = 1e-6;
    /// <summary>
    /// Сходимость по силам (0 — не используется): расчёт останавливается, когда за последние
    /// <see cref="ForceWindow"/> итераций размах Cl и Cd не превышает этой доли их величины.
    /// </summary>
    public double ForceTolerance { get; set; }
    /// <summary>Окно (число итераций) для проверки сходимости по силам.</summary>
    public int ForceWindow { get; set; } = 50;
    /// <summary>Зоны, по которым считаются силы (пусто — все стенки).</summary>
    public List<string> ForceZones { get; set; } = new();

    public BoundaryCondition? Bc(string zone) => Boundaries.FirstOrDefault(b => b.Zone == zone);

    /// <summary>Заполнить ГУ по умолчанию по именам зон.</summary>
    public void AutoAssign(IEnumerable<string> zones)
    {
        foreach (var z in zones)
        {
            if (Bc(z) != null) continue;
            var n = z.ToLowerInvariant();
            var t = n.Contains("far") ? BcType.PressureFarfield
                : n.Contains("inlet") ? BcType.VelocityInlet
                : n.Contains("outlet") ? BcType.PressureOutlet
                : n.Contains("sym") || n == "top" || n == "bottom" ? BcType.Symmetry
                : BcType.Wall;
            Boundaries.Add(new BoundaryCondition { Zone = z, Type = t });
        }
    }

    /// <summary>Опорные величины по условиям дальнего поля / входа.</summary>
    public void ComputeReferenceFrom(BoundaryCondition bc)
    {
        if (Solver == SolverKind.DensityBased)
        {
            double rho = bc.Pressure / (Material.R * bc.Temperature);
            double c = Math.Sqrt(Material.Gamma * Material.R * bc.Temperature);
            Reference.Density = rho;
            Reference.Velocity = bc.Type == BcType.VelocityInlet ? bc.Velocity : bc.Mach * c;
            Reference.Pressure = bc.Pressure;
        }
        else
        {
            Reference.Density = Material.Density;
            Reference.Velocity = bc.Velocity;
            Reference.Pressure = bc.Pressure;
        }
        Reference.FlowAngleDeg = bc.FlowAngleDeg;
    }
}
