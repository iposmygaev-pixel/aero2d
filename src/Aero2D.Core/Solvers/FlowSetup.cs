using Aero2D.Core.Aeroelastic;
using Aero2D.Core.Conjugate;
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

/// <summary>Модель вязкости; <c>TransitionSst</c> — k-ω SST с моделью перехода γ–Re_θt (Лэнгтри–Ментер).</summary>
public enum ViscousModel { Inviscid, Laminar, SpalartAllmaras, KOmegaSst, TransitionSst, KEpsilon }

/// <summary>
/// Обработка течения у стенки в моделях турбулентности: разрешение вязкого подслоя (сетка с y⁺ ≈ 1) или пристенные
/// функции (y⁺ ≈ 30–300): напряжение трения по закону стенки Сполдинга, ω и ε в пристенной ячейке — по нему же.
/// </summary>
public enum WallTreatment { Resolved, WallFunctions }

/// <summary>
/// Вариант модели k-ε: низкорейнольдсовая Абэ–Кондо–Нагано (до стенки, y⁺ ≈ 1); стандартная высокорейнольдсовая
/// (Launder–Spalding, 1974; C_μ = 0.09, C_ε1 = 1.44, C_ε2 = 1.92, σ_k = 1.0, σ_ε = 1.3) или реализуемая (Shih и др., 1995;
/// переменный C_μ, порождение ε по модулю деформаций) — обе всегда с пристенными функциями.
/// </summary>
public enum KEpsilonVariant { LowReynolds, Standard, Realizable }

public enum FluxScheme { Roe, Rusanov, AusmPlusUp, Hllc }

public enum SpatialOrder { First, Second }

public enum TimeScheme { ImplicitGmres, ImplicitLuSgs, ExplicitRungeKutta }

/// <summary>
/// Уровень заполнения неполного разложения ILU(k) предобуславливателя GMRES. Авто: ILU(1) для уравнений Эйлера
/// и ламинарных течений; с моделью турбулентности — ILU(0) на переходном этапе, затем ILU(1) (стационарный расчёт).
/// </summary>
public enum IluFillLevel { Auto, Ilu0, Ilu1, Ilu2, Ilu3 }

public enum LimiterKind { None, Venkatakrishnan, Barth }

/// <summary>Шаблон МНК-градиента: авто (треугольники — по узлам), по граням, по узлам.</summary>
public enum GradientStencil { Auto, Faces, Nodes }

public enum BcType
{
    Wall,
    PressureFarfield,
    VelocityInlet,
    PressureOutlet,
    Symmetry,
    /// <summary>Вход по полному давлению и полной температуре (направление — угол потока).</summary>
    PressureInlet,
    /// <summary>Сверхзвуковой вход: все параметры потока заданы (сжимаемый решатель).</summary>
    SupersonicInlet,
    /// <summary>Вход с заданным массовым расходом на единицу площади (плотностью потока массы) и полной температурой.</summary>
    MassFlowInlet,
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
    /// <summary>
    /// Удельная теплоёмкость cp для уравнения энергии несжимаемого решателя, Дж/(кг·К) (по умолчанию — воздух;
    /// вода — 4182). Сжимаемый решатель берёт cp = γR/(γ − 1).
    /// </summary>
    public double SpecificHeat { get; set; } = 1004.675;
    /// <summary>
    /// Коэффициент объёмного теплового расширения β, 1/К, для плавучести в приближении Буссинеска
    /// (по умолчанию — воздух при 20 °C, 1/T ≈ 3.41·10⁻³; вода при 20 °C — 2.07·10⁻⁴).
    /// </summary>
    public double ThermalExpansion { get; set; } = 3.41e-3;

    public double Cp => Gamma * R / (Gamma - 1);

    public double Mu(double T) => ViscosityLaw == ViscosityLaw.Constant
        ? Viscosity
        : SutherlandMu0 * Math.Pow(T / SutherlandT0, 1.5) * (SutherlandT0 + SutherlandS) / (T + SutherlandS);
}

/// <summary>Тепловое условие на стенке (сжимаемый вязкий решатель).</summary>
public enum WallThermal
{
    /// <summary>Теплоизолированная стенка: тепловой поток равен нулю.</summary>
    Adiabatic,
    /// <summary>Заданная температура стенки.</summary>
    Temperature,
    /// <summary>Заданный тепловой поток из стенки в газ, Вт/м².</summary>
    HeatFlux,
    /// <summary>
    /// Теплоотдача через стенку наружу: q = (T_внеш − T_w)/(1/h + δ/λ) — стенка толщиной δ с теплопроводностью λ
    /// и коэффициентом теплоотдачи h с внешней стороны (сопряжённый теплообмен в приближении тонкой стенки).
    /// </summary>
    Convection,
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
    /// <summary>Интенсивность турбулентности на входе, % (модель k-ω SST).</summary>
    public double TurbIntensity { get; set; } = 0.1;
    /// <summary>Скольжение для стенки (true — стенка без трения).</summary>
    public bool SlipWall { get; set; } = false;
    /// <summary>Изотермическая стенка: температура, К; NaN — не задана.</summary>
    public double WallTemperature { get; set; } = double.NaN;

    private WallThermal? _thermal;
    /// <summary>
    /// Тепловое условие на стенке. Если не задано явно (проекты прежних версий), определяется по
    /// <see cref="WallTemperature"/>: задана — изотермическая, нет — адиабатическая.
    /// </summary>
    public WallThermal Thermal
    {
        get => _thermal ?? (double.IsNaN(WallTemperature) ? WallThermal.Adiabatic : WallThermal.Temperature);
        set => _thermal = value;
    }
    /// <summary>Тепловой поток из стенки в газ, Вт/м² (отрицательный — охлаждение газа).</summary>
    public double WallHeatFlux { get; set; } = 1000;
    /// <summary>Коэффициент теплоотдачи с внешней стороны стенки, Вт/(м²·К).</summary>
    public double HeatTransferCoefficient { get; set; } = 100;
    /// <summary>Температура среды с внешней стороны стенки, К.</summary>
    public double ExternalTemperature { get; set; } = 288.15;
    /// <summary>Толщина стенки, м (0 — без термического сопротивления стенки).</summary>
    public double WallThickness { get; set; } = 0;
    /// <summary>Теплопроводность материала стенки, Вт/(м·К).</summary>
    public double WallConductivity { get; set; } = 16;

    /// <summary>Эффективный коэффициент теплопередачи от наружной среды до поверхности стенки: 1/(1/h + δ/λ).</summary>
    public double EffectiveHeatTransfer =>
        1 / (1 / HeatTransferCoefficient + (WallThickness > 0 ? WallThickness / WallConductivity : 0));
    /// <summary>Скорость движения стенки, м/с (0 — неподвижная). Учитывается касательная составляющая.</summary>
    public double WallSpeed { get; set; } = 0;
    /// <summary>Направление движения стенки (угол к оси x), градусы.</summary>
    public double WallAngleDeg { get; set; } = 0;
    /// <summary>Полное давление, Па (вход по давлению; для несжимаемого — избыточное).</summary>
    public double TotalPressure { get; set; } = 101325;
    /// <summary>Полная температура, К (вход по давлению).</summary>
    public double TotalTemperature { get; set; } = 288.15;
    /// <summary>Плотность потока массы через границу G = ρ·Vn, кг/(с·м²) (вход по расходу).</summary>
    public double MassFlux { get; set; } = 10;

    /// <summary>Вектор скорости стенки.</summary>
    public Vec2 WallVelocity => WallSpeed == 0 ? new Vec2(0, 0)
        : new(WallSpeed * Math.Cos(WallAngleDeg * Math.PI / 180), WallSpeed * Math.Sin(WallAngleDeg * Math.PI / 180));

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
    /// <summary>Опорная температура, К (числа Нуссельта и Стантона).</summary>
    public double Temperature { get; set; } = 288.15;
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
    /// <summary>
    /// Шаблон МНК-градиента и ограничителя: соседи по граням или по узлам. У треугольника всего три соседа по граням —
    /// ограничитель срезает гладкие экстремумы (занижение Cl в трансзвуке), а на мелкой сетке «дрожит» и держит невязку.
    /// Авто: треугольники — по узлам, четырёхугольники (C/O-сетки, призматические слои) — по граням.
    /// </summary>
    public GradientStencil Stencil { get; set; } = GradientStencil.Auto;
    /// <summary>
    /// Замораживать ограничитель при застое невязки (стационарный расчёт второго порядка): значения ограничителя
    /// в ячейках перестают пересчитываться, и невязка сходится дальше уровня, на котором её держит «дрожание» ограничителя у скачков.
    /// </summary>
    public bool FreezeLimiter { get; set; } = true;
    /// <summary>
    /// Заморозка ограничителя допускается, когда сумма невязок уравнений течения ниже этого уровня. Многоэлементным
    /// профилям (щели, острые кромки) нужен уровень выше: невязку у кромок «дрожание» ограничителя держит около 3·10⁻².
    /// </summary>
    public double FreezeLimiterBelow { get; set; } = 1e-2;
    /// <summary>Поправка схемы Роу для малых чисел Маха (Рипер): без неё при M &lt; 0.3 завышается сопротивление давления.</summary>
    public bool LowMachCorrection { get; set; } = true;
    /// <summary>
    /// Поддерживающие члены модели k-ω SST (вариант SST-sust): турбулентность набегающего потока не вырождается до тела.
    /// По умолчанию выключены: при малой турбулентности набегающего потока (μt/μ ≈ 0.01, как в NASA TMR) у SST-sust есть
    /// устойчивое ламинарное решение, и расчёт профиля может к нему прийти; эталоны TMR получены стандартным SST.
    /// </summary>
    public bool SstSustainingTerms { get; set; }
    /// <summary>
    /// Поддерживающие члены модели k-ε: k и ε набегающего потока не затухают до тела. По умолчанию включены —
    /// низкорейнольдсовой k-ε турбулентность набегающего потока нужна для перехода пограничного слоя.
    /// </summary>
    public bool KEpsilonSustainingTerms { get; set; } = true;
    /// <summary>
    /// Поправка дальнего поля на циркуляцию (стационарный расчёт, сжимаемый и несжимаемый): набегающий поток на внешней границе
    /// берётся из поля точечного вихря с циркуляцией по текущей подъёмной силе. Без неё при границе в 20 хордах
    /// Cl занижен на несколько процентов.
    /// </summary>
    public bool FarfieldVortex { get; set; } = true;
    /// <summary>Порядок для уравнения турбулентности.</summary>
    public SpatialOrder TurbulenceOrder { get; set; } = SpatialOrder.First;
}

public enum TimeOrder { FirstOrder, SecondOrder }

/// <summary>
/// Нестационарный расчёт методом двойного шага по времени: физическое время — неявная схема
/// BDF1/BDF2, на каждом шаге — внутренние итерации по псевдовремени тем же неявным решателем.
/// </summary>
public sealed class UnsteadySettings
{
    public bool Enabled { get; set; }
    /// <summary>Шаг по физическому времени, с.</summary>
    public double TimeStep { get; set; } = 0.01;
    /// <summary>Число шагов по времени за один запуск.</summary>
    public int Steps { get; set; } = 200;
    /// <summary>Наибольшее число внутренних итераций на шаг.</summary>
    public int InnerIterations { get; set; } = 20;
    /// <summary>Внутренние итерации прекращаются, когда невязка уменьшилась в 1/InnerTolerance раз.</summary>
    public double InnerTolerance { get; set; } = 1e-3;
    public TimeOrder Order { get; set; } = TimeOrder.SecondOrder;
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
    /// <summary>
    /// Уровень заполнения неполного разложения ILU(k) предобуславливателя. Заполнение уровня 1 (блоки между соседями
    /// соседей) делает предобуславливатель ближе к точному обращению на вытянутых ячейках и при большом CFL:
    /// без модели турбулентности расчёт быстрее на 10–40 %. С моделью турбулентности ILU(1) меняет путь установления
    /// (на k-ω SST — вплоть до застревания в ламинарном состоянии), поэтому «Авто» берёт для RANS ILU(0).
    /// </summary>
    public IluFillLevel PreconditionerFill { get; set; } = IluFillLevel.Auto;

    /// <summary>Уровень k разложения ILU(k) для течения без (false) или с (true) моделью турбулентности.</summary>
    public int IluFillFor(bool turbulent) => PreconditionerFill == IluFillLevel.Auto ? (turbulent ? 0 : 1) : (int)PreconditionerFill - 1;
    /// <summary>
    /// Порядок исключения ILU по линиям сильной связи (цепочки вытянутых ячеек пограничного слоя и следа идут подряд):
    /// предобуславливатель близок к неявному решателю по линиям, GMRES сходится быстрее на сетках с y⁺ ≈ 1. Применяется при M∞ &lt; 0.5.
    /// </summary>
    public bool LineOrdering { get; set; } = true;
    /// <summary>
    /// Многосеточный (агломерационный) предобуславливатель GMRES: ILU(0) — сглаживатель, грубые уровни гасят
    /// глобальные составляющие ошибки. Экспериментальный: на RANS-сетках с y⁺ ≈ 1 V-цикл дороже, а нелинейная
    /// сходимость не лучше, чем с одним ILU по линиям, поэтому по умолчанию выключен.
    /// </summary>
    public bool Multigrid { get; set; } = false;
    /// <summary>
    /// Предобусловливание по малым числам Маха (Вайсс–Смит) в псевдовремени, стационарный расчёт сжимаемого течения.
    /// Решение не меняется; при M &lt; 0.3 система лучше обусловлена и допускает большие CFL. Включается при M∞ &lt; 0.5.
    /// </summary>
    public bool LowMachPreconditioning { get; set; } = true;
    /// <summary>
    /// Сколько шагов Ньютона подряд можно использовать один предобуславливатель (якобиан первого порядка и его ILU),
    /// когда CFL достиг наибольшего, а GMRES сходится: оператор GMRES (безматричный, второго порядка) остаётся точным,
    /// устаревает только предобуславливатель. 1 — пересчитывать на каждом шаге.
    /// </summary>
    public int PreconditionerReuse { get; set; } = 1;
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
    /// <summary>
    /// Число потоков решателя: 0 — все логические ядра. Сборка якобиана, ILU, GMRES и невязка выполняются
    /// параллельно; результат от числа потоков не зависит (побитово).
    /// </summary>
    public int Threads { get; set; }
}

/// <summary>Полная постановка задачи.</summary>
public sealed class FlowSetup
{
    public SolverKind Solver { get; set; } = SolverKind.DensityBased;
    public ViscousModel Viscous { get; set; } = ViscousModel.Inviscid;
    /// <summary>
    /// Модель SA-neg (Allmaras, Johnson, Spalart, 2012): ν̃ может становиться отрицательной (μt = 0), уравнение для
    /// ν̃ &lt; 0 изменено так, что решение остаётся устойчивым, а S̃ не обрезается грубо. Устойчивее стандартной SA
    /// при больших CFL и на грубых сетках; при ν̃ ≥ 0 совпадает с ней.
    /// </summary>
    public bool SaNegative { get; set; }
    /// <summary>
    /// Поправка на вращение и кривизну линий тока SA-RC (Shur, Strelets, Travin, Spalart, 2000): порождение умножается
    /// на f_r1(r*, r̃). Снижает μt в вихрях и на выпуклых поверхностях, повышает на вогнутых.
    /// </summary>
    public bool SaRotationCurvature { get; set; }
    /// <summary>
    /// Обработка у стенки для SA, k-ω SST и k-ε: разрешение подслоя (y⁺ ≈ 1) или пристенные функции (y⁺ ≈ 30–300).
    /// Модель перехода γ–Re_θt всегда разрешает подслой, стандартная k-ε всегда работает с пристенными функциями.
    /// </summary>
    public WallTreatment WallTreatment { get; set; } = WallTreatment.Resolved;
    /// <summary>Вариант модели k-ε: низкорейнольдсовая (до стенки) или стандартная (с пристенными функциями).</summary>
    public KEpsilonVariant KEpsilonVariant { get; set; } = KEpsilonVariant.LowReynolds;
    /// <summary>
    /// Пристенные функции действуют: SA или k-ω SST с выбранными пристенными функциями или высокорейнольдсовая k-ε
    /// (стандартная, реализуемая). Низкорейнольдсовая k-ε и модель перехода всегда разрешают подслой.
    /// </summary>
    [System.Text.Json.Serialization.JsonIgnore]
    public bool WallFunctionsActive => Viscous is ViscousModel.SpalartAllmaras or ViscousModel.KOmegaSst
        && WallTreatment == WallTreatment.WallFunctions || HighReKEpsilon;
    /// <summary>Высокорейнольдсовая модель k-ε (стандартная или реализуемая) — с пристенными функциями.</summary>
    [System.Text.Json.Serialization.JsonIgnore]
    public bool HighReKEpsilon => Viscous == ViscousModel.KEpsilon && KEpsilonVariant != KEpsilonVariant.LowReynolds;
    /// <summary>Выбор обработки у стенки доступен: SA или k-ω SST (у k-ε она задаётся вариантом модели).</summary>
    [System.Text.Json.Serialization.JsonIgnore]
    public bool WallTreatmentSelectable => Viscous is ViscousModel.SpalartAllmaras or ViscousModel.KOmegaSst;
    /// <summary>
    /// Осесимметричная постановка: ось симметрии — ось x (y = 0), y — радиус. Потоки через грани и объёмы ячеек
    /// берутся с весом r, в уравнение радиального импульса добавляются давление и окружное напряжение;
    /// силы, расходы и тепловые потоки — на полный оборот (2π). Только сжимаемый решатель; сетка — в полуплоскости y ≥ 0.
    /// </summary>
    public bool Axisymmetric { get; set; }
    /// <summary>
    /// Уравнение энергии в несжимаемом решателе: перенос температуры как пассивного скаляра
    /// ∂T/∂t + ∇·(uT) = ∇·((ν/Pr + νt/Prt)∇T) с тепловыми условиями на стенках (температура, поток, теплоотдача).
    /// Плотность и вязкость от температуры не зависят. Сжимаемый решатель решает уравнение энергии всегда.
    /// </summary>
    public bool EnergyEquation { get; set; }
    /// <summary>
    /// Плавучесть в приближении Буссинеска (несжимаемый решатель с уравнением энергии): в уравнениях импульса
    /// источник −β·(T − T₀)·g, плотность в остальном постоянна. Давление — без гидростатической части ρ₀g·x.
    /// </summary>
    public bool Buoyancy { get; set; }
    /// <summary>Ускорение свободного падения g, м/с² (вектор; по умолчанию вниз по оси y).</summary>
    public Vec2 Gravity { get; set; } = new(0, -9.81);
    /// <summary>
    /// Опорная температура T₀ приближения Буссинеска, К; NaN — середина между наименьшей и наибольшей температурой
    /// в граничных условиях.
    /// </summary>
    public double BuoyancyReferenceTemperature { get; set; } = double.NaN;
    /// <summary>Плавучесть действует: включена, несжимаемый решатель, уравнение энергии.</summary>
    [System.Text.Json.Serialization.JsonIgnore]
    public bool BuoyancyActive => Buoyancy && Solver == SolverKind.PressureBasedIncompressible && EnergyEquation;

    /// <summary>
    /// Наименьшая и наибольшая температура в граничных условиях (стенки с заданной температурой, внешняя температура
    /// теплоотдачи, входы, выходы); NaN — температур нет.
    /// </summary>
    public (double Min, double Max) BoundaryTemperatureRange()
    {
        double lo = double.MaxValue, hi = double.MinValue;
        void Add(double t) { if (double.IsFinite(t)) { lo = Math.Min(lo, t); hi = Math.Max(hi, t); } }
        foreach (var b in Boundaries)
        {
            if (b.Type == BcType.Wall)
            {
                if (b.Thermal == WallThermal.Temperature) Add(b.WallTemperature);
                else if (b.Thermal == WallThermal.Convection) Add(b.ExternalTemperature);
            }
            else if (b.Type is BcType.PressureInlet or BcType.MassFlowInlet) Add(b.TotalTemperature);
            else if (b.Type != BcType.Symmetry && b.Type != BcType.Interior) Add(b.Temperature);
        }
        return hi >= lo ? (lo, hi) : (double.NaN, double.NaN);
    }

    /// <summary>
    /// Опорная температура Буссинеска T₀ и перепад ΔT (по граничным условиям; не меньше 1 К). Без температур в
    /// граничных условиях T₀ = опорная температура задачи.
    /// </summary>
    public (double T0, double DeltaT) BuoyancyTemperatures()
    {
        var (lo, hi) = BoundaryTemperatureRange();
        double t0 = double.IsFinite(BuoyancyReferenceTemperature) ? BuoyancyReferenceTemperature
            : double.IsFinite(lo) ? 0.5 * (lo + hi) : Reference.Temperature;
        return (t0, double.IsFinite(lo) ? Math.Max(hi - lo, 1) : 1);
    }

    /// <summary>
    /// Масштаб скорости естественной конвекции U = √(|g|·β·ΔT·L) (L — опорная длина), м/с.
    /// </summary>
    public double BuoyancyVelocity()
    {
        double g = Gravity.Length, dt = BuoyancyTemperatures().DeltaT;
        return Math.Sqrt(Math.Max(g * Material.ThermalExpansion * dt * Reference.Length, 0));
    }

    /// <summary>
    /// Число Рэлея Ra = |g|·β·ΔT·L³/(ν·a), a = ν/Pr, и число Прандтля (несжимаемая жидкость, L — опорная длина).
    /// </summary>
    public (double Ra, double Pr) RayleighNumber()
    {
        double nu = Material.Viscosity / Material.Density, pr = Material.Prandtl, L = Reference.Length;
        double g = Gravity.Length, dt = BuoyancyTemperatures().DeltaT;
        return (g * Material.ThermalExpansion * dt * L * L * L / (nu * nu / pr), pr);
    }
    /// <summary>Уравнение энергии решается: всегда в сжимаемом решателе, по выбору — в несжимаемом.</summary>
    [System.Text.Json.Serialization.JsonIgnore] public bool SolvesEnergy => Solver == SolverKind.DensityBased || EnergyEquation;
    /// <summary>Течение турбулентное (RANS): SA, SST, SST с моделью перехода или k-ε.</summary>
    [System.Text.Json.Serialization.JsonIgnore] public bool IsTurbulent => Viscous is ViscousModel.SpalartAllmaras or ViscousModel.KOmegaSst or ViscousModel.TransitionSst or ViscousModel.KEpsilon;
    /// <summary>Двухпараметрическая модель с уравнением k (SST, SST с переходом, k-ε): на входе задаётся интенсивность турбулентности.</summary>
    [System.Text.Json.Serialization.JsonIgnore] public bool HasKineticEnergy => Viscous is ViscousModel.KOmegaSst or ViscousModel.TransitionSst or ViscousModel.KEpsilon;
    /// <summary>Модель семейства k-ω SST (с переходом или без).</summary>
    [System.Text.Json.Serialization.JsonIgnore] public bool IsSst => Viscous is ViscousModel.KOmegaSst or ViscousModel.TransitionSst;
    /// <summary>
    /// Ограничитель не обязателен: сжимаемый вязкий расчёт второго порядка обтекания тела (дальнее поле, M∞ &lt; 0.3) —
    /// скачков нет, а в пограничном слое ограничитель работает как лишняя диссипация. Если невязка застывает и он
    /// замораживается, ответ зависит от момента заморозки (щелевой закрылок, SA: Cl 2.69 или 2.76 в зависимости
    /// от предобуславливателя); без ограничителя решение единственно и сходится до машинной точности (Cl 2.617).
    /// </summary>
    [System.Text.Json.Serialization.JsonIgnore]
    public bool LimiterOptional => Solver == SolverKind.DensityBased && Viscous != ViscousModel.Inviscid
        && Methods.Order == SpatialOrder.Second && Methods.Limiter != LimiterKind.None
        && Boundaries.Any(b => b.Type == BcType.PressureFarfield)
        && Boundaries.All(b => b.Type is BcType.Wall or BcType.Symmetry or BcType.PressureOutlet or BcType.Interior
                               || b.Type == BcType.PressureFarfield && b.Mach < 0.3);
    public Material Material { get; set; } = new();
    public List<BoundaryCondition> Boundaries { get; set; } = new();
    public ReferenceValues Reference { get; set; } = new();
    public SolutionMethods Methods { get; set; } = new();
    public SolutionControls Controls { get; set; } = new();
    /// <summary>Нестационарный расчёт (двойной шаг по времени).</summary>
    public UnsteadySettings Unsteady { get; set; } = new();
    /// <summary>Движение тела (качание, вертикальные колебания) в нестационарном расчёте.</summary>
    public MotionSettings Motion { get; set; } = new();
    /// <summary>Аэроупругость: профиль с двумя степенями свободы (изгиб и кручение) на пружинах.</summary>
    public AeroelasticSettings Aeroelastic { get; set; } = new();
    /// <summary>Твёрдые тела внутри стенок: теплопроводность и сопряжённый теплообмен с газом.</summary>
    public List<SolidZone> Solids { get; set; } = new();
    /// <summary>Тело движется (заданное движение или аэроупругий отклик): расчёт в подвижной системе координат.</summary>
    [System.Text.Json.Serialization.JsonIgnore]
    public bool BodyMoves => Motion.Enabled || Aeroelastic.Enabled;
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
    /// <summary>Зонды: точки, в которых значение выражения записывается после каждой итерации (шага по времени).</summary>
    public List<Post.ProbeSpec> Probes { get; set; } = new();
    /// <summary>Пользовательские поля (калькулятор полей): доступны в контурах, графиках, зондах и интегралах.</summary>
    public List<Post.CustomField> CustomFields { get; set; } = new();

    public BoundaryCondition? Bc(string zone) => Boundaries.FirstOrDefault(b => b.Zone == zone);

    /// <summary>
    /// Проверка постановки до расчёта: недопустимые свойства газа, граничные условия зон <paramref name="zones"/>
    /// (null — всех заданных), параметры решателя. Пустой список — всё допустимо. Без проверки такие ошибки
    /// проявлялись как «Решение разошлось…» с советом уменьшить CFL или как молча неверный результат.
    /// </summary>
    public List<string> Validate(IEnumerable<string>? zones = null)
    {
        var e = new List<string>();
        void Need(bool ok, string msg) { if (!ok) e.Add(msg); }
        static bool Pos(double x) => x > 0 && double.IsFinite(x);
        bool compressible = Solver == SolverKind.DensityBased;
        bool turbulent = IsTurbulent;
        var m = Material;
        if (compressible)
        {
            Need(m.Gamma > 1 && double.IsFinite(m.Gamma), "Показатель адиабаты γ должен быть больше 1");
            Need(Pos(m.R), "Газовая постоянная R должна быть положительной");
        }
        else
        {
            Need(Pos(m.Density), "Плотность жидкости должна быть положительной");
            if (EnergyEquation) Need(Pos(m.SpecificHeat), "Удельная теплоёмкость cp должна быть положительной");
        }
        if (Buoyancy)
        {
            Need(!compressible && EnergyEquation, "Плавучесть (Буссинеск) — только в несжимаемом решателе с уравнением энергии");
            Need(Pos(m.ThermalExpansion), "Коэффициент теплового расширения β должен быть положительным");
            Need(double.IsFinite(Gravity.X) && double.IsFinite(Gravity.Y) && Gravity.Length > 0, "Ускорение свободного падения g должно быть ненулевым");
            Need(double.IsNaN(BuoyancyReferenceTemperature) || Pos(BuoyancyReferenceTemperature), "Опорная температура T₀ должна быть положительной");
        }
        if (Viscous != ViscousModel.Inviscid)
        {
            if (m.ViscosityLaw == ViscosityLaw.Constant) Need(Pos(m.Viscosity), "Вязкость должна быть положительной");
            else
            {
                Need(Pos(m.SutherlandMu0) && Pos(m.SutherlandT0), "Закон Сазерленда: μ₀ и T₀ должны быть положительными");
                Need(m.SutherlandS >= 0, "Закон Сазерленда: постоянная S не может быть отрицательной");
            }
            Need(Pos(m.Prandtl), "Число Прандтля должно быть положительным");
            if (turbulent) Need(Pos(m.TurbulentPrandtl), "Турбулентное число Прандтля должно быть положительным");
        }

        var set = zones?.ToHashSet();
        foreach (var b in Boundaries.Where(b => set == null || set.Contains(b.Zone)))
        {
            string z = $"Зона «{b.Zone}»: ";
            bool inflow = b.Type is BcType.PressureFarfield or BcType.VelocityInlet or BcType.PressureInlet or BcType.SupersonicInlet or BcType.MassFlowInlet;
            if (compressible)
            {
                if (b.Type is BcType.PressureFarfield or BcType.PressureOutlet or BcType.PressureInlet or BcType.SupersonicInlet or BcType.MassFlowInlet)
                    Need(Pos(b.Pressure), z + "статическое давление должно быть положительным");
                if (b.Type is BcType.PressureFarfield or BcType.VelocityInlet or BcType.SupersonicInlet)
                    Need(Pos(b.Temperature), z + "температура должна быть положительной");
                if (b.Type is BcType.PressureFarfield or BcType.SupersonicInlet)
                    Need(b.Mach >= 0 && double.IsFinite(b.Mach), z + "число Маха не может быть отрицательным");
                if (b.Type == BcType.SupersonicInlet) Need(b.Mach > 1, z + "на сверхзвуковом входе число Маха должно быть больше 1");
                if (b.Type is BcType.PressureInlet or BcType.MassFlowInlet)
                    Need(Pos(b.TotalTemperature), z + "полная температура должна быть положительной");
                if (b.Type == BcType.PressureInlet)
                    Need(b.TotalPressure >= b.Pressure && Pos(b.TotalPressure), z + "полное давление должно быть не меньше статического");
            }
            else if (EnergyEquation)
            {
                if (b.Type is BcType.PressureFarfield or BcType.VelocityInlet or BcType.PressureOutlet)
                    Need(Pos(b.Temperature), z + "температура должна быть положительной");
                if (b.Type is BcType.PressureInlet or BcType.MassFlowInlet)
                    Need(Pos(b.TotalTemperature), z + "полная температура должна быть положительной");
            }
            if (SolvesEnergy)
            {
                if (b.Type == BcType.Wall && b.Thermal == WallThermal.Temperature)
                    Need(Pos(b.WallTemperature), z + "температура стенки должна быть положительной");
                if (b.Type == BcType.Wall && b.Thermal == WallThermal.HeatFlux)
                    Need(double.IsFinite(b.WallHeatFlux), z + "тепловой поток должен быть числом");
                if (b.Type == BcType.Wall && b.Thermal == WallThermal.Convection)
                {
                    Need(Pos(b.HeatTransferCoefficient), z + "коэффициент теплоотдачи должен быть положительным");
                    Need(Pos(b.ExternalTemperature), z + "внешняя температура должна быть положительной");
                    Need(b.WallThickness >= 0 && double.IsFinite(b.WallThickness), z + "толщина стенки не может быть отрицательной");
                    Need(b.WallThickness == 0 || Pos(b.WallConductivity), z + "теплопроводность стенки должна быть положительной");
                }
            }
            if (b.Type == BcType.MassFlowInlet) Need(Pos(b.MassFlux), z + "плотность потока массы должна быть положительной");
            if (inflow && turbulent)
            {
                Need(Pos(b.TurbViscosityRatio), z + "отношение турбулентной вязкости должно быть положительным");
                if (HasKineticEnergy) Need(Pos(b.TurbIntensity), z + "интенсивность турбулентности должна быть положительной");
            }
        }

        if (Axisymmetric)
        {
            Need(compressible, "Осесимметричная постановка доступна только для сжимаемого решателя (по плотности)");
            Need(!Motion.Enabled, "Движение тела в осесимметричной постановке не поддерживается");
        }

        var c = Controls;
        Need(Pos(c.Cfl), "Начальное число Куранта должно быть положительным");
        Need(Pos(c.CflMax), "Наибольшее число Куранта должно быть положительным");
        Need(c.CflRamp >= 1, "Множитель роста CFL должен быть не меньше 1");
        Need(c.FirstOrderIterations >= 0, "Число итераций первого порядка не может быть отрицательным");
        Need(c.Threads >= 0, "Число потоков не может быть отрицательным (0 — все ядра)");
        if (c.TimeScheme == TimeScheme.ImplicitGmres)
        {
            Need(c.GmresRestart >= 1 && c.GmresMaxIterations >= 1, "Размер базиса и число итераций GMRES должны быть не меньше 1");
            Need(c.GmresTolerance is > 0 and < 1, "Допуск GMRES — от 0 до 1");
            Need(Enum.IsDefined(c.PreconditionerFill), "Уровень заполнения ILU — авто или от 0 до 3");
            Need(c.PreconditionerReuse >= 1, "Повторное использование предобуславливателя — не меньше 1 шага");
        }
        if (c.TimeScheme == TimeScheme.ImplicitLuSgs) Need(c.ImplicitSweeps >= 1, "Число проходов LU-SGS должно быть не меньше 1");
        if (!compressible)
        {
            Need(Pos(c.ArtificialCompressibility), "Искусственная сжимаемость должна быть положительной");
            Need(c.UnderRelaxation is > 0 and <= 1, "Коэффициент нижней релаксации — от 0 до 1");
        }
        if (Methods.Limiter == LimiterKind.Venkatakrishnan) Need(Pos(Methods.VenkatK), "Параметр K Венкатакришнана должен быть положительным");
        if (Methods.FreezeLimiter) Need(Pos(Methods.FreezeLimiterBelow), "Уровень заморозки ограничителя должен быть положительным");
        if (Unsteady.Enabled)
        {
            Need(Pos(Unsteady.TimeStep), "Шаг по времени должен быть положительным");
            Need(Unsteady.Steps >= 1 && Unsteady.InnerIterations >= 1, "Число шагов и внутренних итераций должно быть не меньше 1");
            Need(Unsteady.InnerTolerance >= 0, "Допуск внутренних итераций не может быть отрицательным");
        }
        if (Motion.Enabled) Need(Motion.Frequency >= 0 && double.IsFinite(Motion.Frequency), "Частота колебаний не может быть отрицательной");
        if (Aeroelastic.Enabled)
        {
            Need(!Motion.Enabled, "Заданное движение тела и аэроупругость одновременно не допускаются");
            Need(!Axisymmetric, "Аэроупругость в осесимметричной постановке не поддерживается");
            Need(Unsteady.Enabled, "Аэроупругий расчёт — только нестационарный (включите расчёт по времени)");
            e.AddRange(Aeroelastic.Validate());
        }
        var solids = Solids.Where(z => z.Enabled).ToList();
        if (solids.Count > 0)
        {
            Need(!Axisymmetric, "Сопряжённый теплообмен в осесимметричной постановке не поддерживается");
            Need(Viscous != ViscousModel.Inviscid, "Сопряжённый теплообмен требует вязкого расчёта (теплопроводность газа)");
            Need(Solver == SolverKind.DensityBased || EnergyEquation, "Сопряжённый теплообмен требует уравнения энергии (включите его на странице «Модели»)");
            foreach (var z in solids)
            {
                Need(Bc(z.Zone) is { Type: BcType.Wall }, $"Твёрдое тело: зона «{z.Zone}» — не стенка");
                e.AddRange(z.Validate());
            }
            Need(solids.Select(z => z.Zone).Distinct().Count() == solids.Count, "Твёрдое тело задано для одной зоны дважды");
        }
        Need(ConvergenceCriterion >= 0, "Критерий сходимости не может быть отрицательным");
        Need(ForceTolerance >= 0, "Допуск сходимости по силам не может быть отрицательным");
        Need(ForceWindow >= 1, "Окно сходимости по силам — не меньше 1 итерации");
        Need(Pos(Reference.Length) && Pos(Reference.Area), "Опорные длина и площадь должны быть положительными");
        Need(Pos(Reference.Density) && Pos(Reference.Velocity), "Опорные плотность и скорость должны быть положительными (задайте скорость или число Маха потока)");
        return e;
    }

    /// <summary>Заполнить ГУ по умолчанию по именам зон.</summary>
    public void AutoAssign(IEnumerable<string> zones)
    {
        foreach (var z in zones)
        {
            if (Bc(z) != null) continue;
            var n = z.ToLowerInvariant();
            var t = n.Contains("far") ? BcType.PressureFarfield
                : n.Contains("inlet") ? BcType.VelocityInlet
                : n.Contains("lid") ? BcType.Wall
                : n.Contains("outlet") ? BcType.PressureOutlet
                : n.Contains("sym") || n.Contains("axis") || n == "top" || n == "bottom" ? BcType.Symmetry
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
            Reference.Temperature = bc.Temperature;
            Reference.Velocity = bc.Type == BcType.VelocityInlet ? bc.Velocity : bc.Mach * c;
            if (bc.Type == BcType.PressureInlet)
            {
                // изэнтропическое течение от (p0, T0) до статического давления опорной точки
                double g = Material.Gamma, pr = Math.Min(bc.Pressure / bc.TotalPressure, 1);
                double m2 = 2 / (g - 1) * (Math.Pow(pr, -(g - 1) / g) - 1), T = bc.TotalTemperature / (1 + 0.5 * (g - 1) * m2);
                Reference.Density = bc.Pressure / (Material.R * T);
                Reference.Temperature = T;
                Reference.Velocity = Math.Sqrt(m2 * g * Material.R * T);
            }
            if (bc.Type == BcType.MassFlowInlet)
            {
                double V = MassFlowVelocity.Compressible(bc.MassFlux, bc.Pressure, bc.TotalTemperature, Material.R, Material.Gamma);
                double T = bc.TotalTemperature - V * V * (Material.Gamma - 1) / (2 * Material.Gamma * Material.R);
                Reference.Density = bc.Pressure / (Material.R * T);
                Reference.Temperature = T;
                Reference.Velocity = V;
            }
            Reference.Pressure = bc.Pressure;
        }
        else
        {
            Reference.Density = Material.Density;
            Reference.Velocity = bc.Type == BcType.MassFlowInlet ? bc.MassFlux / Material.Density : bc.Velocity;
            Reference.Pressure = bc.Pressure;
            // опорная температура для St и Nu — температура набегающего потока
            if (EnergyEquation) Reference.Temperature = bc.Type is BcType.PressureInlet or BcType.MassFlowInlet ? bc.TotalTemperature : bc.Temperature;
        }
        Reference.FlowAngleDeg = bc.FlowAngleDeg;
    }
}
