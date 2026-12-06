namespace Aero2D.App.Services;

/// <summary>Русские подписи для свойств и значений перечислений в панели свойств.</summary>
public static class Labels
{
    private static readonly Dictionary<string, string> Props = new()
    {
        // Тело
        ["BodySpec.Name"] = "Имя", ["BodySpec.Zone"] = "Зона стенки", ["BodySpec.Source"] = "Источник геометрии",
        ["BodySpec.NacaCode"] = "Профиль NACA (4/5 цифр)", ["BodySpec.PointsPerSide"] = "Точек на сторону",
        ["BodySpec.Chord"] = "Хорда / диаметр, м", ["BodySpec.AspectRatio"] = "Отношение осей b/a",
        ["BodySpec.AngleDeg"] = "Угол установки, °", ["BodySpec.OffsetX"] = "Смещение X, м", ["BodySpec.OffsetY"] = "Смещение Y, м",
        // Структурированная сетка
        ["StructuredMeshSettings.SurfacePoints"] = "Узлов по поверхности",
        ["StructuredMeshSettings.NormalLayers"] = "Узлов по нормали",
        ["StructuredMeshSettings.FirstCellHeight"] = "Высота 1-й ячейки, хорд",
        ["StructuredMeshSettings.FarfieldDistance"] = "Дальняя граница, хорд",
        ["StructuredMeshSettings.WakeLength"] = "Длина следа, хорд",
        ["StructuredMeshSettings.WakePoints"] = "Узлов по следу",
        ["StructuredMeshSettings.EdgeClustering"] = "Сгущение к кромкам",
        ["StructuredMeshSettings.Smoothing"] = "Сглаживание слоёв",
        ["StructuredMeshSettings.WallZone"] = "Зона стенки", ["StructuredMeshSettings.FarfieldZone"] = "Зона дальнего поля",
        ["StructuredMeshSettings.OutletZone"] = "Зона выхода",
        // Неструктурированная
        ["UnstructuredMeshSettings.Farfield"] = "Форма внешней границы",
        ["UnstructuredMeshSettings.FarfieldRadius"] = "Радиус внешней границы, м",
        ["UnstructuredMeshSettings.RectMin"] = "Прямоугольник: мин. угол",
        ["UnstructuredMeshSettings.RectMax"] = "Прямоугольник: макс. угол",
        ["UnstructuredMeshSettings.FarfieldCenter"] = "Центр внешней границы",
        ["UnstructuredMeshSettings.SurfacePoints"] = "Узлов на теле",
        ["UnstructuredMeshSettings.SurfaceClustering"] = "Сгущение к кромкам",
        ["UnstructuredMeshSettings.FarfieldPoints"] = "Узлов на внешней границе",
        ["UnstructuredMeshSettings.MaxCellSize"] = "Макс. размер ячейки, м",
        ["UnstructuredMeshSettings.GrowthRate"] = "Скорость роста размера",
        ["UnstructuredMeshSettings.MinAngle"] = "Мин. угол треугольника, °",
        ["UnstructuredMeshSettings.SmoothingPasses"] = "Проходов сглаживания",
        ["UnstructuredMeshSettings.PrismLayers"] = "Призматические слои",
        ["UnstructuredMeshSettings.LayerCount"] = "Число слоёв",
        ["UnstructuredMeshSettings.FirstLayerHeight"] = "Высота 1-го слоя, м",
        ["UnstructuredMeshSettings.LayerGrowth"] = "Коэффициент роста слоёв",
        ["UnstructuredMeshSettings.TargetYPlus"] = "Целевой y+ (0 — высота вручную)",
        ["UnstructuredMeshSettings.AutoLayerCount"] = "Число слоёв автоматически",
        ["UnstructuredMeshSettings.TransitionRatio"] = "Переход: высота слоя / шаг",
        ["UnstructuredMeshSettings.MaxLayers"] = "Макс. число слоёв",
        ["UnstructuredMeshSettings.ProximityLimit"] = "Ограничение в узких зазорах",
        ["UnstructuredMeshSettings.FarfieldZone"] = "Зона дальнего поля", ["UnstructuredMeshSettings.InletZone"] = "Зона входа",
        ["UnstructuredMeshSettings.OutletZone"] = "Зона выхода", ["UnstructuredMeshSettings.TopZone"] = "Зона верха",
        ["UnstructuredMeshSettings.BottomZone"] = "Зона низа",
        // Импорт сетки
        ["MeshImportSettings.Path"] = "Файл сетки", ["MeshImportSettings.Format"] = "Формат",
        ["MeshImportSettings.Scale"] = "Масштаб координат", ["MeshImportSettings.Naming"] = "Имена зон",
        ["MeshImportSettings.MergeTolerance"] = "Допуск слияния узлов (доля размера)",
        // Адаптация
        ["AdaptSettings.Criterion"] = "Критерий", ["AdaptSettings.Field"] = "Величина",
        ["AdaptSettings.RefineFraction"] = "Доля измельчаемых ячеек", ["AdaptSettings.Threshold"] = "Порог индикатора (0 — по доле)",
        ["AdaptSettings.MaxLevel"] = "Макс. уровень измельчения", ["AdaptSettings.MinCellSize"] = "Мин. размер ячейки, м",
        ["AdaptSettings.MaxCells"] = "Макс. число ячеек", ["AdaptSettings.MaxAspectRatio"] = "Не дробить ячейки с удлинением более",
        ["AdaptSettings.RegionMin"] = "Область: мин. угол", ["AdaptSettings.RegionMax"] = "Область: макс. угол",
        ["AdaptSettings.Zone"] = "Граничная зона", ["AdaptSettings.ZoneLayers"] = "Слоёв ячеек от границы",
        ["AdaptSettings.ProjectToGeometry"] = "Проецировать узлы на геометрию",
        // Канал
        ["ChannelSpec.Length"] = "Длина, м", ["ChannelSpec.Height"] = "Высота, м", ["ChannelSpec.Nx"] = "Ячеек по X",
        ["ChannelSpec.Ny"] = "Ячеек по Y", ["ChannelSpec.WallGrowth"] = "Сгущение к нижней стенке",
        ["ChannelSpec.BumpHeight"] = "Высота бугорка (доля H)", ["ChannelSpec.BumpStart"] = "Начало бугорка, м",
        ["ChannelSpec.BumpEnd"] = "Конец бугорка, м", ["ChannelSpec.Cavity"] = "Замкнутая каверна (стенки и крышка)",
        // Общие
        ["FlowSetup.Solver"] = "Тип решателя", ["FlowSetup.Viscous"] = "Модель вязкости",
        ["FlowSetup.ConvergenceCriterion"] = "Критерий сходимости невязок",
        ["FlowSetup.ForceTolerance"] = "Сходимость по силам (0 — нет)", ["FlowSetup.ForceWindow"] = "Окно для сил, итераций",
        ["PolarSettings.AlphaStart"] = "Угол потока: от, °", ["PolarSettings.AlphaEnd"] = "Угол потока: до, °",
        ["PolarSettings.AlphaStep"] = "Шаг, °", ["PolarSettings.IterationsPerPoint"] = "Итераций на точку (макс.)",
        ["PolarSettings.ForceTolerance"] = "Сходимость по силам",
        ["LineProbeSettings.X1"] = "Начало: x, м", ["LineProbeSettings.Y1"] = "Начало: y, м",
        ["LineProbeSettings.X2"] = "Конец: x, м", ["LineProbeSettings.Y2"] = "Конец: y, м",
        ["LineProbeSettings.Points"] = "Число точек",
        ["StreamlineSettings.X1"] = "Гребёнка, начало: x, м", ["StreamlineSettings.Y1"] = "Гребёнка, начало: y, м",
        ["StreamlineSettings.X2"] = "Гребёнка, конец: x, м", ["StreamlineSettings.Y2"] = "Гребёнка, конец: y, м",
        ["StreamlineSettings.Count"] = "Число линий",
        // Материал
        ["Material.Name"] = "Название", ["Material.Gamma"] = "Показатель адиабаты γ", ["Material.R"] = "Газовая постоянная R, Дж/(кг·К)",
        ["Material.ViscosityLaw"] = "Закон вязкости", ["Material.Viscosity"] = "Вязкость μ, Па·с",
        ["Material.SutherlandT0"] = "Сазерленд: T₀, К", ["Material.SutherlandS"] = "Сазерленд: S, К",
        ["Material.SutherlandMu0"] = "Сазерленд: μ₀, Па·с", ["Material.Prandtl"] = "Число Прандтля",
        ["Material.TurbulentPrandtl"] = "Турбулентное число Прандтля", ["Material.Density"] = "Плотность (несжим.), кг/м³",
        // ГУ
        ["BoundaryCondition.Zone"] = "Зона", ["BoundaryCondition.Type"] = "Тип условия",
        ["BoundaryCondition.Mach"] = "Число Маха", ["BoundaryCondition.Pressure"] = "Давление (статич.), Па",
        ["BoundaryCondition.Temperature"] = "Температура, К", ["BoundaryCondition.Velocity"] = "Скорость, м/с",
        ["BoundaryCondition.FlowAngleDeg"] = "Угол потока, °", ["BoundaryCondition.TurbViscosityRatio"] = "Отношение μt/μ",
        ["BoundaryCondition.TurbIntensity"] = "Интенсивность турбулентности, %",
        ["BoundaryCondition.WallSpeed"] = "Скорость стенки, м/с (0 — неподвижная)", ["BoundaryCondition.WallAngleDeg"] = "Направление движения стенки, °",
        ["BoundaryCondition.TotalPressure"] = "Полное давление, Па", ["BoundaryCondition.TotalTemperature"] = "Полная температура, К",
        ["BoundaryCondition.SlipWall"] = "Скольжение (невязкая стенка)", ["BoundaryCondition.WallTemperature"] = "Температура стенки, К («нет» — адиабатическая)",
        // Опорные
        ["ReferenceValues.Area"] = "Площадь (хорда×1 м), м²", ["ReferenceValues.Length"] = "Длина, м",
        ["ReferenceValues.Velocity"] = "Скорость, м/с", ["ReferenceValues.Density"] = "Плотность, кг/м³",
        ["ReferenceValues.Pressure"] = "Давление, Па", ["ReferenceValues.MomentCenter"] = "Центр моментов",
        ["ReferenceValues.FlowAngleDeg"] = "Угол потока, °",
        // Методы
        ["SolutionMethods.Flux"] = "Схема потока", ["SolutionMethods.Order"] = "Порядок (поток)",
        ["SolutionMethods.Limiter"] = "Ограничитель градиента", ["SolutionMethods.VenkatK"] = "Параметр K Венкатакришнана", ["SolutionMethods.FreezeLimiter"] = "Замораживать ограничитель при застое", ["SolutionMethods.LowMachCorrection"] = "Поправка Роу для малых M",
        ["SolutionMethods.TurbulenceOrder"] = "Порядок (турбулентность)", ["SolutionMethods.SstSustainingTerms"] = "SST: поддержка турбулентности набегающего потока",
        ["SolutionControls.PreconditionerReuse"] = "Шагов на один предобуславливатель (при наибольшем CFL)",
        // Управление
        ["SolutionControls.TimeScheme"] = "Схема по псевдовремени", ["SolutionControls.GmresRestart"] = "GMRES: перезапуск",
        ["SolutionControls.GmresMaxIterations"] = "GMRES: макс. итераций", ["SolutionControls.GmresTolerance"] = "GMRES: относит. точность", ["SolutionControls.MatrixFree"] = "Безматричный якобиан",
        ["SolutionControls.LineOrdering"] = "ILU(0): порядок по линиям и потоку", ["SolutionControls.Multigrid"] = "Многосеточный предобуславливатель",
        ["SolutionControls.LowMachPreconditioning"] = "Предобусловливание малых M",
        ["SolutionControls.ImplicitSweeps"] = "LU-SGS: проходов", ["SolutionControls.Cfl"] = "Число Куранта (начальное)",
        ["SolutionControls.CflMax"] = "Число Куранта (макс.)", ["SolutionControls.CflRamp"] = "Рост CFL за итерацию",
        ["SolutionControls.FirstOrderIterations"] = "Итераций 1-го порядка в начале",
        ["SolutionControls.ArtificialCompressibility"] = "Иск. сжимаемость β (× U²)",
        ["SolutionControls.UnderRelaxation"] = "Нижняя релаксация",
        ["SolutionControls.Threads"] = "Потоков (0 — все ядра)",
        // Панельный метод
        ["PanelSettings.AlphaDeg"] = "Угол атаки, °", ["PanelSettings.Reynolds"] = "Число Рейнольдса",
        ["PanelSettings.Mach"] = "Число Маха (поправка Кармана–Цяня)", ["PanelSettings.Panels"] = "Число панелей",
        ["PanelSettings.ForcedTransitionUpper"] = "Принуд. переход, верх (x/c)",
        ["PanelSettings.ForcedTransitionLower"] = "Принуд. переход, низ (x/c)",
        // Проект
        ["Project.Name"] = "Имя проекта", ["Project.MeshKind"] = "Тип сетки", ["Project.IterationsToRun"] = "Число итераций",
    };

    private static readonly Dictionary<string, string> Enums = new()
    {
        ["FarfieldShape.Circle"] = "Окружность", ["FarfieldShape.Rectangle"] = "Прямоугольник (аэродинамическая труба)",
        ["BodySource.Naca"] = "Профиль NACA", ["BodySource.Points"] = "Точки (импорт)", ["BodySource.Circle"] = "Круг",
        ["BodySource.Ellipse"] = "Эллипс",
        ["MeshKind.OGrid"] = "Структурированная O-сетка", ["MeshKind.CGrid"] = "Структурированная C-сетка",
        ["MeshKind.Triangular"] = "Неструктурированная (треугольники)", ["MeshKind.Hybrid"] = "Гибридная (призм. слои + треугольники)",
        ["MeshKind.Channel"] = "Канал (внутреннее течение)", ["MeshKind.Imported"] = "Импорт из файла (Gmsh, Plot3D)",
        ["MeshFileFormat.Auto"] = "По расширению", ["MeshFileFormat.Gmsh"] = "Gmsh (.msh, ASCII 2.2 / 4.1)",
        ["MeshFileFormat.Plot3D"] = "Plot3D (ASCII, 2D/3D, многоблочный)",
        ["ZoneNaming.FromFile"] = "Из файла (физ. группы / грани блоков)", ["ZoneNaming.ByLoops"] = "По контурам (farfield, wall, wall-2…)",
        ["AdaptCriterion.Gradient"] = "Градиент величины", ["AdaptCriterion.Shock"] = "Скачки уплотнения",
        ["AdaptCriterion.Region"] = "Область (прямоугольник)", ["AdaptCriterion.Boundary"] = "У граничной зоны",
        ["SolverKind.DensityBased"] = "На основе плотности (сжимаемый)",
        ["SolverKind.PressureBasedIncompressible"] = "Несжимаемый (иск. сжимаемость)",
        ["ViscousModel.Inviscid"] = "Невязкое (Эйлер)", ["ViscousModel.Laminar"] = "Ламинарное (Навье–Стокс)",
        ["UnsteadySettings.Enabled"] = "Нестационарный расчёт", ["UnsteadySettings.TimeStep"] = "Шаг по времени, с",
        ["UnsteadySettings.Steps"] = "Число шагов за запуск", ["UnsteadySettings.InnerIterations"] = "Внутренних итераций (макс.)",
        ["UnsteadySettings.InnerTolerance"] = "Допуск внутренних итераций", ["UnsteadySettings.Order"] = "Схема по времени",
        ["AnimationOptions.Record"] = "Записывать кадры", ["AnimationOptions.MaxFrames"] = "Наибольшее число кадров",
        ["AnimationOptions.FramesPerSecond"] = "Кадров в секунду", ["AnimationOptions.FixedRange"] = "Единая шкала по всем кадрам",
        ["MotionSettings.Enabled"] = "Движение тела", ["MotionSettings.PitchAmplitudeDeg"] = "Амплитуда качания θ₀, °",
        ["MotionSettings.PitchMeanDeg"] = "Средний доворот угла, °", ["MotionSettings.Frequency"] = "Частота, Гц",
        ["MotionSettings.Pivot"] = "Ось качания (x, y), м", ["MotionSettings.PlungeAmplitude"] = "Амплитуда верт. колебаний h₀, м",
        ["MotionSettings.PlungePhaseDeg"] = "Сдвиг фазы h относительно θ, °",
        ["TimeOrder.FirstOrder"] = "BDF1 (1-й порядок)", ["TimeOrder.SecondOrder"] = "BDF2 (2-й порядок)",
        ["ViscousModel.SpalartAllmaras"] = "Спаларт–Аллмарас (RANS)", ["ViscousModel.KOmegaSst"] = "k-ω SST (RANS)",
        ["FluxScheme.Roe"] = "Роу", ["FluxScheme.Rusanov"] = "Русанов", ["FluxScheme.AusmPlusUp"] = "AUSM+-up", ["FluxScheme.Hllc"] = "HLLC",
        ["SpatialOrder.First"] = "Первый, против потока", ["SpatialOrder.Second"] = "Второй, против потока",
        ["TimeScheme.ImplicitGmres"] = "Неявная, Ньютон–Крылов (GMRES+ILU0)", ["TimeScheme.ImplicitLuSgs"] = "Неявная, LU-SGS",
        ["TimeScheme.ExplicitRungeKutta"] = "Явная, Рунге–Кутта 4 ст.",
        ["LimiterKind.None"] = "Нет", ["LimiterKind.Venkatakrishnan"] = "Венкатакришнан", ["LimiterKind.Barth"] = "Барт–Йесперсен",
        ["BcType.Wall"] = "Стенка", ["BcType.PressureFarfield"] = "Дальнее поле (давление)", ["BcType.VelocityInlet"] = "Вход (скорость)",
        ["BcType.PressureOutlet"] = "Выход (давление)", ["BcType.Symmetry"] = "Симметрия",
        ["BcType.PressureInlet"] = "Вход (полное давление)", ["BcType.SupersonicInlet"] = "Сверхзвуковой вход", ["BcType.MassFlowInlet"] = "Вход (массовый расход)",
        ["BoundaryCondition.MassFlux"] = "Плотность потока массы G, кг/(с·м²)", ["BcType.Interior"] = "Внутренняя",
        ["ViscosityLaw.Constant"] = "Постоянная", ["ViscosityLaw.Sutherland"] = "Сазерленд",
    };

    public static string Prop(Type owner, string name) =>
        Props.TryGetValue(owner.Name + "." + name, out var s) ? s : name;

    public static string Enum(object value) =>
        value is Aero2D.Core.Post.FieldKind fk ? Aero2D.Core.Post.Fields.Title(fk) :
        Enums.TryGetValue(value.GetType().Name + "." + value, out var s) ? s : value.ToString() ?? "";
}
