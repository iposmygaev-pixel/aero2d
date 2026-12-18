using Aero2D.Core.Conjugate;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>Шаблон типовой задачи: готовые геометрия, сетка, модель и граничные условия.</summary>
public sealed record CaseTemplate(string Id, string Title, string Description, Func<Project> Create);

/// <summary>
/// Шаблоны задач. Каждый создаёт проект без сетки: пользователь может поправить параметры,
/// затем построить сетку и запустить расчёт. Новые шаблоны добавляются через <see cref="Register"/>.
/// </summary>
public static class CaseTemplates
{
    private static readonly List<CaseTemplate> _all = new();

    public static IReadOnlyList<CaseTemplate> All => _all;

    public static void Register(CaseTemplate t)
    {
        _all.RemoveAll(x => x.Id == t.Id);
        _all.Add(t);
    }

    public static CaseTemplate? Find(string id) =>
        _all.FirstOrDefault(t => string.Equals(t.Id, id, StringComparison.OrdinalIgnoreCase));

    static CaseTemplates()
    {
        Register(new("subsonic", "Профиль, дозвуковое невязкое течение",
            "NACA 0012, M = 0.5, α = 2°, уравнения Эйлера, C-сетка. Быстрая проверка: сходится за ~150 итераций.",
            () =>
            {
                var p = new Project { Name = "NACA 0012, M = 0.5, α = 2° (Эйлер)", MeshKind = MeshKind.CGrid };
                p.Structured.SurfacePoints = 160; p.Structured.NormalLayers = 48; p.Structured.FirstCellHeight = 2e-3;
                p.IterationsToRun = 300;
                return p;
            }));

        Register(new("transonic", "Профиль, трансзвуковое невязкое течение",
            "NACA 0012, M = 0.8, α = 1.25° (AGARD-AR-211), уравнения Эйлера, C-сетка. Скачок на верхней стороне x/c ≈ 0.62.",
            () =>
            {
                var p = new Project { Name = "NACA 0012, M = 0.8, α = 1.25° (трансзвук)", MeshKind = MeshKind.CGrid };
                Flow(p, 0.8, 1.25);
                p.Setup.ConvergenceCriterion = 1e-6;
                p.IterationsToRun = 400;
                return p;
            }));

        Register(new("rans-sa", "Профиль, турбулентное течение (RANS SA)",
            "NACA 0012, M = 0.15, Re = 6·10⁶, α = 0°, модель Спаларта–Аллмараса (NASA TMR). Сетка со сгущением к стенке, y⁺ ≈ 1. Расчёт длительный.",
            () => Rans("NACA 0012, M = 0.15, Re = 6e6 (SA)", ViscousModel.SpalartAllmaras)));

        // ω у стенки задаётся пристенным решением, расходящийся расчёт откатывается к лучшему состоянию —
        // SST выдерживает тот же CFL, что и SA; турбулентность набегающего потока — по NASA TMR
        Register(new("rans-sst", "Профиль, турбулентное течение (RANS k-ω SST)",
            "NACA 0012, M = 0.15, Re = 6·10⁶, α = 0°, модель k-ω SST (Ментер, 2003; NASA TMR). Сетка со сгущением к стенке, y⁺ ≈ 1. Расчёт длительный.",
            () =>
            {
                var p = Rans("NACA 0012, M = 0.15, Re = 6e6 (SST)", ViscousModel.KOmegaSst, b => { b.TurbViscosityRatio = 0.01; b.TurbIntensity = 0.05; });
                // SST: GMRES достигает допуска 0.05 за ~20 итераций, а сходимость по шагам не меняется и при 15 —
                // расчёт на 50 тыс. ячеек на 30 % быстрее (у SA при 15 итерациях шагов втрое больше — там 30)
                p.Setup.Controls.GmresMaxIterations = 15;
                return p;
            }));

        // низкорейнольдсовой k-ε нужна турбулентность набегающего потока: при Tu = 0.1 % слой ламинарный до отрыва
        Register(new("rans-ke", "Профиль, турбулентное течение (RANS k-ε)",
            "NACA 0012, M = 0.15, Re = 6·10⁶, α = 0°, низкорейнольдсовая модель k-ε Абэ–Кондо–Нагано. Tu = 1 %, μt/μ = 10, поддерживающие члены. Сетка со сгущением к стенке, y⁺ ≈ 1. Расчёт длительный.",
            () => Rans("NACA 0012, M = 0.15, Re = 6e6 (k-ε)", ViscousModel.KEpsilon, b => { b.TurbViscosityRatio = 10; b.TurbIntensity = 1; })));

        // пристенные функции: первая ячейка в логарифмическом слое (y⁺ ≈ 50), сетка вчетверо меньше — расчёт за секунды
        Register(new("rans-sa-wf", "Профиль, RANS SA с пристенными функциями (быстро)",
            "NACA 0012, M = 0.15, Re = 6·10⁶, α = 0°, модель Спаларта–Аллмараса с пристенными функциями (закон стенки Сполдинга). " +
            "Первая ячейка 4·10⁻⁴ хорды (y⁺ ≈ 50), 40 слоёв. Эталон NASA TMR (до стенки): Cd = 0.0081; с пристенными функциями на такой сетке — около 0.009.",
            () => WallFunctionRans("NACA 0012, M = 0.15, Re = 6e6 (SA, пристенные функции)", ViscousModel.SpalartAllmaras)));

        Register(new("rans-ke-wf", "Профиль, RANS k-ε реализуемая (пристенные функции)",
            "NACA 0012, M = 0.15, Re = 6·10⁶, α = 0°, реализуемая модель k-ε (Shih и др., 1995) с пристенными функциями, Tu = 1 %, μt/μ = 10. " +
            "Первая ячейка 4·10⁻⁴ хорды (y⁺ ≈ 50), 40 слоёв. Эталон NASA TMR (SA до стенки): Cd = 0.0081; здесь — около 0.009.",
            () =>
            {
                var p = WallFunctionRans("NACA 0012, M = 0.15, Re = 6e6 (k-ε реализуемая)", ViscousModel.KEpsilon,
                    b => { b.TurbViscosityRatio = 10; b.TurbIntensity = 1; });
                p.Setup.KEpsilonVariant = KEpsilonVariant.Realizable;
                return p;
            }));

        Register(new("cylinder", "Цилиндр, ламинарное несжимаемое течение",
            "Круговой цилиндр, Re = 40, несжимаемый решатель, гибридная сетка. Эталон: Cd ≈ 1.5–1.6, длина зоны возврата L/D ≈ 2.2.",
            () =>
            {
                var p = new Project { Name = "Цилиндр, Re = 40", MeshKind = MeshKind.Hybrid };
                var b0 = p.Bodies[0];
                b0.Name = "cylinder"; b0.Source = BodySource.Circle; b0.PointsPerSide = 60; b0.Chord = 1;
                var u = p.Unstructured;
                u.SurfacePoints = 120; u.FarfieldRadius = 30; u.MaxCellSize = 2;
                u.LayerCount = 10; u.FirstLayerHeight = 0.005; u.LayerGrowth = 1.15;
                var s = p.Setup;
                s.Solver = SolverKind.PressureBasedIncompressible; s.Viscous = ViscousModel.Laminar;
                s.Material.Density = 1; s.Material.Viscosity = 1.0 / 40;
                foreach (var b in s.Boundaries) { b.Velocity = 1; b.FlowAngleDeg = 0; b.SlipWall = false; b.Pressure = 0; }
                s.ConvergenceCriterion = 1e-6;
                p.IterationsToRun = 400;
                return p;
            }));

        Register(new("cylinder-heat", "Нагретый цилиндр, теплообмен",
            "Круговой цилиндр D = 1 м с температурой стенки 330 К в потоке воздуха 300 К, M = 0.1, Re = 40, сжимаемый " +
            "ламинарный расчёт, гибридная сетка. Эталон — среднее число Нуссельта: корреляции Хилперта и Черчилля–Бернштейна дают 3.4 (±10 %), численные расчёты — около 3.2.",
            HeatedCylinder));

        Register(new("cylinder-heat-inc", "Нагретый цилиндр, несжимаемый (уравнение энергии)",
            "Тот же нагретый цилиндр (Re = 40, Pr = 0.72, стенка 330 К, поток 300 К) в несжимаемой постановке: температура — " +
            "пассивный скаляр, уравнение энергии включено на странице «Модели». Эталон — среднее число Нуссельта около 3.2–3.4, " +
            "как в сжимаемом расчёте при M = 0.1.",
            HeatedCylinderIncompressible));

        Register(new("sphere-axi", "Шар, осесимметричное течение",
            "Шар D = 1 м, M = 0.1, Re = 100, сжимаемый ламинарный расчёт в осесимметричной постановке: считается полуплоскость " +
            "над осью, грани на оси — условие симметрии. O-сетка. Эталон: Cd ≈ 1.09 (Клифт, Грейс, Вебер).",
            () => Sphere()));

        Register(new("pipe-axi", "Течение в круглой трубе",
            "Труба радиусом 0.5 м и длиной 10 м, Re = 50 по диаметру, сжимаемый ламинарный расчёт в осесимметричной постановке. " +
            "Эталон — течение Пуазейля: скорость на оси 2U, профиль u = 2U(1 − r²/R²).",
            Pipe));

        Register(new("plate-transition", "Пластина, ламинарно-турбулентный переход",
            "Плоская пластина длиной 1 м, M = 0.1, Re = 6·10⁵ на длину, Tu = 3.3 %, μt/μ = 12 (опыт ERCOFTAC T3A). " +
            "Модель k-ω SST с переходом γ–Re_θt. Эталон: Cf идёт по Блазиусу 0.664/√Re_x, минимум около Re_x ≈ 10⁵, " +
            "далее — турбулентная ветвь 0.0576·Re_x^−0.2.",
            () => FlatPlate()));

        Register(new("cylinder-re100", "Цилиндр, вихревая дорожка (нестационарный)",
            "Круговой цилиндр, Re = 100, несжимаемый ламинарный нестационарный расчёт (BDF2). Эталон: число Струхаля St ≈ 0.165, Cd ≈ 1.33.",
            () =>
            {
                var p = new Project { Name = "Цилиндр, Re = 100, нестационарный", MeshKind = MeshKind.Hybrid };
                var b0 = p.Bodies[0];
                b0.Name = "cylinder"; b0.Source = BodySource.Circle; b0.PointsPerSide = 60; b0.Chord = 1;
                var u = p.Unstructured;
                u.SurfacePoints = 120; u.FarfieldRadius = 25; u.MaxCellSize = 1.5; u.GrowthRate = 0.07;
                u.LayerCount = 8; u.FirstLayerHeight = 0.01; u.LayerGrowth = 1.15;
                var s = p.Setup;
                s.Solver = SolverKind.PressureBasedIncompressible; s.Viscous = ViscousModel.Laminar;
                s.Material.Density = 1; s.Material.Viscosity = 1.0 / 100;
                foreach (var b in s.Boundaries) { b.Velocity = 1; b.FlowAngleDeg = 0; b.SlipWall = false; b.Pressure = 0; }
                s.Controls.FirstOrderIterations = 0;
                s.Unsteady.Enabled = true; s.Unsteady.TimeStep = 0.2; s.Unsteady.Steps = 600;
                s.Unsteady.InnerIterations = 25; s.Unsteady.InnerTolerance = 1e-3;
                p.IterationsToRun = 300;
                return p;
            }));

        Register(new("pitching", "Качающийся профиль (нестационарный)",
            "NACA 0012, M = 0.3, качание ±2° вокруг четверти хорды с приведённой частотой k = 0.1, уравнения Эйлера. " +
            "Петля гистерезиса Cl(α), сравнение с теорией Теодорсена. 48 шагов на период, 3 периода.",
            () =>
            {
                var p = new Project { Name = "NACA 0012, качание ±2°, k = 0.1", MeshKind = MeshKind.CGrid };
                p.Structured.SurfacePoints = 120; p.Structured.NormalLayers = 40; p.Structured.WakePoints = 24;
                Flow(p, 0.3, 0);
                var s = p.Setup;
                double v = 0.3 * Math.Sqrt(s.Material.Gamma * s.Material.R * 288.15);
                var m = s.Motion;
                m.Enabled = true; m.PitchAmplitudeDeg = 2; m.Pivot = new(0.25, 0);
                m.Frequency = Math.Round(MotionSettings.FrequencyFor(0.1, 1, v), 3);
                s.Unsteady.Enabled = true; s.Unsteady.TimeStep = 1 / (m.Frequency * 48); s.Unsteady.Steps = 144;
                s.Unsteady.InnerIterations = 20; s.Unsteady.InnerTolerance = 1e-3;
                p.IterationsToRun = 200;
                return p;
            }));

        Register(new("cavity", "Каверна с подвижной крышкой, Re = 100",
            "Квадратная каверна, крышка движется со скоростью 1 м/с, несжимаемый ламинарный решатель. Эталон: профили скорости Ghia et al. (1982).",
            () => Cavity(100)));

        Register(new("cavity-natural", "Естественная конвекция в каверне, Ra = 10⁵",
            "Квадратная каверна 1×1 м: левая стенка 305 К, правая 295 К, верх и низ теплоизолированы. Несжимаемый ламинарный " +
            "решатель с уравнением энергии и плавучестью (приближение Буссинеска), Pr = 0.71, Ra = 10⁵, сетка 48×48 со сгущением к стенкам. " +
            "Эталон de Vahl Davis (1983): среднее число Нуссельта горячей стенки 4.519.",
            () => NaturalConvectionCavity(1e5)));

        Register(new("multi", "Два тела, неструктурированная сетка",
            "Профиль NACA 4412 и закрылок NACA 0012 за ним, M = 0.3, α = 4°, уравнения Эйлера, треугольная сетка.",
            () =>
            {
                var p = new Project { Name = "Профиль с закрылком", MeshKind = MeshKind.Triangular };
                p.Bodies[0].NacaCode = "4412"; p.Bodies[0].Name = "main"; p.Bodies[0].Zone = "wall";
                p.Bodies.Add(new BodySpec
                {
                    Name = "flap", Zone = "wall2", NacaCode = "0012", Chord = 0.3, AngleDeg = 15, OffsetX = 1.02, OffsetY = -0.06,
                });
                Flow(p, 0.3, 4);
                p.Setup.ForceTolerance = 1e-3;
                p.IterationsToRun = 800;
                return p;
            }));

        Register(new("flap1", "Профиль с однощелевым закрылком",
            "NACA 4412 с закрылком NACA 4415 (хорда 0.4, как в опытах Адэра и Хорна), отклонение 20°, зазор 2 %, перекрытие 1 %, " +
            "угол установки 4°. M = 0.2, уравнения Эйлера, треугольная сетка. Зазор, перекрытие и углы меняются в узле «Геометрия».",
            () => SlottedFlap("Профиль с однощелевым закрылком", FlapKind.SingleSlotted)));

        Register(new("flap1-sa", "Профиль с однощелевым закрылком, RANS SA",
            "Тот же профиль с закрылком, что в шаблоне «flap1», в вязком турбулентном течении: M = 0.15, Re = 1.8·10⁶, " +
            "модель Спаларта–Аллмараса, гибридная сетка с призматическим слоем (y⁺ ≈ 1), второй порядок без ограничителя (скачков нет). " +
            "Сходится по силам за ~360 итераций (~2 мин), по невязкам — до машинной точности. Невязкий расчёт завышает Cl: 3.30 против 2.62 с вязкостью.",
            () =>
            {
                var p = SlottedFlap("Профиль с однощелевым закрылком (SA)", FlapKind.SingleSlotted);
                p.MeshKind = MeshKind.Hybrid;
                p.Unstructured.TargetYPlus = 1;
                var s = p.Setup;
                s.Viscous = ViscousModel.SpalartAllmaras;
                double T = 300, M = 0.15, V = M * Math.Sqrt(s.Material.Gamma * s.Material.R * T);
                double rho = 1.8e6 * s.Material.Mu(T) / V;
                foreach (var b in s.Boundaries) { b.Mach = M; b.Temperature = T; b.Pressure = rho * s.Material.R * T; b.SlipWall = false; }
                s.Controls.CflMax = 200;
                // M = 0.15, скачков нет: без ограничителя решение единственно и сходится до машинной точности; с ним
                // ограничитель в пограничном слое замораживается, и Cl зависит от момента заморозки (2.69…2.76)
                s.Methods.Limiter = LimiterKind.None;
                return p;
            }));

        Register(new("flap2", "Профиль с двухщелевым закрылком",
            "NACA 4412, дефлектор NACA 4412 (хорда 0.15, 15°) и закрылок NACA 4415 (хорда 0.3, 35°), зазоры 1.5 и 2 %, " +
            "угол установки 4°. M = 0.2, уравнения Эйлера, треугольная сетка. Зазоры, перекрытия и углы меняются в узле «Геометрия».",
            () => SlottedFlap("Профиль с двухщелевым закрылком", FlapKind.DoubleSlotted)));
        Register(new("slat", "Профиль с предкрылком и закрылком",
            "Трёхэлементный профиль: предкрылок NACA 4412 (хорда 0.15, носок вниз на 25°, зазор и перекрытие 2 %), основной " +
            "NACA 4412 и однощелевой закрылок NACA 4415 (хорда 0.3, 30°), угол установки 4°. M = 0.2, уравнения Эйлера, " +
            "треугольная сетка. Предкрылок снимает пик разрежения у носка основного профиля.",
            () => SlottedFlap("Профиль с предкрылком и закрылком", FlapKind.SingleSlotted, slat: true)));

        Register(new("flutter", "Флаттер профиля (2 степени свободы)",
            "NACA 0012 на пружинах: изгиб и кручение, μ = 20, упругая ось на 0.4 хорды (a = −0.2), x_α = 0.1, r_α² = 0.24, " +
            "ω_h/ω_α = 0.4. Несжимаемое невязкое течение, U = 30 м/с, приведённая скорость V* = 0.4 — ниже границы флаттера " +
            "по теории Теодорсена (V*_F = 0.488): колебания затухают. Увеличьте V* до 0.55 — колебания начнут расти.",
            () => Flutter()));

        Register(new("isogai", "Флаттер Изоги (случай A), трансзвук",
            "Типовое сечение Изоги: NACA 64A010, упругая ось на полхорды впереди носка (a = −2), x_α = 1.8, r_α² = 3.48, " +
            "ω_h/ω_α = 1, μ = 60. M = 0.825, уравнения Эйлера, C-сетка. Классическая задача трансзвукового провала " +
            "границы флаттера; меняйте V* и M и смотрите, затухают колебания или растут.",
            () => Isogai()));

        Register(new("cascade", "Решётка профилей, несжимаемое невязкое течение",
            "Компрессорная решётка NACA 4410: густота c/s = 1, угол установки 30°, угол потока на входе 40°. Расчётная область — " +
            "один межлопаточный канал с периодическими границами, треугольная сетка, несжимаемый невязкий решатель. " +
            "Результаты — узел «Решётка» (углы, поворот потока, потери); панельный метод решётки даёт ту же картину за доли секунды.",
            () => Cascade(SolverKind.PressureBasedIncompressible)));

        Register(new("cascade-euler", "Решётка профилей, сжимаемое течение (Эйлер)",
            "Та же решётка NACA 4410 (c/s = 1, установка 30°, вход 40°), M₁ = 0.5, уравнения Эйлера, вход — скорость и температура, " +
            "выход — статическое давление. Коэффициент потерь показывает численную диссипацию схемы.",
            () => Cascade(SolverKind.DensityBased)));

        Register(new("cht-cylinder", "Сопряжённый теплообмен: цилиндр с источником тепла",
            "Сплошной медный цилиндр D = 1 м с источником тепла 1000 Вт/м (на единицу длины) в несжимаемом ламинарном потоке, " +
            "Re = 40, Pr = 0.72, поток 300 К. Теплопроводность в теле решается вместе с газом; в установившемся режиме " +
            "всё выделенное тепло уходит в газ, температура меди почти одинакова, Nu — как у изотермического цилиндра (3.2–3.4).",
            () => ConjugateCylinder(false)));

        Register(new("cht-tube", "Сопряжённый теплообмен: труба с горячей полостью",
            "Труба из нержавеющей стали (λ = 16 Вт/(м·К)), наружный диаметр 1 м, внутренний 0.6 м; полость поддерживается при 350 К, " +
            "снаружи — несжимаемый ламинарный поток 300 К, Re = 40. Температура стенки трубы меняется по окружности: " +
            "передняя кромка холоднее кормы. Сравните с условием «теплоотдача через стенку» той же толщины.",
            () => ConjugateCylinder(true)));
    }

    /// <summary>Нагретый цилиндр с твёрдым телом внутри стенки (сопряжённый теплообмен): сплошной с источником или труба.</summary>
    public static Project ConjugateCylinder(bool tube)
    {
        var p = HeatedCylinderIncompressible();
        p.Name = tube ? "Труба с горячей полостью (сопряжённый теплообмен)" : "Цилиндр с источником тепла (сопряжённый теплообмен)";
        var u = p.Unstructured;
        u.SurfacePoints = 90; u.FarfieldRadius = 15; u.LayerCount = 8; u.FirstLayerHeight = 0.01;
        string zone = p.Bodies[0].Zone;
        foreach (var b in p.Setup.Boundaries.Where(b => b.Type == BcType.Wall)) b.WallTemperature = 300;
        p.Setup.Solids.Add(tube
            ? new SolidZone { Zone = zone, Material = SolidMaterial.StainlessSteel, Cavity = true, CavityRadius = 0.3, CavityTemperature = 350 }
            : new SolidZone { Zone = zone, Material = SolidMaterial.Copper, HeatSource = 1000 });
        p.Setup.ConvergenceCriterion = 1e-7;
        p.IterationsToRun = 1500;
        return p;
    }

    /// <summary>Профиль с двумя степенями свободы в несжимаемом потоке (параметры учебного примера Теодорсена).</summary>
    private static Project Flutter()
    {
        var p = new Project { Name = "Флаттер NACA 0012 (2 степени свободы)", MeshKind = MeshKind.CGrid };
        p.Structured.SurfacePoints = 80; p.Structured.NormalLayers = 24; p.Structured.WakePoints = 16;
        var s = p.Setup;
        s.Solver = SolverKind.PressureBasedIncompressible; s.Viscous = ViscousModel.Inviscid;
        s.Material.Density = 1.225; s.Material.Viscosity = 1.79e-5;
        foreach (var bc in s.Boundaries.Where(x => x.Type == BcType.PressureFarfield)) { bc.Velocity = 30; bc.FlowAngleDeg = 0; }
        s.Controls.CflMax = 1e4;
        var a = s.Aeroelastic;
        a.MassRatio = 20; a.ElasticAxis = -0.2; a.StaticImbalance = 0.1; a.GyrationRadiusSq = 0.24; a.FrequencyRatio = 0.4;
        a.SpeedIndex = 0.4; a.InitialPitchDeg = 1;
        AeroelasticCommands.Enable(p, true);
        s.Unsteady.InnerIterations = 20; s.Unsteady.InnerTolerance = 1e-4;
        p.IterationsToRun = 200;
        return p;
    }

    /// <summary>Случай A Изоги: NACA 64A010, a = −2, x_α = 1.8, r_α² = 3.48, ω_h/ω_α = 1, μ = 60.</summary>
    private static Project Isogai()
    {
        var p = new Project { Name = "Изоги, случай A, M = 0.825", MeshKind = MeshKind.CGrid };
        p.Bodies[0].NacaCode = "64A010";
        p.Structured.SurfacePoints = 120; p.Structured.NormalLayers = 32; p.Structured.WakePoints = 20;
        Flow(p, 0.825, 0);
        var s = p.Setup;
        s.Viscous = ViscousModel.Inviscid;
        var a = s.Aeroelastic;
        a.MassRatio = 60; a.ElasticAxis = -2; a.StaticImbalance = 1.8; a.GyrationRadiusSq = 3.48; a.FrequencyRatio = 1;
        a.SpeedIndex = 0.6; a.InitialPitchDeg = 0.5;
        AeroelasticCommands.Enable(p, true);
        s.Unsteady.InnerIterations = 20; s.Unsteady.InnerTolerance = 1e-3;
        p.IterationsToRun = 300;
        return p;
    }

    /// <summary>Компрессорная решётка NACA 4410: c/s = 1, угол установки 30°, угол потока на входе 40°.</summary>
    private static Project Cascade(SolverKind kind)
    {
        bool comp = kind == SolverKind.DensityBased;
        var p = new Project { Name = comp ? "Решётка NACA 4410, M₁ = 0.5" : "Решётка NACA 4410 (несжимаемая)", MeshKind = MeshKind.Triangular };
        var b = p.Bodies[0];
        b.NacaCode = "4410"; b.AngleDeg = -30;
        p.Unstructured.SurfacePoints = 200; p.Unstructured.MaxCellSize = 0.06;
        var s = p.Setup;
        s.Solver = kind; s.Viscous = ViscousModel.Inviscid;
        if (!comp) { s.Material.Density = 1.225; s.Material.Viscosity = 1.79e-5; }
        foreach (var bc in s.Boundaries.Where(x => x.Type == BcType.PressureFarfield)) { bc.FlowAngleDeg = 40; bc.Velocity = 30; bc.Mach = 0.5; }
        p.EnableCascade(true);
        s.Controls.CflMax = comp ? 200 : 1e4; s.Controls.CflRamp = 1.3; s.Controls.FirstOrderIterations = 10;
        s.ConvergenceCriterion = 1e-7;
        p.IterationsToRun = 400;
        return p;
    }

    /// <summary>
    /// Нагретый цилиндр: сжимаемый ламинарный расчёт при M = 0.1, Re = 40 по диаметру (вязкость постоянная, подобрана
    /// под Re), изотермическая стенка 330 К, поток 300 К. Среднее Nu = Q/(π·λ·ΔT).
    /// </summary>
    public static Project HeatedCylinder()
    {
        var p = new Project { Name = "Нагретый цилиндр, Re = 40", MeshKind = MeshKind.Hybrid };
        var b0 = p.Bodies[0];
        b0.Name = "cylinder"; b0.Source = BodySource.Circle; b0.PointsPerSide = 60; b0.Chord = 1;
        var u = p.Unstructured;
        u.SurfacePoints = 120; u.FarfieldRadius = 30; u.MaxCellSize = 2;
        u.LayerCount = 10; u.FirstLayerHeight = 0.005; u.LayerGrowth = 1.15;
        var s = p.Setup;
        s.Viscous = ViscousModel.Laminar;
        double T = 300, M = 0.1, pInf = 101325;
        double V = M * Math.Sqrt(s.Material.Gamma * s.Material.R * T), rho = pInf / (s.Material.R * T);
        s.Material.ViscosityLaw = ViscosityLaw.Constant; s.Material.Viscosity = rho * V * 1.0 / 40;
        foreach (var b in s.Boundaries)
        {
            b.Mach = M; b.Temperature = T; b.Pressure = pInf; b.FlowAngleDeg = 0; b.SlipWall = false;
            if (b.Type == BcType.Wall) { b.Thermal = WallThermal.Temperature; b.WallTemperature = 330; }
        }
        s.ConvergenceCriterion = 1e-6;
        p.IterationsToRun = 600;
        return p;
    }

    /// <summary>Нагретый цилиндр в несжимаемой постановке с уравнением энергии (D = 1 м, U = 1 м/с, ρ = 1 кг/м³, Re = 40).</summary>
    public static Project HeatedCylinderIncompressible()
    {
        var p = new Project { Name = "Нагретый цилиндр, Re = 40 (несжимаемый)", MeshKind = MeshKind.Hybrid };
        var b0 = p.Bodies[0];
        b0.Name = "cylinder"; b0.Source = BodySource.Circle; b0.PointsPerSide = 60; b0.Chord = 1;
        var u = p.Unstructured;
        u.SurfacePoints = 120; u.FarfieldRadius = 30; u.MaxCellSize = 2;
        u.LayerCount = 10; u.FirstLayerHeight = 0.005; u.LayerGrowth = 1.15;
        var s = p.Setup;
        s.Solver = SolverKind.PressureBasedIncompressible; s.Viscous = ViscousModel.Laminar; s.EnergyEquation = true;
        s.Material.Density = 1; s.Material.Viscosity = 1.0 / 40; s.Material.Prandtl = 0.72;
        foreach (var b in s.Boundaries)
        {
            b.Velocity = 1; b.FlowAngleDeg = 0; b.SlipWall = false; b.Pressure = 0; b.Temperature = 300;
            if (b.Type == BcType.Wall) { b.Thermal = WallThermal.Temperature; b.WallTemperature = 330; }
        }
        s.ConvergenceCriterion = 1e-6;
        p.IterationsToRun = 400;
        return p;
    }

    /// <summary>Шар в осесимметричной постановке: O-сетка вокруг круга, отрезанная по оси (см. <c>AxisCut</c>).</summary>
    public static Project Sphere(double re = 100)
    {
        var p = new Project { Name = $"Шар, Re = {re:G4} (осесимметрично)", MeshKind = MeshKind.OGrid };
        var b0 = p.Bodies[0];
        b0.Name = "sphere"; b0.Source = BodySource.Circle; b0.PointsPerSide = 64; b0.Chord = 1;
        var st = p.Structured;
        st.FarfieldDistance = 20; st.NormalLayers = 80; st.SurfacePoints = 128; st.FirstCellHeight = 0.004;
        var s = p.Setup;
        s.Axisymmetric = true;
        s.Viscous = ViscousModel.Laminar;
        double T = 300, M = 0.1, pInf = 101325;
        double V = M * Math.Sqrt(s.Material.Gamma * s.Material.R * T), rho = pInf / (s.Material.R * T);
        s.Material.ViscosityLaw = ViscosityLaw.Constant; s.Material.Viscosity = rho * V / re;
        foreach (var b in s.Boundaries) { b.Mach = M; b.Temperature = T; b.Pressure = pInf; b.FlowAngleDeg = 0; b.SlipWall = false; }
        s.ConvergenceCriterion = 1e-7;
        p.IterationsToRun = 400;
        return p;
    }

    /// <summary>Круглая труба R = 0.5 м, L = 10 м: нижняя сторона канала — ось, верхняя — стенка; Re = 50 по диаметру.</summary>
    public static Project Pipe()
    {
        var p = new Project { Name = "Труба, Re = 50 (осесимметрично)", MeshKind = MeshKind.Channel };
        var c = p.Channel;
        c.Length = 10; c.Height = 0.5; c.Nx = 80; c.Ny = 20; c.BumpHeight = 0; c.WallGrowth = 1;
        var s = p.Setup;
        s.Axisymmetric = true;
        s.Viscous = ViscousModel.Laminar;
        double T = 300, pOut = 101325, U = 10, rho = pOut / (s.Material.R * T);
        s.Material.ViscosityLaw = ViscosityLaw.Constant; s.Material.Viscosity = rho * U * 1.0 / 50;
        s.Boundaries.Clear();
        s.Boundaries.Add(new BoundaryCondition { Zone = "inlet", Type = BcType.VelocityInlet, Velocity = U, Temperature = T, Pressure = pOut });
        s.Boundaries.Add(new BoundaryCondition { Zone = "outlet", Type = BcType.PressureOutlet, Velocity = U, Temperature = T, Pressure = pOut });
        s.Boundaries.Add(new BoundaryCondition { Zone = AxisCut.AxisZone, Type = BcType.Symmetry, Temperature = T, Pressure = pOut });
        s.Boundaries.Add(new BoundaryCondition { Zone = "top-wall", Type = BcType.Wall, SlipWall = false, Temperature = T, Pressure = pOut });
        s.ForceZones.Add("top-wall");
        s.Reference.Length = 1;
        s.ConvergenceCriterion = 1e-7;
        p.IterationsToRun = 1000;
        return p;
    }

    /// <summary>
    /// Плоская пластина в канале: вход по скорости у передней кромки, низ — стенка, верх — симметрия. Вязкость постоянная,
    /// подобрана под Re на длину пластины; поддерживающие члены SST сохраняют Tu набегающего потока до пластины.
    /// </summary>
    public static Project FlatPlate(double tu = 3.3, double viscosityRatio = 12, double reL = 6e5,
        ViscousModel model = ViscousModel.TransitionSst, int nx = 150)
    {
        var p = new Project { Name = $"Пластина, Tu = {tu:G3} %", MeshKind = MeshKind.Channel };
        var c = p.Channel;
        c.Length = 1; c.Height = 0.1; c.Nx = nx; c.Ny = 70; c.BumpHeight = 0; c.WallGrowth = 1.1;
        var s = p.Setup;
        s.Viscous = model;
        s.Methods.SstSustainingTerms = true;
        double T = 300, pOut = 101325, rho = pOut / (s.Material.R * T), U = 0.1 * Math.Sqrt(s.Material.Gamma * s.Material.R * T);
        s.Material.ViscosityLaw = ViscosityLaw.Constant; s.Material.Viscosity = rho * U / reL;
        s.Boundaries.Clear();
        BoundaryCondition Bc(string zone, BcType type) => new()
        {
            Zone = zone, Type = type, Velocity = U, Temperature = T, Pressure = pOut, SlipWall = false,
            TurbIntensity = tu, TurbViscosityRatio = viscosityRatio,
        };
        s.Boundaries.Add(Bc("inlet", BcType.VelocityInlet));
        s.Boundaries.Add(Bc("outlet", BcType.PressureOutlet));
        s.Boundaries.Add(Bc("bottom-wall", BcType.Wall));
        s.Boundaries.Add(Bc("top-wall", BcType.Symmetry));
        s.ForceZones.Add("bottom-wall");
        s.Reference.Length = 1;
        s.ConvergenceCriterion = 1e-6;
        s.Controls.CflMax = 200;
        p.IterationsToRun = 1500;
        return p;
    }

    /// <summary>
    /// Естественная конвекция в квадратной каверне (de Vahl Davis, 1983): L = 1 м, левая стенка T_h = 305 К, правая
    /// T_c = 295 К, верх и низ теплоизолированы, Pr = 0.71, g = 9.81 м/с², β = 1/300 К⁻¹; вязкость — по числу Рэлея
    /// Ra = gβΔT·L³·Pr/ν². Опорная температура для Nu — T_c: число Нуссельта горячей стенки совпадает с эталоном.
    /// Сетка n×n со сгущением к стенкам.
    /// </summary>
    public static Project NaturalConvectionCavity(double ra, int n = 48)
    {
        var p = new Project { Name = "Естественная конвекция в каверне, Ra = " + Aero2D.Core.Post.Reports.Sci(ra), MeshKind = MeshKind.Channel };
        var c = p.Channel;
        c.Cavity = true; c.Length = 1; c.Height = 1; c.Nx = n; c.Ny = n; c.BumpHeight = 0; c.WallGrowth = 1;
        c.CavityClustering = ra >= 5e5 ? 3.5 : 2.5;
        var s = p.Setup;
        s.Solver = SolverKind.PressureBasedIncompressible; s.Viscous = ViscousModel.Laminar;
        s.EnergyEquation = true; s.Buoyancy = true;
        s.Gravity = new Vec2(0, -9.81);
        const double th = 305, tc = 295, pr = 0.71;
        var m = s.Material;
        m.Density = 1; m.SpecificHeat = 1000; m.Prandtl = pr; m.ThermalExpansion = 1.0 / 300;
        m.ViscosityLaw = ViscosityLaw.Constant;
        m.Viscosity = Math.Sqrt(9.81 * m.ThermalExpansion * (th - tc) * pr / ra); // ρ = 1: μ = ν
        s.Boundaries.Clear();
        s.Boundaries.Add(new BoundaryCondition { Zone = "left-wall", Type = BcType.Wall, Thermal = WallThermal.Temperature, WallTemperature = th });
        s.Boundaries.Add(new BoundaryCondition { Zone = "right-wall", Type = BcType.Wall, Thermal = WallThermal.Temperature, WallTemperature = tc });
        s.Boundaries.Add(new BoundaryCondition { Zone = "bottom-wall", Type = BcType.Wall });
        s.Boundaries.Add(new BoundaryCondition { Zone = "lid", Type = BcType.Wall });
        s.Reference.Length = 1; s.Reference.Area = 1; s.Reference.Density = 1; s.Reference.Pressure = 0;
        s.Reference.Temperature = tc;
        s.Reference.Velocity = s.BuoyancyVelocity();
        s.ForceZones.Clear(); s.ForceZones.Add("left-wall");
        s.ConvergenceCriterion = 1e-6;
        p.IterationsToRun = 600;
        return p;
    }

    /// <summary>Каверна 1×1 м с подвижной крышкой (U = 1 м/с), ν = 1/Re.</summary>
    public static Project Cavity(double re, int n = 64)
    {
        var p = new Project { Name = $"Каверна, Re = {re:G4}", MeshKind = MeshKind.Channel };
        var c = p.Channel;
        c.Cavity = true; c.Length = 1; c.Height = 1; c.Nx = n; c.Ny = n; c.BumpHeight = 0; c.WallGrowth = 1;
        var s = p.Setup;
        s.Solver = SolverKind.PressureBasedIncompressible; s.Viscous = ViscousModel.Laminar;
        s.Material.Density = 1; s.Material.Viscosity = 1.0 / re;
        s.Boundaries.Clear();
        foreach (var z in new[] { "left-wall", "right-wall", "bottom-wall" }) s.Boundaries.Add(new BoundaryCondition { Zone = z, Type = BcType.Wall });
        s.Boundaries.Add(new BoundaryCondition { Zone = "lid", Type = BcType.Wall, WallSpeed = 1, Velocity = 1, Pressure = 0 });
        s.Reference.Velocity = 1; s.Reference.Density = 1; s.Reference.Pressure = 0; s.Reference.Length = 1; s.Reference.Area = 1;
        s.ForceZones.Add("lid");
        s.ConvergenceCriterion = 1e-6;
        p.IterationsToRun = 600;
        return p;
    }

    /// <summary>
    /// Турбулентное обтекание NACA 0012 по NASA TMR: M = 0.15, Re = 6·10⁶ (по хорде), α = 0°, T = 300 К,
    /// пристенный шаг под y⁺ ≈ 1. Большой CFL допускают предобусловливание малых M, отклонение шагов и откат.
    /// </summary>
    private static Project Rans(string name, ViscousModel model, Action<BoundaryCondition>? turbulence = null)
    {
        var p = new Project { Name = name, MeshKind = MeshKind.CGrid };
        p.Structured.FirstCellHeight = 4e-6;
        var s = p.Setup;
        s.Viscous = model;
        double T = 300, M = 0.15, V = M * Math.Sqrt(s.Material.Gamma * s.Material.R * T);
        double rho = 6e6 * s.Material.Mu(T) / V;
        foreach (var b in s.Boundaries)
        {
            b.Mach = M; b.FlowAngleDeg = 0; b.Temperature = T; b.Pressure = rho * s.Material.R * T; b.SlipWall = false;
            turbulence?.Invoke(b);
        }
        s.ForceTolerance = 1e-3;
        s.Controls.CflMax = 1000;
        p.IterationsToRun = 900;
        return p;
    }

    /// <summary>RANS-профиль с пристенными функциями: первая ячейка 4·10⁻⁴ хорды, 40 слоёв.</summary>
    private static Project WallFunctionRans(string name, ViscousModel model, Action<BoundaryCondition>? turbulence = null)
    {
        var p = Rans(name, model, turbulence);
        p.Structured.FirstCellHeight = 4e-4;
        p.Structured.NormalLayers = 40;
        p.Setup.WallTreatment = WallTreatment.WallFunctions;
        p.IterationsToRun = 400;
        return p;
    }

    /// <summary>Профиль со щелевым закрылком: тела по <see cref="HighLiftSpec"/>, Эйлер при M = 0.2, треугольная сетка.</summary>
    private static Project SlottedFlap(string name, FlapKind kind, bool slat = false)
    {
        var p = new Project { Name = name, MeshKind = MeshKind.Triangular };
        var h = p.HighLift;
        h.Kind = kind; h.AngleDeg = 4;
        if (kind == FlapKind.DoubleSlotted) { h.FlapChord = 0.3; h.FlapDeflectionDeg = 35; }
        if (slat) { h.Slat = true; h.FlapChord = 0.3; h.FlapDeflectionDeg = 30; }
        h.Apply(p);
        Flow(p, 0.2, 0);
        p.Setup.Methods.FreezeLimiterBelow = 0.05; // у кромки основного профиля течение почти звуковое: «дрожание» ограничителя держит невязку около 5·10⁻²
        p.Setup.ForceTolerance = 1e-3;
        p.IterationsToRun = 800;
        return p;
    }

    private static void Flow(Project p, double mach, double alpha)
    {
        foreach (var b in p.Setup.Boundaries.Where(b => b.Type == BcType.PressureFarfield)) { b.Mach = mach; b.FlowAngleDeg = alpha; }
    }
}
