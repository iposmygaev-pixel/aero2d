using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

/// <summary>
/// Сведения о физических моделях для страницы «Модели»: краткие описания и число уравнений, турбулентность
/// набегающего потока во всех входных зонах сразу (с рекомендуемыми значениями и производными k∞, ω∞, ε∞, ν̃∞),
/// константы моделей и проверка пристенного шага сетки по y⁺.
/// </summary>
public static class ModelInfo
{
    /// <summary>Модели в порядке показа (от простой к сложной).</summary>
    public static readonly ViscousModel[] Order =
    {
        ViscousModel.Inviscid, ViscousModel.Laminar, ViscousModel.SpalartAllmaras,
        ViscousModel.KOmegaSst, ViscousModel.KEpsilon, ViscousModel.TransitionSst,
    };

    /// <summary>Одна строка о модели: уравнения и область применения.</summary>
    public static string Summary(ViscousModel m) => m switch
    {
        ViscousModel.Inviscid => "Уравнения Эйлера: без вязкости и теплопроводности, на стенке — непротекание.",
        ViscousModel.Laminar => "Навье–Стокс без модели турбулентности. Сетка должна разрешать пограничный слой.",
        ViscousModel.SpalartAllmaras => "1 уравнение (ν̃). Надёжна для внешнего обтекания с присоединённым слоем; y⁺ ≈ 1 или пристенные функции.",
        ViscousModel.KOmegaSst => "2 уравнения (k, ω). Лучше предсказывает отрыв при положительном градиенте давления; y⁺ ≈ 1 или пристенные функции.",
        ViscousModel.KEpsilon => "2 уравнения (k, ε): низкорейнольдсовая до стенки (y⁺ ≈ 1) или стандартная и реализуемая с пристенными функциями (y⁺ 30–300).",
        ViscousModel.TransitionSst => "4 уравнения (k, ω, γ, Re_θt). Ламинарно-турбулентный переход по Tu и градиенту давления.",
        _ => m.ToString(),
    };

    /// <summary>Число уравнений модели турбулентности.</summary>
    public static int TurbulenceEquations(ViscousModel m) => m switch
    {
        ViscousModel.SpalartAllmaras => 1,
        ViscousModel.KOmegaSst or ViscousModel.KEpsilon => 2,
        ViscousModel.TransitionSst => 4,
        _ => 0,
    };

    /// <summary>Всего уравнений: течение (с энергией или без) и турбулентность.</summary>
    public static int EquationCount(FlowSetup s) =>
        (s.Solver == SolverKind.DensityBased ? 4 : s.EnergyEquation ? 4 : 3) + TurbulenceEquations(s.Viscous);

    /// <summary>Константы модели для справки (символ = значение).</summary>
    public static IReadOnlyList<(string Symbol, double Value)> Constants(ViscousModel m) => m switch
    {
        ViscousModel.SpalartAllmaras => new (string, double)[]
        {
            ("c_b1", SpalartAllmarasModel.Cb1), ("c_b2", SpalartAllmarasModel.Cb2), ("σ", SpalartAllmarasModel.Sigma),
            ("κ", SpalartAllmarasModel.Kappa), ("c_w2", SpalartAllmarasModel.Cw2), ("c_w3", SpalartAllmarasModel.Cw3), ("c_v1", SpalartAllmarasModel.Cv1),
        },
        ViscousModel.KOmegaSst or ViscousModel.TransitionSst => SstConstants(m == ViscousModel.TransitionSst),
        ViscousModel.KEpsilon => new (string, double)[]
        {
            ("C_μ", KEpsilonModel.Cmu), ("σ_k", KEpsilonModel.SigmaK), ("σ_ε", KEpsilonModel.SigmaE),
            ("C_ε1", KEpsilonModel.Ce1), ("C_ε2", KEpsilonModel.Ce2),
        },
        _ => Array.Empty<(string, double)>(),
    };

    private static (string, double)[] SstConstants(bool transition)
    {
        var c = new List<(string, double)>
        {
            ("σ_k1", KOmegaSstModel.SigmaK1), ("σ_ω1", KOmegaSstModel.SigmaW1), ("β₁", KOmegaSstModel.Beta1),
            ("σ_k2", KOmegaSstModel.SigmaK2), ("σ_ω2", KOmegaSstModel.SigmaW2), ("β₂", KOmegaSstModel.Beta2),
            ("β*", KOmegaSstModel.BetaStar), ("a₁", KOmegaSstModel.A1),
        };
        if (transition)
            c.AddRange(new (string, double)[]
            {
                ("c_a1", TransitionSstModel.Ca1), ("c_e1", TransitionSstModel.Ce1), ("c_a2", TransitionSstModel.Ca2),
                ("c_e2", TransitionSstModel.Ce2), ("c_θt", TransitionSstModel.CThetaT), ("σ_θt", TransitionSstModel.SigmaThetaT),
            });
        return c.ToArray();
    }

    /// <summary>
    /// Константы модели с учётом варианта k-ε; при пристенных функциях добавлены константы закона стенки (κ, B).
    /// </summary>
    public static IReadOnlyList<(string Symbol, double Value)> Constants(FlowSetup s)
    {
        var c = new List<(string, double)>();
        if (s.Viscous == ViscousModel.KEpsilon && s.KEpsilonVariant != KEpsilonVariant.LowReynolds)
        {
            if (s.KEpsilonVariant == KEpsilonVariant.Realizable)
                c.AddRange(new (string, double)[]
                {
                    ("A₀", KEpsilonModel.RlzA0), ("σ_k", KEpsilonModel.StdSigmaK), ("σ_ε", KEpsilonModel.RlzSigmaE), ("C₂", KEpsilonModel.RlzC2),
                });
            else
                c.AddRange(new (string, double)[]
                {
                    ("C_μ", KEpsilonModel.Cmu), ("σ_k", KEpsilonModel.StdSigmaK), ("σ_ε", KEpsilonModel.StdSigmaE),
                    ("C_ε1", KEpsilonModel.StdCe1), ("C_ε2", KEpsilonModel.StdCe2),
                });
        }
        else c.AddRange(Constants(s.Viscous));
        if (s.WallFunctionsActive) c.AddRange(new (string, double)[] { ("κ", WallLaw.Kappa), ("B", WallLaw.B) });
        return c;
    }

    /// <summary>Краткое имя модели для дерева проекта: «SA», «SST + закон стенки», «k-ε реализуемая».</summary>
    public static string ShortName(FlowSetup s)
    {
        string name = s.Viscous switch
        {
            ViscousModel.Inviscid => "Эйлер", ViscousModel.Laminar => "ламинарное", ViscousModel.SpalartAllmaras => "SA",
            ViscousModel.KOmegaSst => "SST", ViscousModel.TransitionSst => "SST γ–Reθ",
            ViscousModel.KEpsilon => s.KEpsilonVariant switch
            {
                KEpsilonVariant.Standard => "k-ε стандартная", KEpsilonVariant.Realizable => "k-ε реализуемая", _ => "k-ε (АКН)",
            },
            _ => s.Viscous.ToString(),
        };
        return s.WallFunctionsActive && s.WallTreatmentSelectable ? name + " + закон стенки" : name;
    }

    // ================= турбулентность набегающего потока =================

    /// <summary>Зона, через которую втекает поток (на ней задаются Tu и μt/μ).</summary>
    public static bool IsInflow(BcType t) =>
        t is BcType.PressureFarfield or BcType.VelocityInlet or BcType.PressureInlet or BcType.MassFlowInlet or BcType.SupersonicInlet;

    /// <summary>
    /// Tu и μt/μ входных зон: значения первой зоны и признак, что во всех зонах они одинаковы
    /// (null — входных зон нет).
    /// </summary>
    public static (double Tu, double Ratio, bool Uniform)? InflowTurbulence(FlowSetup s)
    {
        var zones = s.Boundaries.Where(b => IsInflow(b.Type)).ToList();
        if (zones.Count == 0) return null;
        var f = zones[0];
        bool uniform = zones.All(b => b.TurbIntensity == f.TurbIntensity && b.TurbViscosityRatio == f.TurbViscosityRatio);
        return (f.TurbIntensity, f.TurbViscosityRatio, uniform);
    }

    /// <summary>Задать Tu и/или μt/μ во всех входных зонах и на выходах (для обратного тока).</summary>
    public static int SetInflowTurbulence(FlowSetup s, double? tu, double? ratio)
    {
        int n = 0;
        foreach (var b in s.Boundaries.Where(b => IsInflow(b.Type) || b.Type == BcType.PressureOutlet))
        {
            if (tu is { } t) b.TurbIntensity = t;
            if (ratio is { } r) b.TurbViscosityRatio = r;
            n++;
        }
        return n;
    }

    /// <summary>
    /// Рекомендуемая турбулентность набегающего потока (Tu, %; μt/μ) для внешнего обтекания; null — для модели не нужна
    /// или зависит от задачи (переход: Tu определяет положение перехода и берётся из опыта).
    /// </summary>
    public static (double Tu, double Ratio)? Recommended(ViscousModel m) => m switch
    {
        ViscousModel.SpalartAllmaras => (0.1, 3),       // шаблоны SA: μt/μ = 3
        ViscousModel.KOmegaSst => (0.05, 0.01),          // NASA TMR: k∞ = 9·10⁻⁹·a∞², μt/μ ≈ 0.01
        ViscousModel.KEpsilon => (1, 10),                // низкорейнольдсовой k-ε нужна Tu ≈ 1 % для перехода у кромки
        _ => null,
    };

    /// <summary>
    /// Значения переменных модели в набегающем потоке первой входной зоны (имя уравнения, значение) — как их получит решатель.
    /// Пусто — без модели турбулентности или без входных зон.
    /// </summary>
    public static IReadOnlyList<(string Name, double Value)> FreestreamTurbulence(FlowSetup s)
    {
        var turb = TurbulenceModels.Create(s);
        var bc = s.Boundaries.FirstOrDefault(b => IsInflow(b.Type));
        if (turb == null || bc == null) return Array.Empty<(string, double)>();
        var (nu, speed) = FreestreamFlow(s, bc);
        var qt = new double[turb.NEq];
        turb.Freestream(bc, nu, speed, qt);
        return turb.EquationNames.Select((n, i) => (n, qt[i])).ToArray();
    }

    /// <summary>Подпись переменной турбулентности с единицами.</summary>
    public static string VariableLabel(string name) => name switch
    {
        "nut" => "ν̃∞, м²/с",
        "k" => "k∞, м²/с²",
        "omega" => "ω∞, 1/с",
        "epsilon" => "ε∞, м²/с³",
        "gamma" => "γ∞",
        "ReThetaT" => "Re_θt∞",
        _ => name,
    };

    /// <summary>Кинематическая вязкость и скорость потока на входной границе.</summary>
    private static (double Nu, double Speed) FreestreamFlow(FlowSetup s, BoundaryCondition bc)
    {
        var flow = FlowModels.Create(s, bc);
        var q = new double[flow.NFlow];
        flow.Freestream(bc, q);
        return (flow.FreestreamKinematicViscosity(bc), Math.Sqrt(q[1] * q[1] + q[2] * q[2]));
    }

    // ================= пристенный шаг сетки =================

    /// <summary>
    /// Совет по пристенному шагу для выбранной модели: текст и признак «шаг подходит». Модели, интегрируемые до стенки,
    /// требуют y⁺ ≲ 1; пристенные функции SA и SST (закон Сполдинга непрерывен от подслоя до логарифмического слоя) —
    /// y⁺ ≲ 300; высокорейнольдсовая k-ε — y⁺ 30–300 (без демпфирования ячейка в буферном слое завышает μt).
    /// </summary>
    public static (string Text, bool Ok) YPlusAdvice(FlowSetup s, YPlusInfo yp)
    {
        if (s.WallFunctionsActive)
        {
            if (yp.Max > 300)
                return ("⚠ y⁺ > 300: пристенная ячейка выходит из логарифмического слоя — уменьшите высоту первой ячейки (y⁺ 30–300).", false);
            if (s.HighReKEpsilon && yp.Median < 15)
                return ("⚠ Высокорейнольдсовая k-ε: y⁺ < 15 — пристенная ячейка в вязком или буферном слое; увеличьте высоту первой ячейки " +
                        "(y⁺ 30–300) или выберите низкорейнольдсовый вариант.", false);
            return (s.HighReKEpsilon
                ? "Шаг подходит для пристенных функций (y⁺ 30–300)."
                : "Шаг подходит: закон стенки Сполдинга непрерывен от вязкого подслоя до логарифмического слоя (y⁺ ≲ 300).", true);
        }
        if (yp.Max <= 1.5) return ("Шаг достаточен для моделей, интегрируемых до стенки (y⁺ ≲ 1).", true);
        return (s.Viscous switch
        {
            ViscousModel.SpalartAllmaras or ViscousModel.KOmegaSst =>
                "⚠ Модель интегрируется до стенки и требует y⁺ ≲ 1 — уменьшите высоту первой ячейки или включите пристенные функции.",
            ViscousModel.KEpsilon =>
                "⚠ Низкорейнольдсовая k-ε требует y⁺ ≲ 1 — уменьшите высоту первой ячейки или выберите стандартную или реализуемую k-ε с пристенными функциями.",
            _ => "⚠ Модель перехода требует y⁺ ≲ 1 — уменьшите высоту первой ячейки.",
        }, false);
    }

    /// <summary>y⁺ центров пристенных ячеек (наибольший, медиана) и откуда он взят.</summary>
    public readonly record struct YPlusInfo(double Max, double Median, bool FromSolution, int Faces);

    /// <summary>
    /// y⁺ центров пристенных ячеек на стенках с прилипанием: по решению (если есть) или оценка до расчёта —
    /// по корреляции турбулентной пластины Cf = 0.026·Re^(−1/7) (Re по опорной длине и скорости первой входной зоны).
    /// null — нет стенок или вязкости.
    /// </summary>
    public static YPlusInfo? WallYPlus(FlowSetup s, Mesh2D mesh, FvSolver? solver = null)
    {
        if (s.Viscous == ViscousModel.Inviscid) return null;
        var walls = s.Boundaries.Where(b => b.Type == BcType.Wall && !b.SlipWall).Select(b => mesh.FindZone(b.Zone)).OfType<FaceZone>().ToList();
        if (walls.Count == 0) return null;
        var faces = walls.SelectMany(z => mesh.ZoneFaces(z.Id)).ToList();
        if (faces.Count == 0) return null;
        var yp = new List<double>(faces.Count);
        if (solver != null && solver.Mesh == mesh)
        {
            foreach (int f in faces) yp.Add(solver.WallShear(f).YPlus);
        }
        else
        {
            var bc = s.Boundaries.FirstOrDefault(b => IsInflow(b.Type));
            if (bc == null) return null;
            var (nu, speed) = FreestreamFlow(s, bc);
            if (!(speed > 0) || !(nu > 0)) return null;
            double re = speed * s.Reference.Length / nu;
            double ut = speed * Math.Sqrt(0.026 / Math.Pow(re, 1.0 / 7) / 2);
            foreach (int f in faces)
            {
                int c = mesh.Owner[f];
                var n = mesh.FaceNormal[f] / mesh.FaceLength[f];
                double d = Math.Abs(Vec2.Dot(mesh.CellCenter[c] - mesh.FaceCenter[f], n));
                yp.Add(d * ut / nu);
            }
        }
        yp.RemoveAll(v => !double.IsFinite(v));
        if (yp.Count == 0) return null;
        yp.Sort();
        return new YPlusInfo(yp[^1], yp[yp.Count / 2], solver != null && solver.Mesh == mesh, yp.Count);
    }
}
