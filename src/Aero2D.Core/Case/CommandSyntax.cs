using System.Globalization;
using System.Text;
using Aero2D.Core.Design;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>
/// Синтаксис команд, общий для пакетного режима и консоли окна: разбор строки на слова, ключевые слова
/// моделей, параметров серий, целевых величин, ключи мастера и оптимизации.
/// </summary>
public static class CommandSyntax
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    /// <summary>Разбор строки: слова через пробел, «"…"» — одно слово, «#» вне кавычек — комментарий.</summary>
    public static string[] Tokenize(string line)
    {
        var r = new List<string>(); var sb = new StringBuilder(); bool q = false, any = false;
        foreach (char ch in line)
        {
            if (ch == '"') { q = !q; any = true; continue; }
            if (!q && ch == '#') break;
            if (!q && char.IsWhiteSpace(ch)) { if (any) { r.Add(sb.ToString()); sb.Clear(); any = false; } continue; }
            sb.Append(ch); any = true;
        }
        if (any) r.Add(sb.ToString());
        return r.ToArray();
    }

    /// <summary>
    /// Модель течения с вариантом: sa-wf, sst-wf — с пристенными функциями; ke — низкорейнольдсовая k-ε,
    /// ke-std, ke-rlz — стандартная и реализуемая (с пристенными функциями). Без суффикса SA и SST разрешают подслой.
    /// </summary>
    public static void ApplyModel(FlowSetup s, string text)
    {
        string t = text.ToLowerInvariant();
        bool wf = t.EndsWith("-wf", StringComparison.Ordinal);
        if (wf) t = t[..^3];
        var variant = t switch
        {
            "ke-std" or "ke-standard" => KEpsilonVariant.Standard,
            "ke-rlz" or "ke-realizable" => KEpsilonVariant.Realizable,
            _ => KEpsilonVariant.LowReynolds,
        };
        var model = variant == KEpsilonVariant.LowReynolds ? ParseModel(t) : ViscousModel.KEpsilon;
        if (wf && model is not (ViscousModel.SpalartAllmaras or ViscousModel.KOmegaSst))
            throw new ArgumentException("Пристенные функции (-wf) — только для sa и sst; у k-ε — варианты ke-std, ke-rlz");
        s.Viscous = model;
        if (model == ViscousModel.KEpsilon) s.KEpsilonVariant = variant;
        if (model is ViscousModel.SpalartAllmaras or ViscousModel.KOmegaSst)
            s.WallTreatment = wf ? WallTreatment.WallFunctions : WallTreatment.Resolved;
    }

    public static ViscousModel ParseModel(string s) => s.ToLowerInvariant() switch
    {
        "inviscid" or "euler" => ViscousModel.Inviscid,
        "laminar" => ViscousModel.Laminar,
        "sa" => ViscousModel.SpalartAllmaras,
        "sst" => ViscousModel.KOmegaSst,
        "transition" => ViscousModel.TransitionSst,
        "ke" or "kepsilon" or "k-epsilon" => ViscousModel.KEpsilon,
        var x => throw new ArgumentException("Неизвестная модель: " + x),
    };

    public static SeriesParameter ParseParameter(string s) => s.ToLowerInvariant() switch
    {
        "alpha" or "aoa" => SeriesParameter.AngleOfAttack,
        "mach" => SeriesParameter.Mach,
        "re" => SeriesParameter.Reynolds,
        "flap" => SeriesParameter.FlapDeflection,
        "gap" => SeriesParameter.FlapGap,
        "overlap" => SeriesParameter.FlapOverlap,
        "slat" => SeriesParameter.SlatDeflection,
        "slatgap" => SeriesParameter.SlatGap,
        _ => throw new ArgumentException("Параметр серии: alpha, mach, re, flap, gap, overlap, slat, slatgap"),
    };

    public static DesignObjective ParseObjective(string s) => s.ToLowerInvariant() switch
    {
        "cl" => DesignObjective.Lift,
        "cd" => DesignObjective.Drag,
        "cm" => DesignObjective.Moment,
        "ld" => DesignObjective.LiftToDrag,
        _ => throw new ArgumentException("Величина: cl, cd, cm или ld"),
    };

    /// <summary>Вид графика для экспериментальных точек: cp, cf, cl, cd, cm, clcd, series.</summary>
    public static ExperimentTarget ParseExperimentTarget(string s) => TryParseExperimentTarget(s, out var t) ? t
        : throw new ArgumentException("вид графика: cp, cf, cl, cd, cm, clcd, series (не " + s + ")");

    public static bool TryParseExperimentTarget(string s, out ExperimentTarget t)
    {
        ExperimentTarget? r = s.ToLowerInvariant() switch
        {
            "cp" => ExperimentTarget.Cp, "cf" => ExperimentTarget.Cf, "cl" => ExperimentTarget.ClAlpha, "cd" => ExperimentTarget.CdAlpha,
            "cm" => ExperimentTarget.CmAlpha, "clcd" => ExperimentTarget.ClCd, "series" => ExperimentTarget.Series, _ => null,
        };
        t = r ?? default;
        return r != null;
    }

    public static MeshDensity ParseDensity(string s) => s.ToLowerInvariant() switch
    {
        "coarse" => MeshDensity.Coarse, "medium" => MeshDensity.Medium, "fine" => MeshDensity.Fine,
        _ => throw new ArgumentException("густота сетки: coarse, medium, fine"),
    };

    /// <summary>
    /// Ключ команды optimize: число — шагов, cd|ld|cl — цель, adjoint|fd — градиент, lift|thickness — ограничения.
    /// false — ключ не распознан.
    /// </summary>
    public static bool ApplyOptimizeOption(OptimizationSettings o, string x)
    {
        if (int.TryParse(x, NumberStyles.Integer, Ci, out int n)) { o.DesignIterations = n; return true; }
        switch (x.ToLowerInvariant())
        {
            case "cd": o.Goal = OptimizationGoal.MinimizeDrag; return true;
            case "ld": o.Goal = OptimizationGoal.MaximizeLiftToDrag; return true;
            case "cl": o.Goal = OptimizationGoal.MaximizeLift; return true;
            case "adjoint": o.Gradient = GradientMethod.Adjoint; return true;
            case "fd": o.Gradient = GradientMethod.FiniteDifferences; return true;
            case "lift": o.KeepLift = true; return true;
            case "thickness": o.KeepThickness = true; return true;
            default: return false;
        }
    }

    /// <summary>
    /// Ключи оптимизации механизации: число расчётов, цель (cl, ld, cd), lift (Cl не ниже исходного), параметры
    /// (flap — угол закрылка, gap, overlap, slat — угол предкрылка, slatgap). Если параметры названы — меняются только они.
    /// </summary>
    public static void ApplyFlapOptimizeOptions(HighLiftOptimizationSettings o, IEnumerable<string> keys)
    {
        var named = new List<SeriesParameter>();
        foreach (var x in keys)
        {
            if (int.TryParse(x, NumberStyles.Integer, Ci, out int n)) { o.MaxEvaluations = n; continue; }
            switch (x.ToLowerInvariant())
            {
                case "cd": o.Goal = OptimizationGoal.MinimizeDrag; break;
                case "ld": o.Goal = OptimizationGoal.MaximizeLiftToDrag; break;
                case "cl": o.Goal = OptimizationGoal.MaximizeLift; break;
                case "lift": o.KeepLift = true; break;
                case "flap": named.Add(SeriesParameter.FlapDeflection); break;
                case "gap": named.Add(SeriesParameter.FlapGap); break;
                case "overlap": named.Add(SeriesParameter.FlapOverlap); break;
                case "slat": named.Add(SeriesParameter.SlatDeflection); break;
                case "slatgap": named.Add(SeriesParameter.SlatGap); break;
                default: throw new ArgumentException("Неизвестный параметр оптимизации механизации: " + x);
            }
        }
        if (named.Count > 0) foreach (var v in o.Variables) v.Enabled = named.Contains(v.Parameter);
    }

    /// <summary>Ключи мастера «naca=2412 mach=0.3 alpha=4 re=3e6 model=sa mesh=coarse yplus=1 chord=1».</summary>
    public static WizardSettings ParseWizard(IEnumerable<string> keys)
    {
        var w = new WizardSettings();
        foreach (var x in keys)
        {
            int eq = x.IndexOf('=', StringComparison.Ordinal);
            if (eq <= 0) throw new ArgumentException("ожидалось КЛЮЧ=ЗНАЧЕНИЕ: " + x);
            string k = x[..eq].ToLowerInvariant(), v = x[(eq + 1)..];
            double N() => double.TryParse(v, NumberStyles.Float, Ci, out double d) ? d : throw new ArgumentException("ожидалось число: " + x);
            switch (k)
            {
                case "naca": w.NacaCode = v; break;
                case "chord": w.Chord = N(); break;
                case "mach": w.Mach = N(); break;
                case "alpha" or "aoa": w.AlphaDeg = N(); break;
                case "re": w.Reynolds = N(); break;
                case "yplus": w.TargetYPlus = N(); break;
                case "model": w.Model = ParseModel(v); break;
                case "mesh": w.Density = ParseDensity(v); break;
                default: throw new ArgumentException("неизвестный ключ мастера: " + k);
            }
        }
        return w;
    }

    /// <summary>Число в инвариантной записи (точка — разделитель).</summary>
    public static double Number(string s) =>
        double.TryParse(s, NumberStyles.Float, Ci, out double v) ? v : throw new ArgumentException("ожидалось число: " + s);
}
