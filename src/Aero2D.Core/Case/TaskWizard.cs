using System.Globalization;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>Густота сетки в мастере новой задачи.</summary>
public enum MeshDensity { Coarse, Medium, Fine }

/// <summary>Ответы мастера новой задачи: профиль, режим обтекания, модель и густота сетки.</summary>
public sealed class WizardSettings
{
    /// <summary>Профиль NACA (4 или 5 цифр, 6-я серия, 6A).</summary>
    public string NacaCode { get; set; } = "0012";
    /// <summary>Хорда, м.</summary>
    public double Chord { get; set; } = 1;
    public double Mach { get; set; } = 0.5;
    /// <summary>Угол потока, °.</summary>
    public double AlphaDeg { get; set; } = 2;
    /// <summary>Число Рейнольдса по хорде (для вязких моделей).</summary>
    public double Reynolds { get; set; } = 6e6;
    public ViscousModel Model { get; set; } = ViscousModel.Inviscid;
    public MeshDensity Density { get; set; } = MeshDensity.Medium;
    /// <summary>Желаемый y⁺ первой ячейки (для турбулентных моделей).</summary>
    public double TargetYPlus { get; set; } = 1;

    /// <summary>Ошибки ввода по-русски; пустой список — можно создавать проект.</summary>
    public List<string> Validate()
    {
        var e = new List<string>();
        var code = (NacaCode ?? "").Trim();
        if (Geometry.Airfoils.CheckNaca(code) is { } err) e.Add(err);
        if (!(Chord > 0)) e.Add("Хорда должна быть больше нуля");
        if (!(Mach > 0) || Mach > 5) e.Add("Число Маха — от 0 до 5");
        if (!(Math.Abs(AlphaDeg) <= 30)) e.Add("Угол потока — от −30° до 30°");
        if (Model != ViscousModel.Inviscid && !(Reynolds >= 10)) e.Add("Число Рейнольдса должно быть не меньше 10");
        if (Model != ViscousModel.Inviscid && !(TargetYPlus > 0)) e.Add("y⁺ должен быть больше нуля");
        return e;
    }
}

/// <summary>
/// Мастер новой задачи: из нескольких ответов (профиль, M, Re, α, модель, густота сетки) собирает
/// проект с C-сеткой, граничными условиями и опорными величинами. Сетка не строится — её строит пользователь.
/// </summary>
public static class TaskWizard
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    public static Project Create(WizardSettings w)
    {
        var errs = w.Validate();
        if (errs.Count > 0) throw new ArgumentException(string.Join("; ", errs));
        var p = new Project { MeshKind = MeshKind.CGrid };
        var b = p.Bodies[0];
        b.Source = BodySource.Naca;
        b.NacaCode = w.NacaCode.Trim();
        b.Chord = w.Chord;

        var s = p.Setup;
        s.Viscous = w.Model;
        bool viscous = w.Model != ViscousModel.Inviscid;
        double T = 288.15;
        double V = w.Mach * Math.Sqrt(s.Material.Gamma * s.Material.R * T);
        foreach (var bc in s.Boundaries)
        {
            bc.Mach = w.Mach; bc.FlowAngleDeg = w.AlphaDeg; bc.Temperature = T;
            bc.SlipWall = !viscous;
            if (viscous) bc.Pressure = w.Reynolds * s.Material.Mu(T) / (V * w.Chord) * s.Material.R * T;
        }
        s.Reference.Length = w.Chord;
        s.Reference.FlowAngleDeg = w.AlphaDeg;

        var (surface, layers, wake) = w.Density switch
        {
            MeshDensity.Coarse => (120, 40, 24),
            MeshDensity.Fine => (320, 96, 64),
            _ => (200, 64, 40),
        };
        var st = p.Structured;
        st.SurfacePoints = surface; st.NormalLayers = layers; st.WakePoints = wake;
        st.FirstCellHeight = FirstCellHeight(w) / w.Chord;

        bool turbulent = w.Model is ViscousModel.SpalartAllmaras or ViscousModel.KOmegaSst or ViscousModel.TransitionSst or ViscousModel.KEpsilon;
        if (turbulent) { s.ForceTolerance = 1e-3; s.Controls.CflMax = 1000; }
        if (w.Model is ViscousModel.KOmegaSst or ViscousModel.TransitionSst)
            foreach (var bc in s.Boundaries) { bc.TurbViscosityRatio = 0.01; bc.TurbIntensity = 0.05; }
        if (w.Model == ViscousModel.KEpsilon) // k-ε нужна турбулентность набегающего потока
            foreach (var bc in s.Boundaries) { bc.TurbViscosityRatio = 10; bc.TurbIntensity = 1; }
        // y⁺ первой ячейки за пределами подслоя — пристенные функции (у k-ε — реализуемый вариант)
        if (turbulent && w.TargetYPlus >= WallFunctionYPlus)
        {
            if (w.Model is ViscousModel.SpalartAllmaras or ViscousModel.KOmegaSst) s.WallTreatment = WallTreatment.WallFunctions;
            if (w.Model == ViscousModel.KEpsilon) s.KEpsilonVariant = KEpsilonVariant.Realizable;
        }
        p.IterationsToRun = turbulent ? 900 : w.Mach > 0.7 ? 400 : 300;
        p.Name = Name(w);
        return p;
    }

    /// <summary>Наименьший y⁺ первой ячейки, при котором мастер включает пристенные функции (SA, SST, k-ε).</summary>
    public const double WallFunctionYPlus = 15;

    /// <summary>
    /// Высота первой ячейки, м. Эйлер — 2·10⁻³ хорды; ламинарное течение — 1/20 толщины пограничного слоя
    /// Блазиуса у задней кромки (5c/√Re); турбулентное — по заданному y⁺ и Cf = 0.026/Re^(1/7).
    /// </summary>
    public static double FirstCellHeight(WizardSettings w)
    {
        switch (w.Model)
        {
            case ViscousModel.Inviscid: return 2e-3 * w.Chord;
            case ViscousModel.Laminar: return 5 * w.Chord / Math.Sqrt(w.Reynolds) / 20;
            default:
                double cf = 0.026 / Math.Pow(w.Reynolds, 1.0 / 7);
                return w.TargetYPlus * w.Chord / (w.Reynolds * Math.Sqrt(cf / 2));
        }
    }

    /// <summary>Имя проекта по ответам: «NACA 2412, M = 0.3, Re = 3e+06, α = 4° (SA)».</summary>
    public static string Name(WizardSettings w)
    {
        string model = w.Model switch
        {
            ViscousModel.Inviscid => "Эйлер", ViscousModel.Laminar => "ламинарное", ViscousModel.SpalartAllmaras => "SA",
            ViscousModel.KOmegaSst => "SST", ViscousModel.KEpsilon => "k-ε", _ => "SST γ–Reθ",
        };
        string re = w.Model == ViscousModel.Inviscid ? "" : string.Create(Ci, $", Re = {w.Reynolds:0.###e+0}");
        return string.Create(Ci, $"NACA {w.NacaCode.Trim()}, M = {w.Mach:0.###}{re}, α = {w.AlphaDeg:0.##}° ({model})");
    }
}
