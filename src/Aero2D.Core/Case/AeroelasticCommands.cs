using System.Globalization;
using Aero2D.Core.Aeroelastic;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>
/// Команды «aeroelastic» и «flutter» консоли окна и пакетного режима: параметры профиля с двумя степенями свободы,
/// отклик по расчёту, флаттер по теории.
/// </summary>
public static class AeroelasticCommands
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    public const string Usage = "aeroelastic [on|off] [mu μ] [a A] [xa Xα] [r2 R²] [sigma ωh/ωα] [vstar V*] [zh ζh] [za ζα] [pitch0 ГРАД] [plunge0 h/b] [max ГРАД] | aeroelastic report";
    public const string Help = "аэроупругость: профиль с двумя степенями свободы (изгиб и кручение) — относительная масса, упругая ось, " +
                               "дисбаланс, радиус инерции, отношение частот, приведённая скорость V*, демпфирование, начальное возмущение; report — отклик по расчёту";
    public const string FlutterUsage = "flutter";
    public const string FlutterHelp = "флаттер по теории Теодорсена: граница V*_F (k-метод), модель Вагнера–Джонса, дивергенция, моды p-k-метода";

    /// <summary>Текущие параметры одной строкой.</summary>
    public static string Status(Project p)
    {
        var a = p.Setup.Aeroelastic;
        if (!a.Enabled) return "Аэроупругость выключена (aeroelastic on — включить).";
        return string.Create(Ci, $"Аэроупругость: μ = {a.MassRatio:G4}, a = {a.ElasticAxis:G4}, x_α = {a.StaticImbalance:G4}, r_α² = {a.GyrationRadiusSq:G4}, " +
            $"ω_h/ω_α = {a.FrequencyRatio:G4}, V* = {a.SpeedIndex:G4}, ζ_h = {a.DampingPlunge:G3}, ζ_α = {a.DampingPitch:G3}; шаг по времени {p.Setup.Unsteady.TimeStep:G4} с");
    }

    /// <summary>
    /// Включить или выключить. При включении: нестационарный расчёт, заданное движение выключается, шаг по времени —
    /// по наименее демпфированной моде (p-k-метод при текущей V*).
    /// </summary>
    public static void Enable(Project p, bool on)
    {
        var s = p.Setup;
        s.Aeroelastic.Enabled = on;
        if (!on) return;
        s.Motion.Enabled = false;
        s.Unsteady.Enabled = true;
        p.UpdateReference();
        SetTimeStep(p);
    }

    /// <summary>
    /// Шаг по времени: <paramref name="perPeriod"/> шагов на период наименее демпфированной моды (она определяет
    /// устойчивость), шагов за запуск — на 6 таких периодов.
    /// </summary>
    public static void SetTimeStep(Project p, int perPeriod = 48)
    {
        var s = p.Setup; var rf = s.Reference; var a = s.Aeroelastic;
        if (!(rf.Velocity > 0) || a.Validate().Count > 0) return;
        var modes = FlutterAnalysis.PK(a, a.SpeedIndex);
        var m = modes[0].Damping <= modes[1].Damping ? modes[0] : modes[1];
        double f = m.FrequencyRatio * a.Dimensional(rf.Density, rf.Velocity, rf.Length).OmegaA / (2 * Math.PI);
        if (!(f > 0) || !double.IsFinite(f)) return;
        s.Unsteady.TimeStep = 1 / (f * perPeriod);
        s.Unsteady.Steps = 6 * perPeriod;
    }

    public static string Run(Project p, string[] a, out bool changed)
    {
        changed = false;
        if (a.Length == 1) return Status(p);
        string sub = a[1].ToLowerInvariant();
        var ae = p.Setup.Aeroelastic;
        if (sub == "report")
        {
            if (p.Solver is not { } s || s.AeroelasticHistory.Count == 0)
                throw new ArgumentException("Нет аэроупругого расчёта: включите аэроупругость (aeroelastic on) и выполните расчёт");
            return AeroelasticReports.Response(s, p.Setup) ?? "Записано меньше 10 шагов — отклик не оценивается";
        }
        int i = 1;
        if (sub is "on" or "off")
        {
            changed = ae.Enabled != (sub == "on");
            Enable(p, sub == "on");
            i = 2;
        }
        var copy = ae.Clone();
        for (; i < a.Length; i += 2)
        {
            if (i + 1 >= a.Length || !double.TryParse(a[i + 1], NumberStyles.Float, Ci, out double v) || !double.IsFinite(v))
                throw new ArgumentException("Формат: " + Usage);
            switch (a[i].ToLowerInvariant())
            {
                case "mu": copy.MassRatio = v; break;
                case "a": copy.ElasticAxis = v; break;
                case "xa": copy.StaticImbalance = v; break;
                case "r2": copy.GyrationRadiusSq = v; break;
                case "sigma": copy.FrequencyRatio = v; break;
                case "vstar": copy.SpeedIndex = v; break;
                case "zh": copy.DampingPlunge = v; break;
                case "za": copy.DampingPitch = v; break;
                case "pitch0": copy.InitialPitchDeg = v; break;
                case "plunge0": copy.InitialPlunge = v; break;
                case "max": copy.MaxPitchDeg = v; break;
                default: throw new ArgumentException("Неизвестный параметр аэроупругости: " + a[i]);
            }
        }
        if (a.Length > (sub is "on" or "off" ? 2 : 1))
        {
            var err = copy.Validate();
            if (err.Count > 0) throw new ArgumentException(string.Join("; ", err));
            CopyTo(copy, ae);
            changed = true;
            if (ae.Enabled) SetTimeStep(p);
        }
        return Status(p);
    }

    private static void CopyTo(AeroelasticSettings from, AeroelasticSettings to)
    {
        to.MassRatio = from.MassRatio; to.ElasticAxis = from.ElasticAxis; to.StaticImbalance = from.StaticImbalance;
        to.GyrationRadiusSq = from.GyrationRadiusSq; to.FrequencyRatio = from.FrequencyRatio; to.SpeedIndex = from.SpeedIndex;
        to.DampingPlunge = from.DampingPlunge; to.DampingPitch = from.DampingPitch; to.InitialPitchDeg = from.InitialPitchDeg;
        to.InitialPlunge = from.InitialPlunge; to.MaxPitchDeg = from.MaxPitchDeg;
    }

    /// <summary>Отчёт о флаттере по теории.</summary>
    public static string Flutter(Project p)
    {
        var err = p.Setup.Aeroelastic.Validate();
        if (err.Count > 0) throw new ArgumentException(string.Join("; ", err));
        p.UpdateReference();
        return AeroelasticReports.Theory(p.Setup.Aeroelastic, p.Setup.Reference);
    }
}
