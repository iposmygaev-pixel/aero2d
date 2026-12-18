using System.Globalization;
using System.Text;
using Aero2D.Core.Aeroelastic;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>Отчёты аэроупругого расчёта: конструкция и флаттер по теории Теодорсена, отклик по расчёту.</summary>
public static class AeroelasticReports
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    /// <summary>Флаттер по теории: k-метод (Теодорсен), модель Вагнера–Джонса, дивергенция, моды p-k-метода при текущей V*.</summary>
    public sealed record TheoryResult(FlutterPoint? Exact, FlutterPoint? Jones, double Divergence, PkMode[] Modes);

    public static TheoryResult Analyze(AeroelasticSettings ae) =>
        new(FlutterAnalysis.KMethod(ae).Flutter, FlutterAnalysis.JonesFlutter(ae), FlutterAnalysis.DivergenceSpeedIndex(ae), FlutterAnalysis.PK(ae, ae.SpeedIndex));

    /// <summary>Параметры конструкции в размерном виде при опорных плотности, скорости и хорде.</summary>
    public static string Structure(AeroelasticSettings ae, ReferenceValues rf)
    {
        var s = ae.Dimensional(rf.Density, rf.Velocity, rf.Length);
        var (w1, w2) = FlutterAnalysis.VacuumFrequencies(ae);
        double f = s.OmegaA / (2 * Math.PI);
        return string.Create(Ci,
            $"Сечение: b = {s.B:G4} м, упругая ось на {ae.AxisChordFraction:G3} хорды, m = {s.Mass:G4} кг/м, I_α = {s.Inertia:G4} кг·м, " +
            $"f_h = {s.OmegaH / (2 * Math.PI):G4} Гц, f_α = {f:G4} Гц; связанные частоты в пустоте {w1 * f:G4} и {w2 * f:G4} Гц");
    }

    /// <summary>Отчёт о флаттере по теории при текущих параметрах.</summary>
    public static string Theory(AeroelasticSettings ae, ReferenceValues rf, TheoryResult? r = null)
    {
        r ??= Analyze(ae);
        var sb = new StringBuilder();
        sb.AppendLine("Флаттер по теории Теодорсена (несжимаемый поток, тонкий профиль):");
        sb.AppendLine("  " + Structure(ae, rf));
        double sm = Math.Sqrt(ae.MassRatio), u = rf.Velocity, v = ae.SpeedIndex;
        if (r.Exact is { } fl)
            sb.AppendLine(string.Create(Ci,
                $"  граница флаттера: V*_F = {fl.VStar:F4} (U/(bω_α) = {fl.VStar * sm:F4}), k_F = {fl.K:F4}, ω/ω_α = {fl.FrequencyRatio:F4}; " +
                $"при этой конструкции U_F = {fl.VStar / v * u:G4} м/с"));
        else sb.AppendLine("  флаттер (k-метод) до V* = 10 не найден");
        if (r.Jones is { } jo)
            sb.AppendLine(string.Create(Ci, $"  модель Вагнера–Джонса: {(jo.IsDivergence ? "дивергенция" : "флаттер")} при V* = {jo.VStar:F4}, ω/ω_α = {jo.FrequencyRatio:F4}"));
        sb.AppendLine(double.IsInfinity(r.Divergence)
            ? "  статической дивергенции нет (упругая ось впереди четверти хорды)"
            : string.Create(Ci, $"  дивергенция (квазистационарно): V*_D = {r.Divergence:F4}, U_D = {r.Divergence / v * u:G4} м/с"));
        var fa = ae.Dimensional(rf.Density, rf.Velocity, rf.Length).OmegaA / (2 * Math.PI);
        sb.Append(string.Create(Ci, $"  при V* = {v:G4}: моды p-k-метода — ζ = {r.Modes[0].Damping:F4}, f = {r.Modes[0].FrequencyRatio * fa:G4} Гц; " +
            $"ζ = {r.Modes[1].Damping:F4}, f = {r.Modes[1].FrequencyRatio * fa:G4} Гц — "));
        sb.Append(r.Modes.Min(m => m.Damping) > 0 ? "устойчиво" : "неустойчиво (флаттер)");
        return sb.ToString();
    }

    /// <summary>Частота и демпфирование отклика по расчёту (кручение и изгиб) и сравнение с p-k-методом.</summary>
    public static string? Response(FvSolver s, FlowSetup setup)
    {
        var h = s.AeroelasticHistory;
        if (h.Count < 10) return null;
        var t = h.Select(x => x.Time).ToList();
        var ea = ResponseEstimate.From(t, h.Select(x => x.Alpha).ToList());
        var eh = ResponseEstimate.From(t, h.Select(x => x.H).ToList());
        var sb = new StringBuilder();
        sb.Append(string.Create(Ci, $"Аэроупругий отклик за {t[^1]:G4} с: α от {h.Min(x => x.Alpha) * 180 / Math.PI:F3} до {h.Max(x => x.Alpha) * 180 / Math.PI:F3}°, " +
            $"h от {h.Min(x => x.H):G4} до {h.Max(x => x.H):G4} м"));
        string Est(string name, ResponseEstimate.Result? e) => e is { } r
            ? string.Create(Ci, $"; {name}: f = {r.Frequency:G4} Гц, ζ = {r.Damping:F4}")
            : $"; {name}: мало экстремумов для оценки";
        sb.Append(Est("кручение", ea)).Append(Est("изгиб", eh));
        if (ea is { } a)
            sb.Append(a.Growth > 0 ? " — колебания растут (флаттер)" : " — колебания затухают");
        if (s.AeroelasticStop != null) sb.Append(". ").Append(s.AeroelasticStop.TrimEnd('.'));
        var modes = FlutterAnalysis.PK(setup.Aeroelastic, setup.Aeroelastic.SpeedIndex);
        var rf = setup.Reference;
        double fa = setup.Aeroelastic.Dimensional(rf.Density, rf.Velocity, rf.Length).OmegaA / (2 * Math.PI);
        var lm = modes[0].Damping < modes[1].Damping ? modes[0] : modes[1];
        sb.Append(string.Create(Ci, $". Теория (p-k): наименее демпфированная мода f = {lm.FrequencyRatio * fa:G4} Гц, ζ = {lm.Damping:F4}"));
        return sb.ToString();
    }
}
