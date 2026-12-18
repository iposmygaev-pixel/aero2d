using System.Globalization;
using System.Text;
using Aero2D.Core.Case;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>Текстовые отчёты для консоли и страниц: силы, панельный метод, нестационарный расчёт, проверка сетки.</summary>
public static class Reports
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    /// <summary>Силы и коэффициенты текущего решения; <paramref name="iterations"/> — номер итерации для подписи.</summary>
    /// <summary>
    /// Число для подписи: точная степень десяти — «10⁵», большие и малые — «2.5·10⁶» (три значащие цифры),
    /// остальные — четыре значащие цифры.
    /// </summary>
    public static string Sci(double v)
    {
        if (!double.IsFinite(v) || v == 0) return v.ToString("G4", Ci);
        int e = (int)Math.Floor(Math.Log10(Math.Abs(v)));
        if (e is >= -2 and <= 3) return v.ToString("G4", Ci);
        double m = v / Math.Pow(10, e);
        if (Math.Abs(m) >= 9.995) { m /= 10; e++; }
        string pow = "10" + string.Concat(e.ToString(Ci).Select(ch => ch == '-' ? '⁻' : "⁰¹²³⁴⁵⁶⁷⁸⁹"[ch - '0']));
        return Math.Abs(Math.Abs(m) - 1) < 5e-4 ? (m < 0 ? "−" : "") + pow : m.ToString("0.##", Ci) + "·" + pow;
    }

    /// <summary>
    /// Теплообмен стенок: тепловой поток зоны Q (Вт на 1 м размаха), средние q̄ и T_w, среднее число Нуссельта
    /// по опорной длине и температуре (для каверны с естественной конвекцией — сравнение с де Валь Дэвисом).
    /// </summary>
    public static string HeatTransfer(FvSolver sv)
    {
        var sb = new StringBuilder();
        var s = sv.Setup;
        sb.AppendLine(string.Create(Ci, $"Теплообмен стенок (T_ref = {s.Reference.Temperature:G5} К, L = {s.Reference.Length:G4} м)"));
        foreach (var b in s.Boundaries.Where(b => b.Type == BcType.Wall && sv.Mesh.FindZone(b.Zone) != null))
        {
            var (q, tw, nu) = sv.ZoneHeatTransfer(b.Zone);
            sb.AppendLine(string.Create(Ci, $"  {b.Zone,-14} Q = {sv.ZoneHeatFlow(b.Zone),12:G6} Вт/м, q̄ = {q,11:G5} Вт/м², T_w = {tw,9:G6} К, Nu = {nu:G5}"));
        }
        return sb.ToString().TrimEnd();
    }

    public static string Forces(ForceCoefficients f, ReferenceValues rf, int iterations)
    {
        var sb = new StringBuilder();
        sb.AppendLine("Силы (на единицу размаха)");
        sb.AppendLine(string.Create(Ci, $"  Fx = {f.Fx,12:G6} Н/м"));
        sb.AppendLine(string.Create(Ci, $"  Fy = {f.Fy,12:G6} Н/м"));
        sb.AppendLine("Коэффициенты (в осях потока)");
        sb.AppendLine(string.Create(Ci, $"  Cl  = {f.Cl,10:F5}"));
        sb.AppendLine(string.Create(Ci, $"  Cd  = {f.Cd,10:F6}"));
        sb.AppendLine(string.Create(Ci, $"    давления = {f.CdPressure,10:F6}"));
        sb.AppendLine(string.Create(Ci, $"    трения   = {f.CdViscous,10:F6}"));
        sb.AppendLine(string.Create(Ci, $"  Cm  = {f.Cm,10:F5}  (отн. ({rf.MomentCenter.X:G4}; {rf.MomentCenter.Y:G4}))"));
        if (Math.Abs(f.Cd) > 1e-9) sb.AppendLine(string.Create(Ci, $"  K = Cl/Cd = {f.Cl / f.Cd:F2}"));
        sb.AppendLine(string.Create(Ci, $"Опорные: q∞ = {rf.DynamicPressure:G6} Па, S = {rf.Area:G4} м², L = {rf.Length:G4} м"));
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"Итераций: {iterations}"));
        return sb.ToString();
    }

    /// <summary>Итоги панельного метода: Cl, Cm, сопротивление, переход и отрыв.</summary>
    public static string Panel(PanelResult r, PanelSettings ps)
    {
        var sb = new StringBuilder();
        sb.AppendLine(string.Create(Ci, $"α = {ps.AlphaDeg:G4}°, Re = {ps.Reynolds:E3}, M = {ps.Mach:G3}"));
        sb.AppendLine(string.Create(Ci, $"  Cl = {r.Cl,9:F4}"));
        sb.AppendLine(string.Create(Ci, $"  Cm = {r.Cm,9:F4}  (отн. 1/4 хорды)"));
        if (ps.Reynolds > 0)
        {
            sb.AppendLine(string.Create(Ci, $"  Cd = {r.Cd,9:F5}  (трение {r.CdFriction:F5}, давление {r.CdPressure:F5})"));
            if (r.Cd > 0) sb.AppendLine(string.Create(Ci, $"  K  = {r.Cl / r.Cd,9:F1}"));
            static string X(double v) => double.IsNaN(v) ? "нет" : v.ToString("F3", Ci);
            sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"  переход: верх x/c = {X(r.XTransitionUpper)}, низ x/c = {X(r.XTransitionLower)}"));
            if (!double.IsNaN(r.XSeparationUpper) || !double.IsNaN(r.XSeparationLower))
                sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"  отрыв: верх x/c = {X(r.XSeparationUpper)}, низ x/c = {X(r.XSeparationLower)}"));
        }
        if (!string.IsNullOrEmpty(r.Notes)) sb.AppendLine("  " + r.Notes);
        return sb.ToString().TrimEnd();
    }

    /// <summary>Результат панельного метода решётки: углы, поворот потока, отношение скоростей, повышение давления, Cl.</summary>
    public static string CascadePanel(CascadePanelResult r, double pitch)
    {
        var sb = new StringBuilder();
        sb.AppendLine(string.Create(Ci, $"Решётка, панельный метод (несжимаемый потенциальный поток), шаг s = {pitch:G4} м"));
        sb.AppendLine(string.Create(Ci, $"  Угол потока на входе β₁ = {r.InletAngleDeg:F2}°, на выходе β₂ = {r.OutletAngleDeg:F2}°, поворот Δβ = {r.DeflectionDeg:F2}°"));
        sb.AppendLine(string.Create(Ci, $"  Средний поток β_m = {r.MeanAngleDeg:F2}°, W₂/W₁ = {r.VelocityRatio:F4}, (p₂ − p₁)/q₁ = {r.PressureRise:F4}"));
        sb.Append(string.Create(Ci, $"  Cl по среднему потоку = {r.Cl:F4}, циркуляция Γ/(W₁·c) = {r.Circulation:F4}"));
        return sb.ToString();
    }

    /// <summary>Сравнение характеристик решётки по расчёту МКО и панельным методом (одна строка на величину).</summary>
    public static string CascadeComparison(CascadeReport r, CascadePanelResult pr)
    {
        var sb = new StringBuilder();
        sb.AppendLine("Сравнение (МКО / панельный метод):");
        sb.AppendLine(string.Create(Ci, $"  β₂ = {r.Outlet.AngleDeg:F2}° / {pr.OutletAngleDeg:F2}°, поворот {r.DeflectionDeg:F2}° / {pr.DeflectionDeg:F2}°"));
        sb.Append(string.Create(Ci, $"  W₂/W₁ = {r.VelocityRatio:F4} / {pr.VelocityRatio:F4}, Cl = {r.Cl:F4} / {pr.Cl:F4}"));
        return sb.ToString();
    }

    /// <summary>
    /// Итоги нестационарного расчёта: при движении тела — первые гармоники Cl и Cm по последним периодам,
    /// иначе — средние и амплитуды по второй половине записи, частота и число Струхаля. null — записано меньше 10 шагов.
    /// </summary>
    public static string? Unsteady(FvSolver s, FlowSetup setup)
    {
        if (s.TimeHistory.Count < 10) return null;
        var t = s.TimeHistory.Select(h => h.Time).ToList();
        var cl = s.TimeHistory.Select(h => h.Forces.Cl).ToList();
        var rf = setup.Reference;
        var mo = setup.Motion;
        if (s.FrameActive && mo.Enabled && s.MotionHistory.Count == s.TimeHistory.Count)
        {
            var a = s.MotionHistory.Select(h => h.AlphaDeg).ToList();
            var cm = s.TimeHistory.Select(h => h.Forces.Cm).ToList();
            var ha = TimeSeries.Harmonic(t, a, mo.Omega, 2);
            var hl = TimeSeries.Harmonic(t, cl, mo.Omega, 2);
            var hm = TimeSeries.Harmonic(t, cm, mo.Omega, 2);
            if (double.IsNaN(ha.Amplitude)) return "Движение тела: записано меньше одного периода, гармоники не определены.";
            if (ha.Amplitude < 1e-9)
            {
                // только вертикальные колебания: угол не меняется, фаза — относительно sin ωt (раньше |dCl/dα| = ∞)
                double Deg(double ph) => ph * 180 / Math.PI;
                return string.Create(Ci, $"Движение тела (вертикальные колебания), k = {mo.ReducedFrequency(rf.Length, rf.Velocity):G3}: " +
                    $"Cl = {hl.Mean:F4} + {hl.Amplitude:F4}·sin(ωt + {Deg(hl.Phase):F1}°), Cm = {hm.Mean:F4} + {hm.Amplitude:F4}·sin(ωt + {Deg(hm.Phase):F1}°)");
            }
            double Lag(double ph) => Math.IEEERemainder(ha.Phase - ph, 2 * Math.PI) * 180 / Math.PI;
            return string.Create(Ci, $"Движение тела, k = {mo.ReducedFrequency(rf.Length, rf.Velocity):G3}: Cl = {hl.Mean:F4} + {hl.Amplitude:F4}·sin(ωt − {Lag(hl.Phase):F1}°), " +
                $"Cm = {hm.Mean:F4} + {hm.Amplitude:F4}·sin(ωt − {Lag(hm.Phase):F1}°) при Δα = {ha.Mean:F2} + {ha.Amplitude:F2}·sin ωt°; " +
                $"|dCl/dα| = {hl.Amplitude / (ha.Amplitude * Math.PI / 180):F3} 1/рад");
        }
        var cd = s.TimeHistory.Select(h => h.Forces.Cd).ToList();
        double fr = TimeSeries.Frequency(t, cl);
        var (clm, cla) = TimeSeries.MeanAmplitude(cl);
        var (cdm, cda) = TimeSeries.MeanAmplitude(cd);
        string st = double.IsNaN(fr) ? "частота не определена (менее трёх периодов)" : string.Create(Ci, $"f = {fr:G4} Гц, St = f·L/U = {fr * rf.Length / rf.Velocity:F4}");
        return string.Create(Ci, $"Вторая половина записи: Cl = {clm:F4} ± {cla:F4}, Cd = {cdm:F4} ± {cda:F4}; {st}");
    }

    /// <summary>Проверка сетки: область, площадь, ячейки с неположительной площадью, замкнутость ячеек.</summary>
    public static string MeshCheck(Mesh2D m)
    {
        var (mn, mx) = m.Bounds();
        int neg = m.CellArea.Count(a => a <= 0);
        double worst = m.MaxClosureError();
        var sb = new StringBuilder();
        sb.AppendLine("Проверка сетки:");
        sb.AppendLine(string.Create(Ci, $"  область: [{mn.X:G4}; {mx.X:G4}] × [{mn.Y:G4}; {mx.Y:G4}] м"));
        sb.AppendLine(string.Create(Ci, $"  площадь области: {m.TotalArea:G6} м²"));
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"  ячеек с неположительной площадью: {neg}"));
        sb.AppendLine(string.Create(Ci, $"  макс. незамкнутость ячейки: {worst:E2}"));
        sb.Append(neg == 0 && worst < 1e-10 ? "  Проверка пройдена." : "  ВНИМАНИЕ: сетка содержит ошибки.");
        return sb.ToString();
    }

    /// <summary>Сводка построенной сетки: число ячеек по типам, зоны, качество.</summary>
    public static string MeshSummary(Mesh2D m, MeshQualityReport q, double seconds)
    {
        int tri = m.CountCells(3), quad = m.CountCells(4);
        var sb = new StringBuilder();
        sb.AppendLine(string.Create(Ci, $"Сетка построена за {seconds:F1} с: ячеек {m.CellCount} (треуг. {tri}, четырёхуг. {quad}, прочих {m.CellCount - tri - quad}), ") +
            $"граней {m.FaceCount}, узлов {m.NodeCount}.");
        sb.AppendLine("Зоны: " + string.Join(", ", m.Zones.Select(z => $"{z.Name} ({z.FaceCount})")));
        sb.Append(string.Create(Ci, $"Качество: мин. ортогональное {q.MinOrthogonalQuality:F3}, макс. скошенность {q.MaxSkewness:F3}, мин. площадь {q.MinArea:E3} м²"));
        if (q.MinArea <= 0) sb.Append("\nВНИМАНИЕ: есть ячейки с неположительной площадью!");
        return sb.ToString();
    }
}
