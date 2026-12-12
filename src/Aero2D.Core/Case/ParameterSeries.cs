using System.Globalization;
using System.Text;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>Параметр серии расчётов.</summary>
public enum SeriesParameter
{
    AngleOfAttack, Mach, Reynolds,
    FlapDeflection, FlapGap, FlapOverlap,
    SlatDeflection, SlatGap,
}

/// <summary>Параметры серии расчётов: изменяемая величина, значения, итерации на точку.</summary>
public sealed class SeriesSettings
{
    public SeriesParameter Parameter { get; set; } = SeriesParameter.Mach;
    public double Start { get; set; } = 0.3;
    public double End { get; set; } = 0.7;
    public double Step { get; set; } = 0.1;
    /// <summary>Значения через пробел или «;» (если заданы — вместо начала, конца и шага).</summary>
    public string Values { get; set; } = "";
    public int IterationsPerPoint { get; set; } = 400;
    public double ForceTolerance { get; set; } = 1e-3;

    public IReadOnlyList<double> Points()
    {
        if (!string.IsNullOrWhiteSpace(Values))
            return Values.Split(new[] { ' ', ';', '\t' }, StringSplitOptions.RemoveEmptyEntries)
                .Select(v => double.Parse(v.Replace(',', '.'), CultureInfo.InvariantCulture)).ToList();
        var a = new List<double>();
        double step = Math.Abs(Step) < 1e-12 ? 1 : Math.Abs(Step);
        if (End >= Start) for (int i = 0; Start + i * step <= End + 1e-9 * step && i < 10000; i++) a.Add(Math.Round(Start + i * step, 10));
        else for (int i = 0; Start - i * step >= End - 1e-9 * step && i < 10000; i++) a.Add(Math.Round(Start - i * step, 10));
        return a;
    }

    public List<string> Validate(Project p)
    {
        var e = new List<string>();
        IReadOnlyList<double> pts;
        try { pts = Points(); }
        catch (FormatException) { e.Add("Значения серии: ожидаются числа через пробел"); return e; }
        if (pts.Count == 0) e.Add("Серия пуста");
        if (pts.Count > 200) e.Add("Не больше 200 точек в серии");
        if (IterationsPerPoint < 1) e.Add("Итераций на точку — не меньше 1");
        if (ParameterSeries.IsGeometric(Parameter) && p.HighLift.Kind == FlapKind.None && !p.HighLift.Slat)
            e.Add("Параметр механизации: в проекте нет закрылка или предкрылка (узел «Геометрия»)");
        if (Parameter is SeriesParameter.SlatDeflection or SeriesParameter.SlatGap && !p.HighLift.Slat) e.Add("В проекте нет предкрылка");
        if (Parameter is SeriesParameter.FlapDeflection or SeriesParameter.FlapGap or SeriesParameter.FlapOverlap && p.HighLift.Kind == FlapKind.None)
            e.Add("В проекте нет закрылка");
        if (Parameter == SeriesParameter.Reynolds && p.Setup.Viscous == ViscousModel.Inviscid) e.Add("Число Рейнольдса: течение невязкое");
        if (Parameter == SeriesParameter.Mach && p.Setup.Solver != SolverKind.DensityBased) e.Add("Число Маха меняется только в сжимаемом расчёте");
        foreach (var v in pts)
            if (Parameter is SeriesParameter.Mach or SeriesParameter.Reynolds or SeriesParameter.FlapGap or SeriesParameter.SlatGap && !(v > 0))
            { e.Add($"Значение {v.ToString(CultureInfo.InvariantCulture)} должно быть положительным"); break; }
        return e;
    }
}

/// <summary>Точка серии.</summary>
public sealed record SeriesPoint(double Value, double Cl, double Cd, double Cm, double CdPressure, double CdViscous,
    int Iterations, bool Converged, int Cells, string? Note);

/// <summary>
/// Серия расчётов по числу Маха, Рейнольдса, углу потока или параметрам механизации. Параметры потока меняются
/// в граничных условиях входа и дальнего поля, и каждая точка продолжает решение предыдущей; параметры
/// механизации меняют геометрию — сетка строится заново, и точка считается с начального поля.
/// Число Рейнольдса по хорде меняется давлением набегающего потока (M и T сохраняются) у сжимаемого
/// решателя и вязкостью — у несжимаемого.
/// </summary>
public static class ParameterSeries
{
    public static bool IsGeometric(SeriesParameter p) => p >= SeriesParameter.FlapDeflection;

    public static string Title(SeriesParameter p) => p switch
    {
        SeriesParameter.AngleOfAttack => "Угол потока α, °",
        SeriesParameter.Mach => "Число Маха",
        SeriesParameter.Reynolds => "Число Рейнольдса",
        SeriesParameter.FlapDeflection => "Отклонение закрылка, °",
        SeriesParameter.FlapGap => "Зазор закрылка, доли хорды",
        SeriesParameter.FlapOverlap => "Перекрытие закрылка, доли хорды",
        SeriesParameter.SlatDeflection => "Отклонение предкрылка, °",
        _ => "Зазор предкрылка, доли хорды",
    };

    private static List<BoundaryCondition> Inflow(FlowSetup s) =>
        s.Boundaries.Where(b => b.Type is BcType.PressureFarfield or BcType.VelocityInlet).ToList();

    /// <summary>Текущее значение параметра в проекте.</summary>
    public static double Current(Project p, SeriesParameter par)
    {
        var s = p.Setup; var bc = Inflow(s).FirstOrDefault();
        var h = p.HighLift;
        return par switch
        {
            SeriesParameter.AngleOfAttack => bc?.FlowAngleDeg ?? 0,
            SeriesParameter.Mach => bc == null ? 0 : bc.Type == BcType.VelocityInlet && s.Solver == SolverKind.DensityBased
                ? bc.Velocity / Math.Sqrt(s.Material.Gamma * s.Material.R * bc.Temperature) : bc.Mach,
            SeriesParameter.Reynolds => Reynolds(p),
            SeriesParameter.FlapDeflection => h.FlapDeflectionDeg,
            SeriesParameter.FlapGap => h.Gap,
            SeriesParameter.FlapOverlap => h.Overlap,
            SeriesParameter.SlatDeflection => h.SlatDeflectionDeg,
            _ => h.SlatGap,
        };
    }

    /// <summary>Число Рейнольдса по опорной длине и параметрам набегающего потока.</summary>
    public static double Reynolds(Project p)
    {
        var s = p.Setup;
        var bc = Inflow(s).FirstOrDefault();
        if (bc == null) return 0;
        s.ComputeReferenceFrom(bc);
        var r = s.Reference;
        double mu = s.Solver == SolverKind.DensityBased ? s.Material.Mu(bc.Temperature) : s.Material.Viscosity;
        return mu > 0 ? r.Density * r.Velocity * r.Length / mu : 0;
    }

    /// <summary>Задать значение параметра в проекте (геометрию — без перестроения сетки).</summary>
    public static void Apply(Project p, SeriesParameter par, double v)
    {
        var s = p.Setup; var h = p.HighLift;
        switch (par)
        {
            case SeriesParameter.AngleOfAttack:
                foreach (var b in Inflow(s)) b.FlowAngleDeg = v;
                s.Reference.FlowAngleDeg = v;
                break;
            case SeriesParameter.Mach:
                foreach (var b in Inflow(s))
                {
                    if (b.Type == BcType.VelocityInlet) b.Velocity = v * Math.Sqrt(s.Material.Gamma * s.Material.R * b.Temperature);
                    else b.Mach = v;
                }
                foreach (var b in s.Boundaries.Where(b => b.Type == BcType.PressureOutlet)) b.Mach = v;
                break;
            case SeriesParameter.Reynolds:
            {
                double re0 = Reynolds(p);
                if (!(re0 > 0)) throw new InvalidOperationException("Не удаётся определить число Рейнольдса исходной постановки");
                double k = v / re0;
                if (s.Solver == SolverKind.DensityBased)
                    foreach (var b in s.Boundaries) { b.Pressure *= k; b.TotalPressure *= k; b.MassFlux *= k; }
                else s.Material.Viscosity /= k;
                break;
            }
            case SeriesParameter.FlapDeflection: h.FlapDeflectionDeg = v; break;
            case SeriesParameter.FlapGap: h.Gap = v; break;
            case SeriesParameter.FlapOverlap: h.Overlap = v; break;
            case SeriesParameter.SlatDeflection: h.SlatDeflectionDeg = v; break;
            default: h.SlatGap = v; break;
        }
        if (IsGeometric(par)) h.Apply(p);
        var inflow = Inflow(s).FirstOrDefault();
        if (inflow != null) s.ComputeReferenceFrom(inflow);
    }

    public static List<SeriesPoint> Run(Project p, SeriesSettings ss,
        Action<double, int, double[]>? onIteration = null, Action<SeriesPoint, FvSolver>? onPoint = null,
        CancellationToken ct = default)
    {
        var errs = ss.Validate(p);
        if (errs.Count > 0) throw new InvalidOperationException(string.Join("; ", errs));
        if (p.Mesh == null) p.PrepareMesh();
        var s = p.Setup;
        bool geom = IsGeometric(ss.Parameter);
        double savedTol = s.ForceTolerance;
        int savedFirst = s.Controls.FirstOrderIterations;
        var result = new List<SeriesPoint>();
        double[]? state = geom ? null : p.Solver?.ExportState();
        try
        {
            s.ForceTolerance = ss.ForceTolerance;
            foreach (var v in ss.Points())
            {
                ct.ThrowIfCancellationRequested();
                Apply(p, ss.Parameter, v);
                if (geom) p.PrepareMesh();
                var solver = new FvSolver(p.Mesh!, s);
                if (state != null && state.Length == solver.W.Length)
                {
                    solver.ImportState(state);
                    s.Controls.FirstOrderIterations = 0;
                }
                bool conv;
                try { conv = solver.Run(ss.IterationsPerPoint, (it, r) => { onIteration?.Invoke(v, it, r); return true; }, ct); }
                finally { s.Controls.FirstOrderIterations = savedFirst; }
                var f = solver.Forces();
                var pt = new SeriesPoint(v, f.Cl, f.Cd, f.Cm, f.CdPressure, f.CdViscous, solver.Iteration, conv, p.Mesh!.CellCount, solver.StopReason);
                result.Add(pt);
                if (!geom) state = solver.ExportState();
                p.Solver = solver;
                onPoint?.Invoke(pt, solver);
            }
        }
        finally
        {
            s.ForceTolerance = savedTol;
            s.Controls.FirstOrderIterations = savedFirst;
            p.SeriesResult = result;
            p.SeriesResultParameter = ss.Parameter;
        }
        return result;
    }

    public static string ToCsv(SeriesParameter par, IEnumerable<SeriesPoint> pts)
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder($"{par};Cl;Cd;Cm;Cd_pressure;Cd_friction;L/D;iterations;converged;cells\n");
        foreach (var x in pts)
            sb.AppendLine(string.Create(ci, $"{x.Value:G8};{x.Cl:G8};{x.Cd:G8};{x.Cm:G8};{x.CdPressure:G8};{x.CdViscous:G8};{(Math.Abs(x.Cd) > 1e-12 ? x.Cl / x.Cd : 0):G6};{x.Iterations};{(x.Converged ? 1 : 0)};{x.Cells}"));
        return sb.ToString();
    }

    public static string Report(SeriesParameter par, IEnumerable<SeriesPoint> pts)
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder($"{Title(par),-28}  Cl         Cd         Cm      Cl/Cd  итер.\n");
        foreach (var x in pts)
            sb.AppendLine(string.Create(ci, $"{x.Value,-28:G6} {x.Cl,9:F5} {x.Cd,10:F6} {x.Cm,9:F5} {(Math.Abs(x.Cd) > 1e-12 ? x.Cl / x.Cd : 0),7:F1} {x.Iterations,5}{(x.Converged ? "" : " *")}"));
        if (pts.Any(x => !x.Converged)) sb.AppendLine("* — точка не сошлась за заданное число итераций");
        return sb.ToString();
    }
}
