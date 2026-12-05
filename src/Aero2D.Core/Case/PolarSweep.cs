using System.Globalization;
using System.Text;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>Параметры расчёта поляры.</summary>
public sealed class PolarSettings
{
    /// <summary>Начальный угол потока, °.</summary>
    public double AlphaStart { get; set; } = -4;
    /// <summary>Конечный угол потока, °.</summary>
    public double AlphaEnd { get; set; } = 10;
    /// <summary>Шаг по углу, °.</summary>
    public double AlphaStep { get; set; } = 2;
    /// <summary>Максимум итераций на точку.</summary>
    public int IterationsPerPoint { get; set; } = 400;
    /// <summary>Сходимость по силам для точки поляры (доля величины Cl, Cd).</summary>
    public double ForceTolerance { get; set; } = 1e-3;

    public IReadOnlyList<double> Angles()
    {
        var a = new List<double>();
        double step = Math.Abs(AlphaStep) < 1e-9 ? 1 : Math.Abs(AlphaStep);
        if (AlphaEnd >= AlphaStart) for (double x = AlphaStart; x <= AlphaEnd + 1e-9; x += step) a.Add(Math.Round(x, 6));
        else for (double x = AlphaStart; x >= AlphaEnd - 1e-9; x -= step) a.Add(Math.Round(x, 6));
        return a;
    }
}

/// <summary>Точка поляры.</summary>
public sealed record PolarPoint(double Alpha, double Cl, double Cd, double Cm, double CdPressure, double CdViscous,
    int Iterations, bool Converged, string? StopReason);

/// <summary>
/// Поляра: серия расчётов по углу потока. Каждая точка стартует с решения предыдущей (продолжение по параметру),
/// поэтому вторая и следующие точки сходятся заметно быстрее. Угол задаётся во всех зонах дальнего поля и входа.
/// </summary>
public static class PolarSweep
{
    /// <param name="onIteration">(угол, итерация, невязки) — для журнала и графиков.</param>
    /// <param name="onPoint">Вызывается после каждой точки; решатель точки можно показать в графике.</param>
    public static List<PolarPoint> Run(Project p, PolarSettings ps,
        Action<double, int, double[]>? onIteration = null, Action<PolarPoint, FvSolver>? onPoint = null,
        CancellationToken ct = default)
    {
        if (p.Mesh == null) throw new InvalidOperationException("Сначала постройте сетку");
        var s = p.Setup;
        var inflow = s.Boundaries.Where(b => b.Type is BcType.PressureFarfield or BcType.VelocityInlet).ToList();
        if (inflow.Count == 0) throw new InvalidOperationException("Нет зон дальнего поля или входа — угол потока задать негде");

        double savedAngle = inflow[0].FlowAngleDeg, savedTol = s.ForceTolerance;
        int savedFirst = s.Controls.FirstOrderIterations;
        var result = new List<PolarPoint>();
        double[]? state = p.Solver?.ExportState();
        try
        {
            s.ForceTolerance = ps.ForceTolerance;
            foreach (var alpha in ps.Angles())
            {
                ct.ThrowIfCancellationRequested();
                foreach (var b in inflow) b.FlowAngleDeg = alpha;
                s.Reference.FlowAngleDeg = alpha;
                var solver = new FvSolver(p.Mesh, s);
                if (state != null && state.Length == solver.W.Length)
                {
                    solver.ImportState(state);
                    // поле уже второго порядка: повторная разгонка первым порядком не нужна
                    s.Controls.FirstOrderIterations = 0;
                }
                bool conv = solver.Run(ps.IterationsPerPoint, (it, r) => { onIteration?.Invoke(alpha, it, r); return true; }, ct);
                s.Controls.FirstOrderIterations = savedFirst;
                var f = solver.Forces();
                var pt = new PolarPoint(alpha, f.Cl, f.Cd, f.Cm, f.CdPressure, f.CdViscous, solver.Iteration, conv, solver.StopReason);
                result.Add(pt);
                state = solver.ExportState();
                p.Solver = solver;
                onPoint?.Invoke(pt, solver);
            }
        }
        finally
        {
            s.ForceTolerance = savedTol;
            s.Controls.FirstOrderIterations = savedFirst;
            p.Polar = result;
            if (result.Count == 0) { foreach (var b in inflow) b.FlowAngleDeg = savedAngle; s.Reference.FlowAngleDeg = savedAngle; }
        }
        return result;
    }

    /// <summary>Таблица поляры (CSV, разделитель «;»).</summary>
    public static string ToCsv(IEnumerable<PolarPoint> pts)
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder("alpha;Cl;Cd;Cm;Cd_pressure;Cd_friction;L/D;iterations;converged\n");
        foreach (var p in pts)
            sb.AppendLine(string.Create(ci, $"{p.Alpha:G6};{p.Cl:G6};{p.Cd:G6};{p.Cm:G6};{p.CdPressure:G6};{p.CdViscous:G6};{(Math.Abs(p.Cd) > 1e-12 ? p.Cl / p.Cd : 0):G6};{p.Iterations};{(p.Converged ? 1 : 0)}"));
        return sb.ToString();
    }

    /// <summary>Текстовая таблица для отчёта.</summary>
    public static string Report(IEnumerable<PolarPoint> pts)
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder("   α, °       Cl         Cd         Cm      K=Cl/Cd  итер.\n");
        foreach (var p in pts)
            sb.AppendLine(string.Create(ci, $"{p.Alpha,7:F2} {p.Cl,10:F5} {p.Cd,10:F6} {p.Cm,10:F5} {(Math.Abs(p.Cd) > 1e-12 ? p.Cl / p.Cd : 0),8:F1} {p.Iterations,5}{(p.Converged ? "" : " *")}"));
        if (pts.Any(p => !p.Converged)) sb.AppendLine("* — точка не сошлась за заданное число итераций");
        return sb.ToString();
    }
}
