using Aero2D.Core.Case;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>Величина на стенке для XY-графика.</summary>
public enum WallQuantity { Cp, Cf, YPlus, Pressure, HeatFlux, WallTemperature, Stanton, Nusselt }

/// <summary>Величина графика поляры.</summary>
public enum PolarPlot { ClAlpha, CdAlpha, CmAlpha, ClCd, KAlpha }

/// <summary>Именованный набор точек графика.</summary>
public sealed record PlotLine(string Name, List<(double X, double Y)> Points);

/// <summary>Данные XY-графиков без привязки к интерфейсу: распределения по стенке, поляра.</summary>
public static class PlotData
{
    public static readonly string[] WallQuantityNames = { "Cp", "Cf", "y+", "p, Па", "q, Вт/м² (из стенки в газ)", "T стенки, К", "St", "Nu" };

    /// <summary>Величина относится к теплообмену (имеет смысл для сжимаемого вязкого решателя).</summary>
    public static bool IsThermal(WallQuantity q) => q >= WallQuantity.HeatFlux;
    public static readonly string[] PolarPlotNames = { "Cl(α)", "Cd(α)", "Cm(α)", "Поляра Cl(Cd)", "Качество K(α) = Cl/Cd" };

    /// <summary>
    /// Распределение величины по зоне стенки: x отсчитывается от передней кромки тела этой зоны и делится на хорду
    /// (для канала — x в метрах). Для профиля точки делятся на верхнюю и нижнюю поверхности по нормали грани.
    /// </summary>
    public static List<PlotLine> Wall(Project p, string zone, WallQuantity q)
    {
        var lines = new List<PlotLine>();
        bool channel = p.MeshKind == MeshKind.Channel;
        var (x0, c) = WallScale(p, zone);
        if (p.Solver is { } s && p.Mesh?.FindZone(zone) is { } z)
        {
            var upper = new List<(double, double)>(); var lower = new List<(double, double)>();
            var rf = p.Setup.Reference;
            bool inviscid = p.Setup.Viscous == ViscousModel.Inviscid;
            foreach (int f in p.Mesh.ZoneFaces(z.Id))
            {
                int cell = p.Mesh.Owner[f];
                double val = q switch
                {
                    WallQuantity.Cp => (s.Pressure(cell) - rf.Pressure) / rf.DynamicPressure,
                    WallQuantity.Cf => inviscid ? 0 : s.WallShear(f).TauW / rf.DynamicPressure,
                    WallQuantity.YPlus => inviscid ? 0 : s.WallShear(f).YPlus,
                    WallQuantity.HeatFlux => s.WallHeatFlux(f).Q,
                    WallQuantity.WallTemperature => s.WallHeatFlux(f).Tw,
                    WallQuantity.Stanton => s.HeatTransferNumbers(s.WallHeatFlux(f).Q, s.WallHeatFlux(f).Tw).St,
                    WallQuantity.Nusselt => s.HeatTransferNumbers(s.WallHeatFlux(f).Q, s.WallHeatFlux(f).Tw).Nu,
                    _ => s.Pressure(cell),
                };
                if (!double.IsFinite(val)) continue;
                var fc = p.Mesh.FaceCenter[f];
                // внешняя нормаль стенки (из жидкости) смотрит внутрь тела: верхняя поверхность — нормаль вниз
                bool isUpper = channel || p.Mesh.FaceNormal[f].Y < 0;
                (isUpper ? upper : lower).Add(((fc.X - x0) / c, val));
            }
            upper.Sort(); lower.Sort();
            lines.Add(new PlotLine("МКО" + (channel ? "" : ", верх"), upper));
            if (lower.Count > 0) lines.Add(new PlotLine("МКО, низ", lower));
        }
        if (p.PanelResult is { } pr && q is WallQuantity.Cp or WallQuantity.Cf && !channel)
        {
            var up = new List<(double, double)>(); var lo = new List<(double, double)>();
            foreach (var sp in pr.Surface) (sp.Upper ? up : lo).Add((sp.X, q == WallQuantity.Cp ? sp.Cp : sp.Cf));
            up.Sort(); lo.Sort();
            lines.Add(new PlotLine("Панельный метод, верх", up));
            lines.Add(new PlotLine("Панельный метод, низ", lo));
        }
        return lines;
    }

    /// <summary>Начало отсчёта и масштаб по x для зоны стенки: передняя кромка и хорда тела, для канала — (0, 1).</summary>
    public static (double X0, double Scale) WallScale(Project p, string zone)
    {
        if (p.MeshKind == MeshKind.Channel) return (0, 1);
        var body = p.Bodies.FirstOrDefault(b => b.Zone == zone);
        return body != null ? (body.OffsetX, body.Chord) : (0, p.Setup.Reference.Length);
    }

    /// <summary>Точки поляры для выбранного вида графика.</summary>
    public static List<(double X, double Y)> Polar(IEnumerable<PolarPoint> points, PolarPlot kind) =>
        points.Select(pt => kind switch
        {
            PolarPlot.ClAlpha => (pt.Alpha, pt.Cl),
            PolarPlot.CdAlpha => (pt.Alpha, pt.Cd),
            PolarPlot.CmAlpha => (pt.Alpha, pt.Cm),
            PolarPlot.ClCd => (pt.Cd, pt.Cl),
            _ => (pt.Alpha, Math.Abs(pt.Cd) > 1e-12 ? pt.Cl / pt.Cd : 0),
        }).ToList();

    /// <summary>Подписи осей графика поляры.</summary>
    public static (string X, string Y) PolarAxes(PolarPlot kind) => kind switch
    {
        PolarPlot.ClAlpha => ("α, °", "Cl"), PolarPlot.CdAlpha => ("α, °", "Cd"), PolarPlot.CmAlpha => ("α, °", "Cm"),
        PolarPlot.ClCd => ("Cd", "Cl"), _ => ("α, °", "Cl/Cd"),
    };

    /// <summary>Петля гистерезиса: Cl и Cm по добавке к углу атаки (последние общие точки истории движения и сил).</summary>
    public static (List<(double, double)> Cl, List<(double, double)> Cm) Hysteresis(FvSolver s)
    {
        var cl = new List<(double, double)>(); var cm = new List<(double, double)>();
        int n = Math.Min(s.MotionHistory.Count, s.TimeHistory.Count);
        for (int i = 0; i < n; i++)
        {
            var f = s.TimeHistory[s.TimeHistory.Count - n + i].Forces;
            double a = s.MotionHistory[s.MotionHistory.Count - n + i].AlphaDeg;
            cl.Add((a, f.Cl)); cm.Add((a, f.Cm));
        }
        return (cl, cm);
    }

    /// <summary>Таблица «x;y;Cp;Cf» распределения по стенке (CSV с разделителем «;»).</summary>
    public static string WallCsv(FvSolver s, string zone)
    {
        bool heat = s.IsCompressible && s.Setup.Viscous != ViscousModel.Inviscid;
        var sb = new System.Text.StringBuilder(heat ? "x;y;Cp;Cf;q;Tw\n" : "x;y;Cp;Cf\n");
        var faces = s.Mesh.FindZone(zone) is { } z ? s.Mesh.ZoneFaces(z.Id).ToList() : new List<int>();
        var rows = Fields.WallDistribution(s, zone);
        for (int i = 0; i < rows.Count; i++)
        {
            var r = rows[i];
            string line = string.Create(System.Globalization.CultureInfo.InvariantCulture, $"{r.X:G9};{r.Y:G9};{r.Cp:G9};{r.Cf:G9}");
            if (heat)
            {
                var (q, tw) = s.WallHeatFlux(faces[i]);
                line += string.Create(System.Globalization.CultureInfo.InvariantCulture, $";{q:G9};{tw:G9}");
            }
            sb.AppendLine(line);
        }
        return sb.ToString();
    }
}
