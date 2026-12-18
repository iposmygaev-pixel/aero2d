using System.Globalization;
using System.Text;
using Aero2D.Core.Conjugate;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>Тексты о твёрдых телах сопряжённого теплообмена: параметры и результаты.</summary>
public static class ConjugateReports
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    /// <summary>Название материала.</summary>
    public static string MaterialName(SolidMaterial m) => m switch
    {
        SolidMaterial.Steel => "углеродистая сталь",
        SolidMaterial.StainlessSteel => "нержавеющая сталь",
        SolidMaterial.Aluminium => "алюминий",
        SolidMaterial.Copper => "медь",
        SolidMaterial.Titanium => "титан",
        SolidMaterial.Glass => "стекло",
        SolidMaterial.Ceramic => "керамика",
        _ => "свой материал",
    };

    /// <summary>Параметры тела одной строкой.</summary>
    public static string Settings(SolidZone z)
    {
        var sb = new StringBuilder();
        sb.Append(string.Create(Ci, $"Твёрдое тело «{z.Zone}»: {MaterialName(z.Material)}, λ = {z.EffectiveConductivity:G4} Вт/(м·К)"));
        if (z.HeatSource != 0) sb.Append(string.Create(Ci, $", источник {z.HeatSource:G5} Вт/м"));
        if (z.Cavity)
            sb.Append(z.CavityCondition == CavityCondition.Temperature
                ? string.Create(Ci, $", полость r = {z.CavityRadius:G4} м, {z.CavityTemperature:G5} К")
                : string.Create(Ci, $", полость r = {z.CavityRadius:G4} м, поток {z.CavityHeatFlux:G5} Вт/м²"));
        if (!z.Enabled) sb.Append(" (выключено)");
        return sb.ToString();
    }

    /// <summary>Результаты расчёта по телам (null — нет расчёта с твёрдыми телами).</summary>
    public static string? Results(FvSolver s)
    {
        if (s.Conjugate is not { } cht) return null;
        var sb = new StringBuilder();
        foreach (var sc in cht.Solids)
        {
            var z = sc.Settings;
            if (sb.Length > 0) sb.AppendLine();
            sb.AppendLine(Settings(z));
            sb.AppendLine(string.Create(Ci, $"  сетка тела: {sc.Mesh.CellCount} ячеек, площадь сечения {sc.Area:G4} м²"));
            var (mn, mx, mean) = sc.Range();
            sb.AppendLine(string.Create(Ci, $"  температура тела: от {mn:F2} до {mx:F2} К, средняя {mean:F2} К"));
            var tw = sc.WallTemperatures;
            double qGas = s.ZoneHeatFlow(z.Zone);
            sb.AppendLine(string.Create(Ci, $"  поверхность: T_w от {tw.Min():F2} до {tw.Max():F2} К; поток в газ {qGas:G6} Вт/м"));
            double gen = z.HeatSource + sc.CavityHeat();
            if (z.HeatSource != 0) sb.AppendLine(string.Create(Ci, $"  источник {z.HeatSource:G6} Вт/м"));
            if (z.Cavity) sb.AppendLine(string.Create(Ci, $"  поток из полости {sc.CavityHeat():G6} Вт/м"));
            double scale = Math.Max(Math.Abs(gen), Math.Abs(qGas));
            if (scale > 0)
                sb.AppendLine(string.Create(Ci, $"  баланс: подведено к телу {gen:G6} Вт/м, отдано газу {qGas:G6} Вт/м, небаланс {Math.Abs(gen - qGas) / scale * 100:G3} %"));
            var (_, twm, nu) = s.ZoneHeatTransfer(z.Zone);
            if (double.IsFinite(nu)) sb.AppendLine(string.Create(Ci, $"  средняя температура поверхности {twm:F2} К, число Нуссельта Nu = {nu:G4}"));
        }
        return sb.ToString().TrimEnd();
    }

    /// <summary>Температура в ячейках твёрдых тел: зона; x, м; y, м; площадь, м²; T, К.</summary>
    public static string ToCsv(FvSolver s)
    {
        if (s.Conjugate is not { } cht) throw new InvalidOperationException("нет расчёта с твёрдым телом");
        var sb = new StringBuilder("zone,x,y,area,T\n");
        foreach (var sc in cht.Solids)
            for (int c = 0; c < sc.Mesh.CellCount; c++)
            {
                var p = sc.Mesh.CellCenter[c];
                sb.Append(string.Create(Ci, $"{sc.Settings.Zone},{p.X:G9},{p.Y:G9},{sc.Mesh.CellArea[c]:G6},{sc.T[c]:G9}\n"));
            }
        return sb.ToString();
    }
}
