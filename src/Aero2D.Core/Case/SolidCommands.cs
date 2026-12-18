using System.Globalization;
using Aero2D.Core.Conjugate;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>Команда «solid» консоли окна и пакетного режима: твёрдые тела сопряжённого теплообмена.</summary>
public static class SolidCommands
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    public const string Usage = "solid [on|off] [zone ЗОНА] [material steel|stainless|aluminium|copper|titanium|glass|ceramic] [k λ] [source Вт/м] [cavity R|off] [tcav К] [qcav Вт/м²] [size М] | solid report";
    public const string Help = "сопряжённый теплообмен: теплопроводность внутри тела (стенки) — материал, источник тепла, полость с заданной " +
                               "температурой или потоком; report — температура тела и тепловой баланс";

    /// <summary>Тела проекта (по строке на тело).</summary>
    public static string Status(Project p)
    {
        var list = p.Setup.Solids;
        if (list.Count == 0) return "Твёрдых тел нет (solid on — тело внутри стенки).";
        return string.Join("\n", list.Select(ConjugateReports.Settings));
    }

    /// <summary>Стенки — кандидаты для твёрдого тела (зоны граничных условий «стенка»).</summary>
    public static List<string> WallZones(Project p) =>
        p.Setup.Boundaries.Where(b => b.Type == BcType.Wall).Select(b => b.Zone).ToList();

    /// <summary>
    /// Включить или выключить тело в зоне. При включении в несжимаемом расчёте включается уравнение энергии.
    /// Возвращает тело (при выключении — null).
    /// </summary>
    public static SolidZone? Enable(Project p, string zone, bool on)
    {
        var s = p.Setup;
        var z = s.Solids.FirstOrDefault(x => x.Zone == zone);
        if (!on)
        {
            if (z != null) z.Enabled = false;
            return null;
        }
        if (z == null) { z = new SolidZone { Zone = zone }; s.Solids.Add(z); }
        z.Enabled = true;
        if (s.Solver == SolverKind.PressureBasedIncompressible) s.EnergyEquation = true;
        return z;
    }

    public static string Run(Project p, string[] a, out bool changed)
    {
        changed = false;
        if (a.Length == 1) return Status(p);
        string sub = a[1].ToLowerInvariant();
        if (sub == "report")
        {
            if (p.Solver is not { } sv || ConjugateReports.Results(sv) is not { } rep)
                throw new ArgumentException("Нет расчёта с твёрдым телом: включите тело (solid on) и выполните расчёт");
            return rep;
        }
        int i = 1;
        bool? on = null;
        if (sub is "on" or "off") { on = sub == "on"; i = 2; }
        string? zone = null;
        // зона — по ключу zone, иначе единственное тело или первая стенка
        for (int k = i; k + 1 < a.Length; k += 2)
            if (a[k].Equals("zone", StringComparison.OrdinalIgnoreCase)) zone = a[k + 1];
        var walls = WallZones(p);
        zone ??= p.Setup.Solids.Count == 1 ? p.Setup.Solids[0].Zone : walls.FirstOrDefault();
        if (zone == null) throw new ArgumentException("Нет стенок: постройте сетку");
        if (!walls.Contains(zone)) throw new ArgumentException($"Зона «{zone}» — не стенка; стенки: {string.Join(", ", walls)}");
        var z = p.Setup.Solids.FirstOrDefault(x => x.Zone == zone);
        if (on == false)
        {
            if (z == null) throw new ArgumentException($"Твёрдого тела в зоне «{zone}» нет");
            changed = z.Enabled;
            Enable(p, zone, false);
            return Status(p);
        }
        var copy = z?.Clone() ?? new SolidZone { Zone = zone };
        bool any = false;
        for (; i < a.Length; i += 2)
        {
            if (i + 1 >= a.Length) throw new ArgumentException("Формат: " + Usage);
            string key = a[i].ToLowerInvariant(), val = a[i + 1];
            double Num()
            {
                if (!double.TryParse(val, NumberStyles.Float, Ci, out double v) || !double.IsFinite(v)) throw new ArgumentException("Формат: " + Usage);
                return v;
            }
            switch (key)
            {
                case "zone": continue;
                case "material":
                    copy.Material = val.ToLowerInvariant() switch
                    {
                        "steel" => SolidMaterial.Steel, "stainless" => SolidMaterial.StainlessSteel, "aluminium" or "aluminum" => SolidMaterial.Aluminium,
                        "copper" => SolidMaterial.Copper, "titanium" => SolidMaterial.Titanium, "glass" => SolidMaterial.Glass,
                        "ceramic" => SolidMaterial.Ceramic,
                        _ => throw new ArgumentException("Неизвестный материал: " + val),
                    };
                    break;
                case "k": copy.Material = SolidMaterial.Custom; copy.Conductivity = Num(); break;
                case "source": copy.HeatSource = Num(); break;
                case "cavity":
                    if (val.Equals("off", StringComparison.OrdinalIgnoreCase)) copy.Cavity = false;
                    else { copy.Cavity = true; copy.CavityRadius = Num(); }
                    break;
                case "tcav": copy.CavityCondition = CavityCondition.Temperature; copy.CavityTemperature = Num(); break;
                case "qcav": copy.CavityCondition = CavityCondition.HeatFlux; copy.CavityHeatFlux = Num(); break;
                case "size": copy.CellSize = Num(); break;
                default: throw new ArgumentException("Неизвестный параметр твёрдого тела: " + a[i]);
            }
            any = true;
        }
        if (any)
        {
            var err = copy.Validate();
            if (err.Count > 0) throw new ArgumentException(string.Join("; ", err));
        }
        if (on == true || any)
        {
            if (z == null && on != true) throw new ArgumentException($"Твёрдого тела в зоне «{zone}» нет: solid on");
            // включение — с уравнением энергии; правка параметров выключенного тела его не включает
            if (on == true) z = Enable(p, zone, true);
            CopyTo(copy, z!);
            changed = true;
        }
        return Status(p);
    }

    private static void CopyTo(SolidZone from, SolidZone to)
    {
        to.Material = from.Material; to.Conductivity = from.Conductivity; to.HeatSource = from.HeatSource;
        to.Cavity = from.Cavity; to.CavityRadius = from.CavityRadius; to.CavityCenter = from.CavityCenter;
        to.CavityCondition = from.CavityCondition; to.CavityTemperature = from.CavityTemperature;
        to.CavityHeatFlux = from.CavityHeatFlux; to.CellSize = from.CellSize;
    }
}
