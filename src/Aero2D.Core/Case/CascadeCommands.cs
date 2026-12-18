using System.Globalization;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;

namespace Aero2D.Core.Case;

/// <summary>
/// Команда «cascade» консоли окна и пакетного режима: включить или выключить решётку, задать шаг и расстояния до
/// входа и выхода, вывести характеристики по расчёту (report) или панельным методом решётки (panel).
/// </summary>
public static class CascadeCommands
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    public const string Usage = "cascade [on|off] [pitch ШАГ] [inlet ХОРД] [outlet ХОРД] | cascade report | cascade panel";
    public const string Help = "решётка профилей: включить или выключить, шаг (м), расстояния от лопатки до входа и выхода (в хордах); " +
                               "report — углы, поворот и потери по расчёту, panel — панельный метод решётки";

    /// <summary>Текущие параметры решётки одной строкой.</summary>
    public static string Status(Project p)
    {
        var c = p.Cascade;
        if (!c.Enabled) return "Решётка выключена (cascade on — включить).";
        return string.Create(Ci, $"Решётка: шаг s = {c.Pitch:G4} м, вход за {c.InletDistance:G3} хорды, выход за {c.OutletDistance:G3} хорды") +
               (p.IsCascade ? "" : "; нужна треугольная или гибридная сетка");
    }

    /// <summary>
    /// Выполнить команду. <paramref name="changed"/> — изменились параметры решётки (сетка и решение сброшены,
    /// окно должно обновить страницы).
    /// </summary>
    public static string Run(Project p, string[] a, out bool changed)
    {
        changed = false;
        if (a.Length == 1) return Status(p);
        string sub = a[1].ToLowerInvariant();
        if (sub == "report")
            return (p.CascadeReport() ?? throw new ArgumentException("Нет расчёта решётки: включите решётку, постройте сетку и выполните расчёт")).ToText();
        if (sub == "panel")
        {
            if (!p.IsCascade) throw new ArgumentException("Решётка не включена (cascade on) или сетка не треугольная и не гибридная");
            PanelCase.Run(p);
            return Reports.CascadePanel(p.CascadePanelResult!, p.Cascade.Pitch);
        }
        int i = 1;
        if (sub is "on" or "off")
        {
            if (p.Cascade.Enabled != (sub == "on")) changed = true;
            p.EnableCascade(sub == "on");
            i = 2;
        }
        var spec = p.Cascade;
        for (; i < a.Length; i += 2)
        {
            if (i + 1 >= a.Length || !double.TryParse(a[i + 1], NumberStyles.Float, Ci, out double v) || !double.IsFinite(v))
                throw new ArgumentException("Формат: " + Usage);
            switch (a[i].ToLowerInvariant())
            {
                case "pitch":
                    if (v <= 0) throw new ArgumentException("Шаг решётки должен быть положительным");
                    spec.Pitch = v; break;
                case "inlet":
                    if (v <= 0) throw new ArgumentException("Расстояние до входа должно быть положительным");
                    spec.InletDistance = v; break;
                case "outlet":
                    if (v <= 0) throw new ArgumentException("Расстояние до выхода должно быть положительным");
                    spec.OutletDistance = v; break;
                default: throw new ArgumentException("Неизвестный параметр решётки: " + a[i]);
            }
            changed = true;
        }
        if (changed) { p.Mesh = null; p.Solver = null; p.PanelResult = null; p.CascadePanelResult = null; }
        return Status(p);
    }
}
