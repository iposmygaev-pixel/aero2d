using System.Globalization;
using System.Text;
using Aero2D.Core.Geometry;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>
/// Команды обработки результатов, общие для консоли окна и пакетного режима: поля пользователя (calc), точечные
/// зонды (probe) и интегралы (integrate). Аргументы — слова команды (a[0] — имя команды); ошибка формата или
/// постановки — <see cref="ArgumentException"/> с понятным текстом.
/// </summary>
public static class PostCommands
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    public const string CalcUsage = "calc [ИМЯ = ВЫРАЖЕНИЕ [ЕДИНИЦА]] | calc del ИМЯ";
    public const string CalcHelp = "поля пользователя: список, задать или изменить (единица — в квадратных скобках), удалить";
    public const string ProbeUsage = "probe [list] | probe add ИМЯ X Y [ВЫРАЖЕНИЕ] | probe del ИМЯ|all | probe spectrum ИМЯ";
    public const string ProbeHelp = "точечные зонды: история величины в точке по итерациям или по времени; спектр и число Струхаля";
    public const string IntegrateUsage = "integrate zone ЗОНА [ВЫР] | line x1 y1 x2 y2 [ВЫР] | area [x0 y0 x1 y1] [ВЫР]";
    public const string IntegrateHelp = "интеграл, среднее и среднее по расходу выражения по граничной зоне, отрезку или области";

    private static bool Same(string a, string b) => string.Equals(a, b, StringComparison.OrdinalIgnoreCase);
    private static bool IsNum(string s, out double v) => double.TryParse(s, NumberStyles.Float, Ci, out v);

    /// <summary>Разбор «ИМЯ = ВЫРАЖЕНИЕ [ЕДИНИЦА]».</summary>
    public static (string Name, string Expression, string Unit) FieldDefinition(string text)
    {
        int eq = text.IndexOf('=');
        if (eq <= 0) throw new ArgumentException("Формат: calc ИМЯ = ВЫРАЖЕНИЕ [ЕДИНИЦА], например calc cpt = (p0 - p_inf)/q_inf");
        string name = text[..eq].Trim(), expr = text[(eq + 1)..].Trim(), unit = "";
        if (expr.EndsWith(']') && expr.LastIndexOf('[') is int lb and >= 0)
        {
            unit = expr[(lb + 1)..^1].Trim();
            expr = expr[..lb].Trim();
        }
        return (name, expr, unit);
    }

    /// <summary>Список полей пользователя построчно.</summary>
    public static string ListFields(IReadOnlyList<CustomField> fields) =>
        fields.Count == 0 ? "Полей пользователя нет (calc ИМЯ = ВЫРАЖЕНИЕ)."
            : string.Join("\n", fields.Select(f => $"  {f.Name} = {f.Expression}" + (string.IsNullOrWhiteSpace(f.Unit) ? "" : $" [{f.Unit}]")));

    /// <summary>calc: задать, изменить, удалить поле или вывести список. Возвращает сообщение.</summary>
    public static string Calc(FlowSetup setup, FvSolver? solver, string[] a)
    {
        var fields = setup.CustomFields;
        if (a.Length == 1 || a.Length == 2 && Same(a[1], "list")) return ListFields(fields);
        if (Same(a[1], "del") || Same(a[1], "delete"))
        {
            if (a.Length < 3) throw new ArgumentException("Укажите имя поля: calc del ИМЯ");
            if (FieldCalculator.Remove(fields, a[2]) is { } re) throw new ArgumentException(re);
            return $"Поле «{a[2]}» удалено.";
        }
        var (name, expr, unit) = FieldDefinition(string.Join(' ', a.Skip(1)));
        var old = fields.FirstOrDefault(f => Same(f.Name, name));
        if (FieldCalculator.Define(fields, name, expr, unit, old?.Name) is { } err) throw new ArgumentException(err);
        var f = fields.First(c => Same(c.Name, name));
        string msg = (old != null ? "Поле изменено: " : "Поле задано: ") + $"{f.Name} = {f.Expression}" + (f.Unit.Length > 0 ? $" [{f.Unit}]" : "");
        if (solver != null && solver.Mesh != null)
        {
            try
            {
                var v = FieldContext.Evaluate(solver.Mesh, solver, fields, f.Expression);
                var fin = v.Where(double.IsFinite).ToArray();
                msg += fin.Length > 0 ? string.Create(Ci, $"; в ячейках от {fin.Min():G5} до {fin.Max():G5}") : "; конечных значений нет";
            }
            catch (InvalidOperationException e) { msg += "; " + e.Message; }
        }
        return msg;
    }

    /// <summary>probe: добавить, удалить, список, спектр. Возвращает сообщение.</summary>
    public static string Probe(FlowSetup setup, FvSolver? solver, string[] a)
    {
        var probes = setup.Probes;
        string sub = a.Length > 1 ? a[1].ToLowerInvariant() : "list";
        switch (sub)
        {
            case "list":
                return ListProbes(setup, solver);
            case "add":
            {
                if (a.Length < 5 || !IsNum(a[3], out double x) || !IsNum(a[4], out double y))
                    throw new ArgumentException("Формат: probe add ИМЯ X Y [ВЫРАЖЕНИЕ]");
                string expr = a.Length > 5 ? string.Join(' ', a.Skip(5)) : "p";
                var p = AddProbe(setup, a[2], x, y, expr);
                return string.Create(Ci, $"Зонд «{p.Name}» в точке ({x:G6}; {y:G6}): {p.Expression}");
            }
            case "del" or "delete":
            {
                if (a.Length < 3) throw new ArgumentException("Укажите зонд: probe del ИМЯ (all — все)");
                if (Same(a[2], "all")) { int n = probes.Count; probes.Clear(); return $"Удалено зондов: {n}."; }
                int i = probes.FindIndex(p => Same(p.Name, a[2]));
                if (i < 0) throw new ArgumentException($"Зонда «{a[2]}» нет");
                string name = probes[i].Name;
                probes.RemoveAt(i);
                return $"Зонд «{name}» удалён.";
            }
            case "spectrum":
            {
                if (a.Length < 3) throw new ArgumentException("Укажите зонд: probe spectrum ИМЯ");
                var tr = solver?.Probes.Find(a[2]) ?? throw new ArgumentException($"У зонда «{a[2]}» нет истории: выполните расчёт");
                var r = SpectrumOf(tr);
                return SpectrumText(tr, r, setup.Reference);
            }
            default:
                throw new ArgumentException("Формат: " + ProbeUsage);
        }
    }

    /// <summary>Добавить зонд с проверкой имени и выражения.</summary>
    public static ProbeSpec AddProbe(FlowSetup setup, string name, double x, double y, string expression)
    {
        name = (name ?? "").Trim(); expression = (expression ?? "").Trim();
        if (name.Length == 0) throw new ArgumentException("Имя зонда не задано");
        if (setup.Probes.Any(p => Same(p.Name, name))) throw new ArgumentException($"Зонд «{name}» уже есть");
        if (!double.IsFinite(x) || !double.IsFinite(y)) throw new ArgumentException("Координаты зонда — конечные числа");
        if (FieldExpression.Check(expression, nm => setup.CustomFields.Any(c => Same(c.Name, nm))) is { } err) throw new ArgumentException(err);
        var p = new ProbeSpec(name, x, y, expression);
        setup.Probes.Add(p);
        return p;
    }

    /// <summary>Список зондов: точка, выражение, последнее значение и число записей.</summary>
    public static string ListProbes(FlowSetup setup, FvSolver? solver)
    {
        if (setup.Probes.Count == 0) return "Зондов нет (probe add ИМЯ X Y [ВЫРАЖЕНИЕ]).";
        var sb = new StringBuilder();
        foreach (var p in setup.Probes)
        {
            var tr = solver?.Probes.Find(p.Name);
            sb.Append(string.Create(Ci, $"  {p.Name,-10} ({p.X:G5}; {p.Y:G5})  {p.Expression}"));
            if (tr?.Error is { } e) sb.Append("  — ").Append(e);
            else if (tr is { Values.Count: > 0 })
                sb.Append(string.Create(Ci, $"  = {tr.Last:G6}  ({tr.Values.Count} {(tr.ByTime ? "шаг." : "итер.")})"));
            else if (tr is { Cell: < 0 }) sb.Append("  — точка вне расчётной области");
            sb.Append('\n');
        }
        return sb.ToString().TrimEnd('\n');
    }

    /// <summary>
    /// Спектр истории зонда по времени: по второй половине записи (переходный участок отбрасывается), а при коротких
    /// записях — по последним 16 шагам.
    /// </summary>
    public static Spectrum.Result SpectrumOf(ProbeTrace tr)
    {
        if (!tr.ByTime) throw new ArgumentException("Спектр строится по истории нестационарного расчёта (по времени)");
        int n = tr.Values.Count;
        if (n < 16) throw new ArgumentException($"Для спектра нужно не меньше 16 шагов по времени (записано {n})");
        double from = n >= 32 ? 0.5 : (n - 16) / (double)(n - 1);
        try { return Spectrum.Compute(tr.X, tr.Values, from); }
        catch (InvalidOperationException e) { throw new ArgumentException(e.Message, e); }
    }

    /// <summary>Текст о пике спектра: частота, амплитуда, число Струхаля по опорным длине и скорости.</summary>
    public static string SpectrumText(ProbeTrace tr, Spectrum.Result r, ReferenceValues rf) =>
        string.Create(Ci, $"Зонд «{tr.Spec.Name}» ({tr.Spec.Expression}): пик спектра f = {r.PeakFrequency:G5} Гц, амплитуда {r.PeakAmplitude:G4}, " +
            $"среднее {r.Mean:G6}; St = f·L/V = {r.Strouhal(rf.Length, rf.Velocity):G4} (L = {rf.Length:G4} м, V = {rf.Velocity:G4} м/с); " +
            $"по {r.Samples} шагам за {r.Duration:G4} с");

    /// <summary>integrate: интеграл по зоне, отрезку или области.</summary>
    public static IntegralResult Integrate(FvSolver solver, string[] a, FieldSampler? sampler = null)
    {
        if (a.Length < 2) throw new ArgumentException("Формат: " + IntegrateUsage);
        string Expr(int from) => a.Length > from ? string.Join(' ', a.Skip(from)) : "p";
        switch (a[1].ToLowerInvariant())
        {
            case "zone":
                if (a.Length < 3) throw new ArgumentException("Укажите зону: integrate zone ЗОНА [ВЫРАЖЕНИЕ]");
                if (solver.Mesh.FindZone(a[2]) == null) throw new ArgumentException($"Зоны «{a[2]}» нет: " + string.Join(", ", solver.Mesh.Zones.Select(z => z.Name)));
                return Integrals.Zone(solver, a[2], Expr(3));
            case "line":
            {
                if (a.Length < 6 || !IsNum(a[2], out double x1) || !IsNum(a[3], out double y1) || !IsNum(a[4], out double x2) || !IsNum(a[5], out double y2))
                    throw new ArgumentException("Формат: integrate line x1 y1 x2 y2 [ВЫРАЖЕНИЕ]");
                return Integrals.Line(solver, new Vec2(x1, y1), new Vec2(x2, y2), Expr(6), sampler: sampler);
            }
            case "area":
            {
                if (a.Length >= 6 && IsNum(a[2], out double x0) && IsNum(a[3], out double y0) && IsNum(a[4], out double x1) && IsNum(a[5], out double y1))
                    return Integrals.Area(solver, Expr(6), new Vec2(Math.Min(x0, x1), Math.Min(y0, y1)), new Vec2(Math.Max(x0, x1), Math.Max(y0, y1)));
                return Integrals.Area(solver, Expr(2));
            }
            default:
                throw new ArgumentException("Формат: " + IntegrateUsage);
        }
    }
}
