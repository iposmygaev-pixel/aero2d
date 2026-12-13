using System.Globalization;

namespace Aero2D.Core.Case;

/// <summary>
/// Доступ к параметрам проекта по текстовому пути «setup.controls.cflmax», «bodies.0.nacacode»: имена без учёта
/// регистра, элементы списков — по номеру. Используется командами set/get пакетного режима и консоли.
/// </summary>
public static class PropertyPath
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;


    private static (object Owner, System.Reflection.PropertyInfo? Prop, int Index) Resolve(object root, string path)
    {
        var parts = path.Split('.', StringSplitOptions.RemoveEmptyEntries);
        if (parts.Length == 0) throw new ArgumentException("пустой путь");
        object cur = root;
        for (int i = 0; i < parts.Length; i++)
        {
            bool last = i == parts.Length - 1;
            if (cur is System.Collections.IList list && int.TryParse(parts[i], NumberStyles.Integer, Ci, out int k))
            {
                if (k < 0 || k >= list.Count) throw new ArgumentException($"индекс {k} вне списка (элементов {list.Count})");
                if (last) return (list, null, k);
                cur = list[k] ?? throw new ArgumentException("пустой элемент " + parts[i]);
                continue;
            }
            var pi = cur.GetType().GetProperties().FirstOrDefault(x => string.Equals(x.Name, parts[i], StringComparison.OrdinalIgnoreCase))
                ?? throw new ArgumentException($"нет параметра «{parts[i]}» у {cur.GetType().Name}; есть: " +
                    string.Join(", ", cur.GetType().GetProperties().Where(x => x.GetIndexParameters().Length == 0).Select(x => x.Name.ToLowerInvariant())));
            if (last) return (cur, pi, -1);
            cur = pi.GetValue(cur) ?? throw new ArgumentException("параметр «" + parts[i] + "» не задан");
        }
        throw new InvalidOperationException();
    }

    /// <summary>Значение параметра по пути (без учёта регистра, элементы списков — по номеру).</summary>
    public static string Get(object root, string path)
    {
        var (o, pi, k) = Resolve(root, path);
        object? v = pi != null ? pi.GetValue(o) : ((System.Collections.IList)o)[k];
        return v is IFormattable f ? f.ToString(null, Ci) : v?.ToString() ?? "";
    }

    /// <summary>Задать параметр по пути: числа, логические значения, перечисления (по имени), строки.</summary>
    public static string Set(object root, string path, string value)
    {
        var (o, pi, k) = Resolve(root, path);
        var t = pi?.PropertyType ?? o.GetType().GetGenericArguments().FirstOrDefault() ?? typeof(object);
        if (pi != null && !pi.CanWrite) throw new ArgumentException("параметр «" + path + "» только для чтения");
        var u = Nullable.GetUnderlyingType(t) ?? t;
        object v;
        if (u == typeof(string)) v = value;
        else if (u == typeof(bool)) v = value.ToLowerInvariant() is "1" or "true" or "on" or "yes" or "да";
        else if (u.IsEnum)
            v = Enum.GetNames(u).FirstOrDefault(n => string.Equals(n, value, StringComparison.OrdinalIgnoreCase)) is { } name
                ? Enum.Parse(u, name) : throw new ArgumentException("значение: " + string.Join(", ", Enum.GetNames(u)));
        else if (u.IsPrimitive || u == typeof(decimal))
            v = Convert.ChangeType(double.Parse(value, NumberStyles.Float, Ci), u, Ci);
        else throw new ArgumentException("параметр «" + path + "» составной; укажите его поле");
        if (pi != null) pi.SetValue(o, v); else ((System.Collections.IList)o)[k] = v;
        return Get(root, path);
    }

}
