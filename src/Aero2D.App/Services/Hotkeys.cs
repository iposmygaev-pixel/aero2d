using Avalonia.Input;

namespace Aero2D.App.Services;

/// <summary>
/// Сочетания клавиш: действие → клавиша. Значения по умолчанию можно переопределить в настройках
/// (<see cref="AppSettings.Hotkeys"/>, страница «Параметры программы» или команда hotkey).
/// Ctrl и ⌘ (Cmd на macOS) равноценны.
/// </summary>
public static class Hotkeys
{
    /// <summary>Действие: ключ, название (по-русски, переводится Loc), клавиша по умолчанию.</summary>
    public sealed record Action(string Id, string Title, string Default);

    public static readonly IReadOnlyList<Action> All = new Action[]
    {
        new("mesh", "Построить сетку", "F5"),
        new("run", "Запуск расчёта", "F6"),
        new("stop", "Остановить расчёт", "Shift+F6"),
        new("help", "Справка по текущей странице", "F1"),
        new("manual", "Руководство пользователя", "Shift+F1"),
        new("save", "Сохранить проект", "Ctrl+S"),
        new("open", "Открыть проект", "Ctrl+O"),
        new("new", "Новый проект", "Ctrl+N"),
        new("undo", "Отменить", "Ctrl+Z"),
        new("redo", "Повторить", "Ctrl+Y"),
        new("image", "Сохранить изображение", "Ctrl+P"),
        new("fit", "Вписать вид", "Ctrl+0"),
        new("theme", "Светлая / тёмная тема", "Ctrl+Shift+T"),
    };

    public static Action? Find(string id) => All.FirstOrDefault(a => string.Equals(a.Id, id, StringComparison.OrdinalIgnoreCase));

    /// <summary>Разобрать запись клавиши («F5», «Ctrl+Shift+S», «Cmd+O»); пустая строка — без клавиши. null — ошибка.</summary>
    public static KeyGesture? Parse(string text, out string? error)
    {
        error = null;
        var t = text.Trim();
        if (t.Length == 0) return null;
        t = t.Replace("Cmd", "Ctrl", StringComparison.OrdinalIgnoreCase).Replace("⌘", "Ctrl", StringComparison.Ordinal)
             .Replace("Command", "Ctrl", StringComparison.OrdinalIgnoreCase).Replace("Meta", "Ctrl", StringComparison.OrdinalIgnoreCase);
        // цифры верхнего ряда: «Ctrl+0» → клавиша D0
        int plus = t.LastIndexOf('+');
        string last = t[(plus + 1)..];
        if (last.Length == 1 && char.IsDigit(last[0])) t = t[..(plus + 1)] + "D" + last;
        try
        {
            var g = KeyGesture.Parse(t);
            if (g.Key == Key.None) { error = "не указана клавиша"; return null; }
            return Normalize(g.Key, g.KeyModifiers);
        }
        catch (Exception ex) when (ex is ArgumentException or FormatException or InvalidOperationException)
        {
            error = "не удалось разобрать «" + text + "»";
            return null;
        }
    }

    /// <summary>Ctrl и ⌘ — одно и то же; Alt+Ctrl и т. п. сохраняются.</summary>
    public static KeyGesture Normalize(Key key, KeyModifiers mods)
    {
        if (mods.HasFlag(KeyModifiers.Meta)) mods = (mods & ~KeyModifiers.Meta) | KeyModifiers.Control;
        return new KeyGesture(key, mods);
    }

    /// <summary>Запись клавиши для показа и настроек: «Ctrl+Shift+S», «F5».</summary>
    public static string Format(KeyGesture? g)
    {
        if (g == null) return "";
        var parts = new List<string>();
        if (g.KeyModifiers.HasFlag(KeyModifiers.Control)) parts.Add("Ctrl");
        if (g.KeyModifiers.HasFlag(KeyModifiers.Shift)) parts.Add("Shift");
        if (g.KeyModifiers.HasFlag(KeyModifiers.Alt)) parts.Add("Alt");
        parts.Add(g.Key switch { >= Key.D0 and <= Key.D9 => ((int)(g.Key - Key.D0)).ToString(System.Globalization.CultureInfo.InvariantCulture), _ => g.Key.ToString() });
        return string.Join("+", parts);
    }

    /// <summary>Действующие клавиши: умолчания с учётом настроек.</summary>
    public static Dictionary<string, KeyGesture?> Effective(AppSettings s)
    {
        var r = new Dictionary<string, KeyGesture?>(StringComparer.OrdinalIgnoreCase);
        foreach (var a in All)
        {
            var text = s.Hotkeys.TryGetValue(a.Id, out var v) ? v : a.Default;
            r[a.Id] = Parse(text, out var err) is { } g ? g : err == null ? null : Parse(a.Default, out _);
        }
        return r;
    }

    /// <summary>Действие для нажатия; дополнительно Ctrl+Shift+Z — повтор, как принято на macOS.</summary>
    public static string? Match(AppSettings s, Key key, KeyModifiers mods)
    {
        var pressed = Normalize(key, mods);
        foreach (var (id, g) in Effective(s))
            if (g != null && g.Key == pressed.Key && g.KeyModifiers == pressed.KeyModifiers) return id;
        if (pressed.Key == Key.Z && pressed.KeyModifiers == (KeyModifiers.Control | KeyModifiers.Shift)) return "redo";
        return null;
    }

    /// <summary>Действия с одинаковой клавишей (для предупреждения в настройках).</summary>
    public static List<(string A, string B, string Gesture)> Conflicts(AppSettings s)
    {
        var eff = Effective(s).Where(kv => kv.Value != null).Select(kv => (kv.Key, G: Format(kv.Value))).ToList();
        var r = new List<(string, string, string)>();
        for (int i = 0; i < eff.Count; i++)
            for (int j = i + 1; j < eff.Count; j++)
                if (eff[i].G == eff[j].G) r.Add((eff[i].Key, eff[j].Key, eff[i].G));
        return r;
    }

    /// <summary>Задать клавишу действия (пустая строка — без клавиши, «default» — по умолчанию). Текст ошибки или null.</summary>
    public static string? Set(AppSettings s, string id, string gesture)
    {
        var a = Find(id);
        if (a == null) return "нет действия «" + id + "»";
        if (gesture.Equals("default", StringComparison.OrdinalIgnoreCase)) { s.Hotkeys.Remove(a.Id); return null; }
        var g = Parse(gesture, out var err);
        if (err != null) return err;
        var text = Format(g);
        if (text == a.Default) s.Hotkeys.Remove(a.Id); else s.Hotkeys[a.Id] = text;
        return null;
    }
}
