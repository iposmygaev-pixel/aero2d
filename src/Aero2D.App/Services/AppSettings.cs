using System.Text.Json;

namespace Aero2D.App.Services;

/// <summary>
/// Настройки программы (не проекта): язык интерфейса, интервал автосохранения, последние файлы.
/// Хранятся в settings.json в папке локальных данных пользователя (Aero2D); путь можно задать
/// переменной окружения AERO2D_SETTINGS.
/// </summary>
public sealed class AppSettings
{
    /// <summary>Язык интерфейса: «ru» или «en».</summary>
    public string Language { get; set; } = "ru";
    /// <summary>Интервал автосохранения, мин (0 — выключено).</summary>
    public double AutosaveMinutes { get; set; } = 5;
    /// <summary>Тема оформления: «light», «dark» или «system» (как в системе).</summary>
    public string Theme { get; set; } = "light";
    /// <summary>Переопределённые сочетания клавиш: действие → клавиша (см. <see cref="Hotkeys"/>).</summary>
    public Dictionary<string, string> Hotkeys { get; set; } = new();
    /// <summary>Последние открытые проекты, новые сначала.</summary>
    public List<string> RecentFiles { get; set; } = new();

    public const int MaxRecent = 10;

    private static readonly JsonSerializerOptions Indented = new() { WriteIndented = true };

    /// <summary>Текущие настройки сеанса.</summary>
    public static AppSettings Current { get; set; } = new();

    public static string DefaultPath()
    {
        var env = Environment.GetEnvironmentVariable("AERO2D_SETTINGS");
        if (!string.IsNullOrEmpty(env)) return env;
        var root = Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData);
        if (string.IsNullOrEmpty(root)) root = Path.GetTempPath();
        return Path.Combine(root, "Aero2D", "settings.json");
    }

    /// <summary>Прочитать настройки; если файла нет или он испорчен — настройки по умолчанию.</summary>
    public static AppSettings Load(string? path = null)
    {
        path ??= DefaultPath();
        try
        {
            if (File.Exists(path) && JsonSerializer.Deserialize<AppSettings>(File.ReadAllText(path)) is { } s)
            {
                s.Language = s.Language == "en" ? "en" : "ru";
                s.AutosaveMinutes = double.IsFinite(s.AutosaveMinutes) ? Math.Clamp(s.AutosaveMinutes, 0, 120) : 5;
                s.RecentFiles ??= new();
                s.Theme = s.Theme is "dark" or "system" ? s.Theme : "light";
                s.Hotkeys = s.Hotkeys == null ? new() : new(s.Hotkeys.Where(kv => Services.Hotkeys.Find(kv.Key) != null && kv.Value != null), StringComparer.OrdinalIgnoreCase);
                return s;
            }
        }
        catch (Exception ex) when (ex is JsonException or IOException or UnauthorizedAccessException) { }
        return new AppSettings();
    }

    /// <summary>Записать настройки; ошибки записи (нет прав) не мешают работе.</summary>
    public bool Save(string? path = null)
    {
        path ??= DefaultPath();
        try
        {
            Directory.CreateDirectory(Path.GetDirectoryName(path)!);
            File.WriteAllText(path, JsonSerializer.Serialize(this, Indented));
            return true;
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException) { return false; }
    }

    /// <summary>Добавить файл в начало списка последних (без повторов, не больше <see cref="MaxRecent"/>).</summary>
    public void AddRecent(string path)
    {
        var full = Path.GetFullPath(path);
        RecentFiles.RemoveAll(f => string.Equals(f, full, OperatingSystem.IsWindows() ? StringComparison.OrdinalIgnoreCase : StringComparison.Ordinal));
        RecentFiles.Insert(0, full);
        if (RecentFiles.Count > MaxRecent) RecentFiles.RemoveRange(MaxRecent, RecentFiles.Count - MaxRecent);
    }
}
