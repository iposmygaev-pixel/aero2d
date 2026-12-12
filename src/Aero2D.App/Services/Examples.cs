namespace Aero2D.App.Services;

/// <summary>
/// Готовые примеры — проекты *.a2d с сеткой и решением из папки examples (рядом с программой,
/// при запуске из исходников — в корне репозитория).
/// </summary>
public static class Examples
{
    /// <summary>Пример, который открывается при запуске программы без файла в командной строке.</summary>
    public const string StartupId = "flap2";

    private static readonly Dictionary<string, string> Titles = new(StringComparer.OrdinalIgnoreCase)
    {
        ["flap2"] = "Профиль с двухщелевым закрылком (решение Эйлера)",
    };

    /// <summary>Папка примеров или null, если её нет.</summary>
    public static string? Folder
    {
        get
        {
            for (var d = new DirectoryInfo(AppContext.BaseDirectory); d != null; d = d.Parent)
            {
                var f = Path.Combine(d.FullName, "examples");
                if (Directory.Exists(f) && Directory.EnumerateFiles(f, "*.a2d").Any()) return f;
            }
            return null;
        }
    }

    /// <summary>Файлы примеров, по алфавиту.</summary>
    public static IReadOnlyList<string> Files() =>
        Folder is { } f ? Directory.GetFiles(f, "*.a2d").OrderBy(x => x, StringComparer.Ordinal).ToArray() : Array.Empty<string>();

    /// <summary>Идентификатор примера — имя файла без расширения.</summary>
    public static string Id(string file) => Path.GetFileNameWithoutExtension(file);

    /// <summary>Название для меню.</summary>
    public static string Title(string file) => Titles.TryGetValue(Id(file), out var t) ? t : Id(file);

    /// <summary>Файл примера по идентификатору (без учёта регистра) или null.</summary>
    public static string? Find(string id) => Files().FirstOrDefault(f => string.Equals(Id(f), id, StringComparison.OrdinalIgnoreCase));
}
