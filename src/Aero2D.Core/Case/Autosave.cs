using System.Text.Json;

namespace Aero2D.Core.Case;

/// <summary>Запись автосохранения: копия проекта и сведения об исходном файле.</summary>
public sealed record AutosaveEntry(string File, string ProjectName, string? OriginalPath, DateTime Time);

/// <summary>
/// Автосохранение для восстановления после сбоя: копия несохранённого проекта (с сеткой и решением)
/// пишется в служебную папку и удаляется при штатном закрытии. Каждый сеанс программы пишет свой файл,
/// поэтому две открытые копии программы не мешают друг другу.
/// </summary>
public sealed class Autosave
{
    private sealed class Meta
    {
        public string ProjectName { get; set; } = "";
        public string? OriginalPath { get; set; }
        public DateTime Time { get; set; }
    }

    /// <summary>Папка автосохранений.</summary>
    public string Directory { get; }

    /// <summary>Файл этого сеанса (без расширения).</summary>
    public string SessionId { get; }

    public Autosave(string? directory = null, string? sessionId = null)
    {
        Directory = directory ?? DefaultDirectory();
        SessionId = sessionId ?? $"session-{Environment.ProcessId}-{DateTime.UtcNow:yyyyMMddHHmmss}";
    }

    /// <summary>Папка по умолчанию: локальные данные приложения пользователя, Aero2D/autosave.</summary>
    public static string DefaultDirectory()
    {
        var env = Environment.GetEnvironmentVariable("AERO2D_AUTOSAVE");
        if (!string.IsNullOrEmpty(env)) return env;
        var root = Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData);
        if (string.IsNullOrEmpty(root)) root = Path.GetTempPath();
        return Path.Combine(root, "Aero2D", "autosave");
    }

    public string ProjectFile => Path.Combine(Directory, SessionId + ".a2d");
    private string MetaFile => Path.Combine(Directory, SessionId + ".json");

    /// <summary>
    /// Записать копию проекта. Сначала во временный файл, затем переименование — сбой во время записи
    /// не портит предыдущую копию.
    /// </summary>
    public void Write(Project p, string? originalPath)
    {
        System.IO.Directory.CreateDirectory(Directory);
        var tmp = ProjectFile + ".tmp";
        CaseIO.Save(tmp, p);
        File.Move(tmp, ProjectFile, overwrite: true);
        var meta = new Meta { ProjectName = p.Name, OriginalPath = originalPath, Time = DateTime.Now };
        File.WriteAllText(MetaFile, JsonSerializer.Serialize(meta));
    }

    /// <summary>Удалить копию этого сеанса (штатное закрытие, сохранение проекта).</summary>
    public void Clear() => Delete(ProjectFile);

    /// <summary>Копии, оставшиеся от прерванных сеансов (кроме текущего), новые сначала.</summary>
    public List<AutosaveEntry> Orphans() =>
        List().Where(e => !string.Equals(Path.GetFileNameWithoutExtension(e.File), SessionId, StringComparison.Ordinal)).ToList();

    /// <summary>Все копии в папке, новые сначала.</summary>
    public List<AutosaveEntry> List()
    {
        var r = new List<AutosaveEntry>();
        if (!System.IO.Directory.Exists(Directory)) return r;
        foreach (var f in System.IO.Directory.GetFiles(Directory, "*.a2d"))
        {
            Meta? m = null;
            var mf = Path.ChangeExtension(f, ".json");
            try { if (File.Exists(mf)) m = JsonSerializer.Deserialize<Meta>(File.ReadAllText(mf)); }
            catch (JsonException) { }
            r.Add(new AutosaveEntry(f, m?.ProjectName ?? Path.GetFileNameWithoutExtension(f), m?.OriginalPath, m?.Time ?? File.GetLastWriteTime(f)));
        }
        return r.OrderByDescending(e => e.Time).ToList();
    }

    /// <summary>Удалить копию (после восстановления или отказа от него).</summary>
    public static void Delete(string file)
    {
        foreach (var f in new[] { file, Path.ChangeExtension(file, ".json"), file + ".tmp" })
            if (File.Exists(f)) File.Delete(f);
    }
}
