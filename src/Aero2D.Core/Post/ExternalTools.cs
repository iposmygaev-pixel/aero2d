using System.Diagnostics;
using System.Globalization;

namespace Aero2D.Core.Post;

/// <summary>
/// Внешние программы для форматов, которые нельзя записать без кодеков: видео MP4 (H.264) — через ffmpeg,
/// PDF отчёта — печатью HTML в браузере на основе Chromium (Chrome, Edge, Chromium) без окна.
/// Путь можно задать переменными окружения AERO2D_FFMPEG и AERO2D_BROWSER; иначе — поиск в PATH и в обычных местах установки.
/// </summary>
public static class ExternalTools
{
    /// <summary>Найти ffmpeg (null — не установлен).</summary>
    public static string? FindFfmpeg() =>
        FromEnv("AERO2D_FFMPEG") ?? FindInPath(OperatingSystem.IsWindows() ? "ffmpeg.exe" : "ffmpeg")
        ?? Existing("/opt/homebrew/bin/ffmpeg", "/usr/local/bin/ffmpeg", @"C:\ffmpeg\bin\ffmpeg.exe");

    /// <summary>Найти браузер на основе Chromium для печати в PDF (null — не найден).</summary>
    public static string? FindBrowser()
    {
        if (FromEnv("AERO2D_BROWSER") is { } e) return e;
        foreach (var n in new[] { "chromium", "chromium-browser", "google-chrome", "google-chrome-stable", "microsoft-edge", "chrome", "msedge" })
            if (FindInPath(OperatingSystem.IsWindows() ? n + ".exe" : n) is { } p) return p;
        string pf = Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles), pf86 = Environment.GetFolderPath(Environment.SpecialFolder.ProgramFilesX86);
        return Existing(
            "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
            "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
            "/Applications/Chromium.app/Contents/MacOS/Chromium",
            Path.Combine(pf86, "Microsoft", "Edge", "Application", "msedge.exe"),
            Path.Combine(pf, "Microsoft", "Edge", "Application", "msedge.exe"),
            Path.Combine(pf, "Google", "Chrome", "Application", "chrome.exe"),
            Path.Combine(pf86, "Google", "Chrome", "Application", "chrome.exe"));
    }

    /// <summary>
    /// Записать MP4 (H.264, yuv420p) из кадров BGRA через ffmpeg. Нечётные размеры дополняются до чётных.
    /// Если в ffmpeg нет libx264 — кодек MPEG-4 part 2.
    /// </summary>
    public static void WriteMp4(string path, IReadOnlyList<byte[]> frames, int width, int height, int fps = 12, string? ffmpeg = null)
    {
        if (frames.Count == 0) throw new ArgumentException("Нет кадров");
        if (width <= 0 || height <= 0) throw new ArgumentOutOfRangeException(nameof(width));
        foreach (var f in frames) if (f.Length < width * height * 4) throw new ArgumentException("Размер кадра не совпадает с шириной и высотой");
        ffmpeg ??= FindFfmpeg() ?? throw new InvalidOperationException(
            "Для записи MP4 нужна программа ffmpeg (https://ffmpeg.org): установите её и добавьте в PATH или укажите путь в переменной AERO2D_FFMPEG. Анимацию можно сохранить в GIF без внешних программ.");
        fps = Math.Clamp(fps, 1, 60);
        Exception? last = null;
        foreach (var codec in new[] { "libx264 -preset medium -crf 20", "mpeg4 -q:v 3" })
        {
            try { RunFfmpeg(ffmpeg, path, frames, width, height, fps, codec); return; }
            catch (InvalidOperationException ex) { last = ex; }
        }
        throw last!;
    }

    private static void RunFfmpeg(string ffmpeg, string path, IReadOnlyList<byte[]> frames, int w, int h, int fps, string codec)
    {
        var args = string.Create(CultureInfo.InvariantCulture,
            $"-y -loglevel error -f rawvideo -pix_fmt bgra -s {w}x{h} -r {fps} -i - -vf \"pad=ceil(iw/2)*2:ceil(ih/2)*2\" -c:v {codec} -pix_fmt yuv420p -movflags +faststart \"{path}\"");
        var psi = new ProcessStartInfo(ffmpeg, args)
        {
            RedirectStandardInput = true, RedirectStandardError = true, RedirectStandardOutput = true, UseShellExecute = false, CreateNoWindow = true,
        };
        using var p = Start(psi);
        var err = p.StandardError.ReadToEndAsync();
        var outp = p.StandardOutput.ReadToEndAsync();
        try
        {
            var stdin = p.StandardInput.BaseStream;
            int n = w * h * 4;
            foreach (var f in frames) stdin.Write(f, 0, n);
            stdin.Close();
        }
        catch (IOException) { /* ffmpeg завершился раньше — причина в stderr */ }
        if (!p.WaitForExit(600_000)) { try { p.Kill(true); } catch (InvalidOperationException) { } throw new InvalidOperationException("ffmpeg не завершился за 10 минут"); }
        _ = outp.Result;
        if (p.ExitCode != 0 || !File.Exists(path) || new FileInfo(path).Length == 0)
            throw new InvalidOperationException("ffmpeg: " + (err.Result.Trim() is { Length: > 0 } e ? e : "код " + p.ExitCode));
    }

    /// <summary>Напечатать HTML-файл в PDF браузером без окна (A4, фон включён).</summary>
    public static void HtmlToPdf(string htmlPath, string pdfPath, string? browser = null)
    {
        browser ??= FindBrowser() ?? throw new InvalidOperationException(
            "Для PDF нужен браузер Chrome, Edge или Chromium (путь можно указать в AERO2D_BROWSER). Отчёт сохранён в HTML — его можно напечатать в PDF из любого браузера.");
        if (File.Exists(pdfPath)) File.Delete(pdfPath);
        var url = new Uri(Path.GetFullPath(htmlPath)).AbsoluteUri;
        var profile = Path.Combine(Path.GetTempPath(), "aero2d-pdf-" + Guid.NewGuid().ToString("N"));
        var psi = new ProcessStartInfo(browser)
        {
            UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true, RedirectStandardOutput = true,
        };
        foreach (var a in new[] { "--headless", "--disable-gpu", "--no-sandbox", "--no-first-run", "--no-pdf-header-footer",
                     "--user-data-dir=" + profile, "--print-to-pdf=" + Path.GetFullPath(pdfPath), url })
            psi.ArgumentList.Add(a);
        try
        {
            using var p = Start(psi);
            var err = p.StandardError.ReadToEndAsync(); var o = p.StandardOutput.ReadToEndAsync();
            if (!p.WaitForExit(120_000)) { try { p.Kill(true); } catch (InvalidOperationException) { } throw new InvalidOperationException("Браузер не напечатал PDF за 2 минуты"); }
            _ = o.Result;
            if (!File.Exists(pdfPath) || new FileInfo(pdfPath).Length == 0)
                throw new InvalidOperationException("Браузер не создал PDF: " + err.Result.Trim().Split('\n').LastOrDefault());
        }
        finally { try { Directory.Delete(profile, true); } catch (IOException) { } catch (UnauthorizedAccessException) { } }
    }

    private static Process Start(ProcessStartInfo psi)
    {
        try { return Process.Start(psi) ?? throw new InvalidOperationException("Не удалось запустить " + psi.FileName); }
        catch (System.ComponentModel.Win32Exception ex) { throw new InvalidOperationException("Не удалось запустить " + psi.FileName + ": " + ex.Message, ex); }
    }

    private static string? FromEnv(string name) => Environment.GetEnvironmentVariable(name) is { Length: > 0 } v && File.Exists(v) ? v : null;

    private static string? Existing(params string[] paths) => paths.FirstOrDefault(File.Exists);

    /// <summary>Поиск исполняемого файла в каталогах PATH.</summary>
    public static string? FindInPath(string exe)
    {
        foreach (var dir in (Environment.GetEnvironmentVariable("PATH") ?? "").Split(Path.PathSeparator, StringSplitOptions.RemoveEmptyEntries))
        {
            try { var f = Path.Combine(dir.Trim('"'), exe); if (File.Exists(f)) return f; }
            catch (ArgumentException) { }
        }
        return null;
    }
}
