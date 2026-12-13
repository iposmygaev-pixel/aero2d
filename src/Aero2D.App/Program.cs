using System.Diagnostics.CodeAnalysis;
using Avalonia;

namespace Aero2D.App;

internal static class Program
{
    public static string[] Args { get; private set; } = Array.Empty<string>();

    /// <summary>Открывать при запуске пример по умолчанию (в тестах окно создаётся без Main — пустой проект).</summary>
    public static bool OpenStartupExample { get; set; }

    /// <summary>Сохранять настройки программы в файл и вести автосохранение по таймеру (в тестах — нет).</summary>
    public static bool PersistSettings { get; set; }

    [STAThread, ExcludeFromCodeCoverage] // запуск окна на настоящем дисплее
    public static void Main(string[] args)
    {
        Args = args;
        OpenStartupExample = true;
        PersistSettings = true;
        Services.AppSettings.Current = Services.AppSettings.Load();
        Services.Loc.English = Services.AppSettings.Current.Language == "en";
        BuildAvaloniaApp().StartWithClassicDesktopLifetime(args);
    }

    [ExcludeFromCodeCoverage]
    public static AppBuilder BuildAvaloniaApp() =>
        AppBuilder.Configure<App>()
            .UsePlatformDetect()
            .WithInterFont()
            .LogToTrace();
}
