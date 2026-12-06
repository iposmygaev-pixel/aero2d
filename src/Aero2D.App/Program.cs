using System.Diagnostics.CodeAnalysis;
using Avalonia;

namespace Aero2D.App;

internal static class Program
{
    public static string[] Args { get; private set; } = Array.Empty<string>();

    [STAThread, ExcludeFromCodeCoverage] // запуск окна на настоящем дисплее
    public static void Main(string[] args)
    {
        Args = args;
        BuildAvaloniaApp().StartWithClassicDesktopLifetime(args);
    }

    [ExcludeFromCodeCoverage]
    public static AppBuilder BuildAvaloniaApp() =>
        AppBuilder.Configure<App>()
            .UsePlatformDetect()
            .WithInterFont()
            .LogToTrace();
}
