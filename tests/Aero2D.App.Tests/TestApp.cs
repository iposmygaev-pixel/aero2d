using Aero2D.App.Tests;
using Avalonia;
using Avalonia.Headless;

[assembly: AvaloniaTestApplication(typeof(TestAppBuilder))]
// окна и диспетчер Avalonia — общие для процесса: тесты интерфейса выполняются последовательно
[assembly: Xunit.CollectionBehavior(DisableTestParallelization = true)]

namespace Aero2D.App.Tests;

public static class TestAppBuilder
{
    public static AppBuilder BuildAvaloniaApp() =>
        AppBuilder.Configure<Aero2D.App.App>()
            .UseSkia()
            .UseHeadless(new AvaloniaHeadlessPlatformOptions { UseHeadlessDrawing = false });
}
