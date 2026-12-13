using Aero2D.Core.Case;
using Xunit;

namespace Aero2D.App.Tests;

internal static class Helpers
{
    /// <summary>Временная папка теста (удаляется при Dispose).</summary>
    public sealed class TempDir : IDisposable
    {
        public string Path { get; } = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "a2d-ui-" + Guid.NewGuid().ToString("N")[..8]);
        public TempDir() => Directory.CreateDirectory(Path);
        public string File(string name) => System.IO.Path.Combine(Path, name);
        public void Dispose() { try { Directory.Delete(Path, true); } catch (IOException) { } }
    }

    /// <summary>Грубая сетка, чтобы сценарии интерфейса шли за секунды.</summary>
    public static void Coarse(Project p)
    {
        p.Structured.SurfacePoints = Math.Min(p.Structured.SurfacePoints, 60);
        p.Structured.NormalLayers = Math.Min(p.Structured.NormalLayers, 16);
        p.Structured.WakePoints = Math.Min(p.Structured.WakePoints, 10);
        p.Unstructured.SurfacePoints = Math.Min(p.Unstructured.SurfacePoints, 40);
        p.Unstructured.MaxCellSize = Math.Max(p.Unstructured.MaxCellSize, 4);
    }

    /// <summary>Дождаться конца фоновой операции окна (расчёт, сетка), обрабатывая очередь интерфейса.</summary>
    public static async Task WaitIdle(MainWindow w)
    {
        for (int i = 0; i < 4000 && w.IsBusy; i++) { Avalonia.Threading.Dispatcher.UIThread.RunJobs(); await Task.Delay(5); }
        Avalonia.Threading.Dispatcher.UIThread.RunJobs();
    }

    /// <summary>Выполнить команды консоли по очереди.</summary>
    public static async Task Run(MainWindow w, params string[] lines)
    {
        foreach (var l in lines) await w.Execute(l);
    }

    /// <summary>Открыть каждую страницу дерева и убедиться, что она построилась без ошибок.</summary>
    public static int OpenAllPages(MainWindow w)
    {
        var tags = w.OutlineTags();
        foreach (var t in tags)
        {
            w.Open(t);
            Assert.Equal(t, w.CurrentPage);
            var texts = w.TaskPanelTexts();
            Assert.False(string.IsNullOrWhiteSpace(texts[0]), "нет заголовка страницы " + t);
        }
        WindowTests.AssertNoErrors(w);
        return tags.Count;
    }
}
