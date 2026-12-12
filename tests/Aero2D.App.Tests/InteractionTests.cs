using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.LogicalTree;
using Avalonia.Threading;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Мышь, клавиатура, модальные окна, руководство и редакторы параметров на всех страницах.</summary>
public class InteractionTests
{
    private static async Task WaitIdle(MainWindow w)
    {
        for (int i = 0; i < 4000 && w.IsBusy; i++) { Dispatcher.UIThread.RunJobs(); await Task.Delay(5); }
        Dispatcher.UIThread.RunJobs();
    }

    private static T? Find<T>(ILogical root, Func<T, bool>? pred = null) where T : class =>
        root.GetLogicalDescendants().OfType<T>().FirstOrDefault(x => pred == null || pred(x));

    private static void Click(Button b) => b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));

    [AvaloniaFact]
    public async Task Mouse_ProbePanZoomAndDoubleClick_OnGraphics()
    {
        var w = WindowTests.Create();
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it 2", "contour cp");
        Dispatcher.UIThread.RunJobs();
        var g = w.GraphicsControl;
        AvaloniaHeadlessPlatform.ForceRenderTimerTick(); // кадр отрисован: есть карта ячеек под курсором
        // точка над телом (в центре окна — сам профиль, ячеек там нет)
        var c = g.TranslatePoint(new Point(g.Bounds.Width / 2, g.Bounds.Height / 2 - 60), w)!.Value;
        w.MouseMove(c);
        Assert.Contains("x =", w.CursorText);
        Assert.Contains("ячейка", w.CursorText);
        w.MouseWheel(c, new Vector(0, 1));
        w.MouseWheel(c, new Vector(0, -1));
        w.MouseDown(c, MouseButton.Left); w.MouseMove(c + new Point(30, 10), RawInputModifiers.LeftMouseButton); w.MouseUp(c + new Point(30, 10), MouseButton.Left);
        w.MouseDown(c, MouseButton.Middle); w.MouseMove(c + new Point(-20, 5), RawInputModifiers.MiddleMouseButton); w.MouseUp(c, MouseButton.Middle);
        w.MouseDown(c, MouseButton.Right); w.MouseUp(c, MouseButton.Right);
        w.MouseDown(c, MouseButton.Left); w.MouseUp(c, MouseButton.Left);
        w.MouseDown(c, MouseButton.Left, RawInputModifiers.None); w.MouseUp(c, MouseButton.Left); // двойной щелчок — вписать
        foreach (var tab in new[] { 1, 2, 3, 0 }) { w.ViewTab = tab; Dispatcher.UIThread.RunJobs(); w.MouseMove(c); }
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Keyboard_Shortcuts()
    {
        var w = WindowTests.Create();
        Coarse(w.CurrentProject);
        w.CurrentProject.IterationsToRun = 2;
        w.KeyPressQwerty(PhysicalKey.F5, RawInputModifiers.None); await WaitIdle(w);
        Assert.NotNull(w.CurrentProject.Mesh);
        w.KeyPressQwerty(PhysicalKey.F6, RawInputModifiers.None); await WaitIdle(w);
        Assert.Equal(2, w.CurrentProject.Solver!.Iteration);
        await w.Execute("aoa 4");
        w.KeyPressQwerty(PhysicalKey.Z, RawInputModifiers.Control);
        Assert.NotEqual(4, w.CurrentProject.Setup.Boundaries.First(b => b.Type == Core.Solvers.BcType.PressureFarfield).FlowAngleDeg);
        w.KeyPressQwerty(PhysicalKey.Y, RawInputModifiers.Control);
        Assert.Equal(4, w.CurrentProject.Setup.Boundaries.First(b => b.Type == Core.Solvers.BcType.PressureFarfield).FlowAngleDeg);
        w.KeyPressQwerty(PhysicalKey.Escape, RawInputModifiers.None);
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task ModalDialogs_AskAboutAndConfirmDiscard()
    {
        var w = WindowTests.Create();
        var t = w.AskAsync("Вопрос", "Текст вопроса", "Да", "Нет", "Отмена");
        Dispatcher.UIThread.RunJobs();
        var dlg = Assert.Single(w.OwnedWindows);
        Assert.Equal("Вопрос", dlg.Title);
        Click(Find<Button>(dlg, b => (string?)b.Content == "Нет")!);
        Assert.Equal(1, await t);

        var a = w.AboutAsync();
        Dispatcher.UIThread.RunJobs();
        var about = Assert.Single(w.OwnedWindows);
        Assert.Contains(about.GetLogicalDescendants().OfType<TextBlock>(), tb => tb.Text == "Версия " + MainWindow.AppVersion);
        about.Close();
        await a;

        Assert.True(await w.ConfirmDiscardAsync()); // без изменений — без вопроса
        await w.Execute("aoa 5");
        var c = w.ConfirmDiscardAsync();
        Dispatcher.UIThread.RunJobs();
        Click(Find<Button>(Assert.Single(w.OwnedWindows), b => (string?)b.Content == "Не сохранять")!);
        Assert.True(await c);
        var c2 = w.ConfirmDiscardAsync();
        Dispatcher.UIThread.RunJobs();
        Click(Find<Button>(Assert.Single(w.OwnedWindows), b => (string?)b.Content == "Отмена")!);
        Assert.False(await c2);
    }

    [AvaloniaFact]
    public async Task Manual_IsConvertedToHtml_AndOpened()
    {
        var w = WindowTests.Create();
        string? opened = null;
        w.ExternalOpener = p => opened = p;
        await w.ShowManualAsync();
        Assert.NotNull(opened);
        Assert.EndsWith("aero2d-manual.html", opened);
        var html = File.ReadAllText(opened!);
        Assert.Contains("<h1", html);
        Assert.Contains("Руководство", w.ConsoleLog);
        w.ExternalOpener = _ => throw new InvalidOperationException("нет браузера");
        await w.ShowManualAsync();
        Assert.Contains("Не удалось открыть", w.ConsoleLog);
    }

    /// <summary>
    /// Каждый список, флажок и поле ввода на каждой странице: перебор значений и возврат исходного,
    /// ввод неверного числа (значение должно остаться прежним).
    /// </summary>
    [AvaloniaFact]
    public async Task Editors_OnEveryPage_AcceptChangesAndRejectBadInput()
    {
        var w = WindowTests.Create();
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it 2");
        int combos = 0, boxes = 0, texts = 0;
        foreach (var tag in w.OutlineTags())
        {
            w.Open(tag);
            int nCombo = Panel(w).OfType<ComboBox>().Count();
            for (int k = 0; k < nCombo; k++)
            {
                w.Open(tag);
                var cb = Panel(w).OfType<ComboBox>().ElementAtOrDefault(k);
                if (cb == null || !cb.IsEnabled) continue;
                int orig = cb.SelectedIndex, n = cb.ItemCount;
                for (int i = 0; i < n; i++) { cb.SelectedIndex = i; await WaitIdle(w); }
                cb.SelectedIndex = orig; await WaitIdle(w);
                combos++;
            }
            w.Open(tag);
            foreach (var chk in Panel(w).OfType<CheckBox>().ToList())
            {
                if (!chk.IsEnabled) continue;
                var v = chk.IsChecked;
                chk.IsChecked = !v; await WaitIdle(w);
                chk.IsChecked = v; await WaitIdle(w);
                boxes++;
            }
            w.Open(tag);
            foreach (var tb in Panel(w).OfType<TextBox>().Where(t => !t.IsReadOnly).ToList())
            {
                var old = tb.Text;
                tb.Text = "abc"; tb.RaiseEvent(new KeyEventArgs { RoutedEvent = InputElement.KeyDownEvent, Key = Key.Enter });
                tb.Text = old; tb.RaiseEvent(new KeyEventArgs { RoutedEvent = InputElement.KeyDownEvent, Key = Key.Enter });
                tb.RaiseEvent(new RoutedEventArgs(InputElement.LostFocusEvent));
                texts++;
            }
            await WaitIdle(w);
        }
        Assert.True(combos > 20 && boxes > 5 && texts > 40, $"списков {combos}, флажков {boxes}, полей {texts}");
        WindowTests.AssertNoErrors(w);
    }

    /// <summary>
    /// Щелевой закрылок на странице «Геометрия»: изменение зазора перестраивает тела, смена вида механизации
    /// добавляет дефлектор и переключает структурированную сетку на треугольную, неверный параметр — сообщение об ошибке.
    /// </summary>
    [AvaloniaFact]
    public async Task HighLift_EditGapAndKind_RebuildsBodies()
    {
        var w = WindowTests.Create();
        var p = w.CurrentProject;
        Assert.Equal(Core.Case.MeshKind.CGrid, p.MeshKind);
        w.Open("geometry");
        var kind = Panel(w).OfType<ComboBox>().Single(c => c.SelectedItem?.ToString()?.StartsWith("Нет (тела") == true);
        kind.SelectedIndex = 1; await WaitIdle(w);
        p = w.CurrentProject;
        Assert.Equal(Core.Case.FlapKind.SingleSlotted, p.HighLift.Kind);
        Assert.Equal(new[] { "main", "flap" }, p.Bodies.Select(b => b.Name));
        Assert.Equal(Core.Case.MeshKind.Triangular, p.MeshKind);
        Assert.Contains("body:1", w.OutlineTags());

        void Enter(string from, string to)
        {
            var tb = Panel(w).OfType<TextBox>().First(t => t.Text == from);
            tb.Text = to; tb.RaiseEvent(new KeyEventArgs { RoutedEvent = InputElement.KeyDownEvent, Key = Key.Enter });
        }
        Enter("0.02", "0.035"); await WaitIdle(w);
        Assert.Equal(0.035, p.HighLift.Gap);
        double gap = Core.Case.HighLiftSpec.Distance(p.Bodies[1].Build(), Core.Case.HighLiftSpec.TrailingEdge(p.Bodies[0]));
        Assert.Equal(0.035, gap, 1e-6);
        WindowTests.AssertNoErrors(w);

        // перекрытие, при котором закрылок задевает профиль: ошибка, тела прежние
        var before = p.Bodies[1].OffsetY;
        p.HighLift.Gap = 0.005; p.HighLift.FlapDeflectionDeg = 0;
        Enter("0.01", "0.3"); await WaitIdle(w);
        Assert.Contains("задевает", w.ConsoleLog);
        Assert.Equal(before, p.Bodies[1].OffsetY);
        p.HighLift.Overlap = 0.01; p.HighLift.Gap = 0.02; p.HighLift.FlapDeflectionDeg = 20;

        // неверный код NACA: сообщение в консоли (раньше — необработанное исключение), тела прежние
        w.Open("geometry");
        Enter("4412", "12x4"); await WaitIdle(w);
        Assert.Contains("Основной профиль: Неизвестный код NACA", w.ConsoleLog);
        Assert.Equal(before, p.Bodies[1].OffsetY);
        p.HighLift.MainNaca = "4412";

        w.Open("geometry");
        kind = Panel(w).OfType<ComboBox>().Single(c => c.SelectedItem?.ToString() == "Однощелевой закрылок");
        kind.SelectedIndex = 2; await WaitIdle(w);
        Assert.Equal(new[] { "main", "vane", "flap" }, w.CurrentProject.Bodies.Select(b => b.Name));
        Assert.Contains("body:2", w.OutlineTags());
        await Run(w, "mesh");
        Assert.Contains("vane", w.CurrentProject.Mesh!.Zones.Select(z => z.Name));
    }

    private static IEnumerable<ILogical> Panel(MainWindow w) =>
        w.GetLogicalDescendants().Where(c => c is ComboBox or CheckBox or TextBox && IsInTaskPanel(c));

    private static bool IsInTaskPanel(ILogical c)
    {
        for (var p = c.LogicalParent; p != null; p = p.LogicalParent)
            if (p is StackPanel { Name: "TaskPanel" }) return true;
        return false;
    }
}
