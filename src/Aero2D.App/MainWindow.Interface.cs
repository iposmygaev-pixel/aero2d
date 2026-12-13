using Aero2D.App.Services;
using Aero2D.App.Views;
using Aero2D.Core.Post;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Styling;
using Avalonia.VisualTree;

namespace Aero2D.App;

/// <summary>Оформление и удобство: тема, настраиваемые клавиши, контекстная справка (этап 24).</summary>
public partial class MainWindow
{
    // ----- тема -----

    private static ThemeVariant Variant(string theme) => theme switch
    {
        "dark" => ThemeVariant.Dark,
        "system" => ThemeVariant.Default,
        _ => ThemeVariant.Light,
    };

    /// <summary>Применить тему из настроек: окно и ресурсы — через ThemeVariant, самостоятельно рисуемые виды перерисовываются.</summary>
    internal void ApplyTheme()
    {
        if (Application.Current is { } app) app.RequestedThemeVariant = Variant(AppSettings.Current.Theme);
        RedrawViews();
    }

    private void RedrawViews()
    {
        Graphics.Refresh();
        foreach (var v in this.GetVisualDescendants())
            if (v is PlotView or IconView) v.InvalidateVisual();
    }

    private void SetTheme(string theme)
    {
        AppSettings.Current.Theme = theme;
        SaveSettings();
        ApplyTheme();
        SetStatus(theme == "dark" ? "Тёмная тема" : theme == "system" ? "Тема как в системе" : "Светлая тема");
    }

    private static readonly string[] ThemeIds = { "light", "dark", "system" };
    private static readonly string[] ThemeNames = { "Светлая", "Тёмная", "Как в системе" };

    // ----- клавиши -----

    /// <summary>Выполнить действие сочетания клавиш.</summary>
    internal async Task RunHotkey(string id)
    {
        switch (id)
        {
            case "mesh": await Safe(BuildMesh); break;
            case "run": await Safe(() => RunSolver()); break;
            case "stop": Stop(); break;
            case "help": await Safe(() => ShowManual(ContextHelp.Section(_currentPage))); break;
            case "manual": await Safe(() => ShowManual()); break;
            case "save": await Safe(Save); break;
            case "open": await Safe(OpenDialog); break;
            case "new": if (!_busy && await ConfirmDiscard()) NewProject(); break;
            case "undo": UndoRedo(false); break;
            case "redo": UndoRedo(true); break;
            case "image": await Safe(SaveImage); break;
            case "fit": Graphics.Fit(); break;
            case "theme": SetTheme(ViewPalette.Dark ? "light" : "dark"); break;
        }
    }

    /// <summary>Подпись клавиши действия для подсказок: « (F5)» или пусто.</summary>
    internal static string KeyHint(string id) =>
        Hotkeys.Effective(AppSettings.Current).TryGetValue(id, out var g) && g != null ? " (" + Hotkeys.Format(g) + ")" : "";

    private void PageHotkeys(PropertyGrid g)
    {
        var s = AppSettings.Current;
        foreach (var a in Hotkeys.All)
        {
            var box = new TextBox
            {
                Text = s.Hotkeys.TryGetValue(a.Id, out var v) ? v : a.Default,
                Watermark = "—", MinHeight = 24, Tag = a.Id,
            };
            ToolTip.SetTip(box, Loc.T("Например: F5, Ctrl+Shift+S; пусто — без клавиши. По умолчанию: ") + a.Default);
            box.LostFocus += (_, _) => CommitHotkey(a.Id, box);
            box.KeyDown += (_, e) => { if (e.Key == Key.Enter) { CommitHotkey(a.Id, box); e.Handled = true; } };
            g.AddRow(new TextBlock { Text = Loc.T(a.Title), VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 1, 8, 1) }, box);
        }
    }

    private void CommitHotkey(string id, TextBox box)
    {
        var s = AppSettings.Current;
        var before = s.Hotkeys.TryGetValue(id, out var v) ? v : Hotkeys.Find(id)!.Default;
        if ((box.Text ?? "").Trim() == before) return;
        var err = Hotkeys.Set(s, id, box.Text ?? "");
        if (err != null) { SetStatus("Клавиша не изменена: " + err); box.Text = before; return; }
        SaveSettings();
        box.Text = s.Hotkeys.TryGetValue(id, out v) ? v : Hotkeys.Find(id)!.Default;
        var c = Hotkeys.Conflicts(s);
        SetStatus(c.Count == 0 ? "Клавиши сохранены" : $"Одна клавиша у двух действий: {c[0].A} и {c[0].B} ({c[0].Gesture})");
    }

    private string HotkeyTable() =>
        string.Join("\n", Hotkeys.All.Select(a =>
        {
            var g = Hotkeys.Effective(AppSettings.Current)[a.Id];
            return "  " + a.Id.PadRight(8) + " " + (g == null ? "—" : Hotkeys.Format(g)).PadRight(14) + " " + Loc.T(a.Title);
        }));

    private Task HotkeyCommand(string[] a)
    {
        var s = AppSettings.Current;
        if (a.Length == 1) { Log(Loc.T("Сочетания клавиш:") + "\n" + HotkeyTable()); return Task.CompletedTask; }
        if (a[1].Equals("reset", StringComparison.OrdinalIgnoreCase))
        {
            s.Hotkeys.Clear(); SaveSettings();
            return Say("Клавиши — по умолчанию.");
        }
        if (Hotkeys.Find(a[1]) is not { } act) return Say("Нет действия «" + a[1] + "». Список: hotkey");
        var err = Hotkeys.Set(s, act.Id, a.Length > 2 ? string.Join(" ", a.Skip(2)) : "");
        if (err != null) return Say("Клавиша не изменена: " + err);
        SaveSettings();
        var c = Hotkeys.Conflicts(s);
        Log(Loc.T(act.Title) + ": " + (Hotkeys.Effective(s)[act.Id] is { } g ? Hotkeys.Format(g) : "—"));
        if (c.Count > 0) Log($"⚠ Одна клавиша у двух действий: {c[0].A} и {c[0].B} ({c[0].Gesture})");
        return Task.CompletedTask;
    }

    // ----- справка -----

    /// <summary>Раздел руководства, открытый последним (для тестов).</summary>
    internal string? LastHelpSection { get; private set; }

    /// <summary>Кнопка «?» в заголовке панели задачи: справка по текущей странице.</summary>
    private void AddHelpButton()
    {
        if (TaskTitle.Parent is not Border { } border) return;
        var title = TaskTitle;
        border.Child = null;
        var dock = new DockPanel();
        var help = new Button { Content = "?", Padding = new Thickness(6, 0), MinHeight = 18, FontWeight = Avalonia.Media.FontWeight.Bold, Focusable = false };
        help.Classes.Add("rb");
        ToolTip.SetTip(help, Loc.T("Справка по этой странице") + KeyHint("help"));
        help.Click += async (_, _) => await RunHotkey("help");
        DockPanel.SetDock(help, Dock.Right);
        dock.Children.Add(help);
        dock.Children.Add(title);
        border.Child = dock;
        HelpButton = help;
    }

    internal Button? HelpButton { get; private set; }

    private static string ManualAnchor(string section) => MarkdownHtml.Anchor(section);
}
