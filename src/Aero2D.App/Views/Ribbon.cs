using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using Aero2D.App.Services;

namespace Aero2D.App.Views;

/// <summary>
/// Лента команд: строка вкладок (с панелью быстрого доступа слева) и полоса групп выбранной вкладки.
/// Группа содержит крупные кнопки (иконка 32 и подпись) и столбцы по три мелкие (иконка 16 и подпись).
/// Двойной щелчок по вкладке сворачивает или разворачивает ленту.
/// </summary>
public sealed class Ribbon : DockPanel
{
    private readonly StackPanel _tabStrip = new() { Orientation = Orientation.Horizontal };
    private readonly StackPanel _quick = new() { Orientation = Orientation.Horizontal, Spacing = 1, Margin = new Thickness(4, 0, 10, 0), VerticalAlignment = VerticalAlignment.Center };
    private readonly Border _body;
    private readonly List<(ToggleButton Header, RibbonTab Tab)> _tabs = new();
    private bool _collapsed;

    public Ribbon()
    {
        var strip = new DockPanel { Background = new SolidColorBrush(Color.FromRgb(0xE6, 0xE9, 0xEE)) };
        strip.Children.Add(_quick); DockPanel.SetDock(_quick, Dock.Left);
        strip.Children.Add(_tabStrip);
        Children.Add(strip); DockPanel.SetDock(strip, Dock.Top);
        _body = new Border
        {
            Background = new SolidColorBrush(Color.FromRgb(0xFA, 0xFB, 0xFC)),
            BorderBrush = new SolidColorBrush(Color.FromRgb(0xC4, 0xCA, 0xD3)),
            BorderThickness = new Thickness(0, 1, 0, 1),
            Height = 96,
        };
        Children.Add(_body);
    }

    /// <summary>Кнопка панели быстрого доступа (иконка 16, подсказка).</summary>
    public Button Quick(string icon, string tip, Action click)
    {
        var b = new Button { Content = new IconView(icon, 16), Padding = new Thickness(4) };
        b.Classes.Add("rb");
        ToolTip.SetTip(b, Loc.T(tip));
        b.Click += (_, _) => click();
        _quick.Children.Add(b);
        return b;
    }

    public void QuickSeparator() =>
        _quick.Children.Add(new Border { Width = 1, Margin = new Thickness(3, 5), Background = new SolidColorBrush(Color.FromRgb(0xB8, 0xBE, 0xC8)) });

    public RibbonTab Tab(string title, bool accent = false)
    {
        var tab = new RibbonTab();
        var h = new ToggleButton { Content = Loc.T(title), Tag = title, Padding = new Thickness(14, 4), Margin = new Thickness(0, 3, 1, 0) };
        h.Classes.Add("rtab");
        if (accent) h.Classes.Add("raccent");
        h.Click += (_, _) => Select(tab);
        h.DoubleTapped += (_, _) => { _collapsed = !_collapsed; _body.IsVisible = !_collapsed; };
        _tabs.Add((h, tab));
        _tabStrip.Children.Add(h);
        if (_tabs.Count == 1 || (_tabs.Count == 2 && _tabs[0].Header.Classes.Contains("raccent"))) Select(tab);
        return tab;
    }

    public void Select(RibbonTab tab)
    {
        foreach (var (h, t) in _tabs) h.IsChecked = t == tab;
        _body.Child = tab.Panel;
        if (_collapsed) { _collapsed = false; _body.IsVisible = true; }
    }

    /// <summary>Названия вкладок (исходные, русские — независимо от языка интерфейса).</summary>
    public IEnumerable<string> Titles => _tabs.Select(t => (string)t.Header.Tag!);

    public void Select(string title)
    {
        foreach (var (h, t) in _tabs) if ((string?)h.Tag == title) Select(t);
    }

    /// <summary>Все команды ленты: (вкладка, кнопка); у панели быстрого доступа вкладка — пустая строка.</summary>
    public IEnumerable<(string Tab, Button Button)> Commands()
    {
        foreach (var b in _quick.Children.OfType<Button>()) yield return ("", b);
        foreach (var (h, t) in _tabs)
            foreach (var b in Descendants(t.Panel).OfType<Button>()) yield return ((string)h.Tag!, b);
    }

    /// <summary>Иконка команды (первый значок в содержимом кнопки).</summary>
    public static IconView? IconOf(Button b) => b.Content as IconView ?? Descendants(b.Content as Control).OfType<IconView>().FirstOrDefault();

    private static IEnumerable<Control> Descendants(Control? c)
    {
        if (c == null) yield break;
        var children = c switch
        {
            Panel p => p.Children.AsEnumerable(),
            Decorator d when d.Child != null => new[] { d.Child },
            ContentControl { Content: Control cc } => new[] { cc },
            _ => Array.Empty<Control>(),
        };
        foreach (var ch in children)
        {
            yield return ch;
            foreach (var x in Descendants(ch)) yield return x;
        }
    }
}

public sealed class RibbonTab
{
    public StackPanel Panel { get; } = new() { Orientation = Orientation.Horizontal, Margin = new Thickness(2, 2, 2, 0) };

    public RibbonGroup Group(string title)
    {
        var g = new RibbonGroup(title);
        Panel.Children.Add(g.Root);
        return g;
    }
}

public sealed class RibbonGroup
{
    public Control Root { get; }
    private readonly StackPanel _items = new() { Orientation = Orientation.Horizontal, Spacing = 1, VerticalAlignment = VerticalAlignment.Top };
    private StackPanel? _column;

    public RibbonGroup(string title)
    {
        var caption = new TextBlock
        {
            Text = Loc.T(title), FontSize = 11, Foreground = new SolidColorBrush(Color.FromRgb(0x66, 0x6E, 0x7A)),
            HorizontalAlignment = HorizontalAlignment.Center, Margin = new Thickness(0, 0, 0, 2),
        };
        var dp = new DockPanel { Margin = new Thickness(3, 2, 3, 0), MinWidth = 40 };
        dp.Children.Add(caption); DockPanel.SetDock(caption, Dock.Bottom);
        dp.Children.Add(_items);
        Root = new Border
        {
            Child = dp, BorderBrush = new SolidColorBrush(Color.FromRgb(0xD4, 0xD9, 0xE0)), BorderThickness = new Thickness(0, 0, 1, 0),
            Padding = new Thickness(0, 0, 2, 0), Margin = new Thickness(0, 0, 2, 4),
        };
    }

    private static Control LargeContent(string icon, string text) => new StackPanel
    {
        Spacing = 2,
        Children =
        {
            new IconView(icon, 32) { HorizontalAlignment = HorizontalAlignment.Center },
            new TextBlock { Text = Loc.T(text), TextAlignment = TextAlignment.Center, TextWrapping = TextWrapping.Wrap, MaxWidth = 92, FontSize = 11.5, LineHeight = 13 },
        },
    };

    private static Control SmallContent(string icon, string text) => new StackPanel
    {
        Orientation = Orientation.Horizontal, Spacing = 5,
        Children = { new IconView(icon, 16), new TextBlock { Text = Loc.T(text), VerticalAlignment = VerticalAlignment.Center, FontSize = 11.5 } },
    };

    private T Add<T>(T b, string tip, bool large) where T : Control
    {
        b.Classes.Add("rb");
        b.Classes.Add(large ? "rlarge" : "rsmall");
        if (!string.IsNullOrEmpty(tip)) ToolTip.SetTip(b, Loc.T(tip));
        if (large) { _column = null; _items.Children.Add(b); }
        else
        {
            if (_column == null || _column.Children.Count >= 3)
            {
                _column = new StackPanel { Spacing = 0, VerticalAlignment = VerticalAlignment.Top };
                _items.Children.Add(_column);
            }
            _column.Children.Add(b);
        }
        return b;
    }

    public Button Large(string icon, string text, string tip, Action click)
    {
        var b = new Button { Content = LargeContent(icon, text) };
        b.Click += (_, _) => click();
        return Add(b, tip, true);
    }

    public Button Small(string icon, string text, string tip, Action click)
    {
        var b = new Button { Content = SmallContent(icon, text) };
        b.Click += (_, _) => click();
        return Add(b, tip, false);
    }

    /// <summary>Крупная кнопка с выпадающим меню.</summary>
    public Button LargeMenu(string icon, string text, string tip, Func<IEnumerable<(string Text, string? Tip, Action Click)>> items)
    {
        var b = new Button { Content = LargeContent(icon, Loc.T(text) + " ▾") };
        b.Click += (_, _) =>
        {
            var f = new MenuFlyout();
            foreach (var (t, tp, a) in items())
            {
                var mi = new MenuItem { Header = Loc.T(t) };
                if (tp != null) ToolTip.SetTip(mi, Loc.T(tp));
                mi.Click += (_, _) => a();
                f.Items.Add(mi);
            }
            f.ShowAt(b);
        };
        return Add(b, tip, true);
    }

    public ToggleButton LargeToggle(string icon, string text, string tip, Action<bool> changed)
    {
        var b = new ToggleButton { Content = LargeContent(icon, text) };
        b.IsCheckedChanged += (_, _) => changed(b.IsChecked == true);
        return Add(b, tip, true);
    }

    public ToggleButton SmallToggle(string icon, string text, string tip, Action<bool> changed)
    {
        var b = new ToggleButton { Content = SmallContent(icon, text) };
        b.IsCheckedChanged += (_, _) => changed(b.IsChecked == true);
        return Add(b, tip, false);
    }
}
