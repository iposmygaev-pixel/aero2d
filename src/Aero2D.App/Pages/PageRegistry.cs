using System.Diagnostics;
using System.Globalization;
using System.Text;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Platform.Storage;
using Avalonia.Threading;

namespace Aero2D.App;

// Дерево проекта, реестр страниц панели задачи и элементы для построения страниц.
public partial class MainWindow
{
    // ======================================================================
    // Дерево проекта и реестр страниц
    // ======================================================================
    //
    // Новая страница: метод Page…(string tag) в Pages/*.cs, строка RegisterPage(…) в RegisterPages()
    // и узел в OutlineModel(). Ядро окна (ShowPage, дерево, меню) при этом не меняется.

    /// <summary>Узел дерева проекта. <see cref="Dynamic"/> — дочерние узлы, вычисляемые по проекту (тела, зоны).</summary>
    private sealed record OutlineNode(string Title, string Key, params OutlineNode[] Children)
    {
        public Func<IEnumerable<OutlineNode>>? Dynamic { get; init; }
        /// <summary>Краткое состояние серым после названия (модель, тип ГУ, размер сетки).</summary>
        public string? Info { get; init; }
    }

    /// <summary>Развёрнутые узлы дерева (сохраняются при перестроении). По умолчанию развёрнуты только разделы верхнего уровня.</summary>
    private readonly HashSet<string> _expanded = new() { "geometry", "setup", "solution", "results" };

    private readonly Dictionary<string, Action<string>> _pages = new();
    private readonly List<(string Prefix, Action<string> Build)> _prefixPages = new();

    /// <summary>Зарегистрировать страницу панели задачи под одним или несколькими ключами.</summary>
    private void RegisterPage(Action<string> build, params string[] keys)
    {
        foreach (var k in keys) _pages[k] = build;
    }

    /// <summary>Зарегистрировать страницу для ключей вида «префикс:аргумент» (тело, зона ГУ).</summary>
    private void RegisterPagePrefix(string prefix, Action<string> build) => _prefixPages.Add((prefix, build));

    private void RegisterPages()
    {
        // Геометрия и сетка
        RegisterPage(PageGeometry, "geometry");
        RegisterPagePrefix("body:", PageBody);
        RegisterPage(PageMesh, "mesh");
        RegisterPage(PageMeshQuality, "mesh-quality");
        RegisterPage(PageZones, "zones");
        RegisterPage(PageAdapt, "adapt");
        // Постановка
        RegisterPage(PageGeneral, "setup", "general");
        RegisterPage(PageModels, "models");
        RegisterPage(PageMaterials, "materials");
        RegisterPage(PageBc, "bc");
        RegisterPagePrefix("bc:", PageBcZone);
        RegisterPage(PageReference, "reference");
        RegisterPage(PageMotion, "motion");
        // Решение
        RegisterPage(PageMethods, "solution", "methods");
        RegisterPage(PageControls, "controls");
        RegisterPage(PageMonitors, "monitors");
        RegisterPage(PageUnsteady, "unsteady");
        RegisterPage(PageInit, "init");
        RegisterPage(PageRun, "run");
        RegisterPage(PagePanel, "panel");
        RegisterPage(PagePolar, "polar");
        // Результаты
        RegisterPage(PageGraphics, "results", "graphics", "show-mesh");
        RegisterPage(PageContours, "contours");
        RegisterPage(PageVectors, "vectors");
        RegisterPage(PageStreamlines, "streamlines");
        RegisterPage(PageAnimation, "animation");
        RegisterPage(PageLinePlot, "line-plot");
        RegisterPage(PageXy, "plots", "xy");
        RegisterPage(PageResiduals, "residuals");
        RegisterPage(PageForces, "reports", "forces");
        RegisterPage(PageExport, "export");
    }

    /// <summary>
    /// Структура дерева проекта (Геометрия → Сетка → Постановка → Решение → Результаты), как в CAE-пакетах:
    /// разделы верхнего уровня развёрнуты, подсписки (зоны ГУ, графика, графики, отчёты) свёрнуты.
    /// </summary>
    private IEnumerable<OutlineNode> OutlineModel()
    {
        var s = _p.Setup;
        yield return new OutlineNode("Геометрия", "geometry")
        {
            Dynamic = () => _p.Bodies.Select((b, i) => new OutlineNode(b.Name, "body:" + i)
            {
                Info = b.Source switch { BodySource.Naca => "NACA " + b.NacaCode, BodySource.Circle => "круг", BodySource.Ellipse => "эллипс", _ => "точки" },
            }),
        };
        yield return new OutlineNode("Сетка", "mesh",
            new OutlineNode("Качество", "mesh-quality"),
            new OutlineNode("Зоны", "zones"),
            new OutlineNode("Адаптация", "adapt") { Info = _p.Mesh?.CellLevel is { Length: > 0 } lv ? $"ур. {lv.Max()}" : null })
        {
            Info = _p.Mesh != null ? $"{_p.Mesh.CellCount} яч." : "нет",
        };
        yield return new OutlineNode("Постановка", "setup",
            new OutlineNode("Общие", "general") { Info = s.Solver == SolverKind.DensityBased ? "сжимаемый" : "несжимаемый" },
            new OutlineNode("Модели", "models")
            {
                Info = s.Viscous switch { ViscousModel.Inviscid => "Эйлер", ViscousModel.Laminar => "ламинарное", ViscousModel.SpalartAllmaras => "SA", ViscousModel.KOmegaSst => "SST", _ => s.Viscous.ToString() },
            },
            new OutlineNode("Материалы", "materials"),
            new OutlineNode("Граничные условия", "bc")
            {
                Dynamic = () => (_p.Mesh?.Zones.Select(z => z.Name) ?? s.Boundaries.Select(b => b.Zone))
                    .Select(z => new OutlineNode(z, "bc:" + z) { Info = BcShort(s.Bc(z)?.Type) }),
            },
            new OutlineNode("Опорные величины", "reference"),
            new OutlineNode("Движение тела", "motion") { Info = s.Motion.Enabled ? "качание" : null });
        yield return new OutlineNode("Решение", "solution",
            new OutlineNode("Методы", "methods"),
            new OutlineNode("Управление", "controls"),
            new OutlineNode("Мониторы", "monitors"),
            new OutlineNode("Время", "unsteady") { Info = s.Unsteady.Enabled ? "нестац." : "стац." },
            new OutlineNode("Инициализация", "init"),
            new OutlineNode("Запуск расчёта", "run") { Info = _p.Solver != null ? $"{_itOffset + _p.Solver.Iteration} ит." : null },
            new OutlineNode("Поляра", "polar") { Info = _p.Polar.Count > 0 ? $"{_p.Polar.Count} т." : null },
            new OutlineNode("Панельный метод", "panel"));
        yield return new OutlineNode("Результаты", "results",
            new OutlineNode("Графика", "graphics",
                new OutlineNode("Сетка", "show-mesh"),
                new OutlineNode("Контуры", "contours"),
                new OutlineNode("Векторы", "vectors"),
                new OutlineNode("Линии тока", "streamlines"),
                new OutlineNode("Анимация", "animation") { Info = _recorder.Count > 0 ? $"{_recorder.Count} кадр." : null }),
            new OutlineNode("Графики", "plots",
                new OutlineNode("По стенке", "xy"),
                new OutlineNode("Вдоль линии", "line-plot"),
                new OutlineNode("Невязки", "residuals")),
            new OutlineNode("Отчёты", "reports",
                new OutlineNode("Силы и моменты", "forces"),
                new OutlineNode("Экспорт", "export")));
    }

    private static string? BcShort(BcType? t) => t switch
    {
        BcType.Wall => "стенка", BcType.PressureFarfield => "дальнее поле", BcType.VelocityInlet => "вход",
        BcType.PressureOutlet => "выход", BcType.Symmetry => "симметрия",
        BcType.PressureInlet => "вход p0", BcType.SupersonicInlet => "сверхзв. вход", BcType.MassFlowInlet => "вход ṁ", null => null, _ => t.ToString(),
    };

    private TreeViewItem ToTreeItem(OutlineNode n)
    {
        var header = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4 };
        header.Children.Add(new IconView(TreeIcon(n.Key), 16));
        header.Children.Add(new TextBlock { Text = n.Title, VerticalAlignment = VerticalAlignment.Center });
        if (!string.IsNullOrEmpty(n.Info))
            header.Children.Add(new TextBlock { Text = n.Info, Classes = { "tinfo" }, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(2, 0, 0, 0) });
        var t = new TreeViewItem { Header = header, Tag = n.Key, IsExpanded = _expanded.Contains(n.Key) };
        foreach (var c in n.Children) t.Items.Add(ToTreeItem(c));
        if (n.Dynamic != null) foreach (var c in n.Dynamic()) t.Items.Add(ToTreeItem(c));
        t.PropertyChanged += (_, e) =>
        {
            if (e.Property != TreeViewItem.IsExpandedProperty) return;
            if (t.IsExpanded) _expanded.Add(n.Key); else _expanded.Remove(n.Key);
        };
        return t;
    }

    /// <summary>Иконка узла дерева по ключу страницы.</summary>
    private static string TreeIcon(string key)
    {
        if (key.StartsWith("body:")) return "airfoil";
        if (key.StartsWith("bc:")) return "zone-colors";
        return key switch
        {
            "geometry" => "airfoil", "mesh" => "show-mesh", "mesh-quality" => "mesh-quality", "zones" => "zones", "adapt" => "adapt",
            "setup" => "general", "general" => "general", "models" => "models", "materials" => "material",
            "bc" => "bc", "reference" => "reference", "motion" => "motion",
            "solution" => "run", "methods" => "methods", "controls" => "controls", "monitors" => "monitors", "unsteady" => "unsteady",
            "init" => "init", "run" => "run", "polar" => "polar", "panel" => "panel",
            "results" => "contours", "graphics" => "view-graphics", "show-mesh" => "show-mesh", "contours" => "contours",
            "vectors" => "vectors", "streamlines" => "streamlines", "animation" => "animation",
            "plots" => "wallplot", "xy" => "wallplot", "line-plot" => "lineplot", "residuals" => "residuals",
            "reports" => "report", "forces" => "forces", "export" => "export",
            _ => "report",
        };
    }

    private void BuildOutline()
    {
        _rebuildingOutline = true;
        try
        {
            Outline.ItemsSource = null;
            Outline.Items.Clear();
            foreach (var r in OutlineModel()) Outline.Items.Add(ToTreeItem(r));
            if (_currentPage.Length > 0 && FindNode(_currentPage) is { } sel) { ExpandParents(sel); Outline.SelectedItem = sel; }
        }
        finally { _rebuildingOutline = false; }
    }

    private bool _rebuildingOutline;

    private TreeViewItem? FindNode(string tag)
    {
        TreeViewItem? Find(IEnumerable<object?> items)
        {
            foreach (var o in items)
                if (o is TreeViewItem t)
                {
                    if (Equals(t.Tag, tag)) return t;
                    if (Find(t.Items) is { } r) return r;
                }
            return null;
        }
        return Find(Outline.Items);
    }

    /// <summary>Развернуть родителей узла, чтобы он был виден (переход с ленты к свёрнутому узлу).</summary>
    private static void ExpandParents(TreeViewItem node)
    {
        for (var p = node.Parent as TreeViewItem; p != null; p = p.Parent as TreeViewItem) p.IsExpanded = true;
    }

    private void SelectPage(string tag)
    {
        var node = FindNode(tag);
        if (node != null) ExpandParents(node);
        if (node != null && !ReferenceEquals(Outline.SelectedItem, node)) Outline.SelectedItem = node;
        else ShowPage(tag);
        node?.BringIntoView();
    }

    private void ShowPage(string tag)
    {
        CommitHistory(); // правки кнопками на предыдущей странице
        if (tag != "animation" && _currentPage == "animation") EndAnimation(true);
        _currentPage = tag;
        TaskPanel.Children.Clear();
        try { BuildPage(tag); }
        catch (Exception ex) { Note("Ошибка построения страницы: " + ex.Message, false); }
    }

    private void BuildPage(string tag)
    {
        if (_pages.TryGetValue(tag, out var build)) { build(tag); return; }
        foreach (var (prefix, b) in _prefixPages)
            if (tag.StartsWith(prefix, StringComparison.Ordinal)) { b(tag); return; }
        TaskTitle.Text = "Панель задачи";
    }

    // ======================================================================
    // Элементы панели задачи (для страниц)
    // ======================================================================

    private PropertyGrid NewGrid()
    {
        var g = new PropertyGrid();
        g.Changed += _ => CommitHistory();
        TaskPanel.Children.Add(g);
        return g;
    }

    private TextBlock Note(string text, bool dim = true)
    {
        var t = new TextBlock { Text = text, TextWrapping = TextWrapping.Wrap, Foreground = dim ? Brushes.DimGray : Brushes.Black, Margin = new Thickness(0, 2) };
        TaskPanel.Children.Add(t);
        return t;
    }

    private void Header(string text) =>
        TaskPanel.Children.Add(new TextBlock { Text = text, FontWeight = FontWeight.SemiBold, Margin = new Thickness(0, 8, 0, 2) });

    private Button Button(string text, Action onClick, bool accent = false)
    {
        var b = new Button { Content = text, HorizontalAlignment = HorizontalAlignment.Left, Margin = new Thickness(0, 4, 0, 0) };
        if (accent) b.Classes.Add("accent");
        b.Click += (_, _) => onClick();
        TaskPanel.Children.Add(b);
        return b;
    }

    private Button AsyncButton(string text, Func<Task> onClick, bool accent = false) =>
        Button(text, async () => await Safe(onClick), accent);

    private StackPanel Row()
    {
        var s = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6 };
        TaskPanel.Children.Add(s);
        return s;
    }

    private static Button MakeButton(string text, Action a)
    {
        var b = new Button { Content = text };
        b.Click += (_, _) => a();
        return b;
    }

    private TextBox Report(string text)
    {
        var t = new TextBox
        {
            Text = text, IsReadOnly = true, AcceptsReturn = true, TextWrapping = TextWrapping.NoWrap,
            FontFamily = new FontFamily("Consolas,Menlo,monospace"), FontSize = 11.5, Margin = new Thickness(0, 4),
        };
        TaskPanel.Children.Add(t);
        return t;
    }

    private ComboBox Combo(PropertyGrid g, string label, IList<string> items, int selected, Action<int> changed)
    {
        var c = new ComboBox { ItemsSource = items, SelectedIndex = selected, HorizontalAlignment = HorizontalAlignment.Stretch, MinHeight = 24 };
        c.SelectionChanged += (_, _) => { if (c.SelectedIndex >= 0) changed(c.SelectedIndex); };
        g.AddRow(new TextBlock { Text = label, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 1, 8, 1) }, c);
        return c;
    }

    private static string Labels(BodySource s) => Aero2D.App.Services.Labels.Enum(s);
}
