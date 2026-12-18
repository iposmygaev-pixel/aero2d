using Aero2D.App.Services;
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
        RegisterPage(PageCascade, "cascade");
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
        RegisterPage(PageAeroelastic, "aeroelastic");
        RegisterPage(PageSolids, "solids");
        // Решение
        RegisterPage(PageMethods, "solution", "methods");
        RegisterPage(PageControls, "controls");
        RegisterPage(PageMonitors, "monitors");
        RegisterPage(PageProbes, "probes");
        RegisterPage(PageUnsteady, "unsteady");
        RegisterPage(PageInit, "init");
        RegisterPage(PageRun, "run");
        RegisterPage(PagePanel, "panel");
        RegisterPage(PagePolar, "polar");
        RegisterPage(PageSeries, "series");
        RegisterPage(PageSensitivity, "sensitivity");
        RegisterPage(PageOptimize, "optimize");
        RegisterPage(PageFlapOptimize, "flap-optimize");
        // Результаты
        RegisterPage(PageGraphics, "results", "graphics", "show-mesh");
        RegisterPage(PageCalc, "calc");
        RegisterPage(PageIntegrals, "integrals");
        RegisterPage(PageContours, "contours");
        RegisterPage(PageVectors, "vectors");
        RegisterPage(PageStreamlines, "streamlines");
        RegisterPage(PageAnimation, "animation");
        RegisterPage(PageLinePlot, "line-plot");
        RegisterPage(PageXy, "plots", "xy");
        RegisterPage(PageResiduals, "residuals");
        RegisterPage(PageForces, "reports", "forces");
        RegisterPage(PageCascadeReport, "cascade-report");
        RegisterPage(PageAeroelasticReport, "aeroelastic-report");
        RegisterPage(PageSolidsReport, "solids-report");
        RegisterPage(PageExport, "export");
        RegisterPage(PageReport, "report");
        RegisterPage(PageCompare, "compare");
        RegisterPage(PageExperiments, "experiments");
        // Удобство
        RegisterPage(PageWizard, "wizard");
        RegisterPage(PageQueue, "queue");
        RegisterPage(PagePreferences, "preferences");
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
            }).Append(new OutlineNode("Решётка", "cascade") { Info = _p.Cascade.Enabled ? string.Create(Ci, $"s = {_p.Cascade.Pitch:G3}") : "выкл." }),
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
                Info = ModelInfo.ShortName(s),
            },
            new OutlineNode("Материалы", "materials"),
            new OutlineNode("Граничные условия", "bc")
            {
                Dynamic = () => (_p.Mesh?.Zones.Select(z => z.Name) ?? s.Boundaries.Select(b => b.Zone))
                    .Select(z => new OutlineNode(z, "bc:" + z) { Info = BcShort(s.Bc(z)?.Type) }),
            },
            new OutlineNode("Опорные величины", "reference"),
            new OutlineNode("Движение тела", "motion") { Info = s.Motion.Enabled ? "качание" : null },
            new OutlineNode("Аэроупругость", "aeroelastic") { Info = s.Aeroelastic.Enabled ? string.Create(Ci, $"V* = {s.Aeroelastic.SpeedIndex:G3}") : null },
            new OutlineNode("Твёрдые тела", "solids") { Info = s.Solids.Count(z => z.Enabled) is > 0 and var ns ? $"{ns} шт." : null });
        yield return new OutlineNode("Решение", "solution",
            new OutlineNode("Методы", "methods"),
            new OutlineNode("Управление", "controls"),
            new OutlineNode("Мониторы", "monitors"),
            new OutlineNode("Зонды", "probes") { Info = s.Probes.Count > 0 ? $"{s.Probes.Count} шт." : null },
            new OutlineNode("Время", "unsteady") { Info = s.Unsteady.Enabled ? "нестац." : "стац." },
            new OutlineNode("Инициализация", "init"),
            new OutlineNode("Запуск расчёта", "run") { Info = _p.Solver != null ? $"{_itOffset + _p.Solver.Iteration} ит." : null },
            new OutlineNode("Поляра", "polar") { Info = _p.Polar.Count > 0 ? $"{_p.Polar.Count} т." : null },
            new OutlineNode("Серия расчётов", "series") { Info = _p.SeriesResult.Count > 0 ? $"{_p.SeriesResult.Count} т." : null },
            new OutlineNode("Чувствительность", "sensitivity") { Info = _p.Sensitivity != null ? "есть" : null },
            new OutlineNode("Оптимизация формы", "optimize") { Info = _p.Optimization is { } opt ? $"{opt.History.Count - 1} ш." : null },
            new OutlineNode("Оптимизация механизации", "flap-optimize") { Info = _p.HighLiftOptimization is { } ho ? $"{ho.Evaluations.Count} р." : null },
            new OutlineNode("Панельный метод", "panel"),
            new OutlineNode("Очередь заданий", "queue") { Info = QueueInfo() is { Length: > 0 } qi ? qi : null });
        yield return new OutlineNode("Результаты", "results",
            new OutlineNode("Поля пользователя", "calc") { Info = s.CustomFields.Count > 0 ? $"{s.CustomFields.Count} шт." : null },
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
                new OutlineNode("Решётка", "cascade-report") { Info = _p.IsCascade ? (_p.Solver != null ? "есть" : null) : "выкл." },
                new OutlineNode("Аэроупругость", "aeroelastic-report") { Info = s.Aeroelastic.Enabled ? (_p.Solver is { AeroelasticHistory.Count: > 0 } ? "есть" : null) : "выкл." },
                new OutlineNode("Твёрдые тела", "solids-report") { Info = s.Solids.Any(z => z.Enabled) ? (_p.Solver?.Conjugate != null ? "есть" : null) : "нет" },
                new OutlineNode("Интегралы", "integrals"),
                new OutlineNode("Отчёт HTML/PDF", "report"),
                new OutlineNode("Сравнение", "compare") { Info = _comparison != null ? "B" : null },
                new OutlineNode("Эксперимент", "experiments") { Info = _p.Experiments.Count > 0 ? $"{_p.Experiments.Count} кр." : null },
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
        // Иконка | название (усекается многоточием) | состояние серым справа (усекается первым).
        // DockPanel отдаёт названию столько места, сколько осталось, поэтому оно усекается, а состояние — первым.
        var header = new DockPanel { Background = Brushes.Transparent };
        var icon = new IconView(TreeIcon(n.Key), 16);
        DockPanel.SetDock(icon, Dock.Left);
        header.Children.Add(icon);
        var title = new TextBlock { Text = Loc.T(n.Title), VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(4, 0, 0, 0), TextTrimming = TextTrimming.CharacterEllipsis };
        DockPanel.SetDock(title, Dock.Left);
        header.Children.Add(title);
        if (!string.IsNullOrEmpty(n.Info))
        {
            var info = new TextBlock { Text = Loc.T(n.Info), Classes = { "tinfo" }, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(6, 0, 2, 0), TextTrimming = TextTrimming.CharacterEllipsis };
            header.Children.Add(info);
        }
        ToolTip.SetTip(header, string.IsNullOrEmpty(n.Info) ? Loc.T(n.Title) : Loc.T(n.Title) + " — " + Loc.T(n.Info));
        var t = new TreeViewItem { Header = header, Tag = n.Key, IsExpanded = _expanded.Contains(n.Key) };
        _naturalWidth[t] = NaturalWidth(n);
        foreach (var c in n.Children) t.Items.Add(ToTreeItem(c));
        if (n.Dynamic != null) foreach (var c in n.Dynamic()) t.Items.Add(ToTreeItem(c));
        t.PropertyChanged += (_, e) =>
        {
            if (e.Property != TreeViewItem.IsExpandedProperty) return;
            if (t.IsExpanded) _expanded.Add(n.Key); else _expanded.Remove(n.Key);
            if (!_rebuildingOutline) FitOutlineWidth();
        };
        return t;
    }

    // ----- ширина дерева -----

    /// <summary>Ширина заголовка узла без усечения (иконка, название, состояние).</summary>
    private readonly Dictionary<TreeViewItem, double> _naturalWidth = new();

    /// <summary>Пользователь сам задал ширину дерева разделителем: автоподгонка больше не расширяет колонку.</summary>
    private bool _outlineWidthByUser;

    /// <summary>Отступ уровня и место под стрелку раскрытия в шаблоне TreeViewItem (см. App.axaml).</summary>
    private const double OutlineIndent = 14, OutlineChevron = 22, OutlinePadding = 18;

    private double NaturalWidth(OutlineNode n)
    {
        double W(string text)
        {
            var tb = new TextBlock { Text = text, FontSize = 12 };
            tb.Measure(Size.Infinity);
            return tb.DesiredSize.Width;
        }
        return 16 + 4 + W(Loc.T(n.Title)) + (string.IsNullOrEmpty(n.Info) ? 0 : 8 + W(Loc.T(n.Info)));
    }

    /// <summary>Ширина колонки, при которой видимые (раскрытые) узлы дерева помещаются целиком.</summary>
    internal double OutlineRequiredWidth()
    {
        double max = 0;
        void Walk(IEnumerable<object?> items, int depth)
        {
            foreach (var o in items)
                if (o is TreeViewItem t)
                {
                    if (_naturalWidth.TryGetValue(t, out var w)) max = Math.Max(max, depth * OutlineIndent + OutlineChevron + w);
                    if (t.IsExpanded) Walk(t.Items, depth + 1);
                }
        }
        Walk(Outline.Items, 0);
        return max + OutlinePadding;
    }

    /// <summary>
    /// Подогнать ширину дерева по содержимому: от 200 px до трети окна. Колонка только расширяется,
    /// чтобы графика не прыгала при сворачивании узлов; <paramref name="force"/> — и сужается.
    /// </summary>
    internal void FitOutlineWidth(bool force = false)
    {
        if (_outlineWidthByUser && !force) return;
        double limit = Math.Max(200, (Bounds.Width > 0 ? Bounds.Width : Width) / 3);
        double want = Math.Clamp(OutlineRequiredWidth(), 200, limit);
        var col = MainColumns.ColumnDefinitions[0];
        double cur = col.Width.IsAbsolute ? col.Width.Value : col.ActualWidth;
        if (force || want > cur + 0.5) col.Width = new GridLength(Math.Round(want));
        if (force) _outlineWidthByUser = false;
    }

    /// <summary>Иконка узла дерева по ключу страницы.</summary>
    private static string TreeIcon(string key)
    {
        if (key.StartsWith("body:", StringComparison.Ordinal)) return "airfoil";
        if (key.StartsWith("bc:", StringComparison.Ordinal)) return "zone-colors";
        return key switch
        {
            "geometry" => "airfoil", "cascade" => "cascade", "cascade-report" => "cascade", "mesh" => "show-mesh", "mesh-quality" => "mesh-quality", "zones" => "zones", "adapt" => "adapt",
            "setup" => "general", "general" => "general", "models" => "models", "materials" => "material",
            "bc" => "bc", "reference" => "reference", "motion" => "motion", "aeroelastic" => "aeroelastic", "aeroelastic-report" => "aeroelastic", "solids" => "solid", "solids-report" => "solid",
            "solution" => "run", "methods" => "methods", "controls" => "controls", "monitors" => "monitors", "unsteady" => "unsteady",
            "init" => "init", "run" => "run", "polar" => "polar", "panel" => "panel",
            "results" => "contours", "graphics" => "view-graphics", "show-mesh" => "show-mesh", "contours" => "contours",
            "vectors" => "vectors", "streamlines" => "streamlines", "animation" => "animation",
            "plots" => "wallplot", "xy" => "wallplot", "line-plot" => "lineplot", "residuals" => "residuals",
            "reports" => "report", "forces" => "forces", "calc" => "calc", "probes" => "probe", "integrals" => "integral", "export" => "export", "queue" => "queue", "wizard" => "wizard", "preferences" => "settings",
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
            _naturalWidth.Clear();
            foreach (var r in OutlineModel()) Outline.Items.Add(ToTreeItem(r));
            if (_currentPage.Length > 0 && FindNode(_currentPage) is { } sel) { ExpandParents(sel); Outline.SelectedItem = sel; }
        }
        finally { _rebuildingOutline = false; }
        FitOutlineWidth();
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
        if (_contourEdit != null && tag != "body:" + _contourEdit.Body) StopContourEdit();
        if (tag != "probes" && Graphics.Markers != null) { Graphics.Markers = null; Graphics.Refresh(); }
        if (tag != "probes" && _pickStep == 3) _pickStep = 0;
        _currentPage = tag;
        TaskPanel.Children.Clear();
        try { BuildPage(tag); }
        catch (Exception ex) { Note("Ошибка построения страницы: " + ex.Message, false); }
        TaskTitle.Text = Loc.T(TaskTitle.Text ?? "");
        if (Loc.English) TranslateTree(TaskPanel);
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
        var t = new TextBlock { Text = Loc.Lines(text), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 2) }
            .Res(TextBlock.ForegroundProperty, dim ? "A2DDimText" : "A2DText");
        TaskPanel.Children.Add(t);
        return t;
    }

    private void Header(string text) =>
        TaskPanel.Children.Add(new TextBlock { Text = Loc.T(text), FontWeight = FontWeight.SemiBold, Margin = new Thickness(0, 8, 0, 2) });

    private Button Button(string text, Action onClick, bool accent = false)
    {
        var b = new Button { Content = Loc.T(text), HorizontalAlignment = HorizontalAlignment.Left, Margin = new Thickness(0, 4, 0, 0) };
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

    /// <summary>Кнопка для строки <see cref="Row"/> (accent — основное действие страницы).</summary>
    private static Button MakeButton(string text, Action a, bool accent = false)
    {
        var b = new Button { Content = Loc.T(text) };
        if (accent) b.Classes.Add("accent");
        b.Click += (_, _) => a();
        return b;
    }

    /// <summary>Кнопка с асинхронным действием: ошибки выводятся в консоль и строку состояния.</summary>
    private Button MakeButton(string text, Func<Task> a, bool accent = false)
    {
        Action run = () => _ = Safe(a); // явный тип: иначе лямбда снова подходит под эту же перегрузку
        return MakeButton(text, run, accent);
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
        var c = new ComboBox { ItemsSource = items.Select(Loc.T).ToList(), SelectedIndex = selected, HorizontalAlignment = HorizontalAlignment.Stretch, MinHeight = 24 };
        c.SelectionChanged += (_, _) => { if (c.SelectedIndex >= 0) changed(c.SelectedIndex); };
        g.AddRow(new TextBlock { Text = Loc.T(label), VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 1, 8, 1) }, c);
        return c;
    }

}
