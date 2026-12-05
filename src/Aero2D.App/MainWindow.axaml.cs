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

public partial class MainWindow : Window
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    private Project _p = new();
    private string? _path;
    private CancellationTokenSource? _cts;
    private bool _busy;
    private bool _setupChanged;
    private bool _autoReference = true;
    private MeshQualityReport? _quality;
    private string _currentPage = "";

    // --- отображение результатов ---
    private enum Gfx { Geometry, Mesh, Contours, Vectors, Quality }
    private Gfx _gfx = Gfx.Geometry;
    private FieldKind _field = FieldKind.PressureCoefficient;
    private bool _banded;
    private int _levels = 20;
    private bool _autoRange = true;
    private double _rangeMin, _rangeMax = 1;
    private bool _contourMesh;
    private int _liveUpdateEvery = 25;
    private double _qualityThreshold = 0.1;

    // --- история (копия для интерфейса) ---
    private readonly List<(int It, double[] R)> _res = new();
    private readonly List<(int It, double Cl, double Cd, double Cm)> _forces = new();
    private string[] _eqNames = Array.Empty<string>();
    private int _itOffset;

    // --- XY-график ---
    private string _wallZone = "wall";
    private int _wallQuantity; // 0 Cp, 1 Cf, 2 y+, 3 p

    public MainWindow()
    {
        InitializeComponent();
        WireMenu();
        Graphics.Probe += OnProbe;
        ConsoleInput.KeyDown += (_, e) =>
        {
            if (e.Key == Key.Enter) { var cmd = ConsoleInput.Text ?? ""; ConsoleInput.Text = ""; _ = RunCommand(cmd); e.Handled = true; }
        };
        Outline.SelectionChanged += (_, _) =>
        {
            if (Outline.SelectedItem is TreeViewItem { Tag: string tag }) ShowPage(tag);
        };
        KeyDown += OnKey;
        Closing += (_, _) => _cts?.Cancel();
        Log("Aero2D " + typeof(Project).Assembly.GetName().Version?.ToString(3) + " — двумерная аэродинамика: панельный метод, Эйлер, Навье–Стокс, RANS (SA).");
        Log("Порядок работы: Геометрия → Сетка → Постановка → Решение → Результаты. Команда help — список команд консоли.");
        NewProject();
        Opened += async (_, _) =>
        {
            Graphics.Fit();
            var args = Program.Args;
            int i = Array.IndexOf(args, "--demo");
            if (i >= 0)
            {
                await Demo(i + 1 < args.Length ? args[i + 1] : "naca0012");
                int si = Array.IndexOf(args, "--shots");
                if (si >= 0 && si + 1 < args.Length) await Screenshots(args[si + 1]);
            }
            else
            {
                var file = args.FirstOrDefault(a => a.EndsWith(".a2d", StringComparison.OrdinalIgnoreCase) && File.Exists(a));
                if (file != null) await OpenFile(file);
            }
        };
    }

    // ======================================================================
    // Меню, клавиши
    // ======================================================================

    private void WireMenu()
    {
        void On(MenuItem m, Func<Task> a) => m.Click += async (_, _) => await Safe(a);
        void OnS(MenuItem m, Action a) => m.Click += (_, _) => a();
        void Btn(Button b, Func<Task> a) => b.Click += async (_, _) => await Safe(a);

        OnS(MiNew, () => { if (!_busy) NewProject(); });
        On(MiOpen, OpenDialog); On(MiSave, Save); On(MiSaveAs, SaveAs);
        On(MiImportDat, () => ImportDat(0));
        On(MiExportVtk, () => Export("vtk")); On(MiExportCsv, () => Export("csv"));
        On(MiExportHist, () => Export("hist")); On(MiExportWall, () => Export("wall"));
        OnS(MiExit, Close);
        On(MiMesh, BuildMesh);
        OnS(MiMeshCheck, MeshCheck);
        OnS(MiMeshQuality, () => SelectPage("mesh-quality"));
        OnS(MiInit, () => { Initialize(); });
        On(MiRun, () => RunSolver());
        OnS(MiStop, Stop);
        OnS(MiPanel, () => SelectPage("panel"));
        OnS(MiContours, () => SelectPage("contours"));
        OnS(MiVectors, () => SelectPage("vectors"));
        OnS(MiWallPlot, () => SelectPage("xy"));
        OnS(MiForces, () => SelectPage("forces"));
        OnS(MiFit, () => Graphics.Fit());
        OnS(MiFitBody, () => Graphics.FitBodies());
        MiShowMesh.Click += (_, _) => { Graphics.ShowMesh = MiShowMesh.IsChecked; _contourMesh = MiShowMesh.IsChecked; Graphics.Refresh(); };
        MiShowZones.Click += (_, _) => { Graphics.ShowZones = MiShowZones.IsChecked; Graphics.Refresh(); };
        On(MiAbout, About);

        TbNew.Click += (_, _) => { if (!_busy) NewProject(); };
        Btn(TbOpen, OpenDialog); Btn(TbSave, Save);
        Btn(TbMesh, BuildMesh);
        TbInit.Click += (_, _) => Initialize();
        Btn(TbRun, () => RunSolver());
        TbStop.Click += (_, _) => Stop();
        TbFit.Click += (_, _) => Graphics.Fit();
        TbFitBody.Click += (_, _) => Graphics.FitBodies();
    }

    private async void OnKey(object? sender, KeyEventArgs e)
    {
        bool ctrl = e.KeyModifiers.HasFlag(KeyModifiers.Control) || e.KeyModifiers.HasFlag(KeyModifiers.Meta);
        if (e.Key == Key.F5) { e.Handled = true; await Safe(BuildMesh); }
        else if (e.Key == Key.F6) { e.Handled = true; await Safe(() => RunSolver()); }
        else if (ctrl && e.Key == Key.S) { e.Handled = true; await Safe(Save); }
        else if (ctrl && e.Key == Key.O) { e.Handled = true; await Safe(OpenDialog); }
        else if (ctrl && e.Key == Key.N) { e.Handled = true; if (!_busy) NewProject(); }
    }

    private async Task Safe(Func<Task> a)
    {
        try { await a(); }
        catch (Exception ex) { Error(ex); }
    }

    private void Error(Exception ex)
    {
        Log("ОШИБКА: " + ex.Message);
        SetStatus("Ошибка: " + ex.Message);
    }

    // ======================================================================
    // Консоль и состояние
    // ======================================================================

    private readonly StringBuilder _log = new();

    public void Log(string s)
    {
        if (!Dispatcher.UIThread.CheckAccess()) { Dispatcher.UIThread.Post(() => Log(s)); return; }
        _log.AppendLine(s);
        if (_log.Length > 400_000) _log.Remove(0, _log.Length - 300_000);
        ConsoleText.Text = _log.ToString();
        ConsoleText.CaretIndex = ConsoleText.Text.Length;
    }

    private void SetStatus(string s) => StatusText.Text = s;

    private void SetBusy(bool busy, string? status = null)
    {
        _busy = busy;
        StatusProgress.IsVisible = busy;
        TbMesh.IsEnabled = TbInit.IsEnabled = TbRun.IsEnabled = TbOpen.IsEnabled = TbNew.IsEnabled = !busy;
        MiMesh.IsEnabled = MiInit.IsEnabled = MiRun.IsEnabled = MiOpen.IsEnabled = MiNew.IsEnabled = !busy;
        TbStop.IsEnabled = MiStop.IsEnabled = busy && _cts != null;
        if (status != null) SetStatus(status);
    }

    private void UpdateMeshStatus()
    {
        var m = _p.Mesh;
        StatusMesh.Text = m == null ? "Сетки нет"
            : $"Ячеек: {m.CellCount}  Граней: {m.FaceCount}  Узлов: {m.NodeCount}";
        Title = $"Aero2D — {_p.Name}" + (_path != null ? $" [{Path.GetFileName(_path)}]" : "");
    }

    private void OnProbe(Vec2 w, int cell)
    {
        var s = string.Create(Ci, $"x = {w.X,10:F5}  y = {w.Y,10:F5}");
        if (cell >= 0)
        {
            s += $"  ячейка {cell}";
            if (Graphics.CellValues is { } v && cell < v.Length && (_gfx is Gfx.Contours or Gfx.Quality))
                s += "  " + GraphicsView.FormatNum(v[cell]);
        }
        StatusCursor.Text = s;
    }

    // ======================================================================
    // Проект
    // ======================================================================

    private void NewProject()
    {
        _p = new Project();
        _path = null;
        ResetHistory();
        _quality = null;
        BuildOutline();
        ShowGeometry();
        UpdateMeshStatus();
        SelectPage("geometry");
        Log("Создан новый проект: профиль NACA 0012, C-сетка, невязкое течение M = 0.5, α = 2°.");
    }

    private void ResetHistory()
    {
        _res.Clear(); _forces.Clear(); _itOffset = 0; _eqNames = Array.Empty<string>();
        RefreshResidualPlot(); RefreshForcePlot();
    }

    private async Task OpenDialog()
    {
        if (_busy) return;
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Открыть проект",
            FileTypeFilter = new[] { new FilePickerFileType("Проект Aero2D") { Patterns = new[] { "*.a2d" } }, FilePickerFileTypes.All },
        });
        var path = files.FirstOrDefault()?.TryGetLocalPath();
        if (path != null) await OpenFile(path);
    }

    private async Task OpenFile(string path)
    {
        SetBusy(true, "Чтение " + Path.GetFileName(path) + "…");
        try
        {
            var p = await Task.Run(() => CaseIO.Load(path));
            _p = p; _path = path;
            ResetHistory();
            _quality = _p.Mesh != null ? MeshQuality.Analyze(_p.Mesh) : null;
            if (_p.Solver != null) { _eqNames = _p.Solver.EquationNames; }
            BuildOutline();
            UpdateMeshStatus();
            if (_p.Solver != null) { _gfx = Gfx.Contours; ShowResults(); }
            else if (_p.Mesh != null) ShowMesh();
            else ShowGeometry();
            Graphics.Fit();
            SelectPage("geometry");
            Log($"Открыт проект {path}" + (_p.Mesh != null ? $": сетка {_p.Mesh.CellCount} ячеек" : "") + (_p.Solver != null ? ", есть данные решения" : ""));
            SetStatus("Проект открыт");
        }
        finally { SetBusy(false); }
    }

    private async Task Save()
    {
        if (_path == null) { await SaveAs(); return; }
        await SaveTo(_path);
    }

    private async Task SaveAs()
    {
        var f = await StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = "Сохранить проект", SuggestedFileName = _p.Name + ".a2d", DefaultExtension = "a2d",
            FileTypeChoices = new[] { new FilePickerFileType("Проект Aero2D") { Patterns = new[] { "*.a2d" } } },
        });
        var path = f?.TryGetLocalPath();
        if (path != null) await SaveTo(path);
    }

    private async Task SaveTo(string path)
    {
        if (_busy) { Log("Дождитесь окончания расчёта перед сохранением."); return; }
        SetBusy(true, "Сохранение…");
        try
        {
            await Task.Run(() => CaseIO.Save(path, _p));
            _path = path;
            UpdateMeshStatus();
            Log("Проект сохранён: " + path + (_p.Solver != null ? " (с данными решения)" : ""));
            SetStatus("Сохранено");
        }
        finally { SetBusy(false); }
    }

    private async Task ImportDat(int bodyIndex)
    {
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Импорт координат профиля (Selig/Lednicer)",
            FileTypeFilter = new[] { new FilePickerFileType("Координаты") { Patterns = new[] { "*.dat", "*.txt", "*.csv" } }, FilePickerFileTypes.All },
        });
        var path = files.FirstOrDefault()?.TryGetLocalPath();
        if (path == null) return;
        var pl = Polyline.ParseXY(await File.ReadAllTextAsync(path), Path.GetFileNameWithoutExtension(path));
        if (bodyIndex >= _p.Bodies.Count) _p.Bodies.Add(new BodySpec { Name = "body" + (bodyIndex + 1), Zone = "wall" + (bodyIndex + 1) });
        var b = _p.Bodies[bodyIndex];
        b.Source = BodySource.Points; b.Points = pl.Points.ToList(); b.Name = pl.Name;
        Log($"Импортирован контур «{pl.Name}»: {pl.Points.Count} точек.");
        GeometryChanged();
        BuildOutline();
        SelectPage("body:" + bodyIndex);
    }

    private async Task<string?> AskSavePath(string title, string name, string ext)
    {
        var f = await StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = title, SuggestedFileName = name + "." + ext, DefaultExtension = ext,
            FileTypeChoices = new[] { new FilePickerFileType(ext.ToUpperInvariant()) { Patterns = new[] { "*." + ext } } },
        });
        return f?.TryGetLocalPath();
    }

    private async Task Export(string what)
    {
        if (_p.Mesh == null) { Log("Нет сетки."); return; }
        if (what != "vtk" && _p.Solver == null) { Log("Нет решения."); return; }
        if (_busy) { Log("Дождитесь окончания расчёта."); return; }
        switch (what)
        {
            case "vtk":
                if (await AskSavePath("Экспорт VTK", _p.Name, "vtk") is { } p1) { Fields.ExportVtk(p1, _p.Mesh, _p.Solver); Log("Записан " + p1); }
                break;
            case "csv":
                if (await AskSavePath("Экспорт CSV (ячейки)", _p.Name + "_cells", "csv") is { } p2) { Fields.ExportCellCsv(p2, _p.Mesh, _p.Solver!); Log("Записан " + p2); }
                break;
            case "hist":
                if (await AskSavePath("Экспорт истории", _p.Name + "_history", "csv") is { } p3) { Fields.ExportHistoryCsv(p3, _p.Solver!); Log("Записан " + p3); }
                break;
            case "wall":
                if (await AskSavePath("Распределение по стенке", _p.Name + "_" + _wallZone, "csv") is { } p4)
                {
                    var d = Fields.WallDistribution(_p.Solver!, _wallZone);
                    var sb = new StringBuilder("x;y;Cp;Cf\n");
                    foreach (var r in d) sb.AppendLine(string.Create(Ci, $"{r.X:G9};{r.Y:G9};{r.Cp:G9};{r.Cf:G9}"));
                    await File.WriteAllTextAsync(p4, sb.ToString(), new UTF8Encoding(true));
                    Log("Записан " + p4);
                }
                break;
        }
    }

    private async Task About()
    {
        var w = new Window
        {
            Title = "О программе", Width = 460, Height = 260, CanResize = false, WindowStartupLocation = WindowStartupLocation.CenterOwner,
            Content = new StackPanel
            {
                Margin = new Thickness(16), Spacing = 6,
                Children =
                {
                    new TextBlock { Text = "Aero2D", FontSize = 18, FontWeight = FontWeight.SemiBold },
                    new TextBlock { Text = "Версия " + typeof(Project).Assembly.GetName().Version?.ToString(3) },
                    new TextBlock { TextWrapping = TextWrapping.Wrap, Text =
                        "Численное решение двумерных задач аэродинамики: построение геометрии и сеток (O/C, треугольные, гибридные), " +
                        "панельный метод с пограничным слоем, метод конечных объёмов (Эйлер, Навье–Стокс, RANS Спаларта–Аллмараса, " +
                        "несжимаемый вариант), постобработка и экспорт в VTK/CSV." },
                    new TextBlock { Foreground = Brushes.DimGray, Text = ".NET " + Environment.Version + ", " + System.Runtime.InteropServices.RuntimeInformation.OSDescription },
                },
            },
        };
        await w.ShowDialog(this);
    }

    // ======================================================================
    // Дерево проекта
    // ======================================================================

    private static TreeViewItem Node(string header, string tag, params TreeViewItem[] children)
    {
        var t = new TreeViewItem { Header = header, Tag = tag, IsExpanded = true };
        foreach (var c in children) t.Items.Add(c);
        return t;
    }

    private void BuildOutline()
    {
        var bodies = _p.Bodies.Select((b, i) => Node(b.Name, "body:" + i)).ToArray();
        var zones = (_p.Mesh?.Zones.Select(z => z.Name) ?? _p.Setup.Boundaries.Select(b => b.Zone))
            .Select(z => Node(z, "bc:" + z)).ToArray();
        var root = new[]
        {
            Node("Геометрия", "geometry", bodies),
            Node("Сетка", "mesh",
                Node("Качество", "mesh-quality"),
                Node("Зоны", "zones")),
            Node("Постановка", "setup",
                Node("Общие", "general"),
                Node("Модели", "models"),
                Node("Материалы", "materials"),
                Node("Граничные условия", "bc", zones),
                Node("Опорные величины", "reference")),
            Node("Решение", "solution",
                Node("Методы", "methods"),
                Node("Управление", "controls"),
                Node("Мониторы", "monitors"),
                Node("Инициализация", "init"),
                Node("Запуск расчёта", "run"),
                Node("Панельный метод", "panel")),
            Node("Результаты", "results",
                Node("Графика", "graphics",
                    Node("Сетка", "show-mesh"),
                    Node("Контуры", "contours"),
                    Node("Векторы", "vectors")),
                Node("Графики", "plots",
                    Node("XY-график по стенке", "xy"),
                    Node("Невязки", "residuals")),
                Node("Отчёты", "reports",
                    Node("Силы и моменты", "forces"),
                    Node("Экспорт", "export"))),
        };
        Outline.ItemsSource = null;
        Outline.Items.Clear();
        foreach (var r in root) Outline.Items.Add(r);
    }

    private void SelectPage(string tag)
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
        var node = Find(Outline.Items);
        if (node != null && !ReferenceEquals(Outline.SelectedItem, node)) Outline.SelectedItem = node;
        else ShowPage(tag);
    }

    // ======================================================================
    // Панель задачи
    // ======================================================================

    private PropertyGrid NewGrid()
    {
        var g = new PropertyGrid();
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

    private void ShowPage(string tag)
    {
        _currentPage = tag;
        TaskPanel.Children.Clear();
        try { BuildPage(tag); }
        catch (Exception ex) { Note("Ошибка построения страницы: " + ex.Message, false); }
    }

    private void BuildPage(string tag)
    {
        var s = _p.Setup;
        switch (tag)
        {
            // ---------------- Геометрия ----------------
            case "geometry":
            {
                TaskTitle.Text = "Геометрия";
                var g = NewGrid();
                g.AddProperty(_p, "Name");
                g.Changed += _ => UpdateMeshStatus();
                Header("Тела");
                for (int i = 0; i < _p.Bodies.Count; i++)
                {
                    int k = i;
                    var b = _p.Bodies[i];
                    var r = Row();
                    r.Children.Add(MakeButton(b.Name, () => SelectPage("body:" + k)));
                    r.Children.Add(new TextBlock { VerticalAlignment = VerticalAlignment.Center, Foreground = Brushes.DimGray,
                        Text = $"{Labels(b.Source)}{(b.Source == BodySource.Naca ? " " + b.NacaCode : "")}, хорда {b.Chord.ToString(Ci)} м, зона «{b.Zone}»" });
                }
                var row = Row();
                row.Children.Add(MakeButton("Добавить тело", () =>
                {
                    int n = _p.Bodies.Count + 1;
                    _p.Bodies.Add(new BodySpec { Name = "body" + n, Zone = "wall" + n, Chord = 0.4, OffsetX = 1.2, OffsetY = -0.15, AngleDeg = 20, NacaCode = "4412" });
                    GeometryChanged(); BuildOutline(); SelectPage("body:" + (n - 1));
                }));
                row.Children.Add(MakeButton("Импорт .dat…", () => _ = Safe(() => ImportDat(_p.Bodies.Count))));
                Note("Профили задаются кодом NACA (4 или 5 цифр) или импортом координат в формате Selig/Lednicer. " +
                     "Несколько тел (например, профиль с закрылком) поддерживаются треугольными и гибридными сетками.");
                Button("Показать геометрию", () => { ShowGeometry(); Graphics.FitBodies(); });
                break;
            }
            case var t when t.StartsWith("body:"):
            {
                int i = int.Parse(t[5..], Ci);
                if (i >= _p.Bodies.Count) { ShowPage("geometry"); return; }
                var b = _p.Bodies[i];
                TaskTitle.Text = "Тело: " + b.Name;
                var g = NewGrid();
                g.AddObject(b, "Name", "Zone", "Source");
                if (b.Source == BodySource.Naca) g.AddObject(b, "NacaCode", "PointsPerSide");
                if (b.Source is BodySource.Circle or BodySource.Ellipse) g.AddObject(b, "PointsPerSide");
                if (b.Source == BodySource.Ellipse) g.AddObject(b, "AspectRatio");
                g.AddObject(b, "Chord", "AngleDeg", "OffsetX", "OffsetY");
                g.Changed += name =>
                {
                    if (name is "Name") BuildOutline();
                    GeometryChanged();
                    if (name is "Source") ShowPage(tag);
                };
                if (b.Source == BodySource.Points) Note($"Импортировано точек: {b.Points.Count}");
                var r = Row();
                r.Children.Add(MakeButton("Импорт .dat…", () => _ = Safe(() => ImportDat(i))));
                if (_p.Bodies.Count > 1)
                    r.Children.Add(MakeButton("Удалить тело", () => { _p.Bodies.RemoveAt(i); GeometryChanged(); BuildOutline(); SelectPage("geometry"); }));
                Note("Угол установки — поворот вокруг четверти хорды (положительный — нос вверх). Смещение задаёт положение передней кромки.");
                break;
            }

            // ---------------- Сетка ----------------
            case "mesh":
            {
                TaskTitle.Text = "Сетка";
                var g = NewGrid();
                g.AddProperty(_p, "MeshKind");
                g.Changed += _ => ShowPage(tag);
                var g2 = NewGrid();
                switch (_p.MeshKind)
                {
                    case MeshKind.OGrid:
                        g2.AddObject(_p.Structured, "SurfacePoints", "NormalLayers", "FirstCellHeight", "FarfieldDistance", "EdgeClustering", "Smoothing");
                        Note("O-сетка: слои маршем по нормали и эллиптическое сглаживание (Уинслоу). Высоты заданы в хордах.");
                        break;
                    case MeshKind.CGrid:
                        g2.AddObject(_p.Structured, "SurfacePoints", "NormalLayers", "FirstCellHeight", "FarfieldDistance", "WakeLength", "WakePoints", "EdgeClustering", "Smoothing");
                        Note("C-сетка с разрезом по следу за задней кромкой. Для RANS берите высоту 1-й ячейки ~1e-5 хорды (y+ ≈ 1 при Re ~ 10⁶).");
                        break;
                    case MeshKind.Triangular:
                    case MeshKind.Hybrid:
                        g2.AddObject(_p.Unstructured, "Farfield");
                        if (_p.Unstructured.Farfield == FarfieldShape.Circle) g2.AddObject(_p.Unstructured, "FarfieldRadius", "FarfieldCenter");
                        else g2.AddObject(_p.Unstructured, "RectMin", "RectMax");
                        g2.AddObject(_p.Unstructured, "SurfacePoints", "SurfaceClustering", "FarfieldPoints", "MaxCellSize", "GrowthRate", "MinAngle", "SmoothingPasses");
                        if (_p.MeshKind == MeshKind.Hybrid)
                        {
                            g2.AddHeader("Призматические слои");
                            g2.AddObject(_p.Unstructured, "LayerCount", "FirstLayerHeight", "LayerGrowth");
                        }
                        Note("Триангуляция Делоне с улучшением Рупперта; размер ячейки растёт от тел к внешней границе.");
                        break;
                    case MeshKind.Channel:
                        g2.AddObject(_p.Channel);
                        Note("Прямоугольный канал (вход слева, выход справа) с бугорком на нижней стенке — для внутренних задач и проверки решателя.");
                        break;
                }
                g2.Changed += name => { if (name == "Farfield") ShowPage(tag); };
                AsyncButton("Построить сетку", BuildMesh, true);
                if (_p.Mesh != null) Button("Показать сетку", ShowMesh);
                break;
            }
            case "mesh-quality":
            {
                TaskTitle.Text = "Качество сетки";
                if (_p.Mesh == null) { Note("Сетка ещё не построена."); break; }
                _quality ??= MeshQuality.Analyze(_p.Mesh);
                Report(_quality.ToString());
                var g = NewGrid();
                Combo(g, "Показать", new[] { "Ортогональное качество", "Скошенность", "Удлинение", "Площадь" }, 0, _ => { });
                var combo = (ComboBox)g.Children[^1];
                var thr = new TextBox { Text = _qualityThreshold.ToString(Ci), MinHeight = 24 };
                g.AddRow(new TextBlock { Text = "Подсветить ОК ниже", VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 1, 8, 1) }, thr);
                var r = Row();
                r.Children.Add(MakeButton("Контуры метрики", () =>
                {
                    _field = combo.SelectedIndex switch { 0 => FieldKind.CellOrthogonalQuality, 1 => FieldKind.CellSkewness, 2 => FieldKind.CellAspectRatio, _ => FieldKind.CellArea };
                    _gfx = Gfx.Quality; ShowResults();
                }));
                r.Children.Add(MakeButton("Подсветить плохие", () =>
                {
                    if (double.TryParse(thr.Text, NumberStyles.Float, Ci, out var v)) _qualityThreshold = v;
                    var hl = _quality.CellOrthogonalQuality.Select(q => q < _qualityThreshold).ToArray();
                    ShowMesh();
                    Graphics.HighlightCells = hl; Graphics.Refresh();
                    Log($"Ячеек с ортогональным качеством < {_qualityThreshold.ToString(Ci)}: {hl.Count(x => x)}");
                }));
                Note("Ортогональное качество: 0 — плохо, 1 — идеально (рекомендуется > 0.1). Скошенность: 0 — идеально, > 0.9 — плохо.");
                break;
            }
            case "zones":
            {
                TaskTitle.Text = "Зоны границ";
                if (_p.Mesh == null) { Note("Сетка ещё не построена."); break; }
                var g = NewGrid();
                foreach (var z in _p.Mesh.Zones)
                {
                    var bc = s.Bc(z.Name);
                    g.AddRow(new TextBlock { Text = z.Name, FontWeight = FontWeight.SemiBold, Margin = new Thickness(0, 2, 10, 2) },
                        new TextBlock { Text = $"{z.FaceCount} граней — {(bc != null ? Aero2D.App.Services.Labels.Enum(bc.Type) : "нет условия")}", VerticalAlignment = VerticalAlignment.Center });
                }
                Note("Цвета зон на графике: стенка — чёрный, далее синий, красный, зелёный…");
                break;
            }

            // ---------------- Постановка ----------------
            case "setup":
            case "general":
            {
                TaskTitle.Text = "Общие параметры";
                var g = NewGrid();
                g.AddObject(s, "Solver");
                g.Changed += _ => { SetupChanged(); ShowPage(tag); };
                Note(s.Solver == SolverKind.DensityBased
                    ? "Сжимаемый решатель на основе плотности: консервативные переменные, схема Роу/Русанова, неявное интегрирование по псевдовремени. Подходит для дозвуковых и трансзвуковых течений."
                    : "Несжимаемый решатель (метод искусственной сжимаемости Чорина): переменные p/ρ, u, v. Граничные условия задаются скоростью, плотность постоянна.");
                Header("Сетка");
                Note(_p.Mesh == null ? "нет" : $"{_p.Mesh.CellCount} ячеек, область {Fmt(_p.Mesh.Bounds())}");
                Header("Состояние");
                Note(_p.Solver == null ? "Решение не инициализировано." : $"Выполнено итераций: {_itOffset + _p.Solver.Iteration}");
                break;
            }
            case "models":
            {
                TaskTitle.Text = "Модели";
                var g = NewGrid();
                g.AddObject(s, "Viscous");
                g.Changed += _ => { SetupChanged(); ShowPage(tag); };
                Note(s.Viscous switch
                {
                    ViscousModel.Inviscid => "Уравнения Эйлера: вязкость не учитывается, на стенке — условие непротекания.",
                    ViscousModel.Laminar => "Ламинарные уравнения Навье–Стокса. Нужна сетка, разрешающая пограничный слой.",
                    _ => "RANS с однопараметрической моделью Спаларта–Аллмараса. Сетка у стенки — y+ ≈ 1 (высота 1-й ячейки ~1e-5…1e-6 хорды).",
                });
                break;
            }
            case "materials":
            {
                TaskTitle.Text = "Материалы — воздух";
                var g = NewGrid();
                if (s.Solver == SolverKind.DensityBased)
                {
                    g.AddObject(s.Material, "Name", "Gamma", "R", "ViscosityLaw");
                    if (s.Material.ViscosityLaw == ViscosityLaw.Sutherland) g.AddObject(s.Material, "SutherlandMu0", "SutherlandT0", "SutherlandS");
                    else g.AddObject(s.Material, "Viscosity");
                    g.AddObject(s.Material, "Prandtl", "TurbulentPrandtl");
                }
                else g.AddObject(s.Material, "Name", "Density", "Viscosity");
                g.Changed += n => { SetupChanged(); if (n == "ViscosityLaw") ShowPage(tag); };
                break;
            }
            case "bc":
            {
                TaskTitle.Text = "Граничные условия";
                var zones = _p.Mesh?.Zones.Select(z => z.Name).ToList() ?? s.Boundaries.Select(b => b.Zone).ToList();
                var g = NewGrid();
                foreach (var z in zones)
                {
                    var bc = s.Bc(z);
                    var btn = new Button { Content = z, HorizontalAlignment = HorizontalAlignment.Stretch, Margin = new Thickness(0, 1, 8, 1) };
                    btn.Click += (_, _) => SelectPage("bc:" + z);
                    g.AddRow(btn, new TextBlock { Text = bc != null ? Aero2D.App.Services.Labels.Enum(bc.Type) : "—", VerticalAlignment = VerticalAlignment.Center });
                }
                Button("Скопировать параметры дальнего поля во все зоны дальнего поля", () =>
                {
                    var ff = s.Boundaries.FirstOrDefault(b => b.Type == BcType.PressureFarfield);
                    if (ff == null) return;
                    foreach (var b in s.Boundaries.Where(b => b.Type == BcType.PressureFarfield && b != ff))
                    { b.Mach = ff.Mach; b.Velocity = ff.Velocity; b.FlowAngleDeg = ff.FlowAngleDeg; b.Pressure = ff.Pressure; b.Temperature = ff.Temperature; b.TurbViscosityRatio = ff.TurbViscosityRatio; }
                    SetupChanged(); Log($"Параметры зоны «{ff.Zone}» скопированы во все зоны дальнего поля.");
                });
                break;
            }
            case var t when t.StartsWith("bc:"):
            {
                string zone = t[3..];
                var bc = s.Bc(zone);
                if (bc == null) { bc = new BoundaryCondition { Zone = zone, Type = BcType.Wall }; s.Boundaries.Add(bc); }
                TaskTitle.Text = "Граничное условие: " + zone;
                var g = NewGrid();
                g.AddObject(bc, "Type");
                bool comp = s.Solver == SolverKind.DensityBased;
                bool sa = s.Viscous == ViscousModel.SpalartAllmaras;
                switch (bc.Type)
                {
                    case BcType.Wall:
                        g.AddObject(bc, "SlipWall");
                        if (comp && s.Viscous != ViscousModel.Inviscid) g.AddObject(bc, "WallTemperature");
                        break;
                    case BcType.PressureFarfield:
                        g.AddObject(bc, comp ? "Mach" : "Velocity");
                        g.AddObject(bc, "FlowAngleDeg");
                        if (comp) g.AddObject(bc, "Pressure", "Temperature");
                        if (sa) g.AddObject(bc, "TurbViscosityRatio");
                        break;
                    case BcType.VelocityInlet:
                        g.AddObject(bc, "Velocity", "FlowAngleDeg");
                        if (comp) g.AddObject(bc, "Pressure", "Temperature");
                        if (sa) g.AddObject(bc, "TurbViscosityRatio");
                        break;
                    case BcType.PressureOutlet:
                        g.AddObject(bc, "Pressure");
                        if (comp) g.AddObject(bc, "Temperature");
                        if (sa) g.AddObject(bc, "TurbViscosityRatio");
                        break;
                }
                g.Changed += n => { SetupChanged(); if (n == "Type") ShowPage(tag); };
                if (bc.Type == BcType.PressureFarfield && comp)
                {
                    double a = Math.Sqrt(s.Material.Gamma * s.Material.R * bc.Temperature);
                    double rho = bc.Pressure / (s.Material.R * bc.Temperature);
                    double V = bc.Mach * a;
                    double re = s.Viscous == ViscousModel.Inviscid ? double.NaN : rho * V * s.Reference.Length / s.Material.Mu(bc.Temperature);
                    Note($"V∞ = {V:F2} м/с, ρ∞ = {rho:F4} кг/м³" + (double.IsNaN(re) ? "" : $", Re (по опорной длине) = {re:E3}"));
                }
                if (bc.Type == BcType.PressureFarfield)
                    Note("Дальнее поле: характеристическое условие (инварианты Римана) — направление потока задаётся углом (угол атаки).");
                break;
            }
            case "reference":
            {
                TaskTitle.Text = "Опорные величины";
                var cb = new CheckBox { Content = "Вычислять по дальнему полю / входу автоматически", IsChecked = _autoReference };
                cb.IsCheckedChanged += (_, _) => { _autoReference = cb.IsChecked == true; ShowPage(tag); };
                TaskPanel.Children.Add(cb);
                if (_autoReference) _p.UpdateReference();
                var g = NewGrid();
                g.AddObject(s.Reference, "Area", "Length", "Velocity", "Density", "Pressure", "MomentCenter");
                g.IsEnabled = !_autoReference;
                g.Changed += _ => SetupChanged();
                Note("Используются для коэффициентов Cp, Cl, Cd, Cm. Площадь для 2D — хорда × 1 м.");
                break;
            }

            // ---------------- Решение ----------------
            case "solution":
            case "methods":
            {
                TaskTitle.Text = "Методы решения";
                var g = NewGrid();
                g.AddObject(s.Methods, "Flux", "Order", "Limiter");
                if (s.Methods.Limiter == LimiterKind.Venkatakrishnan) g.AddObject(s.Methods, "VenkatK");
                if (s.Viscous == ViscousModel.SpalartAllmaras) g.AddObject(s.Methods, "TurbulenceOrder");
                g.Changed += n => { SetupChanged(); if (n == "Limiter") ShowPage(tag); };
                Note("Градиенты — взвешенный МНК. Второй порядок — MUSCL-реконструкция с ограничителем. " +
                     "Первые итерации выполняются с первым порядком (см. «Управление»).");
                break;
            }
            case "controls":
            {
                TaskTitle.Text = "Управление решением";
                var g = NewGrid();
                g.AddObject(s.Controls, "TimeScheme", "Cfl", "CflMax", "CflRamp", "FirstOrderIterations");
                if (s.Controls.TimeScheme == TimeScheme.ImplicitGmres) g.AddObject(s.Controls, "GmresRestart", "GmresMaxIterations", "GmresTolerance");
                if (s.Controls.TimeScheme == TimeScheme.ImplicitLuSgs) g.AddObject(s.Controls, "ImplicitSweeps");
                if (s.Solver == SolverKind.PressureBasedIncompressible) g.AddObject(s.Controls, "ArtificialCompressibility");
                g.AddObject(s.Controls, "UnderRelaxation");
                g.AddObject(s, "ConvergenceCriterion");
                g.Changed += n => { SetupChanged(); if (n == "TimeScheme") ShowPage(tag); };
                Note(s.Controls.TimeScheme switch
                {
                    TimeScheme.ImplicitGmres => "Ньютон–Крылов: якобиан первого порядка (конечные разности), GMRES с ILU(0). CFL растёт до максимального — сходимость за десятки–сотни итераций.",
                    TimeScheme.ImplicitLuSgs => "LU-SGS: дешёвая неявная схема, CFL до ~10–50.",
                    _ => "Явная схема Рунге–Кутты: CFL ≤ 2, медленная сходимость; для проверки и отладки.",
                });
                break;
            }
            case "monitors":
            {
                TaskTitle.Text = "Мониторы";
                Note("Невязки нормируются на максимум первых пяти итераций; расчёт останавливается, когда все невязки ниже критерия сходимости.");
                var g = NewGrid();
                g.AddObject(s, "ConvergenceCriterion");
                g.Changed += _ => SetupChanged();
                Header("Силы считаются по зонам");
                var walls = s.Boundaries.Where(b => b.Type == BcType.Wall).Select(b => b.Zone).ToList();
                foreach (var w in walls)
                {
                    var cb = new CheckBox { Content = w, IsChecked = s.ForceZones.Count == 0 || s.ForceZones.Contains(w) };
                    cb.IsCheckedChanged += (_, _) =>
                    {
                        var sel = TaskPanel.Children.OfType<CheckBox>().Where(c => c.IsChecked == true).Select(c => (string)c.Content!).ToList();
                        s.ForceZones = sel.Count == walls.Count ? new List<string>() : sel;
                        SetupChanged();
                    };
                    TaskPanel.Children.Add(cb);
                }
                var r = Row();
                r.Children.Add(MakeButton("Невязки", () => ViewTabs.SelectedIndex = 1));
                r.Children.Add(MakeButton("Силы", () => ViewTabs.SelectedIndex = 3));
                r.Children.Add(MakeButton("Очистить графики", ResetHistory));
                break;
            }
            case "init":
            {
                TaskTitle.Text = "Инициализация";
                Note("Стандартная инициализация задаёт во всех ячейках параметры дальнего поля (или входа).");
                Button("Инициализировать", () => Initialize(), true);
                bool canPotential = _p.Bodies.Count == 1 && _p.MeshKind != MeshKind.Channel;
                if (canPotential)
                {
                    Header("Гибридная инициализация");
                    Note("Поле скорости потенциального обтекания из панельного метода — ускоряет установление, особенно для несжимаемого решателя.");
                    Button("Инициализировать потенциальным течением", () => Initialize(true));
                }
                break;
            }
            case "run":
            {
                TaskTitle.Text = "Запуск расчёта";
                var g = NewGrid();
                g.AddProperty(_p, "IterationsToRun");
                var upd = new TextBox { Text = _liveUpdateEvery.ToString(Ci), MinHeight = 24 };
                upd.LostFocus += (_, _) => { if (int.TryParse(upd.Text, NumberStyles.Integer, Ci, out var v)) _liveUpdateEvery = Math.Max(0, v); upd.Text = _liveUpdateEvery.ToString(Ci); };
                g.AddRow(new TextBlock { Text = "Обновлять графику каждые N итераций (0 — нет)", TextWrapping = TextWrapping.Wrap, MaxWidth = 170, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 1, 8, 1) }, upd);
                var r = Row();
                var run = MakeButton("▶ Расчёт", () => _ = Safe(() => RunSolver()));
                run.Classes.Add("accent");
                r.Children.Add(run);
                r.Children.Add(MakeButton("■ Стоп", Stop));
                Note(_p.Solver == null ? "Решение будет инициализировано автоматически." : $"Текущая итерация: {_itOffset + _p.Solver.Iteration}. Расчёт продолжится с текущего поля.");
                if (_p.Solver != null)
                {
                    var t0 = _p.Solver.Timing;
                    Note(string.Create(Ci, $"Время по этапам (с): невязка {t0[0]:F1}, якобиан {t0[1]:F1}, линейная система {t0[2]:F1}, прочее {t0[3]:F1}"));
                }
                break;
            }
            case "panel":
            {
                TaskTitle.Text = "Панельный метод";
                var g = NewGrid();
                g.AddObject(_p.Panel, "AlphaDeg", "Reynolds", "Mach", "Panels", "ForcedTransitionUpper", "ForcedTransitionLower");
                Note("Метод Хесса–Смита (источники + вихрь, условие Кутты) с поправкой Кармана–Цяня; пограничный слой: Туэйтс → переход по Мишелю → турбулентный слой Хеда; сопротивление по Сквайру–Янгу. Расчёт занимает доли секунды. Угол атаки отсчитывается от хорды профиля «Тело 1» без угла установки.");
                var pr = Row();
                var calc = MakeButton("Рассчитать", () => RunPanel()); calc.Classes.Add("accent");
                pr.Children.Add(calc);
                pr.Children.Add(MakeButton("Взять α, M, Re из постановки", () => { PanelFromSetup(); ShowPage(tag); }));
                if (_p.PanelResult != null) Report(PanelReport(_p.PanelResult));
                break;
            }

            // ---------------- Результаты ----------------
            case "results":
            case "graphics":
            case "show-mesh":
                TaskTitle.Text = "Графика";
                Button("Показать сетку", ShowMesh, true);
                Button("Показать геометрию", ShowGeometry);
                Button("Контуры…", () => SelectPage("contours"));
                Button("Векторы…", () => SelectPage("vectors"));
                if (tag == "show-mesh" && _p.Mesh != null) ShowMesh();
                break;
            case "contours":
            {
                TaskTitle.Text = "Контуры";
                var g = NewGrid();
                var kinds = Enum.GetValues<FieldKind>().Where(k => _p.Solver != null || !Fields.NeedsSolution(k))
                    .Where(k => k != FieldKind.TurbulentViscosityRatio || (_p.Solver?.HasTurbulence ?? false))
                    .Where(k => _p.Solver == null || _p.Solver.IsCompressible || k is not (FieldKind.Density or FieldKind.Temperature or FieldKind.Mach))
                    .ToList();
                if (!kinds.Contains(_field)) _field = kinds[0];
                Combo(g, "Величина", kinds.Select(Fields.Title).ToList(), kinds.IndexOf(_field), i => _field = kinds[i]);
                var banded = new CheckBox { IsChecked = _banded, Content = "Ступенчатая заливка" };
                banded.IsCheckedChanged += (_, _) => _banded = banded.IsChecked == true;
                g.AddRow(new TextBlock { Text = "Вид", VerticalAlignment = VerticalAlignment.Center }, banded);
                var levels = new NumericUpDown { Value = _levels, Minimum = 2, Maximum = 100, Increment = 1, FormatString = "0", MinHeight = 24 };
                levels.ValueChanged += (_, _) => _levels = (int)(levels.Value ?? 20);
                g.AddRow(new TextBlock { Text = "Уровней", VerticalAlignment = VerticalAlignment.Center }, levels);
                var mesh = new CheckBox { IsChecked = _contourMesh, Content = "Рёбра сетки" };
                mesh.IsCheckedChanged += (_, _) => _contourMesh = mesh.IsChecked == true;
                g.AddRow(new TextBlock { Text = "Наложить", VerticalAlignment = VerticalAlignment.Center }, mesh);
                var auto = new CheckBox { IsChecked = _autoRange, Content = "Автодиапазон" };
                var mn = new TextBox { Text = _rangeMin.ToString("G6", Ci), MinHeight = 24 };
                var mx = new TextBox { Text = _rangeMax.ToString("G6", Ci), MinHeight = 24 };
                auto.IsCheckedChanged += (_, _) => { _autoRange = auto.IsChecked == true; mn.IsEnabled = mx.IsEnabled = !_autoRange; };
                mn.IsEnabled = mx.IsEnabled = !_autoRange;
                g.AddRow(new TextBlock { Text = "Диапазон", VerticalAlignment = VerticalAlignment.Center }, auto);
                g.AddRow(new TextBlock { Text = "Минимум", VerticalAlignment = VerticalAlignment.Center }, mn);
                g.AddRow(new TextBlock { Text = "Максимум", VerticalAlignment = VerticalAlignment.Center }, mx);
                Button("Показать", () =>
                {
                    if (double.TryParse(mn.Text, NumberStyles.Float, Ci, out var a)) _rangeMin = a;
                    if (double.TryParse(mx.Text, NumberStyles.Float, Ci, out var b)) _rangeMax = b;
                    _gfx = Fields.NeedsSolution(_field) ? Gfx.Contours : Gfx.Quality;
                    ShowResults();
                    if (_autoRange) { mn.Text = Graphics.RangeMin.ToString("G6", Ci); mx.Text = Graphics.RangeMax.ToString("G6", Ci); }
                }, true);
                if (_p.Solver == null) Note("Нет решения — доступны только метрики сетки.");
                break;
            }
            case "vectors":
            {
                TaskTitle.Text = "Векторы скорости";
                if (_p.Solver == null) { Note("Нет решения."); break; }
                var g = NewGrid();
                var sp = new NumericUpDown { Value = (decimal)Graphics.VectorSpacingPx, Minimum = 6, Maximum = 80, Increment = 2, FormatString = "0", MinHeight = 24 };
                sp.ValueChanged += (_, _) => Graphics.VectorSpacingPx = (double)(sp.Value ?? 16);
                g.AddRow(new TextBlock { Text = "Шаг, пикселей", VerticalAlignment = VerticalAlignment.Center }, sp);
                var under = new CheckBox { Content = "Контуры текущей величины под векторами", IsChecked = Graphics.ShowContours };
                g.AddRow(new TextBlock { Text = "Фон", VerticalAlignment = VerticalAlignment.Center }, under);
                Button("Показать", () => { _gfx = Gfx.Vectors; ShowResults(); Graphics.ShowContours = under.IsChecked == true && Graphics.CellValues != null; Graphics.Refresh(); }, true);
                Note("Векторы прорежены по экранной сетке; длина пропорциональна модулю скорости.");
                break;
            }
            case "plots":
            case "xy":
            {
                TaskTitle.Text = "XY-график по стенке";
                if (_p.Solver == null && _p.PanelResult == null) { Note("Нет решения."); break; }
                var g = NewGrid();
                var walls = s.Boundaries.Where(b => b.Type == BcType.Wall && (_p.Mesh?.FindZone(b.Zone) != null)).Select(b => b.Zone).ToList();
                if (walls.Count > 0)
                {
                    if (!walls.Contains(_wallZone)) _wallZone = walls[0];
                    Combo(g, "Зона", walls, walls.IndexOf(_wallZone), i => _wallZone = walls[i]);
                }
                Combo(g, "Величина", new[] { "Коэффициент давления Cp", "Коэффициент трения Cf", "y+", "Давление, Па" }, _wallQuantity, i => _wallQuantity = i);
                Button("Построить", PlotWall, true);
                Note("Ось Cp направлена вниз (как принято для профилей). Если есть результат панельного метода, он добавляется для сравнения.");
                break;
            }
            case "residuals":
                TaskTitle.Text = "Невязки";
                ViewTabs.SelectedIndex = 1;
                Note("График невязок обновляется во время расчёта.");
                Button("Очистить", ResetHistory);
                break;
            case "reports":
            case "forces":
            {
                TaskTitle.Text = "Отчёт: силы и моменты";
                if (_p.Solver == null) { Note("Нет решения."); break; }
                Report(ForceReport());
                Button("Вывести в консоль", () => Log(ForceReport()));
                break;
            }
            case "export":
            {
                TaskTitle.Text = "Экспорт";
                AsyncButton("Поля в VTK (ParaView)…", () => Export("vtk"));
                AsyncButton("Данные в ячейках (CSV)…", () => Export("csv"));
                AsyncButton("История невязок и сил (CSV)…", () => Export("hist"));
                AsyncButton("Распределение по стенке (CSV)…", () => Export("wall"));
                break;
            }
            default:
                TaskTitle.Text = "Панель задачи";
                break;
        }
    }

    private static string Labels(BodySource s) => Aero2D.App.Services.Labels.Enum(s);

    private static string Fmt((Vec2 Min, Vec2 Max) b) =>
        string.Create(Ci, $"[{b.Min.X:G4}; {b.Max.X:G4}] × [{b.Min.Y:G4}; {b.Max.Y:G4}] м");

    // ======================================================================
    // Изменения
    // ======================================================================

    private void GeometryChanged()
    {
        _p.PanelResult = null;
        if (_p.Mesh != null)
        {
            SetStatus("Геометрия изменена — перестройте сетку");
            Graphics.Bodies = SafeBodies();
            Graphics.Refresh();
        }
        else ShowGeometry();
    }

    private void SetupChanged()
    {
        _setupChanged = true;
    }

    private List<Polyline> SafeBodies()
    {
        var list = new List<Polyline>();
        foreach (var b in _p.Bodies)
        {
            try { list.Add(b.Build()); }
            catch (Exception ex) { Log($"Тело «{b.Name}»: {ex.Message}"); }
        }
        return list;
    }

    // ======================================================================
    // Графика
    // ======================================================================

    private void ShowGeometry()
    {
        _gfx = Gfx.Geometry;
        Graphics.Bodies = _p.MeshKind == MeshKind.Channel && _p.Mesh == null ? Array.Empty<Polyline>() : SafeBodies();
        Graphics.SetMesh(null);
        Graphics.Title = "Геометрия";
        Graphics.Subtitle = _p.Name;
        Graphics.ShowContours = Graphics.ShowVectors = false;
        ViewTabs.SelectedIndex = 0;
        Graphics.Refresh();
    }

    private void ShowMesh()
    {
        if (_p.Mesh == null) { ShowGeometry(); return; }
        _gfx = Gfx.Mesh;
        bool same = Graphics.Mesh == _p.Mesh;
        Graphics.Bodies = _p.MeshKind == MeshKind.Channel ? Array.Empty<Polyline>() : SafeBodies();
        if (!same) Graphics.SetMesh(_p.Mesh);
        Graphics.HighlightCells = null;
        Graphics.ShowMesh = true;
        Graphics.ShowContours = Graphics.ShowVectors = false;
        Graphics.Title = $"Сетка: {_p.Mesh.CellCount} ячеек";
        Graphics.Subtitle = _p.Name;
        ViewTabs.SelectedIndex = 0;
        if (!same) Graphics.Fit();
        Graphics.Refresh();
    }

    /// <summary>Отобразить контуры/векторы для текущего решения.</summary>
    private void ShowResults()
    {
        var m = _p.Mesh;
        if (m == null) return;
        if (Graphics.Mesh != m) { Graphics.SetMesh(m); Graphics.Fit(); }
        Graphics.Bodies = _p.MeshKind == MeshKind.Channel ? Array.Empty<Polyline>() : SafeBodies();
        Graphics.HighlightCells = null;
        ViewTabs.SelectedIndex = 0;
        if (_gfx == Gfx.Vectors)
        {
            if (_p.Solver == null) return;
            var s = _p.Solver;
            Graphics.CellVectors = Enumerable.Range(0, m.CellCount).Select(s.Velocity).ToArray();
            Graphics.ShowVectors = true;
            Graphics.ShowMesh = _contourMesh;
            if (Graphics.CellValues == null) Graphics.ShowContours = false;
            Graphics.Title = "Векторы скорости";
            Graphics.Refresh();
            return;
        }
        if (_gfx == Gfx.Contours && _p.Solver == null) return;
        _quality ??= MeshQuality.Analyze(m);
        var cv = Fields.CellValues(m, _p.Solver, _field, _quality);
        ApplyField(cv, Fields.ToNodes(m, cv));
    }

    private void ApplyField(double[] cv, double[] nv)
    {
        Graphics.Banded = _banded; Graphics.Levels = _levels;
        Graphics.SetField(cv, nv, _autoRange ? null : _rangeMin, _autoRange ? null : _rangeMax);
        Graphics.ShowContours = true;
        Graphics.ShowVectors = _gfx == Gfx.Vectors;
        Graphics.ShowMesh = _contourMesh;
        Graphics.Title = Fields.Title(_field);
        Graphics.Subtitle = _p.Solver != null ? $"{_p.Name} — итерация {_itOffset + _p.Solver.Iteration}" : _p.Name;
        Graphics.Refresh();
    }

    private void RefreshResidualPlot()
    {
        ResidualPlot.Series.Clear();
        ResidualPlot.Title = "Невязки (нормированные)";
        ResidualPlot.XLabel = "Итерация"; ResidualPlot.YLabel = "Невязка"; ResidualPlot.LogY = true;
        for (int k = 0; k < _eqNames.Length; k++)
        {
            var s = new PlotSeries { Name = _eqNames[k], Color = PlotView.Palette[k % PlotView.Palette.Length] };
            foreach (var (it, r) in _res) if (k < r.Length) s.Points.Add(new Point(it, r[k]));
            ResidualPlot.Series.Add(s);
        }
        ResidualPlot.Refresh();
    }

    private void RefreshForcePlot()
    {
        ForcePlot.Series.Clear();
        ForcePlot.Title = "Мониторы сил";
        ForcePlot.XLabel = "Итерация"; ForcePlot.YLabel = "Коэффициент";
        var cl = new PlotSeries { Name = "Cl", Color = PlotView.Palette[0] };
        var cd = new PlotSeries { Name = "Cd", Color = PlotView.Palette[1] };
        var cm = new PlotSeries { Name = "Cm", Color = PlotView.Palette[2] };
        foreach (var f in _forces) { cl.Points.Add(new Point(f.It, f.Cl)); cd.Points.Add(new Point(f.It, f.Cd)); cm.Points.Add(new Point(f.It, f.Cm)); }
        ForcePlot.Series.AddRange(new[] { cl, cd, cm });
        ForcePlot.Refresh();
    }

    private void PlotWall()
    {
        XyPlot.Series.Clear();
        string[] names = { "Cp", "Cf", "y+", "p, Па" };
        XyPlot.Title = "Распределение по стенке: " + names[_wallQuantity];
        XyPlot.XLabel = "x/c"; XyPlot.YLabel = names[_wallQuantity];
        XyPlot.InvertY = _wallQuantity == 0; XyPlot.LogY = false;
        double c = _p.Setup.Reference.Length, x0 = 0;
        var body = _p.Bodies.FirstOrDefault(b => b.Zone == _wallZone);
        if (body != null) { c = body.Chord; x0 = body.OffsetX; }
        if (_p.MeshKind == MeshKind.Channel) { c = 1; x0 = 0; XyPlot.XLabel = "x, м"; }
        if (_p.Solver is { } s && _p.Mesh?.FindZone(_wallZone) is { } z)
        {
            var upper = new PlotSeries { Name = "МКО" + (_p.MeshKind == MeshKind.Channel ? "" : ", верх"), Color = PlotView.Palette[0], Line = false, Markers = true };
            var lower = new PlotSeries { Name = "МКО, низ", Color = PlotView.Palette[1], Line = false, Markers = true };
            var rf = _p.Setup.Reference;
            foreach (int f in _p.Mesh.ZoneFaces(z.Id))
            {
                int cell = _p.Mesh.Owner[f];
                double val = _wallQuantity switch
                {
                    0 => (s.Pressure(cell) - rf.Pressure) / rf.DynamicPressure,
                    1 => _p.Setup.Viscous == ViscousModel.Inviscid ? 0 : s.WallShear(f).TauW / rf.DynamicPressure,
                    2 => _p.Setup.Viscous == ViscousModel.Inviscid ? 0 : s.WallShear(f).YPlus,
                    _ => s.Pressure(cell),
                };
                var fc = _p.Mesh.FaceCenter[f];
                // внешняя нормаль стенки (из жидкости) смотрит внутрь тела: верхняя поверхность — нормаль вниз
                bool isUpper = _p.MeshKind == MeshKind.Channel || _p.Mesh.FaceNormal[f].Y < 0;
                (isUpper ? upper : lower).Points.Add(new Point((fc.X - x0) / c, val));
            }
            foreach (var sr in new[] { upper, lower }) sr.Points.Sort((a, b) => a.X.CompareTo(b.X));
            XyPlot.Series.Add(upper);
            if (lower.Points.Count > 0) XyPlot.Series.Add(lower);
        }
        if (_p.PanelResult is { } pr && _wallQuantity <= 1 && _p.MeshKind != MeshKind.Channel)
        {
            var up = new PlotSeries { Name = "Панельный метод, верх", Color = PlotView.Palette[2] };
            var lo = new PlotSeries { Name = "Панельный метод, низ", Color = PlotView.Palette[3] };
            foreach (var sp in pr.Surface)
                (sp.Upper ? up : lo).Points.Add(new Point(sp.X, _wallQuantity == 0 ? sp.Cp : sp.Cf));
            foreach (var sr in new[] { up, lo }) sr.Points.Sort((a, b) => a.X.CompareTo(b.X));
            XyPlot.Series.Add(up); XyPlot.Series.Add(lo);
        }
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
    }

    // ======================================================================
    // Сетка
    // ======================================================================

    private async Task BuildMesh()
    {
        if (_busy) return;
        if (_p.Solver != null) Log("Перестроение сетки сбросит текущее решение.");
        SetBusy(true, "Построение сетки…");
        Log($"Построение сетки: {Aero2D.App.Services.Labels.Enum(_p.MeshKind)}…");
        var sw = Stopwatch.StartNew();
        try
        {
            var m = await Task.Run(() => _p.BuildMesh());
            _p.Mesh = m; _p.Solver = null;
            _quality = await Task.Run(() => MeshQuality.Analyze(m));
            _p.SyncBoundaries();
            if (_autoReference) _p.UpdateReference();
            ResetHistory();
            BuildOutline();
            UpdateMeshStatus();
            Graphics.SetMesh(null);
            ShowMesh();
            Log($"Сетка построена за {sw.Elapsed.TotalSeconds:F1} с: ячеек {m.CellCount} (треуг. {m.CountCells(3)}, четырёхуг. {m.CountCells(4)}, прочих {m.CellCount - m.CountCells(3) - m.CountCells(4)}), " +
                $"граней {m.FaceCount}, узлов {m.NodeCount}.");
            Log("Зоны: " + string.Join(", ", m.Zones.Select(z => $"{z.Name} ({z.FaceCount})")));
            Log(string.Create(Ci, $"Качество: мин. ортогональное {_quality.MinOrthogonalQuality:F3}, макс. скошенность {_quality.MaxSkewness:F3}, мин. площадь {_quality.MinArea:E3} м²"));
            if (_quality.MinArea <= 0) Log("ВНИМАНИЕ: есть ячейки с неположительной площадью!");
            SetStatus("Сетка построена");
            if (_currentPage is "mesh" or "mesh-quality" or "zones") ShowPage(_currentPage);
        }
        finally { SetBusy(false); }
    }

    private void MeshCheck()
    {
        if (_p.Mesh == null) { Log("Сетки нет."); return; }
        var m = _p.Mesh;
        var (mn, mx) = m.Bounds();
        Log("Проверка сетки:");
        Log("  область: " + Fmt((mn, mx)));
        Log(string.Create(Ci, $"  площадь области: {m.TotalArea:G6} м²"));
        int neg = m.CellArea.Count(a => a <= 0);
        Log($"  ячеек с неположительной площадью: {neg}");
        // замкнутость: сумма нормалей граней ячейки должна быть ≈ 0
        double worst = 0;
        for (int c = 0; c < m.CellCount; c++)
        {
            Vec2 sum = Vec2.Zero; double per = 0;
            foreach (int f in m.CellFaces[c]) { sum += m.Owner[f] == c ? m.FaceNormal[f] : -1 * m.FaceNormal[f]; per += m.FaceLength[f]; }
            worst = Math.Max(worst, sum.Length / Math.Max(per, 1e-300));
        }
        Log(string.Create(Ci, $"  макс. незамкнутость ячейки: {worst:E2}"));
        Log(neg == 0 && worst < 1e-10 ? "  Проверка пройдена." : "  ВНИМАНИЕ: сетка содержит ошибки.");
    }

    // ======================================================================
    // Решатель
    // ======================================================================

    private bool Initialize(bool potential = false)
    {
        if (_busy) return false;
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return false; }
        try
        {
            if (_autoReference) _p.UpdateReference();
            var sw = Stopwatch.StartNew();
            var s = new FvSolver(_p.Mesh, _p.Setup);
            s.Initialize();
            if (potential)
            {
                var ff = _p.Setup.Boundaries.FirstOrDefault(b => b.Type is BcType.PressureFarfield or BcType.VelocityInlet);
                if (ff == null) throw new InvalidOperationException("Нет зоны дальнего поля или входа.");
                var body = _p.Bodies[0].Build();
                var pm = new PanelMethod(body, Math.Min(240, Math.Max(80, body.Points.Count)));
                pm.Solve(new PanelSettings { AlphaDeg = ff.FlowAngleDeg, Reynolds = 0 });
                double U = _p.Setup.Reference.Velocity;
                s.InitializeVelocity(p => pm.Velocity(p) * U);
                Log("Начальное поле — потенциальное течение (панельный метод).");
            }
            _p.Solver = s;
            _setupChanged = false;
            ResetHistory();
            _eqNames = s.EquationNames;
            Log($"Решение инициализировано ({sw.Elapsed.TotalSeconds:F2} с): {s.NVar} уравнений, {_p.Mesh.CellCount} ячеек. " +
                $"Решатель: {Aero2D.App.Services.Labels.Enum(_p.Setup.Solver)}, {Aero2D.App.Services.Labels.Enum(_p.Setup.Viscous)}.");
            var rf = _p.Setup.Reference;
            Log(string.Create(Ci, $"Опорные: V = {rf.Velocity:G5} м/с, ρ = {rf.Density:G5} кг/м³, p = {rf.Pressure:G6} Па, L = {rf.Length:G4} м"));
            SetStatus("Инициализировано");
            if (_gfx is Gfx.Contours or Gfx.Vectors) ShowResults();
            return true;
        }
        catch (Exception ex) { Error(ex); return false; }
    }

    private async Task RunSolver(int? iterations = null)
    {
        if (_busy) return;
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return; }
        if (_p.Solver == null && !Initialize()) return;
        var s = _p.Solver!;
        if (_setupChanged)
        {
            // Пересоздать решатель с новыми параметрами, сохранив поле, если число переменных не изменилось
            if (_autoReference) _p.UpdateReference();
            var ns = new FvSolver(_p.Mesh, _p.Setup);
            ns.Initialize();
            if (ns.NVar == s.NVar) { ns.ImportState(s.ExportState()); Log("Параметры постановки изменены — расчёт продолжается с текущего поля."); _itOffset += s.Iteration; }
            else { Log("Изменён набор уравнений — решение инициализировано заново."); ResetHistory(); _eqNames = ns.EquationNames; }
            _p.Solver = s = ns;
            _setupChanged = false;
        }
        if (_gfx is Gfx.Geometry or Gfx.Mesh) { _gfx = Gfx.Contours; }
        int n = iterations ?? _p.IterationsToRun;
        _cts = new CancellationTokenSource();
        var ct = _cts.Token;
        SetBusy(true, "Расчёт…");
        ViewTabs.SelectedIndex = _gfx == Gfx.Contours && _liveUpdateEvery > 0 ? ViewTabs.SelectedIndex : 1;
        if (ViewTabs.SelectedIndex == 0 && _gfx != Gfx.Contours && _gfx != Gfx.Vectors) ViewTabs.SelectedIndex = 1;
        Log($"Расчёт: до {n} итераций, критерий сходимости {_p.Setup.ConvergenceCriterion.ToString("G3", Ci)}");
        Log(" итер  " + string.Join(" ", s.EquationNames.Select(e => e.PadLeft(10))) + "         Cl         Cd    CFL  лин.ит  с/итер");
        int offset = _itOffset;
        var sw = Stopwatch.StartNew();
        var lastUi = Stopwatch.StartNew();
        double lastT = 0;
        bool converged = false;
        int live = _liveUpdateEvery;
        var field = _field;
        var mesh = _p.Mesh;
        try
        {
            converged = await Task.Run(() => s.Run(n, (it, r) =>
            {
                var f = s.ForceHistory.Count > 0 ? s.ForceHistory[^1] : new ForceCoefficients(0, 0, 0, 0, 0, 0, 0);
                var copy = (double[])r.Clone();
                double t = sw.Elapsed.TotalSeconds;
                double per = t - lastT; lastT = t;
                int lin = s.LastLinearIterations;
                double cfl = s.Cfl;
                double[]? cv = null, nv = null;
                if (live > 0 && it % live == 0 && _gfx == Gfx.Contours && Fields.NeedsSolution(field))
                {
                    cv = Fields.CellValues(mesh, s, field);
                    nv = Fields.ToNodes(mesh, cv);
                }
                Dispatcher.UIThread.Post(() =>
                {
                    _res.Add((offset + it, copy));
                    _forces.Add((offset + it, f.Cl, f.Cd, f.Cm));
                    if (it <= 3 || it % 10 == 0)
                        Log(string.Create(Ci, $"{offset + it,5} ") + string.Join(" ", copy.Select(x => x.ToString("0.0000e+00", Ci).PadLeft(10))) +
                            string.Create(Ci, $" {f.Cl,10:F5} {f.Cd,10:F6} {cfl,6:F0} {lin,6} {per,7:F3}"));
                    if (lastUi.ElapsedMilliseconds > 250 || it <= 2)
                    {
                        lastUi.Restart();
                        RefreshResidualPlot(); RefreshForcePlot();
                        SetStatus($"Итерация {offset + it}, невязка {copy.Max().ToString("0.00e+00", Ci)}");
                    }
                    if (cv != null && nv != null && _gfx == Gfx.Contours && _field == field) ApplyField(cv, nv);
                });
                return true;
            }, ct), ct);
        }
        catch (OperationCanceledException) { }
        catch (Exception ex) { Error(ex); }
        finally
        {
            _cts.Dispose(); _cts = null;
            SetBusy(false);
        }
        // дождаться отрисовки последних сообщений
        await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Background);
        RefreshResidualPlot(); RefreshForcePlot();
        double total = sw.Elapsed.TotalSeconds;
        if (converged) Log($"Решение сошлось за {s.Iteration} итераций ({total:F1} с).");
        else if (ct.IsCancellationRequested) Log($"Расчёт остановлен пользователем на итерации {offset + s.Iteration}.");
        else Log($"Выполнено {s.Iteration} итераций ({total:F1} с), критерий сходимости не достигнут.");
        var fc = s.Forces();
        Log(string.Create(Ci, $"Cl = {fc.Cl:F5}  Cd = {fc.Cd:F6} (давл. {fc.CdPressure:F6}, трение {fc.CdViscous:F6})  Cm = {fc.Cm:F5}"));
        SetStatus(converged ? "Решение сошлось" : "Расчёт завершён");
        if (_gfx is Gfx.Contours or Gfx.Vectors) ShowResults();
        if (_currentPage is "run" or "forces") ShowPage(_currentPage);
    }

    private void Stop()
    {
        if (_cts != null) { _cts.Cancel(); SetStatus("Остановка…"); }
    }

    private string ForceReport()
    {
        var s = _p.Solver!;
        var f = s.Forces();
        var rf = _p.Setup.Reference;
        var sb = new StringBuilder();
        sb.AppendLine("Силы (на единицу размаха)");
        sb.AppendLine(string.Create(Ci, $"  Fx = {f.Fx,12:G6} Н/м"));
        sb.AppendLine(string.Create(Ci, $"  Fy = {f.Fy,12:G6} Н/м"));
        sb.AppendLine("Коэффициенты (в осях потока)");
        sb.AppendLine(string.Create(Ci, $"  Cl  = {f.Cl,10:F5}"));
        sb.AppendLine(string.Create(Ci, $"  Cd  = {f.Cd,10:F6}"));
        sb.AppendLine(string.Create(Ci, $"    давления = {f.CdPressure,10:F6}"));
        sb.AppendLine(string.Create(Ci, $"    трения   = {f.CdViscous,10:F6}"));
        sb.AppendLine(string.Create(Ci, $"  Cm  = {f.Cm,10:F5}  (отн. ({rf.MomentCenter.X:G4}; {rf.MomentCenter.Y:G4}))"));
        if (Math.Abs(f.Cd) > 1e-9) sb.AppendLine(string.Create(Ci, $"  K = Cl/Cd = {f.Cl / f.Cd:F2}"));
        sb.AppendLine(string.Create(Ci, $"Опорные: q∞ = {rf.DynamicPressure:G6} Па, S = {rf.Area:G4} м², L = {rf.Length:G4} м"));
        sb.AppendLine($"Итераций: {_itOffset + s.Iteration}");
        return sb.ToString();
    }

    // ======================================================================
    // Панельный метод
    // ======================================================================

    private void RunPanel()
    {
        if (_p.Bodies.Count == 0) return;
        var b0 = _p.Bodies[0];
        var spec = new BodySpec { Source = b0.Source, NacaCode = b0.NacaCode, Points = b0.Points, PointsPerSide = Math.Max(b0.PointsPerSide, 100), AspectRatio = b0.AspectRatio, Name = b0.Name };
        try
        {
            var sw = Stopwatch.StartNew();
            var body = spec.Build();
            var res = new PanelMethod(body, _p.Panel.Panels).Solve(_p.Panel);
            _p.PanelResult = res;
            Log($"Панельный метод ({sw.Elapsed.TotalMilliseconds:F0} мс):");
            Log(PanelReport(res));
            _wallQuantity = 0;
            if (_p.Solver == null) PlotPanelOnly(res);
            else PlotWall();
            if (_currentPage == "panel") ShowPage("panel");
        }
        catch (Exception ex) { Error(ex); }
    }

    /// <summary>Угол атаки (с учётом угла установки тела), M∞ и Re по хорде — из постановки МКО.</summary>
    private void PanelFromSetup()
    {
        var ff = _p.Setup.Boundaries.FirstOrDefault(b => b.Type == BcType.PressureFarfield)
              ?? _p.Setup.Boundaries.FirstOrDefault(b => b.Type == BcType.VelocityInlet);
        if (ff == null || _p.Bodies.Count == 0) return;
        if (_autoReference) _p.UpdateReference();
        var rf = _p.Setup.Reference; var mat = _p.Setup.Material;
        _p.Panel.AlphaDeg = ff.FlowAngleDeg + _p.Bodies[0].AngleDeg;
        bool comp = _p.Setup.Solver == SolverKind.DensityBased;
        _p.Panel.Mach = comp ? ff.Mach : 0;
        double mu = comp ? mat.Mu(ff.Temperature) : mat.Viscosity;
        _p.Panel.Reynolds = _p.Setup.Viscous == ViscousModel.Inviscid ? _p.Panel.Reynolds : rf.Density * rf.Velocity * _p.Bodies[0].Chord / mu;
        Log(string.Create(Ci, $"Панельный метод: α = {_p.Panel.AlphaDeg:G4}°, M = {_p.Panel.Mach:G3}, Re = {_p.Panel.Reynolds:E3}"));
    }

    private void PlotPanelOnly(PanelResult res)
    {
        XyPlot.Series.Clear();
        XyPlot.Title = string.Create(Ci, $"Панельный метод: Cp, α = {_p.Panel.AlphaDeg:G4}°");
        XyPlot.XLabel = "x/c"; XyPlot.YLabel = "Cp"; XyPlot.InvertY = true; XyPlot.LogY = false;
        var up = new PlotSeries { Name = "Верх", Color = PlotView.Palette[0] };
        var lo = new PlotSeries { Name = "Низ", Color = PlotView.Palette[1] };
        foreach (var sp in res.Surface) (sp.Upper ? up : lo).Points.Add(new Point(sp.X, sp.Cp));
        foreach (var sr in new[] { up, lo }) sr.Points.Sort((a, b) => a.X.CompareTo(b.X));
        XyPlot.Series.Add(up); XyPlot.Series.Add(lo);
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
    }

    private string PanelReport(PanelResult r)
    {
        var sb = new StringBuilder();
        sb.AppendLine(string.Create(Ci, $"α = {_p.Panel.AlphaDeg:G4}°, Re = {_p.Panel.Reynolds:E3}, M = {_p.Panel.Mach:G3}"));
        sb.AppendLine(string.Create(Ci, $"  Cl = {r.Cl,9:F4}"));
        sb.AppendLine(string.Create(Ci, $"  Cm = {r.Cm,9:F4}  (отн. 1/4 хорды)"));
        if (_p.Panel.Reynolds > 0)
        {
            sb.AppendLine(string.Create(Ci, $"  Cd = {r.Cd,9:F5}  (трение {r.CdFriction:F5}, давление {r.CdPressure:F5})"));
            if (r.Cd > 0) sb.AppendLine(string.Create(Ci, $"  K  = {r.Cl / r.Cd,9:F1}"));
            static string X(double v) => double.IsNaN(v) ? "нет" : v.ToString("F3", Ci);
            sb.AppendLine($"  переход: верх x/c = {X(r.XTransitionUpper)}, низ x/c = {X(r.XTransitionLower)}");
            if (!double.IsNaN(r.XSeparationUpper) || !double.IsNaN(r.XSeparationLower))
                sb.AppendLine($"  отрыв: верх x/c = {X(r.XSeparationUpper)}, низ x/c = {X(r.XSeparationLower)}");
        }
        if (!string.IsNullOrEmpty(r.Notes)) sb.AppendLine("  " + r.Notes);
        return sb.ToString().TrimEnd();
    }

    // ======================================================================
    // Консольные команды
    // ======================================================================

    private async Task RunCommand(string line)
    {
        line = line.Trim();
        if (line.Length == 0) return;
        Log("> " + line);
        var a = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
        string cmd = a[0].ToLowerInvariant();
        try
        {
            switch (cmd)
            {
                case "help":
                case "?":
                    Log("Команды:\n" +
                        "  mesh                 — построить сетку\n" +
                        "  check                — проверка сетки\n" +
                        "  init [potential]     — инициализация (potential — поле панельного метода)\n" +
                        "  it N | iterate N     — выполнить N итераций\n" +
                        "  stop                 — остановить расчёт\n" +
                        "  forces               — отчёт по силам\n" +
                        "  panel [alpha]        — панельный метод\n" +
                        "  contour <поле>       — контуры: p, cp, p0, v, u, vy, mach, rho, t, vort, mut, wall, oq, skew, ar, area\n" +
                        "  vectors              — векторы скорости\n" +
                        "  cp [zone]            — распределение Cp по стенке\n" +
                        "  aoa <град>           — угол потока во всех зонах дальнего поля/входа\n" +
                        "  mach <M>             — число Маха в зонах дальнего поля\n" +
                        "  cfl <start> [max]    — числа Куранта\n" +
                        "  open <файл> | save [файл] | vtk <файл>\n" +
                        "  fit | clear");
                    break;
                case "mesh": await BuildMesh(); break;
                case "check": MeshCheck(); break;
                case "init": Initialize(a.Length > 1 && a[1].StartsWith("pot")); break;
                case "it":
                case "iterate":
                    await RunSolver(a.Length > 1 ? int.Parse(a[1], Ci) : _p.IterationsToRun); break;
                case "stop": Stop(); break;
                case "forces": if (_p.Solver != null) Log(ForceReport()); else Log("Нет решения."); break;
                case "panel":
                    if (a.Length > 1) _p.Panel.AlphaDeg = double.Parse(a[1], Ci);
                    RunPanel(); break;
                case "contour":
                {
                    var map = new Dictionary<string, FieldKind>
                    {
                        ["p"] = FieldKind.StaticPressure, ["cp"] = FieldKind.PressureCoefficient, ["p0"] = FieldKind.TotalPressure,
                        ["v"] = FieldKind.VelocityMagnitude, ["u"] = FieldKind.VelocityX, ["vy"] = FieldKind.VelocityY, ["mach"] = FieldKind.Mach,
                        ["rho"] = FieldKind.Density, ["t"] = FieldKind.Temperature, ["vort"] = FieldKind.Vorticity,
                        ["mut"] = FieldKind.TurbulentViscosityRatio, ["wall"] = FieldKind.WallDistance, ["oq"] = FieldKind.CellOrthogonalQuality,
                        ["skew"] = FieldKind.CellSkewness, ["ar"] = FieldKind.CellAspectRatio, ["area"] = FieldKind.CellArea,
                    };
                    if (a.Length < 2 || !map.TryGetValue(a[1].ToLowerInvariant(), out var k)) { Log("Укажите поле: " + string.Join(", ", map.Keys)); break; }
                    _field = k; _gfx = Fields.NeedsSolution(k) ? Gfx.Contours : Gfx.Quality;
                    if (_gfx == Gfx.Contours && _p.Solver == null) { Log("Нет решения."); break; }
                    ShowResults(); break;
                }
                case "vectors": _gfx = Gfx.Vectors; ShowResults(); break;
                case "cp":
                    if (a.Length > 1) _wallZone = a[1];
                    _wallQuantity = 0; PlotWall(); break;
                case "aoa":
                {
                    double v = double.Parse(a[1], Ci);
                    foreach (var b in _p.Setup.Boundaries.Where(b => b.Type is BcType.PressureFarfield or BcType.VelocityInlet)) b.FlowAngleDeg = v;
                    _p.Panel.AlphaDeg = v - (_p.Bodies.Count > 0 ? -_p.Bodies[0].AngleDeg : 0);
                    SetupChanged(); Log(string.Create(Ci, $"Угол потока = {v}°")); break;
                }
                case "mach":
                {
                    double v = double.Parse(a[1], Ci);
                    foreach (var b in _p.Setup.Boundaries.Where(b => b.Type == BcType.PressureFarfield)) b.Mach = v;
                    SetupChanged(); Log(string.Create(Ci, $"M∞ = {v}")); break;
                }
                case "cfl":
                    _p.Setup.Controls.Cfl = double.Parse(a[1], Ci);
                    if (a.Length > 2) _p.Setup.Controls.CflMax = double.Parse(a[2], Ci);
                    SetupChanged(); Log("CFL изменено."); break;
                case "open": await OpenFile(string.Join(' ', a.Skip(1))); break;
                case "save":
                    if (a.Length > 1) await SaveTo(string.Join(' ', a.Skip(1))); else await Save();
                    break;
                case "vtk":
                    if (_p.Mesh == null) { Log("Нет сетки."); break; }
                    Fields.ExportVtk(string.Join(' ', a.Skip(1)), _p.Mesh, _p.Solver); Log("Записан VTK."); break;
                case "fit": Graphics.Fit(); break;
                case "clear": _log.Clear(); ConsoleText.Text = ""; break;
                default: Log("Неизвестная команда. help — список команд."); break;
            }
        }
        catch (Exception ex) { Error(ex); }
        if (_currentPage.Length > 0 && !_busy && cmd is "aoa" or "mach" or "cfl") ShowPage(_currentPage);
    }

    /// <summary>Снимки экранов основных видов (для документации и проверки): --demo naca0012 --shots &lt;папка&gt;.</summary>
    private async Task Screenshots(string dir)
    {
        Directory.CreateDirectory(dir);
        async Task Shot(string name)
        {
            await Task.Delay(400);
            await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Background);
            var size = new PixelSize((int)Bounds.Width, (int)Bounds.Height);
            using var bmp = new Avalonia.Media.Imaging.RenderTargetBitmap(size);
            bmp.Render(this);
            bmp.Save(Path.Combine(dir, name + ".png"));
        }
        await Shot("1-forces");
        ViewTabs.SelectedIndex = 1; SelectPage("controls"); await Shot("2-residuals");
        ViewTabs.SelectedIndex = 2; SelectPage("xy"); await Shot("3-cp");
        SelectPage("mesh"); ShowMesh(); Graphics.FitBodies(); await Shot("4-mesh");
        Graphics.Fit(); await Shot("5-mesh-full");
        _field = FieldKind.PressureCoefficient; _gfx = Gfx.Contours; _banded = true; SelectPage("contours"); ShowResults(); Graphics.FitBodies(); await Shot("6-cp-contours");
        SelectPage("vectors"); _gfx = Gfx.Vectors; ShowResults(); await Shot("7-vectors");
        SelectPage("bc:farfield"); await Shot("8-bc");
        PanelFromSetup(); RunPanel(); SelectPage("panel"); await Shot("9-panel");
        SelectPage("mesh-quality"); await Shot("10-quality");
        Close();
    }

    // ======================================================================
    // Демо-задача
    // ======================================================================

    private async Task Demo(string name)
    {
        switch (name.ToLowerInvariant())
        {
            case "naca0012":
            default:
                _p = new Project { Name = "NACA 0012, M = 0.5, α = 2°", MeshKind = MeshKind.CGrid };
                _p.Structured.SurfacePoints = 160; _p.Structured.NormalLayers = 48; _p.Structured.FirstCellHeight = 2e-3;
                _p.Setup.Methods.Order = SpatialOrder.Second;
                _p.IterationsToRun = 300;
                break;
        }
        _path = null;
        BuildOutline();
        Log("Демо-задача: " + _p.Name);
        await BuildMesh();
        if (_p.Mesh == null) return;
        _field = FieldKind.Mach;
        if (!Initialize()) return;
        _gfx = Gfx.Contours;
        await RunSolver();
        PlotWall();
        ViewTabs.SelectedIndex = 0;
        Graphics.FitBodies();
        SelectPage("forces");
    }
}
