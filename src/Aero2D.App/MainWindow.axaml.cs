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

    // --- отмена и несохранённые изменения ---
    private readonly ProjectHistory _history = new();
    private Mesh2D? _savedMesh;
    private FvSolver? _savedSolver;
    private int _savedIteration;
    private bool _forceClose;
    private bool _outlineReady;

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
    /// <summary>График сил по углу качания (петля гистерезиса) вместо графика по времени.</summary>
    private bool _forceVsAngle;
    private string[] _eqNames = Array.Empty<string>();
    private int _itOffset;

    // --- XY-график ---
    private string _wallZone = "wall";
    private int _wallQuantity; // 0 Cp, 1 Cf, 2 y+, 3 p

    public MainWindow()
    {
        InitializeComponent();
        BuildRibbon();
        Graphics.Probe += OnProbe;
        Graphics.Clicked += OnGraphicsClick;
        ConsoleInput.KeyDown += (_, e) =>
        {
            if (e.Key == Key.Enter) { var cmd = ConsoleInput.Text ?? ""; ConsoleInput.Text = ""; _ = RunCommand(cmd); e.Handled = true; }
        };
        Outline.SelectionChanged += (_, _) =>
        {
            if (!_rebuildingOutline && Outline.SelectedItem is TreeViewItem { Tag: string tag }) ShowPage(tag);
        };
        KeyDown += OnKey;
        Closing += async (_, e) =>
        {
            if (_forceClose || Program.Args.Contains("--shots") || !IsDirty()) { _cts?.Cancel(); return; }
            e.Cancel = true;
            if (await ConfirmDiscard()) { _forceClose = true; _cts?.Cancel(); Close(); }
        };
        Log("Aero2D " + AppVersion + " — двумерная аэродинамика: панельный метод, Эйлер, Навье–Стокс, RANS (SA).");
        Log("Порядок работы: Геометрия → Сетка → Постановка → Решение → Результаты. Команда help — список команд консоли.");
        RegisterPages();
        _outlineReady = true;
        RegisterCommands();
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

    private async void OnKey(object? sender, KeyEventArgs e)
    {
        bool ctrl = e.KeyModifiers.HasFlag(KeyModifiers.Control) || e.KeyModifiers.HasFlag(KeyModifiers.Meta);
        if (e.Key == Key.Escape && _pickStep != 0) { _pickStep = 0; SetStatus("Выбор отрезка отменён"); e.Handled = true; return; }
        if (e.Key == Key.F5) { e.Handled = true; await Safe(BuildMesh); }
        else if (e.Key == Key.F6) { e.Handled = true; await Safe(() => RunSolver()); }
        else if (e.Key == Key.F1) { e.Handled = true; await Safe(ShowManual); }
        else if (ctrl && e.Key == Key.S) { e.Handled = true; await Safe(Save); }
        else if (ctrl && e.Key == Key.O) { e.Handled = true; await Safe(OpenDialog); }
        else if (ctrl && e.Key == Key.N) { e.Handled = true; if (!_busy && await ConfirmDiscard()) NewProject(); }
        else if (ctrl && e.Key == Key.Z && !e.KeyModifiers.HasFlag(KeyModifiers.Shift)) { e.Handled = true; UndoRedo(false); }
        else if (ctrl && (e.Key == Key.Y || e.Key == Key.Z)) { e.Handled = true; UndoRedo(true); }
        else if (ctrl && e.Key == Key.P) { e.Handled = true; await Safe(SaveImage); }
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
        foreach (var c in _busyDisabled) c.IsEnabled = !busy;
        foreach (var c in _stopControls) c.IsEnabled = busy && _cts != null;
        if (status != null) SetStatus(status);
        if (!busy) { UpdateTitle(); if (_outlineReady) BuildOutline(); }
    }

    private void UpdateMeshStatus()
    {
        var m = _p.Mesh;
        StatusMesh.Text = m == null ? "Сетки нет"
            : $"Ячеек: {m.CellCount}  Граней: {m.FaceCount}  Узлов: {m.NodeCount}";
        UpdateTitle();
        SyncRibbon();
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

    private void NewFromTemplate(CaseTemplate t)
    {
        _p = t.Create();
        _path = null;
        ResetHistory();
        _quality = null;
        BuildOutline();
        ShowGeometry();
        UpdateMeshStatus();
        MarkClean(reset: true);
        SelectPage("geometry");
        Log($"Проект из шаблона «{t.Title}»: {t.Description}");
        Log("Дальше: Сетка → Инициализация → Расчёт (или команды mesh, init, it).");
    }

    private void NewProject()
    {
        _p = new Project();
        _path = null;
        MarkClean(reset: true);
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
        EndAnimation(); lock (_recorder) _recorder.Clear(); _animRange = null;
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
            MarkClean(reset: true);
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
            MarkClean(reset: false);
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
        if (what == "polar")
        {
            if (_p.Polar.Count == 0) { Log("Поляра ещё не рассчитана."); return; }
            if (await AskSavePath("Экспорт поляры", _p.Name + "_polar", "csv") is { } pp)
            {
                await File.WriteAllTextAsync(pp, PolarSweep.ToCsv(_p.Polar), new UTF8Encoding(true));
                Log("Записан " + pp);
            }
            return;
        }
        if (_p.Mesh == null) { Log("Нет сетки."); return; }
        if (what == "msh")
        {
            if (await AskSavePath("Экспорт сетки Gmsh", _p.Name, "msh") is { } pm) { MeshImport.WriteGmsh(pm, _p.Mesh); Log("Записан " + pm); }
            return;
        }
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

    /// <summary>Сохранить текущий вид (графика или график на активной вкладке) в PNG с удвоенным разрешением.</summary>
    private async Task SaveImage()
    {
        Control view = ViewTabs.SelectedIndex switch { 1 => ResidualPlot, 2 => XyPlot, 3 => ForcePlot, _ => Graphics };
        string[] names = { "graphics", "residuals", "xy", "forces" };
        if (await AskSavePath("Сохранить изображение", _p.Name + "_" + names[Math.Clamp(ViewTabs.SelectedIndex, 0, 3)], "png") is not { } path) return;
        SaveControlPng(view, path);
        Log("Записан " + path);
    }

    private static void SaveControlPng(Control view, string path, double scale = 2)
    {
        var size = new PixelSize(Math.Max(1, (int)(view.Bounds.Width * scale)), Math.Max(1, (int)(view.Bounds.Height * scale)));
        using var bmp = new Avalonia.Media.Imaging.RenderTargetBitmap(size, new Vector(96 * scale, 96 * scale));
        bmp.Render(view);
        bmp.Save(path);
    }

    /// <summary>Руководство пользователя: docs/manual.md переводится в HTML и открывается в браузере.</summary>
    private Task ShowManual()
    {
        string? md = null;
        for (var d = new DirectoryInfo(AppContext.BaseDirectory); d != null && md == null; d = d.Parent)
        {
            var f = Path.Combine(d.FullName, "docs", "manual.md");
            if (File.Exists(f)) md = f;
        }
        if (md == null)
        {
            Log("Руководство не найдено рядом с программой; онлайн-версия: " + ManualUrl);
            OpenExternal(ManualUrl);
            return Task.CompletedTask;
        }
        var dir = Path.GetDirectoryName(md)!;
        var html = MarkdownHtml.Convert(File.ReadAllText(md), "Aero2D — руководство пользователя", new Uri(dir + Path.DirectorySeparatorChar).AbsoluteUri);
        var outPath = Path.Combine(Path.GetTempPath(), "aero2d-manual.html");
        File.WriteAllText(outPath, html);
        OpenExternal(outPath);
        Log("Руководство: " + md);
        return Task.CompletedTask;
    }

    private const string ManualUrl = "https://github.com/iposmygaev-pixel/aero2d/blob/main/docs/manual.md";

    private void OpenExternal(string target)
    {
        try { Process.Start(new ProcessStartInfo(target) { UseShellExecute = true }); }
        catch (Exception ex) { Log("Не удалось открыть " + target + ": " + ex.Message); }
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
                    new TextBlock { Text = "Версия " + AppVersion },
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


    private static string Fmt((Vec2 Min, Vec2 Max) b) =>
        string.Create(Ci, $"[{b.Min.X:G4}; {b.Max.X:G4}] × [{b.Min.Y:G4}; {b.Max.Y:G4}] м");

    // ======================================================================
    // Изменения
    // ======================================================================

    // ======================================================================
    // Отмена и несохранённые изменения
    // ======================================================================

    /// <summary>Версия программы (из Directory.Build.props), например «0.6.0».</summary>
    internal static readonly string AppVersion = typeof(Project).Assembly.GetName().Version?.ToString(3) ?? "?";

    private void UpdateTitle() =>
        Title = (IsDirty() ? "* " : "") + $"Aero2D {AppVersion} — {_p.Name}" + (_path != null ? $" [{Path.GetFileName(_path)}]" : "");

    /// <summary>Состояние считается сохранённым (reset — новый/открытый проект: история отмены очищается).</summary>
    private void MarkClean(bool reset)
    {
        if (reset) _history.Reset(_p); else _history.MarkSaved(_p);
        _savedMesh = _p.Mesh; _savedSolver = _p.Solver; _savedIteration = _p.Solver?.Iteration ?? 0;
    }

    private bool IsDirty() =>
        _history.IsDirty(_p) || _p.Mesh != _savedMesh || _p.Solver != _savedSolver || (_p.Solver?.Iteration ?? 0) != _savedIteration;

    /// <summary>Зафиксировать изменение параметров как шаг отмены.</summary>
    private void CommitHistory()
    {
        if (_busy) return;
        if (_history.Commit(_p)) BuildOutline(); // краткие состояния в дереве (модель, тип ГУ)
        UpdateTitle();
        SyncRibbon();
    }

    private void UndoRedo(bool redo)
    {
        if (_busy) return;
        var r = redo ? _history.Redo(_p) : _history.Undo(_p);
        if (r == null) { SetStatus(redo ? "Нечего повторять" : "Нечего отменять"); return; }
        _p = r;
        _setupChanged = true;
        string page = _currentPage;
        BuildOutline();
        if (_p.Mesh == null) ShowGeometry(); else GeometryChanged();
        UpdateMeshStatus();
        if (page.Length > 0) ShowPage(page);
        SetStatus(redo ? "Повторено" : "Отменено");
        Log(redo ? "Повтор изменения параметров." : "Отмена изменения параметров. Сетка и решение не изменяются: после отмены правок геометрии перестройте сетку.");
    }

    /// <summary>Спросить о несохранённых изменениях. true — можно продолжать (сохранено или отказались сохранять).</summary>
    private async Task<bool> ConfirmDiscard()
    {
        if (!IsDirty()) return true;
        int a = await Ask("Несохранённые изменения", $"Проект «{_p.Name}» изменён. Сохранить изменения?", "Сохранить", "Не сохранять", "Отмена");
        if (a == 0) { await Save(); return !IsDirty(); }
        return a == 1;
    }

    /// <summary>Модальный вопрос с кнопками; возвращает индекс нажатой кнопки (-1 — окно закрыто).</summary>
    private async Task<int> Ask(string title, string text, params string[] buttons)
    {
        int result = -1;
        var w = new Window
        {
            Title = title, SizeToContent = SizeToContent.WidthAndHeight, CanResize = false,
            WindowStartupLocation = WindowStartupLocation.CenterOwner, ShowInTaskbar = false,
        };
        var row = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, HorizontalAlignment = HorizontalAlignment.Right };
        for (int i = 0; i < buttons.Length; i++)
        {
            int k = i;
            var b = new Button { Content = buttons[i], MinWidth = 90, HorizontalContentAlignment = HorizontalAlignment.Center, IsDefault = i == 0, IsCancel = i == buttons.Length - 1 };
            b.Click += (_, _) => { result = k; w.Close(); };
            row.Children.Add(b);
        }
        w.Content = new StackPanel
        {
            Margin = new Thickness(16), Spacing = 14, MaxWidth = 460,
            Children = { new TextBlock { Text = text, TextWrapping = TextWrapping.Wrap }, row },
        };
        await w.ShowDialog(this);
        return result;
    }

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
        if (_p.MeshKind == MeshKind.Imported) return list; // геометрия задана сеткой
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
        Graphics.Streamlines = null; Graphics.ProbeLine = null;
        if (_p.MeshKind == MeshKind.Imported && _p.Mesh != null) { ShowMesh(); return; }
        Graphics.Bodies = _p.MeshKind is MeshKind.Channel or MeshKind.Imported && _p.Mesh == null ? Array.Empty<Polyline>() : SafeBodies();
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
        Graphics.Streamlines = null; Graphics.ProbeLine = null;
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
        if (_forceVsAngle && _p.Setup.Motion.Enabled && _p.Solver is { MotionHistory.Count: > 1 } ms)
        {
            ForcePlot.Series.Clear();
            ForcePlot.Title = "Петля гистерезиса";
            ForcePlot.XLabel = "Добавка к углу атаки Δα, °"; ForcePlot.YLabel = "Коэффициент";
            var hl = new PlotSeries { Name = "Cl", Color = PlotView.Palette[0] };
            var hm = new PlotSeries { Name = "Cm", Color = PlotView.Palette[2] };
            int n = Math.Min(ms.MotionHistory.Count, ms.TimeHistory.Count);
            for (int i = 0; i < n; i++)
            {
                var f = ms.TimeHistory[ms.TimeHistory.Count - n + i].Forces;
                double a = ms.MotionHistory[ms.MotionHistory.Count - n + i].AlphaDeg;
                hl.Points.Add(new Point(a, f.Cl)); hm.Points.Add(new Point(a, f.Cm));
            }
            ForcePlot.Series.AddRange(new[] { hl, hm });
            ForcePlot.Refresh();
            return;
        }
        if (_p.Setup.Unsteady.Enabled && _p.Solver is { TimeHistory.Count: > 0 } us)
        {
            ForcePlot.Series.Clear();
            ForcePlot.Title = "Силы по времени";
            ForcePlot.XLabel = "Время, с"; ForcePlot.YLabel = "Коэффициент";
            var tl = new PlotSeries { Name = "Cl", Color = PlotView.Palette[0] };
            var td = new PlotSeries { Name = "Cd", Color = PlotView.Palette[1] };
            var tm = new PlotSeries { Name = "Cm", Color = PlotView.Palette[2] };
            foreach (var (t, f, _) in us.TimeHistory) { tl.Points.Add(new Point(t, f.Cl)); td.Points.Add(new Point(t, f.Cd)); tm.Points.Add(new Point(t, f.Cm)); }
            ForcePlot.Series.AddRange(new[] { tl, td, tm });
            ForcePlot.Refresh();
            return;
        }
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
        EndAnimation();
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
        Graphics.Streamlines = null; // линии тока относятся к прежнему полю
        if (_p.Setup.Unsteady.Enabled) { await RunUnsteady(s); return; }
        int n = iterations ?? _p.IterationsToRun;
        _cts = new CancellationTokenSource();
        var ct = _cts.Token;
        SetBusy(true, "Расчёт…");
        ViewTabs.SelectedIndex = _gfx == Gfx.Contours && _liveUpdateEvery > 0 ? ViewTabs.SelectedIndex : 1;
        if (ViewTabs.SelectedIndex == 0 && _gfx != Gfx.Contours && _gfx != Gfx.Vectors) ViewTabs.SelectedIndex = 1;
        Log($"Расчёт: до {n} итераций, критерий сходимости {_p.Setup.ConvergenceCriterion.ToString("G3", Ci)}, потоков {Par.Resolve(_p.Setup.Controls.Threads)}");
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
                    if (cv != null && nv != null && _gfx == Gfx.Contours && _field == field && _p.Mesh == mesh) ApplyField(cv, nv);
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

    /// <summary>Нестационарный расчёт: шаги по физическому времени с внутренними итерациями.</summary>
    private async Task RunUnsteady(FvSolver s)
    {
        var u = _p.Setup.Unsteady;
        _cts = new CancellationTokenSource();
        var ct = _cts.Token;
        SetBusy(true, "Нестационарный расчёт…");
        ViewTabs.SelectedIndex = 1;
        Log(string.Create(Ci, $"Нестационарный расчёт: {u.Steps} шагов по {u.TimeStep:G4} с, до {u.InnerIterations} внутренних итераций (снижение невязки в {1 / u.InnerTolerance:G3} раз), {(u.Order == TimeOrder.SecondOrder ? "BDF2" : "BDF1")}"));
        var mo = _p.Setup.Motion;
        if (mo.Enabled)
            Log(string.Create(Ci, $"Движение тела: качание θ₀ = {mo.PitchAmplitudeDeg}° вокруг ({mo.Pivot.X:G4}; {mo.Pivot.Y:G4}), h₀ = {mo.PlungeAmplitude:G4} м, " +
                $"f = {mo.Frequency:G4} Гц, k = {mo.ReducedFrequency(_p.Setup.Reference.Length, _p.Setup.Reference.Velocity):G3}, {1 / (mo.Frequency * u.TimeStep):F1} шагов на период"));
        Log("  шаг    время, с  внутр.         Cl         Cd");
        int offset = _itOffset;
        var sw = Stopwatch.StartNew();
        var lastUi = Stopwatch.StartNew();
        try
        {
            await Task.Run(() => s.RunUnsteady(u.Steps, (step, time) =>
            {
                RecordFrame(s);
                var (t, f, inner) = s.TimeHistory[^1];
                int it = s.Iteration;
                var r = s.ResidualHistory.Count > 0 ? (double[])s.ResidualHistory[^1].Clone() : Array.Empty<double>();
                Dispatcher.UIThread.Post(() =>
                {
                    if (r.Length > 0) _res.Add((offset + it, r));
                    _forces.Add((offset + it, f.Cl, f.Cd, f.Cm));
                    if (step <= 3 || step % 10 == 0)
                        Log(string.Create(Ci, $"{step,6} {time,11:G6} {inner,7} {f.Cl,10:F5} {f.Cd,10:F6}"));
                    if (lastUi.ElapsedMilliseconds > 250)
                    {
                        lastUi.Restart();
                        RefreshResidualPlot(); RefreshForcePlot();
                        SetStatus(string.Create(Ci, $"Шаг {step}, t = {time:G5} с"));
                    }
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
        await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Background);
        RefreshResidualPlot(); RefreshForcePlot();
        Log(string.Create(Ci, $"Выполнено шагов: {s.TimeStepIndex}, t = {s.PhysicalTime:G6} с ({sw.Elapsed.TotalSeconds:F1} с)."));
        ReportUnsteady(s);
        _animRange = null;
        SetStatus("Нестационарный расчёт завершён");
        if (_gfx is Gfx.Contours or Gfx.Vectors) ShowResults();
        if (_currentPage is "run" or "forces") ShowPage(_currentPage);
    }

    /// <summary>Частота колебаний подъёмной силы, число Струхаля, средние и амплитуды коэффициентов.</summary>
    private void ReportUnsteady(FvSolver s)
    {
        if (s.TimeHistory.Count < 10) return;
        var t = s.TimeHistory.Select(h => h.Time).ToList();
        var cl = s.TimeHistory.Select(h => h.Forces.Cl).ToList();
        var cd = s.TimeHistory.Select(h => h.Forces.Cd).ToList();
        double fr = TimeSeries.Frequency(t, cl);
        var (clm, cla) = TimeSeries.MeanAmplitude(cl);
        var (cdm, cda) = TimeSeries.MeanAmplitude(cd);
        var rf = _p.Setup.Reference;
        string st = double.IsNaN(fr) ? "частота не определена (менее трёх периодов)" : string.Create(Ci, $"f = {fr:G4} Гц, St = f·L/U = {fr * rf.Length / rf.Velocity:F4}");
        var mo = _p.Setup.Motion;
        if (s.FrameActive && mo.Enabled && s.MotionHistory.Count == s.TimeHistory.Count)
        {
            // гармоники по последним целым периодам (не более двух)
            var a = s.MotionHistory.Select(h => h.AlphaDeg).ToList();
            var cm = s.TimeHistory.Select(h => h.Forces.Cm).ToList();
            var ha = TimeSeries.Harmonic(t, a, mo.Omega, 2);
            var hl = TimeSeries.Harmonic(t, cl, mo.Omega, 2);
            var hm = TimeSeries.Harmonic(t, cm, mo.Omega, 2);
            if (double.IsNaN(ha.Amplitude)) { Log("Движение тела: записано меньше одного периода, гармоники не определены."); return; }
            double lag(double ph) => Math.IEEERemainder(ha.Phase - ph, 2 * Math.PI) * 180 / Math.PI;
            Log(string.Create(Ci, $"Движение тела, k = {mo.ReducedFrequency(rf.Length, rf.Velocity):G3}: Cl = {hl.Mean:F4} + {hl.Amplitude:F4}·sin(ωt − {lag(hl.Phase):F1}°), " +
                $"Cm = {hm.Mean:F4} + {hm.Amplitude:F4}·sin(ωt − {lag(hm.Phase):F1}°) при Δα = {ha.Mean:F2} + {ha.Amplitude:F2}·sin ωt°; " +
                $"|dCl/dα| = {hl.Amplitude / (ha.Amplitude * Math.PI / 180):F3} 1/рад"));
            return;
        }
        Log(string.Create(Ci, $"Вторая половина записи: Cl = {clm:F4} ± {cla:F4}, Cd = {cdm:F4} ± {cda:F4}; {st}"));
    }

    private async Task RunPolar()
    {
        if (_busy) return;
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return; }
        if (_autoReference) _p.UpdateReference();
        var ps = _p.PolarSettings;
        var angles = ps.Angles();
        _cts = new CancellationTokenSource();
        var ct = _cts.Token;
        SetBusy(true, "Поляра…");
        Log(string.Create(Ci, $"Поляра: {angles.Count} точек, α от {ps.AlphaStart} до {ps.AlphaEnd}° с шагом {ps.AlphaStep}°, до {ps.IterationsPerPoint} итераций на точку."));
        var sw = Stopwatch.StartNew();
        var lastUi = Stopwatch.StartNew();
        _p.Polar = new();
        var live = new List<PolarPoint>();
        try
        {
            await Task.Run(() => PolarSweep.Run(_p, ps,
                (alpha, it, r) =>
                {
                    if (lastUi.ElapsedMilliseconds < 500) return;
                    lastUi.Restart();
                    var copy = r.Max();
                    Dispatcher.UIThread.Post(() => SetStatus(string.Create(Ci, $"Поляра: α = {alpha}°, итерация {it}, невязка {copy:0.00e+00}")));
                },
                (pt, solver) => Dispatcher.UIThread.Post(() =>
                {
                    Log(string.Create(Ci, $"  α = {pt.Alpha,6:F2}°  Cl = {pt.Cl,9:F5}  Cd = {pt.Cd,9:F6}  Cm = {pt.Cm,9:F5}  итераций {pt.Iterations}") +
                        (pt.Converged ? $" (сходимость: {pt.StopReason})" : " — не сошлась"));
                    live.Add(pt);
                    PlotPolar(live);
                }), ct), ct);
        }
        catch (OperationCanceledException) { Log("Поляра остановлена пользователем."); }
        catch (Exception ex) { Error(ex); }
        finally
        {
            _cts?.Dispose(); _cts = null;
            SetBusy(false);
        }
        await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Background);
        _setupChanged = false;
        if (_p.Solver != null) { _eqNames = _p.Solver.EquationNames; }
        Log($"Поляра: рассчитано {_p.Polar.Count} точек за {sw.Elapsed.TotalSeconds:F0} с. Поле решения — для последней точки.");
        SetStatus("Поляра рассчитана");
        PlotPolar();
        if (_currentPage == "polar") ShowPage("polar");
    }

    private void PlotPolar() => PlotPolar(_p.Polar);

    private void PlotPolar(IReadOnlyList<PolarPoint> points)
    {
        if (points.Count == 0) return;
        XyPlot.Series.Clear();
        XyPlot.InvertY = false; XyPlot.LogY = false;
        XyPlot.Title = "Поляра: " + PolarPlotNames[_polarPlot];
        var sr = new PlotSeries { Name = _p.Name, Color = PlotView.Palette[0], Markers = true };
        foreach (var pt in points)
        {
            double k = Math.Abs(pt.Cd) > 1e-12 ? pt.Cl / pt.Cd : 0;
            sr.Points.Add(_polarPlot switch
            {
                0 => new Point(pt.Alpha, pt.Cl),
                1 => new Point(pt.Alpha, pt.Cd),
                2 => new Point(pt.Alpha, pt.Cm),
                3 => new Point(pt.Cd, pt.Cl),
                _ => new Point(pt.Alpha, k),
            });
        }
        (XyPlot.XLabel, XyPlot.YLabel) = _polarPlot switch
        {
            0 => ("α, °", "Cl"), 1 => ("α, °", "Cd"), 2 => ("α, °", "Cm"), 3 => ("Cd", "Cl"), _ => ("α, °", "Cl/Cd"),
        };
        XyPlot.Series.Add(sr);
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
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
        if (Environment.GetEnvironmentVariable("A2D_SHOT_POLAR") == "1")
        {
            _p.PolarSettings.AlphaStart = -2; _p.PolarSettings.AlphaEnd = 6; _p.PolarSettings.AlphaStep = 2;
            SelectPage("polar"); await RunPolar(); SelectPage("polar"); await Shot("11-polar");
            SaveControlPng(XyPlot, Path.Combine(dir, "12-polar-plot.png"));
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_RIBBON") == "1")
        {
            int k = 0;
            foreach (var title in RibbonBar.Titles.ToList())
            {
                RibbonBar.Select(title);
                await Task.Delay(200);
                await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Background);
                SaveControlPng(RibbonBar, Path.Combine(dir, $"r{k++}-ribbon.png"), 1.5);
            }
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_LINES") == "1")
        {
            SelectPage("streamlines"); await BuildStreamlines(); Graphics.FitBodies(); await Shot("16-streamlines");
            SelectPage("line-plot"); PlotLine(); await Shot("17-line-plot");
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_STAGE3") == "1")
        {
            // каверна с подвижной крышкой: модуль скорости и линии тока
            NewFromTemplate(CaseTemplates.Find("cavity")!);
            await BuildMesh(); Initialize(); await RunSolver();
            _field = FieldKind.VelocityMagnitude; _gfx = Gfx.Contours; _banded = false; ShowResults();
            _stream.X1 = _stream.X2 = 0.5; _stream.Y1 = 0.05; _stream.Y2 = 0.95; _stream.Count = 16;
            SelectPage("streamlines"); await BuildStreamlines(); Graphics.Fit(); await Shot("18-cavity");
            // вихревая дорожка за цилиндром (укороченный расчёт)
            NewFromTemplate(CaseTemplates.Find("cylinder-re100")!);
            var u = _p.Setup.Unsteady; u.Steps = int.TryParse(Environment.GetEnvironmentVariable("A2D_SHOT_STEPS"), out var ns) ? ns : 300;
            await BuildMesh(); Initialize();
            _p.Solver!.InitializeVelocity(x => new Vec2(1, 0.3 * Math.Exp(-((x.X - 1.5) * (x.X - 1.5) + x.Y * x.Y))));
            await RunSolver();
            _field = FieldKind.Vorticity; _gfx = Gfx.Contours; ShowResults();
            ViewTabs.SelectedIndex = 0; SelectPage("unsteady");
            Graphics.FitBox(new Vec2(-1.5, -3), new Vec2(14, 3)); await Shot("19-karman");
            ViewTabs.SelectedIndex = 1; SelectPage("run"); await Shot("20-unsteady");
            SaveControlPng(ForcePlot, Path.Combine(dir, "21-unsteady-forces.png"));
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_STAGE4") == "1")
        {
            // адаптация по скачкам: трансзвуковой профиль на треугольной сетке
            NewFromTemplate(CaseTemplates.Find("transonic")!);
            _p.MeshKind = MeshKind.Triangular; _p.Unstructured.SurfacePoints = 140; _p.Unstructured.MaxCellSize = 3; _p.Setup.Methods.VenkatK = 5;
            await BuildMesh(); Initialize(); await RunSolver(400);
            _p.Adaptation.Criterion = AdaptCriterion.Shock; _p.Adaptation.RefineFraction = 0.03;
            for (int k = 0; k < 2; k++) { await AdaptMesh(); await RunSolver(300); }
            SelectPage("adapt"); ShowMesh(); Graphics.FitBox(new Vec2(-0.1, -0.35), new Vec2(1.2, 0.55)); await Shot("22-adapt-mesh");
            _field = FieldKind.Mach; _gfx = Gfx.Contours; ShowResults(); Graphics.FitBox(new Vec2(-0.1, -0.35), new Vec2(1.2, 0.55)); await Shot("23-adapt-mach");
            // импорт Plot3D: O-сетка вокруг круга
            var path = Path.Combine(dir, "ogrid.x");
            var sb = new StringBuilder(); int ni = 97, nj = 41; sb.Append(ni).Append(' ').Append(nj).Append('\n');
            var xs = new List<double>(); var ys = new List<double>();
            for (int j = 0; j < nj; j++) for (int i = 0; i < ni; i++)
            { double rr = 0.5 * Math.Pow(30, (double)j / (nj - 1)), t = 2 * Math.PI * i / (ni - 1); xs.Add(0.5 + rr * Math.Cos(t)); ys.Add(rr * Math.Sin(t)); }
            foreach (var v in xs.Concat(ys)) sb.Append(v.ToString("R", Ci)).Append('\n');
            await File.WriteAllTextAsync(path, sb.ToString());
            NewProject(); await ImportMesh(path); File.Delete(path);
            Graphics.FitBox(new Vec2(-1.5, -1.2), new Vec2(2.5, 1.2)); await Shot("24-import");
            // гибридная сетка: профиль с закрылком, слои в зазоре ограничены
            NewFromTemplate(CaseTemplates.Find("multi")!);
            _p.MeshKind = MeshKind.Hybrid; _p.Unstructured.AutoLayerCount = true; _p.Unstructured.FirstLayerHeight = 5e-4;
            SyncRibbon(); await BuildMesh(); SelectPage("mesh"); ShowMesh();
            Graphics.FitBox(new Vec2(0.85, -0.17), new Vec2(1.15, 0.05)); await Shot("25-hybrid-gap");
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_STAGE5") == "1")
        {
            // параллельный счёт: поле «Потоков» и время по этапам
            NewFromTemplate(CaseTemplates.Find("subsonic")!);
            await BuildMesh(); Initialize(); await RunSolver(60);
            ViewTabs.SelectedIndex = 1; SelectPage("controls"); await Shot("26-controls");
            SelectPage("run"); await Shot("27-run");
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_STAGE6") == "1")
        {
            // качающийся профиль: страница движения, петля гистерезиса, анимация; вход по расходу
            NewFromTemplate(CaseTemplates.Find("pitching")!);
            await BuildMesh();
            if (int.TryParse(Environment.GetEnvironmentVariable("A2D_SHOT_STEPS"), out var st6)) _p.Setup.Unsteady.Steps = st6;
            SelectPage("motion"); await Shot("28-motion");
            Initialize(); await RunSolver();
            _forceVsAngle = true; RefreshForcePlot(); ViewTabs.SelectedIndex = 3; SelectPage("motion"); await Shot("29-hysteresis");
            _field = FieldKind.StaticPressure; _gfx = Gfx.Contours;
            SelectPage("animation"); Graphics.FitBox(new Vec2(-0.6, -0.6), new Vec2(1.6, 0.6));
            if (_recorder.Count > 0) ShowFrame(_recorder.Count / 2);
            await Shot("30-animation");
            var gifDir = Path.Combine(dir, "anim");
            Directory.CreateDirectory(gifDir);
            int nf = _recorder.Count, keepF = _animFrame;
            var frames = new List<byte[]>(); int gw = 0, gh = 0;
            for (int i = 0; i < nf; i += Math.Max(1, nf / 24))
            {
                ShowFrame(i);
                await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Render);
                var (px, pw, ph) = CapturePixels(Graphics);
                if (frames.Count == 0) { gw = pw; gh = ph; }
                if (pw == gw && ph == gh) frames.Add(px);
            }
            await using (var fs = File.Create(Path.Combine(gifDir, "pitching.gif"))) GifWriter.Write(fs, frames, gw, gh, 80);
            ShowFrame(keepF);
            // канал с входом по расходу
            NewFromTemplate(CaseTemplates.Find("subsonic")!);
            _p.MeshKind = MeshKind.Channel; _p.Channel.BumpHeight = 0.05;
            await BuildMesh();
            var inl = _p.Setup.Bc("inlet");
            if (inl != null) { inl.Type = BcType.MassFlowInlet; inl.MassFlux = 150; inl.TotalTemperature = 300; SetupChanged(); }
            Initialize(); await RunSolver(150);
            SelectPage("bc:inlet"); await Shot("31-massflow");
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_UNDO") == "1")
        {
            NewFromTemplate(CaseTemplates.Find("multi")!);
            SelectPage("geometry"); Graphics.FitBodies(); await Shot("13-template");
            _p.Bodies[0].NacaCode = "0006"; GeometryChanged(); CommitHistory(); SelectPage("geometry"); await Shot("14-edited");
            UndoRedo(false); Graphics.FitBodies(); await Shot("15-undo");
        }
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
                _p = CaseTemplates.Find("subsonic")!.Create();
                _p.Name = "NACA 0012, M = 0.5, α = 2°";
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
