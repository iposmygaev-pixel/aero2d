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
using Avalonia.LogicalTree;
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
        if (Loc.English) TranslateStatic();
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
        OutlineSplitter.DragCompleted += (_, _) => _outlineWidthByUser = true;
        OutlineSplitter.DoubleTapped += (_, e) => { FitOutlineWidth(force: true); e.Handled = true; };
        KeyDown += OnKey;
        Closing += async (_, e) =>
        {
            if (_forceClose || Program.Args.Contains("--shots") || !IsDirty()) { ShutDown(); return; }
            e.Cancel = true;
            if (await ConfirmDiscard()) { _forceClose = true; ShutDown(); Close(); }
        };
        Log("Aero2D " + AppVersion + " — двумерная аэродинамика: панельный метод, Эйлер, Навье–Стокс, RANS (SA).");
        Log("Порядок работы: Геометрия → Сетка → Постановка → Решение → Результаты. Команда help — список команд консоли.");
        RegisterPages();
        _outlineReady = true;
        RegisterCommands();
        InitQueue();
        NewProject();
        if (Program.PersistSettings) StartAutosaveTimer();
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
                else if (Program.OpenStartupExample && await OfferRecovery()) { }
                else if (Program.OpenStartupExample && Examples.Find(Examples.StartupId) is { } ex) await Safe(() => OpenExample(ex));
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

    /// <summary>Перевести подписи, заданные в разметке окна (MainWindow.axaml).</summary>
    private void TranslateStatic()
    {
        TranslateTree(this);
        if (ToolTip.GetTip(OutlineSplitter) is string tip) ToolTip.SetTip(OutlineSplitter, Loc.T(tip));
    }

    /// <summary>Перевести подписи элементов (текст, кнопки, флажки, вкладки) — для английского интерфейса.</summary>
    private static void TranslateTree(Control root)
    {
        foreach (var c in root.GetLogicalDescendants())
            switch (c)
            {
                case TextBlock tb when tb.Text != null: tb.Text = Loc.T(tb.Text); break;
                case ContentControl { Content: string str } cc: cc.Content = Loc.T(str); break;
                case Avalonia.Controls.Primitives.HeaderedContentControl { Header: string h } hc: hc.Header = Loc.T(h); break;
                case TextBox box when box.Watermark != null: box.Watermark = Loc.T(box.Watermark); break;
            }
    }

    /// <summary>Штатное закрытие: остановить расчёт и очередь, удалить автокопию.</summary>
    private void ShutDown()
    {
        _cts?.Cancel();
        _queue.CancelAll();
        _autosaveTimer?.Stop();
        TryClearAutosave();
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
        _log.AppendLine(Loc.Lines(s));
        if (_log.Length > 400_000) _log.Remove(0, _log.Length - 300_000);
        ConsoleText.Text = _log.ToString();
        ConsoleText.CaretIndex = ConsoleText.Text.Length;
    }

    private void SetStatus(string s) => StatusText.Text = Loc.T(s);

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
        StatusMesh.Text = m == null ? Loc.T("Сетки нет")
            : Loc.T($"Ячеек: {m.CellCount}  Граней: {m.FaceCount}  Узлов: {m.NodeCount}");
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
}
