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
using Avalonia.Threading;

namespace Aero2D.App;

// Проект: создание, открытие, сохранение, экспорт, отмена изменений.
public partial class MainWindow
{
    // ======================================================================
    // Проект
    // ======================================================================

    /// <summary>
    /// Заменить проект в окне (шаблон, мастер, новый): сбросить историю отмены и графики, перестроить дерево,
    /// показать геометрию. Открытие файла идёт своим путём — там показываются сетка и решение.
    /// </summary>
    private void ReplaceProject(Project p, string? path, string page = "geometry")
    {
        _p = p;
        _path = path;
        MarkClean(reset: true);
        ResetHistory();
        _quality = null;
        BuildOutline();
        ShowGeometry();
        UpdateMeshStatus();
        SelectPage(page);
    }

    private void NewFromTemplate(CaseTemplate t)
    {
        ReplaceProject(t.Create(), null);
        Log($"Проект из шаблона «{t.Title}»: {t.Description}");
        Log("Дальше: Сетка → Инициализация → Расчёт (или команды mesh, init, it).");
    }

    private void NewProject()
    {
        ReplaceProject(new Project(), null);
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
        if (await Dialogs.OpenAsync("Открыть проект", "Проект Aero2D", "*.a2d") is { } path) await OpenFile(path);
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
            RememberRecent(path);
            Log($"Открыт проект {path}" + (_p.Mesh != null ? $": сетка {_p.Mesh.CellCount} ячеек" : "") + (_p.Solver != null ? ", есть данные решения" : ""));
            SetStatus("Проект открыт");
        }
        finally { SetBusy(false); }
    }

    /// <summary>
    /// Открыть готовый пример. Путь не запоминается, чтобы «Сохранить» не перезаписал файл
    /// из папки программы, а спросил новое имя.
    /// </summary>
    private async Task OpenExample(string file)
    {
        await OpenFile(file);
        if (_path != file) return;
        _path = null;
        MarkClean(reset: true);
        Graphics.FitBodies();
        Log($"Пример «{Examples.Title(file)}». Сохранить свою копию — «Сохранить как…».");
    }

    private async Task Save()
    {
        if (_path == null) { await SaveAs(); return; }
        await SaveTo(_path);
    }

    private async Task SaveAs()
    {
        if (await Dialogs.SaveAsync("Сохранить проект", _p.Name, "a2d", "Проект Aero2D") is { } path) await SaveTo(path);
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
            TryClearAutosave();
            RememberRecent(path);
            Log("Проект сохранён: " + path + (_p.Solver != null ? " (с данными решения)" : ""));
            SetStatus("Сохранено");
        }
        finally { SetBusy(false); }
    }

    private async Task ImportDat(int bodyIndex)
    {
        if (await Dialogs.OpenAsync("Импорт координат профиля (Selig/Lednicer)", "Координаты", "*.dat", "*.txt", "*.csv") is { } path)
            await ImportDatFile(path, bodyIndex);
    }

    /// <summary>Контур тела из файла координат (Selig/Lednicer); bodyIndex = число тел — добавить новое тело.</summary>
    private async Task ImportDatFile(string path, int bodyIndex)
    {
        var pl = Polyline.ParseXY(await File.ReadAllTextAsync(path), Path.GetFileNameWithoutExtension(path));
        if (bodyIndex >= _p.Bodies.Count) _p.Bodies.Add(new BodySpec { Name = "body" + (bodyIndex + 1), Zone = "wall" + (bodyIndex + 1) });
        var b = _p.Bodies[bodyIndex];
        b.Source = BodySource.Points; b.Points = pl.Points.ToList(); b.Name = pl.Name;
        Log($"Импортирован контур «{pl.Name}»: {pl.Points.Count} точек.");
        GeometryChanged();
        BuildOutline();
        SelectPage("body:" + bodyIndex);
    }

    private Task<string?> AskSavePath(string title, string name, string ext) => Dialogs.SaveAsync(title, name, ext);

    /// <summary>Виды экспорта: имя в консоли → (заголовок диалога, суффикс имени файла, расширение).</summary>
    private static readonly Dictionary<string, (string Title, string Suffix, string Ext)> ExportKinds = new()
    {
        ["vtk"] = ("Экспорт VTK", "", "vtk"),
        ["csv"] = ("Экспорт CSV (ячейки)", "_cells", "csv"),
        ["hist"] = ("Экспорт истории", "_history", "csv"),
        ["probes"] = ("Экспорт истории зондов", "_probes", "csv"),
        ["wall"] = ("Распределение по стенке", "_wall", "csv"),
        ["polar"] = ("Экспорт поляры", "_polar", "csv"),
        ["series"] = ("Экспорт серии расчётов", "_series", "csv"),
        ["sensitivity"] = ("Экспорт чувствительности", "_sensitivity", "csv"),
        ["optimization"] = ("Экспорт истории оптимизации", "_optimization", "csv"),
        ["msh"] = ("Экспорт сетки Gmsh", "", "msh"),
        ["su2"] = ("Экспорт сетки SU2", "", "su2"),
        ["cgns"] = ("Экспорт CGNS (сетка и поля)", "", "cgns"),
        ["flapopt"] = ("Экспорт оптимизации механизации", "_flapopt", "csv"),
        ["solid"] = ("Экспорт температуры твёрдых тел", "_solid", "csv"),
    };

    /// <summary>Экспорт с выбором файла в диалоге.</summary>
    private async Task Export(string what)
    {
        if (ExportProblem(what) is { } problem) { Log(problem); return; }
        var k = ExportKinds[what];
        string suffix = what == "wall" ? "_" + _wallZone : k.Suffix;
        if (await AskSavePath(k.Title, _p.Name + suffix, k.Ext) is { } path) await ExportTo(what, path);
    }

    /// <summary>Почему экспорт сейчас невозможен (null — возможен).</summary>
    private string? ExportProblem(string what)
    {
        if (!ExportKinds.ContainsKey(what)) return "Неизвестный вид экспорта: " + what + " (" + string.Join(", ", ExportKinds.Keys) + ").";
        if (what == "polar") return _p.Polar.Count == 0 ? "Поляра ещё не рассчитана." : null;
        if (what == "series") return _p.SeriesResult.Count == 0 ? "Серия ещё не рассчитана." : null;
        if (what == "sensitivity") return _p.Sensitivity == null ? "Чувствительность ещё не рассчитана." : null;
        if (what == "optimization") return _p.Optimization == null ? "Оптимизация ещё не выполнялась." : null;
        if (what == "flapopt") return _p.HighLiftOptimization == null ? "Оптимизация механизации ещё не выполнялась." : null;
        if (what == "probes" && _p.Setup.Probes.Count == 0) return "Зондов нет: добавьте их на странице «Зонды».";
        if (_p.Mesh == null) return "Нет сетки.";
        if (what is "msh" or "su2" or "vtk" or "cgns") return null;
        if (_p.Solver == null) return "Нет решения.";
        if (what == "solid" && _p.Solver.Conjugate == null) return "Нет расчёта с твёрдым телом.";
        return _busy ? "Дождитесь окончания расчёта." : null;
    }

    /// <summary>Записать данные выбранного вида в файл.</summary>
    private async Task ExportTo(string what, string path)
    {
        if (ExportProblem(what) is { } problem) { Log(problem); return; }
        var utf8 = new UTF8Encoding(true);
        switch (what)
        {
            case "polar": await File.WriteAllTextAsync(path, PolarSweep.ToCsv(_p.Polar), utf8); break;
            case "series": await File.WriteAllTextAsync(path, ParameterSeries.ToCsv(_p.SeriesResultParameter, _p.SeriesResult), utf8); break;
            case "sensitivity": await File.WriteAllTextAsync(path, _p.Sensitivity!.ToCsv(), utf8); break;
            case "optimization": await File.WriteAllTextAsync(path, _p.Optimization!.ToCsv(), utf8); break;
            case "flapopt": await File.WriteAllTextAsync(path, _p.HighLiftOptimization!.ToCsv(), utf8); break;
            case "solid": await File.WriteAllTextAsync(path, ConjugateReports.ToCsv(_p.Solver!), utf8); break;
            case "msh": MeshImport.WriteGmsh(path, _p.Mesh!); break;
            case "su2": MeshImport.WriteSu2(path, _p.Mesh!); break;
            case "vtk": Fields.ExportVtk(path, _p.Mesh!, _p.Solver); break;
            case "cgns": Fields.ExportCgns(path, _p.Mesh!, _p.Solver, _p.Setup); break;
            case "csv": Fields.ExportCellCsv(path, _p.Mesh!, _p.Solver!); break;
            case "hist": Fields.ExportHistoryCsv(path, _p.Solver!); break;
            case "probes": await File.WriteAllTextAsync(path, _p.Solver!.Probes.ToCsv(), utf8); break;
            case "wall": await File.WriteAllTextAsync(path, PlotData.WallCsv(_p.Solver!, _wallZone), utf8); break;
        }
        Log("Записан " + path);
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
        // снимки — в светлой палитре и в тёмной теме (для отчётов и статей)
        ViewPalette.ForceLight = true;
        try { bmp.Render(view); }
        finally { ViewPalette.ForceLight = false; if (view is GraphicsView gv) gv.Refresh(); else view.InvalidateVisual(); }
        bmp.Save(path);
    }

    /// <summary>Руководство пользователя: docs/manual.md переводится в HTML и открывается в браузере.</summary>
    private Task ShowManual(string? section = null)
    {
        LastHelpSection = section;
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
        if (section != null)
        {
            // контекстная справка: страница открывается на разделе (якорь в адресе файла браузеры при запуске отбрасывают)
            var anchor = ManualAnchor(section);
            html = html.Replace("</body>", "<script>location.hash = '" + anchor + "';</script>\n</body>", StringComparison.Ordinal);
        }
        var outPath = Path.Combine(Path.GetTempPath(), "aero2d-manual.html");
        File.WriteAllText(outPath, html);
        OpenExternal(outPath);
        Log(section == null ? "Руководство: " + md : "Справка: раздел «" + section + "» — " + md);
        return Task.CompletedTask;
    }

    private const string ManualUrl = "https://github.com/iposmygaev-pixel/aero2d/blob/main/docs/manual.md";

    private IFileDialogs? _dialogs;
    /// <summary>Диалоги выбора файлов (по умолчанию — системные); в тестах подменяются.</summary>
    internal IFileDialogs Dialogs { get => _dialogs ??= new SystemFileDialogs(this); set => _dialogs = value; }

    /// <summary>Открытие файла или ссылки внешней программой (браузер); в тестах подменяется.</summary>
    internal Action<string> ExternalOpener { get; set; } = target => Process.Start(new ProcessStartInfo(target) { UseShellExecute = true });

    private void OpenExternal(string target)
    {
        try { ExternalOpener(target); }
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
                        "панельный метод с пограничным слоем, метод конечных объёмов (Эйлер, Навье–Стокс, RANS Спаларта–Аллмараса и k-ω SST, " +
                        "несжимаемый вариант), постобработка и экспорт в VTK/CSV." },
                    new TextBlock { Text = ".NET " + Environment.Version + ", " + System.Runtime.InteropServices.RuntimeInformation.OSDescription }.Res(TextBlock.ForegroundProperty, "A2DDimText"),
                },
            },
        };
        await w.ShowDialog(this);
    }


    private static string Fmt((Vec2 Min, Vec2 Max) b) =>
        string.Create(Ci, $"[{b.Min.X:G4}; {b.Max.X:G4}] × [{b.Min.Y:G4}; {b.Max.Y:G4}] м");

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
        _forceDirty = false;
        _savedMesh = _p.Mesh; _savedSolver = _p.Solver; _savedIteration = _p.Solver?.Iteration ?? 0;
    }

    /// <summary>Проект восстановлен из автокопии: считается несохранённым до первого сохранения.</summary>
    private bool _forceDirty;

    private bool IsDirty() =>
        _forceDirty || _history.IsDirty(_p) || _p.Mesh != _savedMesh || _p.Solver != _savedSolver || (_p.Solver?.Iteration ?? 0) != _savedIteration;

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
            Title = Loc.T(title), SizeToContent = SizeToContent.WidthAndHeight, CanResize = false,
            WindowStartupLocation = WindowStartupLocation.CenterOwner, ShowInTaskbar = false,
        };
        var row = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, HorizontalAlignment = HorizontalAlignment.Right };
        for (int i = 0; i < buttons.Length; i++)
        {
            int k = i;
            var b = new Button { Content = Loc.T(buttons[i]), MinWidth = 90, HorizontalContentAlignment = HorizontalAlignment.Center, IsDefault = i == 0, IsCancel = i == buttons.Length - 1 };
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
}
