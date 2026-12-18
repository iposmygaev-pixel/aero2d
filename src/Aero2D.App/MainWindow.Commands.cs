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

// Реестр команд консоли.
public partial class MainWindow
{
    // ======================================================================
    // Консольные команды
    // ======================================================================
    //
    // Новая команда: строка RegisterCommand(…) в RegisterCommands(). Справка (help) строится из реестра.

    private sealed record ConsoleCommand(string[] Names, string Usage, string Help, Func<string[], Task> Run, bool RefreshPage);

    private readonly List<ConsoleCommand> _commands = new();
    private readonly Dictionary<string, ConsoleCommand> _commandIndex = new(StringComparer.OrdinalIgnoreCase);

    /// <summary>Зарегистрировать команду консоли. args[0] — имя команды, далее аргументы.</summary>
    private void RegisterCommand(string names, string usage, string help, Func<string[], Task> run, bool refreshPage = false)
    {
        var c = new ConsoleCommand(names.Split('|'), usage, help, run, refreshPage);
        _commands.Add(c);
        foreach (var n in c.Names) _commandIndex[n] = c;
    }

    private void RegisterCommand(string names, string usage, string help, Action<string[]> run, bool refreshPage = false) =>
        RegisterCommand(names, usage, help, a => { run(a); return Task.CompletedTask; }, refreshPage);

    private static readonly Dictionary<string, FieldKind> ContourFields = new()
    {
        ["p"] = FieldKind.StaticPressure, ["cp"] = FieldKind.PressureCoefficient, ["p0"] = FieldKind.TotalPressure,
        ["v"] = FieldKind.VelocityMagnitude, ["u"] = FieldKind.VelocityX, ["vy"] = FieldKind.VelocityY, ["mach"] = FieldKind.Mach,
        ["rho"] = FieldKind.Density, ["t"] = FieldKind.Temperature, ["vort"] = FieldKind.Vorticity,
        ["mut"] = FieldKind.TurbulentViscosityRatio, ["k"] = FieldKind.TurbulentKineticEnergy, ["omega"] = FieldKind.SpecificDissipationRate, ["epsilon"] = FieldKind.TurbulentDissipation, ["gamma"] = FieldKind.Intermittency, ["retheta"] = FieldKind.TransitionReynolds, ["wall"] = FieldKind.WallDistance, ["oq"] = FieldKind.CellOrthogonalQuality,
        ["skew"] = FieldKind.CellSkewness, ["ar"] = FieldKind.CellAspectRatio, ["area"] = FieldKind.CellArea,
    };

    private static string Rest(string[] a) => string.Join(' ', a.Skip(1));

    /// <summary>Сообщение в консоль как результат команды.</summary>
    private Task Say(string message) { Log(message); return Task.CompletedTask; }

    private void RegisterCommands()
    {
        RegisterCommand("help|?", "help", "список команд", _ =>
            Log(Loc.T("Команды:") + "\n" + string.Join("\n", _commands.Select(c => "  " + Loc.Usage(c.Usage).PadRight(22) + " — " + Loc.T(c.Help)))));
        RegisterCommand("hotkey", "hotkey [ДЕЙСТВИЕ КЛАВИША|reset]", "сочетания клавиш: список, изменить (пусто — без клавиши, default — по умолчанию)", HotkeyCommand);
        RegisterCommand("theme", "theme light|dark|system", "тема оформления: светлая, тёмная или как в системе", a =>
        {
            if (a.Length < 2 || Array.IndexOf(ThemeIds, a[1].ToLowerInvariant()) < 0) return Say("Тема: light, dark или system. Сейчас: " + AppSettings.Current.Theme);
            SetTheme(a[1].ToLowerInvariant());
            return Task.CompletedTask;
        });
        RegisterCommand("manual", "manual [РАЗДЕЛ]", "руководство: целиком или раздел по заголовку; без раздела на странице — справка по ней", a =>
            a.Length > 1 ? ShowManual(Rest(a)) : ShowManual(ContextHelp.Section(_currentPage)));
        RegisterCommand("mesh", "mesh", "построить сетку", _ => BuildMesh());
        RegisterCommand("check", "check", "проверка сетки", _ => MeshCheck());
        RegisterCommand("import-mesh", "import-mesh ФАЙЛ", "импорт сетки Gmsh (.msh), SU2 (.su2), CGNS (.cgns) или Plot3D", a =>
        {
            if (a.Length < 2) { Log("Укажите путь к файлу сетки."); return Task.CompletedTask; }
            return ImportMesh(Rest(a));
        });
        RegisterCommand("import-dat", "import-dat ФАЙЛ", "контур первого тела из файла координат (Selig/Lednicer)", a =>
            a.Length < 2 ? Say("Укажите путь к файлу координат.") : ImportDatFile(Rest(a), 0));
        RegisterCommand("cst-fit", "cst-fit [СТЕПЕНЬ] [ТЕЛО]", "заменить контур тела (по умолчанию первого) профилем CST", a =>
        {
            int order = 8, body = 0;
            if (a.Length > 1 && !int.TryParse(a[1], NumberStyles.Integer, Ci, out order)) return Say("Степень CST — целое число от 1 до 15.");
            if (a.Length > 2 && (!int.TryParse(a[2], NumberStyles.Integer, Ci, out body) || --body < 0 || body >= _p.Bodies.Count))
                return Say($"Номер тела — от 1 до {_p.Bodies.Count}.");
            if (_p.Bodies.Count == 0) return Say("В проекте нет тел.");
            FitCst(body, order);
            return Task.CompletedTask;
        });
        RegisterCommand("edit-contour", "edit-contour [ТЕЛО|off]", "правка контура тела мышью: опорные точки в окне геометрии (off — закончить)", a =>
        {
            if (a.Length > 1 && a[1].Equals("off", StringComparison.OrdinalIgnoreCase)) { StopContourEdit(); return Say("Правка контура закончена."); }
            int body = 0;
            if (a.Length > 1 && (!int.TryParse(a[1], NumberStyles.Integer, Ci, out body) || --body < 0 || body >= _p.Bodies.Count))
                return Say($"Номер тела — от 1 до {_p.Bodies.Count}.");
            if (_p.Bodies.Count == 0) return Say("В проекте нет тел.");
            StartContourEdit(body);
            ShowPage("body:" + body);
            return Task.CompletedTask;
        });
        RegisterCommand("drag-point", "drag-point N DX DY", "сдвинуть опорную точку N правки контура на (DX, DY), м — то же, что перетаскивание мышью", a =>
        {
            if (_contourEdit == null) return Say("Сначала включите правку контура: edit-contour.");
            if (a.Length < 4 || !int.TryParse(a[1], NumberStyles.Integer, Ci, out int h)
                || !double.TryParse(a[2], NumberStyles.Float, Ci, out double dx) || !double.TryParse(a[3], NumberStyles.Float, Ci, out double dy))
                return Say("Формат: drag-point N DX DY (номер опорной точки с 1, сдвиг в метрах).");
            if (--h < 0 || h >= _contourEdit.Handles.Length) return Say($"Номер опорной точки — от 1 до {_contourEdit.Handles.Length}.");
            ContourHandleDropped(h, _contourEdit.World[_contourEdit.Handles[h]] + new Vec2(dx, dy));
            return Task.CompletedTask;
        });
        RegisterCommand("slat", "slat on|off", "предкрылок перед основным профилем (раздел «Механизация»)", a =>
        {
            if (a.Length < 2 || a[1].ToLowerInvariant() is not ("on" or "off")) return Say("Укажите on или off.");
            _p.HighLift.Slat = a[1].Equals("on", StringComparison.OrdinalIgnoreCase);
            if (_p.HighLift.Enabled && _p.MeshKind is MeshKind.OGrid or MeshKind.CGrid) _p.MeshKind = MeshKind.Triangular;
            ApplyHighLift(null);
            return Task.CompletedTask;
        }, refreshPage: true);
        RegisterCommand("export", "export vtk|csv|hist|probes|wall|polar|series|sensitivity|optimization|solid|msh|su2 ФАЙЛ", "экспорт полей, истории, зондов, распределения по стенке, поляры, серии, чувствительности, оптимизации, температуры твёрдых тел или сетки", a =>
            a.Length < 3 ? Say("Укажите вид экспорта и файл: export vtk|csv|hist|probes|wall|polar|series|sensitivity|optimization|solid|msh|su2 ФАЙЛ") : ExportTo(a[1].ToLowerInvariant(), string.Join(' ', a.Skip(2))));
        RegisterCommand("export-mesh", "export-mesh ФАЙЛ.msh|ФАЙЛ.su2|ФАЙЛ.cgns", "записать сетку в формате Gmsh 2.2, SU2 или CGNS (по расширению; в CGNS — и поля решения)", a =>
            a.Length < 2 ? Say("Укажите путь к файлу.") : ExportTo(Path.GetExtension(Rest(a)).ToLowerInvariant() switch { ".su2" => "su2", ".cgns" => "cgns", _ => "msh" }, Rest(a)));
        RegisterCommand("threads", "threads [N]", "число потоков решателя (0 — все ядра)", a =>
        {
            if (a.Length >= 2 && int.TryParse(a[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out int t) && t >= 0)
                _p.Setup.Controls.Threads = t;
            Log($"Потоков решателя: {Par.Resolve(_p.Setup.Controls.Threads)} (задано {_p.Setup.Controls.Threads}; логических ядер {Environment.ProcessorCount})");
        }, refreshPage: true);
        RegisterCommand("adapt", "adapt [grad ПОЛЕ|shock|wall ЗОНА|region x0 y0 x1 y1] [доля] [aniso|iso] [coarsen|nocoarsen] | adapt reset",
            "адаптация сетки (по умолчанию — текущие параметры; aniso — четырёхугольники пополам поперёк перепада; coarsen — " +
            "огрублять, где течение гладкое; reset — вернуть исходную сетку)", a =>
        {
            var ad = _p.Adaptation;
            if (a.Length > 1 && a[1].Equals("reset", StringComparison.OrdinalIgnoreCase)) return UnrefineMesh();
            if (a.Contains("aniso")) ad.Anisotropic = true;
            if (a.Contains("iso")) ad.Anisotropic = false;
            if (a.Contains("coarsen")) ad.Coarsen = true;
            if (a.Contains("nocoarsen")) ad.Coarsen = false;
            a = a.Where(x => x is not ("aniso" or "iso" or "coarsen" or "nocoarsen")).ToArray();
            int k = 1;
            if (a.Length > 1)
            {
                switch (a[1].ToLowerInvariant())
                {
                    case "grad" or "gradient":
                        ad.Criterion = AdaptCriterion.Gradient;
                        if (a.Length > 2 && ContourFields.TryGetValue(a[2].ToLowerInvariant(), out var fk)) { ad.Field = fk; k = 3; } else k = 2;
                        break;
                    case "shock": ad.Criterion = AdaptCriterion.Shock; k = 2; break;
                    case "wall" or "boundary":
                        ad.Criterion = AdaptCriterion.Boundary; k = 2;
                        if (a.Length > 2 && !double.TryParse(a[2], NumberStyles.Float, Ci, out _)) { ad.Zone = a[2]; k = 3; }
                        break;
                    case "region" when a.Length >= 6:
                        ad.Criterion = AdaptCriterion.Region;
                        ad.RegionMin = new Vec2(double.Parse(a[2], Ci), double.Parse(a[3], Ci));
                        ad.RegionMax = new Vec2(double.Parse(a[4], Ci), double.Parse(a[5], Ci));
                        k = 6;
                        break;
                }
                if (a.Length > k && double.TryParse(a[k], NumberStyles.Float, Ci, out var fr)) ad.RefineFraction = fr;
            }
            return AdaptMesh();
        }, refreshPage: true);
        RegisterCommand("init", "init [potential]", "инициализация (potential — поле панельного метода)",
            a => { Initialize(a.Length > 1 && a[1].StartsWith("pot", StringComparison.Ordinal)); });
        RegisterCommand("it|iterate", "it N | iterate N", "выполнить N итераций",
            a => RunSolver(a.Length > 1 ? int.Parse(a[1], Ci) : _p.IterationsToRun));
        RegisterCommand("polar", "polar [от до шаг]", "поляра по углу потока", a =>
        {
            if (a.Length >= 4)
            {
                _p.PolarSettings.AlphaStart = CommandSyntax.Number(a[1]);
                _p.PolarSettings.AlphaEnd = CommandSyntax.Number(a[2]);
                _p.PolarSettings.AlphaStep = CommandSyntax.Number(a[3]);
            }
            return RunPolar();
        });
        RegisterCommand("series", "series [mach|re|alpha|flap|gap|overlap|slat|slatgap] [от до шаг]", "серия расчётов по параметру", a =>
        {
            if (a.Length >= 2)
            {
                try { _p.Series.Parameter = CommandSyntax.ParseParameter(a[1]); }
                catch (ArgumentException ex) { return Say(ex.Message); }
            }
            if (a.Length >= 5)
            {
                _p.Series.Start = CommandSyntax.Number(a[2]); _p.Series.End = CommandSyntax.Number(a[3]); _p.Series.Step = CommandSyntax.Number(a[4]);
                _p.Series.Values = "";
            }
            return RunSeries();
        });
        RegisterCommand("sensitivity", "sensitivity [cl|cd|cm|ld]", "чувствительность к форме стенки (сопряжённый метод)", a =>
        {
            if (a.Length >= 2)
            {
                try { _p.SensitivityObjective = CommandSyntax.ParseObjective(a[1]); }
                catch (ArgumentException ex) { return Say(ex.Message); }
            }
            return RunSensitivity();
        });
        RegisterCommand("optimize", "optimize [шагов] [cd|ld|cl] [adjoint|fd] [lift] [thickness]", "оптимизация формы профиля", a =>
        {
            var o = _p.OptimizationSettings;
            foreach (var x in a.Skip(1))
                if (!CommandSyntax.ApplyOptimizeOption(o, x)) return Say("Неизвестный параметр: " + x);
            return RunOptimization();
        });
        RegisterCommand("optimize-flap", "optimize-flap [расчётов] [cl|ld|cd] [lift] [flap] [gap] [overlap] [slat] [slatgap]", "оптимизация положения закрылка и предкрылка", a =>
        {
            try { CommandSyntax.ApplyFlapOptimizeOptions(_p.HighLiftOptimizationSettings, a.Skip(1)); }
            catch (ArgumentException ex) { return Say(ex.Message); }
            return RunHighLiftOptimization();
        });
        RegisterCommand("apply-shape", "apply-shape [cst [степень]]", "перенести оптимизированную форму в геометрию (точками или профилем CST)", a =>
        {
            int order = 0;
            if (a.Length > 1 && (!a[1].Equals("cst", StringComparison.OrdinalIgnoreCase)
                || a.Length > 2 && !int.TryParse(a[2], NumberStyles.Integer, Ci, out order))) return Say("Формат: apply-shape [cst [степень]].");
            if (a.Length == 2) order = 8;
            ApplyOptimizedShape(order);
            return Task.CompletedTask;
        });
        RegisterCommand("wizard", "wizard [naca=…] [mach=…] [alpha=…] [re=…] [model=…] [mesh=coarse|medium|fine]", "мастер новой задачи (без ключей — страница мастера)", async a =>
        {
            if (a.Length < 2) { SelectPage("wizard"); return; }
            var p = TaskWizard.Create(CommandSyntax.ParseWizard(a.Skip(1)));
            if (_busy || !await ConfirmDiscard()) return;
            ReplaceProject(p, null);
            Log("Проект мастера: " + p.Name);
        });
        RegisterCommand("queue", "queue [add ФАЙЛ.a2d|ФАЙЛ.txt [команды]] | cancel [N] | clear", "очередь фоновых заданий", a =>
        {
            if (a.Length < 2)
            {
                SelectPage("queue");
                var jobs = _queue.Jobs;
                return Say(jobs.Count == 0 ? "Очередь пуста." : string.Join("\n", jobs.Select(j => $"  #{j.Id} {j.Title} — {StateText(j.State)}")));
            }
            switch (a[1].ToLowerInvariant())
            {
                case "add":
                    if (a.Length < 3) return Say("queue add ФАЙЛ");
                    var f = Path.GetFullPath(a[2]);
                    if (!File.Exists(f)) return Say("Нет файла " + f);
                    AddJob(f.EndsWith(".a2d", StringComparison.OrdinalIgnoreCase) ? Job.FromProject(f, a.Length > 3 ? string.Join(' ', a.Skip(3)) : null) : Job.FromScript(f));
                    return Task.CompletedTask;
                case "cancel":
                    if (a.Length > 2 && int.TryParse(a[2], NumberStyles.Integer, Ci, out int id))
                    {
                        if (_queue.Jobs.FirstOrDefault(j => j.Id == id) is not { } job) return Say("Нет задания #" + id);
                        _queue.Cancel(job);
                    }
                    else _queue.CancelAll();
                    return Task.CompletedTask;
                case "clear": _queue.ClearFinished(); if (_currentPage == "queue") ShowPage("queue"); return Task.CompletedTask;
                default: return Say("queue add ФАЙЛ | cancel [N] | clear");
            }
        });
        RegisterCommand("autosave", "autosave [now|МИНУТ]", "автосохранение: записать копию сейчас или задать интервал (0 — выкл.)", async a =>
        {
            if (a.Length < 2) { Log($"Автосохранение: каждые {AppSettings.Current.AutosaveMinutes:G3} мин, папка {_autosave.Directory}"); return; }
            if (a[1].Equals("now", StringComparison.OrdinalIgnoreCase)) { Log(await AutosaveNow() ? "Копия записана: " + _autosave.ProjectFile : "Копия не нужна (проект не изменён) или идёт расчёт."); return; }
            if (!double.TryParse(a[1], NumberStyles.Float, Ci, out double m) || m < 0) { Log("autosave now | МИНУТ"); return; }
            AppSettings.Current.AutosaveMinutes = Math.Min(m, 120);
            SaveSettings(); StartAutosaveTimer();
            Log($"Автосохранение: {(m > 0 ? $"каждые {AppSettings.Current.AutosaveMinutes:G3} мин" : "выключено")}");
        });
        RegisterCommand("report", "report ФАЙЛ.html|ФАЙЛ.pdf", "отчёт по расчёту (PDF — печатью в браузере Chrome/Edge/Chromium)", a =>
            a.Length < 2 ? Say("Укажите файл: report ФАЙЛ.html или ФАЙЛ.pdf") : SaveReportTo(Rest(a)));
        RegisterCommand("compare", "compare ФАЙЛ.a2d | diff [поле] | cp | off", "сравнение с другим расчётом", a =>
        {
            if (a.Length < 2) return Say(_comparison != null ? _comparison.ForceTable() : "Сравнение не открыто: compare ФАЙЛ.a2d");
            switch (a[1].ToLowerInvariant())
            {
                case "off": _comparison = null; BuildOutline(); return Say("Сравнение закрыто.");
                case "diff":
                    if (_comparison == null) return Say("Сначала откройте расчёт B: compare ФАЙЛ.a2d");
                    if (a.Length > 2)
                    {
                        if (!ContourFields.TryGetValue(a[2].ToLowerInvariant(), out var fk)) return Say("Поле: " + string.Join(", ", ContourFields.Keys));
                        _compareField = fk;
                    }
                    ShowDifference(); return Task.CompletedTask;
                case "cp":
                    if (_comparison == null) return Say("Сначала откройте расчёт B: compare ФАЙЛ.a2d");
                    PlotWallIfOpen(); return Task.CompletedTask;
                default:
                    if (_p.Solver == null) return Say("Нет решения текущего проекта.");
                    return OpenComparisonFile(Rest(a));
            }
        }, refreshPage: true);
        RegisterCommand("exp|experiment", "exp ФАЙЛ [cp|cf|cl|cd|cm|clcd|series] | exp clear", "экспериментальные точки на графике", a =>
        {
            if (a.Length < 2) return Say($"Экспериментальных кривых: {_p.Experiments.Count}");
            if (a[1].Equals("clear", StringComparison.OrdinalIgnoreCase)) { _p.Experiments.Clear(); CommitHistory(); BuildOutline(); return Say("Экспериментальные точки удалены."); }
            var t = _expTarget; var parts = a.Skip(1).ToList();
            if (parts.Count > 1 && CommandSyntax.TryParseExperimentTarget(parts[^1], out var tt)) { t = tt; parts.RemoveAt(parts.Count - 1); }
            AddExperimentFile(string.Join(' ', parts), t);
            return Task.CompletedTask;
        }, refreshPage: true);
        RegisterCommand("template", "template [имя]", "список шаблонов или новый проект из шаблона", async a =>
        {
            if (a.Length < 2)
            {
                foreach (var t in CaseTemplates.All) Log($"  {t.Id,-10} {Loc.T(t.Title)}");
                return;
            }
            var tp = CaseTemplates.Find(a[1]);
            if (tp == null) { Log("Нет шаблона «" + a[1] + "». Список: template"); return; }
            if (await ConfirmDiscard()) NewFromTemplate(tp);
        });
        RegisterCommand("example", "example [имя]", "список готовых примеров или открыть пример (с сеткой и решением)", async a =>
        {
            if (a.Length < 2)
            {
                var files = Examples.Files();
                if (files.Count == 0) Log("Папка примеров не найдена.");
                foreach (var f in files) Log($"  {Examples.Id(f),-10} {Loc.T(Examples.Title(f))}");
                return;
            }
            var ex = Examples.Find(a[1]);
            if (ex == null) { Log("Нет примера «" + a[1] + "». Список: example"); return; }
            if (await ConfirmDiscard()) await OpenExample(ex);
        });
        RegisterCommand("stream|streamlines", "stream [N]", "линии тока с гребёнки перед телом", a =>
        {
            DefaultRake();
            if (a.Length > 1) _stream.Count = int.Parse(a[1], Ci);
            return BuildStreamlines();
        });
        RegisterCommand("line", "line x1 y1 x2 y2 [N]", "график текущей величины контуров вдоль отрезка", a =>
        {
            _line.X1 = double.Parse(a[1], Ci); _line.Y1 = double.Parse(a[2], Ci);
            _line.X2 = double.Parse(a[3], Ci); _line.Y2 = double.Parse(a[4], Ci);
            if (a.Length > 5) _line.Points = int.Parse(a[5], Ci);
            if (_customField != null) _lineCustom = _customField;
            else if (Fields.NeedsSolution(_field)) { _lineField = _field; _lineCustom = null; }
            PlotLine();
        });
        RegisterCommand("time|unsteady", "time off | time dt [шагов] [внутр.]", "нестационарный расчёт (двойной шаг по времени)", a =>
        {
            var u = _p.Setup.Unsteady;
            if (a.Length > 1 && a[1] is "off" or "steady") u.Enabled = false;
            else if (a.Length > 1)
            {
                u.Enabled = true; u.TimeStep = double.Parse(a[1], Ci);
                if (a.Length > 2) u.Steps = int.Parse(a[2], Ci);
                if (a.Length > 3) u.InnerIterations = int.Parse(a[3], Ci);
            }
            SetupChanged();
            Log(u.Enabled ? string.Create(Ci, $"Нестационарный расчёт: Δt = {u.TimeStep:G4} с, {u.Steps} шагов, до {u.InnerIterations} внутр. итераций") : "Стационарный расчёт");
        }, true);
        RegisterCommand("massflow|flowrate", "massflow [зона]", "массовый расход через граничные зоны, кг/с на 1 м размаха", a =>
        {
            if (_p.Solver == null || _p.Mesh == null) { Log("Нет решения."); return; }
            var zones = a.Length > 1 ? new[] { a[1] }
                : _p.Mesh.Zones.Where(z => _p.Setup.Bc(z.Name)?.Type is not (BcType.Wall or BcType.Symmetry or null)).Select(z => z.Name).ToArray();
            double sum = 0;
            foreach (var z in zones)
            {
                double m = _p.Solver.ZoneMassFlow(z); sum += double.IsNaN(m) ? 0 : m;
                Log(string.Create(Ci, $"  {z,-16} {m,14:G6} кг/с"));
            }
            if (zones.Length > 1) Log(string.Create(Ci, $"  {"баланс",-16} {sum,14:G6} кг/с"));
        });
        RegisterCommand("motion", "motion off | motion θ₀ f [ось_x] [h₀]", "качание тела: амплитуда (°), частота (Гц), ось, верт. колебания (м)", a =>
        {
            var m = _p.Setup.Motion;
            if (a.Length > 1 && a[1] is "off") m.Enabled = false;
            else if (a.Length > 2)
            {
                m.Enabled = true; m.PitchAmplitudeDeg = double.Parse(a[1], Ci); m.Frequency = double.Parse(a[2], Ci);
                if (a.Length > 3) m.Pivot = new Vec2(double.Parse(a[3], Ci), m.Pivot.Y);
                if (a.Length > 4) m.PlungeAmplitude = double.Parse(a[4], Ci);
            }
            SetupChanged(); BuildOutline();
            var rf = _p.Setup.Reference;
            Log(m.Enabled ? string.Create(Ci, $"Движение тела: θ₀ = {m.PitchAmplitudeDeg}°, f = {m.Frequency:G4} Гц (k = {m.ReducedFrequency(rf.Length, rf.Velocity):G3}), ось x = {m.Pivot.X:G4}, h₀ = {m.PlungeAmplitude:G4} м") : "Движение тела выключено");
        }, true);
        RegisterCommand("flux", "flux roe|rusanov|ausm|hllc", "схема невязких потоков", a =>
        {
            var m = _p.Setup.Methods;
            m.Flux = a.Length > 1 ? a[1].ToLowerInvariant() switch
            {
                "roe" => FluxScheme.Roe, "rusanov" => FluxScheme.Rusanov, "ausm" or "ausm+up" => FluxScheme.AusmPlusUp, "hllc" => FluxScheme.Hllc,
                _ => m.Flux,
            } : m.Flux;
            SetupChanged(); Log("Схема потоков: " + m.Flux);
        }, true);
        RegisterCommand("undo", "undo", "отменить изменение параметров", _ => UndoRedo(false));
        RegisterCommand("redo", "redo", "повторить отменённое изменение", _ => UndoRedo(true));
        RegisterCommand("stop", "stop", "остановить расчёт", _ => Stop());
        RegisterCommand("forces", "forces", "отчёт по силам", _ => Log(_p.Solver != null ? ForceReport() : "Нет решения."));
        RegisterCommand("panel", "panel [alpha]", "панельный метод (для решётки — панельный метод решётки, угол — из условия входа)", a =>
        {
            if (a.Length > 1) _p.Panel.AlphaDeg = double.Parse(a[1], Ci);
            RunPanel();
        });
        RegisterCommand("cascade", CascadeCommands.Usage, CascadeCommands.Help, a =>
        {
            string sub = a.Length > 1 ? a[1].ToLowerInvariant() : "";
            if (sub == "panel") { RunPanel(); return; }
            string msg; bool changed;
            try { msg = CascadeCommands.Run(_p, a, out changed); }
            catch (Exception e) when (e is ArgumentException or InvalidOperationException) { Log(e.Message); return; }
            Log(msg);
            if (changed) CascadeChanged(null);
        }, refreshPage: true);
        RegisterCommand("aeroelastic", AeroelasticCommands.Usage, AeroelasticCommands.Help, a =>
        {
            string msg; bool changed;
            try { msg = AeroelasticCommands.Run(_p, a, out changed); }
            catch (Exception e) when (e is ArgumentException or InvalidOperationException) { Log(e.Message); return; }
            Log(msg);
            if (changed) { SetupChanged(); BuildOutline(); }
        }, refreshPage: true);
        RegisterCommand("solid", SolidCommands.Usage, SolidCommands.Help, a =>
        {
            string msg; bool changed;
            try { msg = SolidCommands.Run(_p, a, out changed); }
            catch (Exception e) when (e is ArgumentException or InvalidOperationException) { Log(e.Message); return; }
            Log(msg);
            if (changed) { _solidPreview = null; SetupChanged(); BuildOutline(); }
        }, refreshPage: true);
        RegisterCommand("flutter", AeroelasticCommands.FlutterUsage, AeroelasticCommands.FlutterHelp, _ =>
        {
            try { Log(AeroelasticCommands.Flutter(_p)); PlotVg(); }
            catch (ArgumentException e) { Log(e.Message); }
        });
        RegisterCommand("contour", "contour <поле>", "контуры: " + string.Join(", ", ContourFields.Keys) + " или имя поля пользователя (calc)", a =>
        {
            if (a.Length > 1 && FindCustom(a[1]) is { } cf) { ShowCustom(cf.Name); return; }
            if (a.Length < 2 || !ContourFields.TryGetValue(a[1].ToLowerInvariant(), out var k))
            {
                Log("Укажите поле: " + string.Join(", ", ContourFields.Keys.Concat(CustomFields.Select(c => c.Name))));
                return;
            }
            var gfx = Fields.NeedsSolution(k) ? Gfx.Contours : Gfx.Quality;
            if (gfx == Gfx.Contours && _p.Solver == null) { Log("Нет решения."); return; }
            _field = k; _customField = null; _gfx = gfx;
            ShowResults();
        });
        RegisterCommand("calc", PostCommands.CalcUsage, PostCommands.CalcHelp + "; calc show ИМЯ — контуры поля", a =>
        {
            if (a.Length > 2 && a[1].Equals("show", StringComparison.OrdinalIgnoreCase)) { ShowCustom(a[2]); return; }
            int before = CustomFields.Count;
            string msg;
            try { msg = PostCommands.Calc(_p.Setup, _p.Solver, a); }
            catch (ArgumentException e) { Log(e.Message); return; }
            Log(msg);
            if (a.Length > 1 && !a[1].Equals("list", StringComparison.OrdinalIgnoreCase))
            {
                if (FindCustom(_customField) == null) _customField = null;
                if (FindCustom(_lineCustom) == null) _lineCustom = null;
                CommitHistory();
                if (before != CustomFields.Count) BuildOutline();
            }
        }, refreshPage: true);
        RegisterCommand("probe", PostCommands.ProbeUsage + " | probe plot [ИМЯ] | probe csv ФАЙЛ", PostCommands.ProbeHelp + "; plot — история на графике, csv — в файл", a =>
        {
            string sub = a.Length > 1 ? a[1].ToLowerInvariant() : "list";
            if (sub == "plot") { PlotProbes(a.Length > 2 ? a[2] : null); return Task.CompletedTask; }
            if (sub == "csv") return a.Length < 3 ? Say("Укажите файл: probe csv ФАЙЛ") : ExportTo("probes", string.Join(' ', a.Skip(2)));
            if (sub == "spectrum" && a.Length > 2) { _probeSel = a[2]; ProbeSpectrum(a[2]); return Task.CompletedTask; }
            int before = _p.Setup.Probes.Count;
            try { Log(PostCommands.Probe(_p.Setup, _p.Solver, a)); }
            catch (ArgumentException e) { Log(e.Message); return Task.CompletedTask; }
            if (sub == "add") _probeSel = a[2];
            if (before != _p.Setup.Probes.Count) { CommitHistory(); BuildOutline(); }
            if (_currentPage == "probes") UpdateProbeMarkers();
            return Task.CompletedTask;
        }, refreshPage: true);
        RegisterCommand("integrate", PostCommands.IntegrateUsage, PostCommands.IntegrateHelp, a =>
        {
            if (_p.Solver is not { } sv) { Log("Нет решения."); return; }
            try { _lastIntegral = PostCommands.Integrate(sv, a, Sampler()); }
            catch (Exception e) when (e is ArgumentException or InvalidOperationException or FormatException) { Log(e.Message); return; }
            Log(_lastIntegral.ToString());
        }, refreshPage: true);
        RegisterCommand("vectors", "vectors", "векторы скорости", _ => { _gfx = Gfx.Vectors; ShowResults(); });
        RegisterCommand("cp", "cp [zone]", "распределение Cp по стенке", a =>
        {
            if (a.Length > 1) _wallZone = a[1];
            _wallQuantity = 0; PlotWall();
        });
        RegisterCommand("heat", "heat [zone]", "тепловой поток из стенок в газ и среднее число Нуссельта; с зоной — распределение q по стенке", a =>
        {
            if (_p.Solver is not { } sv) { Log("Нет решения."); return; }
            if (!sv.SolvesEnergy || _p.Setup.Viscous == ViscousModel.Inviscid) { Log("Теплообмен считается для вязкого течения с уравнением энергии (несжимаемый решатель — включите его в «Моделях»)."); return; }
            foreach (var b in _p.Setup.Boundaries.Where(b => b.Type == BcType.Wall && _p.Mesh?.FindZone(b.Zone) != null))
            {
                double nu = sv.ZoneHeatTransfer(b.Zone).Nu;
                Log(string.Create(Ci, $"  {b.Zone,-14} {sv.ZoneHeatFlow(b.Zone),14:G6} Вт/м размаха") + (double.IsFinite(nu) ? string.Create(Ci, $", Nu = {nu:G5}") : ""));
            }
            if (a.Length > 1) { _wallZone = a[1]; _wallQuantity = (int)WallQuantity.HeatFlux; PlotWall(); }
        });
        RegisterCommand("aoa", "aoa ГРАД", "угол потока во всех зонах дальнего поля и входа", a =>
        {
            double v = CommandSyntax.Number(a[1]);
            ParameterSeries.Apply(_p, SeriesParameter.AngleOfAttack, v);
            _p.Panel.AlphaDeg = v + (_p.Bodies.Count > 0 ? _p.Bodies[0].AngleDeg : 0);
            SetupChanged(); Log(string.Create(Ci, $"Угол потока = {v}°"));
        }, refreshPage: true);
        RegisterCommand("mach", "mach M", "число Маха во входных зонах и дальнем поле", a =>
        {
            ParameterSeries.Apply(_p, SeriesParameter.Mach, CommandSyntax.Number(a[1]));
            SetupChanged(); Log(string.Create(Ci, $"M∞ = {CommandSyntax.Number(a[1])}"));
        }, refreshPage: true);
        RegisterCommand("re", "re ЧИСЛО", "число Рейнольдса по опорной длине (меняет давление или вязкость)", a =>
        {
            ParameterSeries.Apply(_p, SeriesParameter.Reynolds, CommandSyntax.Number(a[1]));
            SetupChanged(); Log(string.Create(Ci, $"Re = {ParameterSeries.Reynolds(_p):G6}"));
        }, refreshPage: true);
        RegisterCommand("naca", "naca КОД", "профиль NACA первого тела", a =>
        {
            _p.Bodies[0].Source = BodySource.Naca; _p.Bodies[0].NacaCode = a[1];
            CommitHistory(); GeometryChanged(); Log("Профиль NACA " + a[1] + ". Перестройте сетку.");
        }, refreshPage: true);
        RegisterCommand("viscous", "viscous inviscid|laminar|sa|sa-wf|sst|sst-wf|transition|ke|ke-std|ke-rlz", "модель течения (-wf — пристенные функции)", a =>
        {
            CommandSyntax.ApplyModel(_p.Setup, a[1]);
            var s = _p.Setup;
            SetupChanged(); CommitHistory();
            Log("Модель: " + Services.Labels.Enum(s.Viscous)
                + (s.Viscous == ViscousModel.KEpsilon ? ", " + Services.Labels.Enum(s.KEpsilonVariant) : "")
                + (s.WallTreatmentSelectable ? ", " + Services.Labels.Enum(s.WallTreatment) : ""));
        }, refreshPage: true);
        RegisterCommand("set", "set ПУТЬ ЗНАЧЕНИЕ", "любой параметр проекта по пути: set structured.surfacepoints 80, set setup.controls.cflmax 200", a =>
        {
            Log(a[1] + " = " + PropertyPath.Set(_p, a[1], string.Join(' ', a.Skip(2))));
            SetupChanged(); CommitHistory();
        }, refreshPage: true);
        RegisterCommand("get", "get ПУТЬ", "значение параметра проекта по пути", a => Log(a[1] + " = " + PropertyPath.Get(_p, a[1])));
        RegisterCommand("cfl", "cfl НАЧ [МАКС]", "числа Куранта", a =>
        {
            _p.Setup.Controls.Cfl = CommandSyntax.Number(a[1]);
            if (a.Length > 2) _p.Setup.Controls.CflMax = CommandSyntax.Number(a[2]);
            SetupChanged(); Log("CFL изменено.");
        }, refreshPage: true);
        RegisterCommand("open", "open <файл>", "открыть проект", a => OpenFile(Rest(a)));
        RegisterCommand("save", "save [файл]", "сохранить проект", a => a.Length > 1 ? SaveTo(Rest(a)) : Save());
        RegisterCommand("vtk", "vtk ФАЙЛ", "экспорт полей в VTK", a =>
            a.Length < 2 ? Say("Укажите путь к файлу.") : ExportTo("vtk", Rest(a)));
        RegisterCommand("anim|animation", "anim [кадр N | gif ФАЙЛ | mp4 ФАЙЛ | png ФАЙЛ | clear]", "кадры нестационарного расчёта: показ, экспорт, удаление", a =>
        {
            int n; lock (_recorder) n = _recorder.Count;
            if (a.Length < 2) return Say($"Записано кадров: {n}" + (n > 0 ? $", через {_recorder.Every} шаг(а)" : ""));
            switch (a[1].ToLowerInvariant())
            {
                case "gif" or "png" or "mp4" when a.Length > 2: return ExportAnimationTo(string.Join(' ', a.Skip(2)), a[1].ToLowerInvariant());
                case "clear": EndAnimation(true); lock (_recorder) _recorder.Clear(); _animRange = null; return Say("Кадры удалены.");
                default:
                    if (n == 0) return Say("Нет записанных кадров.");
                    ShowFrame(int.Parse(a[^1], Ci) - 1);
                    return Task.CompletedTask;
            }
        }, refreshPage: true);
        RegisterCommand("fit", "fit", "вписать изображение", _ => Graphics.Fit());
        RegisterCommand("clear", "clear", "очистить консоль", _ => { _log.Clear(); ConsoleText.Text = ""; });
    }

    private async Task RunCommand(string line)
    {
        line = line.Trim();
        if (line.Length == 0) return;
        Log("> " + line);
        var a = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
        if (!_commandIndex.TryGetValue(a[0], out var cmd)) { Log("Неизвестная команда. help — список команд."); return; }
        try { await cmd.Run(a); }
        catch (IndexOutOfRangeException) { Log("Не хватает аргументов: " + cmd.Usage); return; }
        catch (FormatException) { Log("Неверный аргумент: " + cmd.Usage); return; }
        catch (Exception ex) { Error(ex); return; }
        if (cmd.RefreshPage && _currentPage.Length > 0 && !_busy) ShowPage(_currentPage);
        CommitHistory();
    }
}
