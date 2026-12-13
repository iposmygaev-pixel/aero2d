using System.Globalization;
using System.Text;
using Aero2D.Core.Design;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>Ошибка в пакетном сценарии (номер строки и текст).</summary>
public sealed class BatchException : Exception
{
    public int Line { get; }
    public BatchException(int line, string message, Exception? inner = null)
        : base($"Строка {line}: {message}", inner) => Line = line;
}

/// <summary>
/// Пакетный режим без окна: построчный сценарий из команд (open, template, mesh, aoa, mach, re, run, polar,
/// series, sensitivity, optimize, export, save, …). Пустые строки и строки, начинающиеся с «#», пропускаются.
/// Пути к файлам отсчитываются от каталога сценария.
/// </summary>
public sealed class BatchRunner
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;
    private readonly Action<string> _log;
    private Comparison? _comparison;
    private readonly Dictionary<string, (string Usage, string Help, Action<string[]> Run)> _cmds = new();

    /// <summary>Текущий проект.</summary>
    public Project Project { get; private set; } = new();
    /// <summary>Каталог, от которого отсчитываются относительные пути.</summary>
    public string BaseDirectory { get; set; } = Environment.CurrentDirectory;
    /// <summary>Каталог примеров (*.a2d) для команды example; null — рядом с программой.</summary>
    public string? ExamplesDirectory { get; set; }
    /// <summary>Печатать невязки через каждые N итераций (0 — не печатать).</summary>
    public int LogEvery { get; set; } = 100;
    public CancellationToken Cancellation { get; set; }

    public BatchRunner(Action<string>? log = null)
    {
        _log = log ?? Console.WriteLine;
        Register("open", "open ФАЙЛ.a2d", "открыть проект", a => { Project = CaseIO.Load(PathArg(a, 1)); Say("Открыт проект «" + Project.Name + "»" + (Project.Mesh != null ? $", сетка {Project.Mesh.CellCount} ячеек" : "")); });
        Register("template", "template ИМЯ", "новый проект из шаблона", a =>
        {
            if (a.Length < 2) { foreach (var t in CaseTemplates.All) Say($"  {t.Id,-18} {t.Title}"); return; }
            var t2 = CaseTemplates.Find(a[1]) ?? throw new ArgumentException("Нет шаблона «" + a[1] + "». Шаблоны: " + string.Join(", ", CaseTemplates.All.Select(x => x.Id)));
            Project = t2.Create(); Say("Проект из шаблона «" + t2.Title + "»");
        });
        Register("example", "example ИМЯ", "открыть готовый пример из каталога examples", a =>
        {
            string dir = ExamplesDirectory ?? Path.Combine(AppContext.BaseDirectory, "examples");
            var files = Directory.Exists(dir) ? Directory.GetFiles(dir, "*.a2d").OrderBy(f => f).ToArray() : Array.Empty<string>();
            if (a.Length < 2) { foreach (var f in files) Say("  " + Path.GetFileNameWithoutExtension(f)); return; }
            var file = files.FirstOrDefault(f => string.Equals(Path.GetFileNameWithoutExtension(f), a[1], StringComparison.OrdinalIgnoreCase))
                ?? throw new ArgumentException("Нет примера «" + a[1] + "» в " + dir);
            Project = CaseIO.Load(file); Say("Открыт пример «" + Project.Name + "»");
        });
        Register("wizard", "wizard [naca=0012] [mach=0.5] [alpha=2] [re=6e6] [model=inviscid|laminar|sa|sst|transition] [mesh=coarse|medium|fine] [yplus=1]",
            "новый проект мастером: профиль, режим, модель, густота C-сетки", a =>
        {
            var w = new WizardSettings();
            foreach (var x in a.Skip(1))
            {
                int eq = x.IndexOf('=');
                if (eq <= 0) throw new ArgumentException("ожидалось КЛЮЧ=ЗНАЧЕНИЕ: " + x);
                string k = x[..eq].ToLowerInvariant(), v = x[(eq + 1)..];
                double N() => double.TryParse(v, NumberStyles.Float, Ci, out double d) ? d : throw new ArgumentException("ожидалось число: " + x);
                switch (k)
                {
                    case "naca": w.NacaCode = v; break;
                    case "chord": w.Chord = N(); break;
                    case "mach": w.Mach = N(); break;
                    case "alpha" or "aoa": w.AlphaDeg = N(); break;
                    case "re": w.Reynolds = N(); break;
                    case "yplus": w.TargetYPlus = N(); break;
                    case "model": w.Model = ParseModel(v); break;
                    case "mesh": w.Density = v.ToLowerInvariant() switch
                    {
                        "coarse" => MeshDensity.Coarse, "medium" => MeshDensity.Medium, "fine" => MeshDensity.Fine,
                        _ => throw new ArgumentException("густота сетки: coarse, medium, fine"),
                    }; break;
                    default: throw new ArgumentException("неизвестный ключ мастера: " + k);
                }
            }
            Project = TaskWizard.Create(w);
            Say("Проект мастера: " + Project.Name);
        });
        Register("mesh", "mesh [auto]", "построить сетку (auto — только если её нет)", a =>
        {
            if (a.Length > 1 && a[1].Equals("auto", StringComparison.OrdinalIgnoreCase) && Project.Mesh != null) { Say("Сетка уже есть"); return; }
            var m = Project.PrepareMesh(); Project.Solver = null;
            Say($"Сетка: {m.CellCount} ячеек, {m.NodeCount} узлов");
        });
        Register("naca", "naca КОД", "профиль NACA первого тела", a => { Project.Bodies[0].Source = BodySource.Naca; Project.Bodies[0].NacaCode = Arg(a, 1); Changed(); });
        Register("aoa", "aoa ГРАД", "угол потока", a => SetFlow(SeriesParameter.AngleOfAttack, Num(a, 1)));
        Register("mach", "mach M", "число Маха", a => SetFlow(SeriesParameter.Mach, Num(a, 1)));
        Register("re", "re ЧИСЛО", "число Рейнольдса (по хорде)", a => SetFlow(SeriesParameter.Reynolds, Num(a, 1)));
        Register("viscous", "viscous inviscid|laminar|sa|sst|transition", "модель вязкости", a =>
        {
            Project.Setup.Viscous = ParseModel(Arg(a, 1));
            Changed();
        });
        Register("cfl", "cfl НАЧ [МАКС]", "числа Куранта", a =>
        {
            Project.Setup.Controls.Cfl = Num(a, 1);
            if (a.Length > 2) Project.Setup.Controls.CflMax = Num(a, 2);
        });
        Register("threads", "threads N", "число потоков (0 — все ядра)", a => Project.Setup.Controls.Threads = (int)Num(a, 1));
        Register("iterations", "iterations N", "число итераций по умолчанию", a => Project.IterationsToRun = (int)Num(a, 1));
        Register("run", "run [N]", "расчёт (продолжает текущее поле)", a => Run(a.Length > 1 ? (int)Num(a, 1) : Project.IterationsToRun));
        Register("forces", "forces", "отчёт по силам", _ => Say(Reports.Forces(Solver().Forces(), Project.Setup.Reference, Solver().Iteration)));
        Register("polar", "polar ОТ ДО ШАГ", "поляра по углу потока", a =>
        {
            NeedMesh();
            var ps = Project.PolarSettings;
            if (a.Length >= 4) { ps.AlphaStart = Num(a, 1); ps.AlphaEnd = Num(a, 2); ps.AlphaStep = Num(a, 3); }
            var pts = PolarSweep.Run(Project, ps, Progress, (pt, _) => Say(string.Create(Ci, $"  α = {pt.Alpha,7:F2}°  Cl = {pt.Cl,9:F5}  Cd = {pt.Cd,9:F6}  Cm = {pt.Cm,9:F5}")), Cancellation);
            Say(PolarSweep.Report(pts));
        });
        Register("series", "series ПАРАМЕТР ОТ ДО ШАГ", "серия расчётов (alpha, mach, re, flap, gap, overlap, slat, slatgap)", a =>
        {
            NeedMesh();
            var ss = Project.Series;
            if (a.Length >= 2) ss.Parameter = ParseParameter(a[1]);
            if (a.Length >= 5) { ss.Start = Num(a, 2); ss.End = Num(a, 3); ss.Step = Num(a, 4); ss.Values = ""; }
            var errs = ss.Validate(Project);
            if (errs.Count > 0) throw new ArgumentException(string.Join("; ", errs));
            var pts = ParameterSeries.Run(Project, ss, Progress,
                (pt, _) => Say(string.Create(Ci, $"  {pt.Value,10:G5}  Cl = {pt.Cl,9:F5}  Cd = {pt.Cd,9:F6}  Cm = {pt.Cm,9:F5}")), Cancellation);
            Say(ParameterSeries.Report(ss.Parameter, pts));
        });
        Register("sensitivity", "sensitivity cl|cd|cm|ld", "сопряжённая чувствительность к форме стенки", a =>
        {
            Solver();
            if (a.Length > 1) Project.SensitivityObjective = ParseObjective(a[1]);
            var s = DiscreteAdjoint.Compute(Project, Project.SensitivityObjective, null, Say, null, Cancellation);
            Say(string.Create(Ci, $"Чувствительность: {s.Values.Length} узлов стенки «{s.Zone}», max |dI/dn| = {s.Values.Max(v => Math.Abs(v)):G4}"));
        });
        Register("optimize", "optimize [ШАГОВ] [cd|ld|cl] [adjoint|fd] [lift] [thickness]", "оптимизация формы профиля", a =>
        {
            Solver();
            var o = Project.OptimizationSettings;
            foreach (var x in a.Skip(1))
            {
                if (int.TryParse(x, NumberStyles.Integer, Ci, out int n)) { o.DesignIterations = n; continue; }
                switch (x.ToLowerInvariant())
                {
                    case "cd": o.Goal = OptimizationGoal.MinimizeDrag; break;
                    case "ld": o.Goal = OptimizationGoal.MaximizeLiftToDrag; break;
                    case "cl": o.Goal = OptimizationGoal.MaximizeLift; break;
                    case "adjoint": o.Gradient = GradientMethod.Adjoint; break;
                    case "fd": o.Gradient = GradientMethod.FiniteDifferences; break;
                    case "lift": o.KeepLift = true; break;
                    case "thickness": o.KeepThickness = true; break;
                    default: throw new ArgumentException("Неизвестный параметр оптимизации: " + x);
                }
            }
            var r = ShapeOptimizer.Run(Project, o, st => Say(string.Create(Ci, $"  шаг {st.Iteration,3}: Cl = {st.Cl:F5}  Cd = {st.Cd:F6}  t = {st.Thickness:F4}{(st.Accepted ? "" : "  (отклонён)")}")), Say, Cancellation);
            Say(r.Report());
        });
        Register("report", "report ФАЙЛ.html|ФАЙЛ.pdf", "отчёт по расчёту (PDF — печатью в браузере Chrome/Edge/Chromium)", a =>
        {
            var f = PathArg(a, 1);
            HtmlReport.Save(f, Project, new ReportExtras { Comparison = _comparison });
            Say("Записан " + f);
        });
        Register("compare", "compare ФАЙЛ.a2d | off", "сравнение с другим расчётом (таблица сил; в отчёте — Cp и разность полей)", a =>
        {
            if (Arg(a, 1).Equals("off", StringComparison.OrdinalIgnoreCase)) { _comparison = null; return; }
            _comparison = Comparison.WithFile(Project, PathArg(a, 1));
            Say(_comparison.ForceTable());
        });
        Register("exp", "exp ФАЙЛ.csv cp|cf|cl|cd|cm|clcd|series", "экспериментальные точки для графиков отчёта", a =>
        {
            var t = Arg(a, 2).ToLowerInvariant() switch
            {
                "cp" => ExperimentTarget.Cp, "cf" => ExperimentTarget.Cf, "cl" => ExperimentTarget.ClAlpha, "cd" => ExperimentTarget.CdAlpha,
                "cm" => ExperimentTarget.CmAlpha, "clcd" => ExperimentTarget.ClCd, "series" => ExperimentTarget.Series,
                var x => throw new ArgumentException("вид графика: cp, cf, cl, cd, cm, clcd, series (не " + x + ")"),
            };
            var lines = ExperimentData.Load(PathArg(a, 1));
            foreach (var l in lines) Project.Experiments.Add(ExperimentCurve.From(l, t));
            Say($"Загружено кривых: {lines.Count}");
        });
        Register("export", "export vtk|csv|hist|wall|polar|series|sensitivity|optimization|msh|su2 ФАЙЛ", "экспорт", a => Export(Arg(a, 1).ToLowerInvariant(), PathArg(a, 2)));
        Register("save", "save ФАЙЛ.a2d", "сохранить проект (с сеткой и решением)", a => { var f = PathArg(a, 1); CaseIO.Save(f, Project); Say("Записан " + f); });
        Register("set", "set ПУТЬ ЗНАЧЕНИЕ", "задать параметр проекта, например set structured.surfacepoints 80, set bodies.0.nacacode 2412, set setup.controls.cflmax 200", a =>
        {
            var v = SetProperty(Project, Arg(a, 1), string.Join(' ', a.Skip(2)));
            Say(a[1] + " = " + v);
        });
        Register("get", "get ПУТЬ", "показать значение параметра проекта", a => Say(a[1] + " = " + GetProperty(Project, Arg(a, 1))));
        Register("echo", "echo ТЕКСТ", "вывести текст", a => Say(string.Join(' ', a.Skip(1))));
        Register("help", "help", "список команд", _ => Say(Help()));
    }

    private void Register(string name, string usage, string help, Action<string[]> run) => _cmds[name] = (usage, help, run);

    /// <summary>Справка по командам сценария.</summary>
    public string Help()
    {
        var sb = new StringBuilder("Команды сценария:\n");
        foreach (var (_, c) in _cmds) sb.Append("  ").Append(c.Usage.PadRight(44)).Append(" — ").Append(c.Help).Append('\n');
        return sb.ToString();
    }

    /// <summary>Выполнить сценарий из файла (каталог файла становится базовым).</summary>
    public void RunFile(string path)
    {
        BaseDirectory = Path.GetDirectoryName(Path.GetFullPath(path)) ?? BaseDirectory;
        RunScript(File.ReadAllText(path));
    }

    /// <summary>Выполнить сценарий; при ошибке — <see cref="BatchException"/> с номером строки.</summary>
    public void RunScript(string script)
    {
        var lines = script.Replace("\r", "").Split('\n');
        for (int i = 0; i < lines.Length; i++)
        {
            Cancellation.ThrowIfCancellationRequested();
            var a = Tokenize(lines[i]);
            if (a.Length == 0) continue;
            Execute(i + 1, a);
        }
    }

    /// <summary>Выполнить одну команду.</summary>
    public void Execute(string line) { var a = Tokenize(line); if (a.Length > 0) Execute(1, a); }

    private void Execute(int line, string[] a)
    {
        if (!_cmds.TryGetValue(a[0].ToLowerInvariant(), out var c)) throw new BatchException(line, "неизвестная команда «" + a[0] + "» (help — список команд)");
        _log("> " + string.Join(' ', a));
        try { c.Run(a); }
        catch (OperationCanceledException) { throw; }
        catch (BatchException) { throw; }
        catch (Exception ex) { throw new BatchException(line, ex.Message, ex); }
    }

    /// <summary>Разбор строки: слова через пробел, «"…"» — одно слово, «#» вне кавычек — комментарий.</summary>
    public static string[] Tokenize(string line)
    {
        var r = new List<string>(); var sb = new StringBuilder(); bool q = false, any = false;
        foreach (char ch in line)
        {
            if (ch == '"') { q = !q; any = true; continue; }
            if (!q && ch == '#') break;
            if (!q && char.IsWhiteSpace(ch)) { if (any) { r.Add(sb.ToString()); sb.Clear(); any = false; } continue; }
            sb.Append(ch); any = true;
        }
        if (any) r.Add(sb.ToString());
        return r.ToArray();
    }

    // ---------- реализация ----------
    private void Say(string s) => _log(s);
    private static string Arg(string[] a, int i) => i < a.Length ? a[i] : throw new ArgumentException("не хватает аргументов");
    private static double Num(string[] a, int i) =>
        double.TryParse(Arg(a, i), NumberStyles.Float, Ci, out double v) ? v : throw new ArgumentException("ожидалось число: " + a[i]);
    private string PathArg(string[] a, int i) => Path.GetFullPath(Path.Combine(BaseDirectory, Arg(a, i)));

    private void Changed() { if (Project.Mesh != null && Project.Bodies.Count > 0) Project.Solver = null; }

    private void SetFlow(SeriesParameter par, double v)
    {
        ParameterSeries.Apply(Project, par, v);
        Say(string.Create(Ci, $"{ParameterSeries.Title(par)} = {v:G6}"));
    }

    private void NeedMesh() { if (Project.Mesh == null) throw new InvalidOperationException("нет сетки (команда mesh)"); }
    private FvSolver Solver() => Project.Solver ?? throw new InvalidOperationException("нет решения (команда run)");

    private void Progress(double v, int it, double[] r)
    {
        if (LogEvery > 0 && it % LogEvery == 0 && r.Length > 0) Say(string.Create(Ci, $"    [{v:G5}] it {it,5}  res = {r[0]:E3}"));
    }

    private void Run(int n)
    {
        NeedMesh();
        Project.UpdateReference();
        var old = Project.Solver;
        var s = new FvSolver(Project.Mesh!, Project.Setup);
        s.Initialize();
        if (old != null && old.NVar == s.NVar && old.W.Length == s.W.Length) s.ImportState(old.ExportState());
        Project.Solver = s;
        var t0 = DateTime.UtcNow;
        bool conv = s.Run(n, (it, r) => { Progress(0, it, r); return true; }, Cancellation);
        var f = s.Forces();
        Say(string.Create(Ci, $"Расчёт: {s.Iteration} итераций за {(DateTime.UtcNow - t0).TotalSeconds:F1} с, {(conv ? "сошёлся" : "не сошёлся")} ({s.StopReason})"));
        Say(string.Create(Ci, $"  Cl = {f.Cl:F5}  Cd = {f.Cd:F6}  Cm = {f.Cm:F5}"));
    }

    private void Export(string what, string path)
    {
        var utf8 = new UTF8Encoding(true);
        switch (what)
        {
            case "polar": File.WriteAllText(path, PolarSweep.ToCsv(Project.Polar), utf8); break;
            case "series": File.WriteAllText(path, ParameterSeries.ToCsv(Project.SeriesResultParameter, Project.SeriesResult), utf8); break;
            case "sensitivity": File.WriteAllText(path, (Project.Sensitivity ?? throw new InvalidOperationException("чувствительность не рассчитана")).ToCsv(), utf8); break;
            case "optimization": File.WriteAllText(path, (Project.Optimization ?? throw new InvalidOperationException("оптимизация не выполнялась")).ToCsv(), utf8); break;
            case "msh": NeedMesh(); MeshImport.WriteGmsh(path, Project.Mesh!); break;
            case "su2": NeedMesh(); MeshImport.WriteSu2(path, Project.Mesh!); break;
            case "vtk": NeedMesh(); Fields.ExportVtk(path, Project.Mesh!, Project.Solver); break;
            case "csv": NeedMesh(); Fields.ExportCellCsv(path, Project.Mesh!, Solver()); break;
            case "hist": Fields.ExportHistoryCsv(path, Solver()); break;
            case "wall": File.WriteAllText(path, PlotData.WallCsv(Solver(), Project.Bodies.Count > 0 ? Project.Bodies[0].Zone : "wall"), utf8); break;
            default: throw new ArgumentException("неизвестный вид экспорта: " + what);
        }
        Say("Записан " + path);
    }

    // ---------- параметры по пути «a.b.0.c» ----------

    private static (object Owner, System.Reflection.PropertyInfo? Prop, int Index) Resolve(object root, string path)
    {
        var parts = path.Split('.', StringSplitOptions.RemoveEmptyEntries);
        if (parts.Length == 0) throw new ArgumentException("пустой путь");
        object cur = root;
        for (int i = 0; i < parts.Length; i++)
        {
            bool last = i == parts.Length - 1;
            if (cur is System.Collections.IList list && int.TryParse(parts[i], NumberStyles.Integer, Ci, out int k))
            {
                if (k < 0 || k >= list.Count) throw new ArgumentException($"индекс {k} вне списка (элементов {list.Count})");
                if (last) return (list, null, k);
                cur = list[k] ?? throw new ArgumentException("пустой элемент " + parts[i]);
                continue;
            }
            var pi = cur.GetType().GetProperties().FirstOrDefault(x => string.Equals(x.Name, parts[i], StringComparison.OrdinalIgnoreCase))
                ?? throw new ArgumentException($"нет параметра «{parts[i]}» у {cur.GetType().Name}; есть: " +
                    string.Join(", ", cur.GetType().GetProperties().Where(x => x.GetIndexParameters().Length == 0).Select(x => x.Name.ToLowerInvariant())));
            if (last) return (cur, pi, -1);
            cur = pi.GetValue(cur) ?? throw new ArgumentException("параметр «" + parts[i] + "» не задан");
        }
        throw new InvalidOperationException();
    }

    /// <summary>Значение параметра по пути (без учёта регистра, элементы списков — по номеру).</summary>
    public static string GetProperty(object root, string path)
    {
        var (o, pi, k) = Resolve(root, path);
        object? v = pi != null ? pi.GetValue(o) : ((System.Collections.IList)o)[k];
        return v is IFormattable f ? f.ToString(null, Ci) : v?.ToString() ?? "";
    }

    /// <summary>Задать параметр по пути: числа, логические значения, перечисления (по имени), строки.</summary>
    public static string SetProperty(object root, string path, string value)
    {
        var (o, pi, k) = Resolve(root, path);
        var t = pi?.PropertyType ?? o.GetType().GetGenericArguments().FirstOrDefault() ?? typeof(object);
        if (pi != null && !pi.CanWrite) throw new ArgumentException("параметр «" + path + "» только для чтения");
        var u = Nullable.GetUnderlyingType(t) ?? t;
        object v;
        if (u == typeof(string)) v = value;
        else if (u == typeof(bool)) v = value.ToLowerInvariant() is "1" or "true" or "on" or "yes" or "да";
        else if (u.IsEnum)
            v = Enum.GetNames(u).FirstOrDefault(n => string.Equals(n, value, StringComparison.OrdinalIgnoreCase)) is { } name
                ? Enum.Parse(u, name) : throw new ArgumentException("значение: " + string.Join(", ", Enum.GetNames(u)));
        else if (u.IsPrimitive || u == typeof(decimal))
            v = Convert.ChangeType(double.Parse(value, NumberStyles.Float, Ci), u, Ci);
        else throw new ArgumentException("параметр «" + path + "» составной; укажите его поле");
        if (pi != null) pi.SetValue(o, v); else ((System.Collections.IList)o)[k] = v;
        return GetProperty(root, path);
    }

    public static ViscousModel ParseModel(string s) => s.ToLowerInvariant() switch
    {
        "inviscid" or "euler" => ViscousModel.Inviscid,
        "laminar" => ViscousModel.Laminar,
        "sa" => ViscousModel.SpalartAllmaras,
        "sst" => ViscousModel.KOmegaSst,
        "transition" => ViscousModel.TransitionSst,
        var x => throw new ArgumentException("Неизвестная модель: " + x),
    };

    public static SeriesParameter ParseParameter(string s) => s.ToLowerInvariant() switch
    {
        "alpha" or "aoa" => SeriesParameter.AngleOfAttack,
        "mach" => SeriesParameter.Mach,
        "re" => SeriesParameter.Reynolds,
        "flap" => SeriesParameter.FlapDeflection,
        "gap" => SeriesParameter.FlapGap,
        "overlap" => SeriesParameter.FlapOverlap,
        "slat" => SeriesParameter.SlatDeflection,
        "slatgap" => SeriesParameter.SlatGap,
        _ => throw new ArgumentException("Параметр серии: alpha, mach, re, flap, gap, overlap, slat, slatgap"),
    };

    public static DesignObjective ParseObjective(string s) => s.ToLowerInvariant() switch
    {
        "cl" => DesignObjective.Lift,
        "cd" => DesignObjective.Drag,
        "cm" => DesignObjective.Moment,
        "ld" => DesignObjective.LiftToDrag,
        _ => throw new ArgumentException("Величина: cl, cd, cm или ld"),
    };
}
