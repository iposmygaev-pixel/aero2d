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
        Register("mesh", "mesh", "построить сетку", _ =>
        {
            var m = Project.PrepareMesh(); Project.Solver = null;
            Say($"Сетка: {m.CellCount} ячеек, {m.NodeCount} узлов");
        });
        Register("naca", "naca КОД", "профиль NACA первого тела", a => { Project.Bodies[0].Source = BodySource.Naca; Project.Bodies[0].NacaCode = Arg(a, 1); Changed(); });
        Register("aoa", "aoa ГРАД", "угол потока", a => SetFlow(SeriesParameter.AngleOfAttack, Num(a, 1)));
        Register("mach", "mach M", "число Маха", a => SetFlow(SeriesParameter.Mach, Num(a, 1)));
        Register("re", "re ЧИСЛО", "число Рейнольдса (по хорде)", a => SetFlow(SeriesParameter.Reynolds, Num(a, 1)));
        Register("viscous", "viscous inviscid|laminar|sa|sst|transition", "модель вязкости", a =>
        {
            Project.Setup.Viscous = Arg(a, 1).ToLowerInvariant() switch
            {
                "inviscid" or "euler" => ViscousModel.Inviscid,
                "laminar" => ViscousModel.Laminar,
                "sa" => ViscousModel.SpalartAllmaras,
                "sst" => ViscousModel.KOmegaSst,
                "transition" => ViscousModel.TransitionSst,
                var x => throw new ArgumentException("Неизвестная модель: " + x),
            };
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
        Register("export", "export vtk|csv|hist|wall|polar|series|sensitivity|optimization|msh|su2 ФАЙЛ", "экспорт", a => Export(Arg(a, 1).ToLowerInvariant(), PathArg(a, 2)));
        Register("save", "save ФАЙЛ.a2d", "сохранить проект (с сеткой и решением)", a => { var f = PathArg(a, 1); CaseIO.Save(f, Project); Say("Записан " + f); });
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
