using System.Globalization;
using System.Text;
using static Aero2D.Core.Case.CommandSyntax;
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
public sealed partial class BatchRunner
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
        RegisterCommands();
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
        if (Project.Setup.Unsteady.Enabled)
        {
            s.RunUnsteady(n, (k, t) =>
            {
                if (LogEvery > 0 && k % Math.Max(1, LogEvery / 10) == 0) Say(string.Create(Ci, $"    шаг {k,5}  t = {t:G6} с"));
                return true;
            }, Cancellation);
            Say(string.Create(Ci, $"Расчёт: {s.TimeStepIndex} шагов по времени, t = {s.PhysicalTime:G6} с, за {(DateTime.UtcNow - t0).TotalSeconds:F1} с"));
            var fu = s.Forces();
            Say(string.Create(Ci, $"  Cl = {fu.Cl:F5}  Cd = {fu.Cd:F6}  Cm = {fu.Cm:F5}"));
            if (s.AeroelasticStop != null) Say(s.AeroelasticStop);
            if (AeroelasticReports.Response(s, Project.Setup) is { } ar) Say(ar);
            if (ConjugateReports.Results(s) is { } crt) Say(crt);
            return;
        }
        bool conv = s.Run(n, (it, r) => { Progress(0, it, r); return true; }, Cancellation);
        var f = s.Forces();
        string why = string.IsNullOrEmpty(s.StopReason) ? "" : $" ({s.StopReason})";
        Say(string.Create(Ci, $"Расчёт: {s.Iteration} итераций за {(DateTime.UtcNow - t0).TotalSeconds:F1} с, {(conv ? "сошёлся" : "не сошёлся")}{why}"));
        Say(string.Create(Ci, $"  Cl = {f.Cl:F5}  Cd = {f.Cd:F6}  Cm = {f.Cm:F5}"));
        if (ConjugateReports.Results(s) is { } cr) Say(cr);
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
            case "cgns": NeedMesh(); Fields.ExportCgns(path, Project.Mesh!, Project.Solver, Project.Setup); break;
            case "flapopt": File.WriteAllText(path, (Project.HighLiftOptimization ?? throw new InvalidOperationException("оптимизация механизации не выполнялась")).ToCsv(), utf8); break;
            case "vtk": NeedMesh(); Fields.ExportVtk(path, Project.Mesh!, Project.Solver); break;
            case "csv": NeedMesh(); Fields.ExportCellCsv(path, Project.Mesh!, Solver()); break;
            case "hist": Fields.ExportHistoryCsv(path, Solver()); break;
            case "probes": File.WriteAllText(path, Solver().Probes.ToCsv(), utf8); break;
            case "solid": File.WriteAllText(path, ConjugateReports.ToCsv(Solver()), utf8); break;
            case "wall": File.WriteAllText(path, PlotData.WallCsv(Solver(), Project.Bodies.Count > 0 ? Project.Bodies[0].Zone : "wall"), utf8); break;
            default: throw new ArgumentException("неизвестный вид экспорта: " + what);
        }
        Say("Записан " + path);
    }
}
