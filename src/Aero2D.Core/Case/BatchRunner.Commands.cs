using System.Globalization;
using Aero2D.Core.Design;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using static Aero2D.Core.Case.CommandSyntax;

namespace Aero2D.Core.Case;

// Команды сценария. Новая команда — строка Register(…) здесь; справка (help) строится из реестра.
public sealed partial class BatchRunner
{
    private void RegisterCommands()
    {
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
        Register("wizard", "wizard [naca=0012] [mach=0.5] [alpha=2] [re=6e6] [model=inviscid|laminar|sa|sst|transition|ke] [mesh=coarse|medium|fine] [yplus=1]",
            "новый проект мастером: профиль, режим, модель, густота C-сетки", a =>
        {
            var w = ParseWizard(a.Skip(1));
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
        Register("viscous", "viscous inviscid|laminar|sa|sa-wf|sst|sst-wf|transition|ke|ke-std|ke-rlz", "модель вязкости (-wf — пристенные функции)", a =>
        {
            ApplyModel(Project.Setup, Arg(a, 1));
            Changed();
        });
        Register("cfl", "cfl НАЧ [МАКС]", "числа Куранта", a =>
        {
            Project.Setup.Controls.Cfl = Num(a, 1);
            if (a.Length > 2) Project.Setup.Controls.CflMax = Num(a, 2);
        });
        Register("threads", "threads N", "число потоков (0 — все ядра)", a => Project.Setup.Controls.Threads = (int)Num(a, 1));
        Register("iterations", "iterations N", "число итераций по умолчанию", a => Project.IterationsToRun = (int)Num(a, 1));
        Register("run", "run [N]", "расчёт (продолжает текущее поле); при нестационарном — N шагов по времени", a =>
            Run(a.Length > 1 ? (int)Num(a, 1) : Project.Setup.Unsteady.Enabled ? Project.Setup.Unsteady.Steps : Project.IterationsToRun));
        Register("forces", "forces", "отчёт по силам", _ => Say(Reports.Forces(Solver().Forces(), Project.Setup.Reference, Solver().Iteration)));
        Register("heat", "heat", "теплообмен стенок: Q, средние q и T_w, число Нуссельта", _ =>
        {
            var sv = Solver();
            if (!sv.SolvesEnergy || Project.Setup.Viscous == ViscousModel.Inviscid)
                throw new InvalidOperationException("Теплообмен считается для вязкого течения с уравнением энергии");
            Say(Reports.HeatTransfer(sv));
        });
        Register("time", "time off | time dt [ШАГОВ] [ВНУТР]", "нестационарный расчёт: run [N] делает N шагов по времени (по умолчанию — заданное число)", a =>
        {
            var u = Project.Setup.Unsteady;
            if (Arg(a, 1) is "off" or "steady") u.Enabled = false;
            else
            {
                u.Enabled = true; u.TimeStep = Num(a, 1);
                if (a.Length > 2) u.Steps = (int)Num(a, 2);
                if (a.Length > 3) u.InnerIterations = (int)Num(a, 3);
            }
            Say(u.Enabled ? string.Create(Ci, $"Нестационарный расчёт: Δt = {u.TimeStep:G4} с, {u.Steps} шагов, до {u.InnerIterations} внутр. итераций") : "Стационарный расчёт");
        });
        Register("calc", PostCommands.CalcUsage, PostCommands.CalcHelp, a => Say(PostCommands.Calc(Project.Setup, Project.Solver, a)));
        Register("probe", PostCommands.ProbeUsage, PostCommands.ProbeHelp, a => Say(PostCommands.Probe(Project.Setup, Project.Solver, a)));
        Register("integrate", PostCommands.IntegrateUsage, PostCommands.IntegrateHelp, a => Say(PostCommands.Integrate(Solver(), a).ToString()));
        Register("aeroelastic", AeroelasticCommands.Usage, AeroelasticCommands.Help, a => Say(AeroelasticCommands.Run(Project, a, out _)));
        Register("flutter", AeroelasticCommands.FlutterUsage, AeroelasticCommands.FlutterHelp, _ => Say(AeroelasticCommands.Flutter(Project)));
        Register("solid", SolidCommands.Usage, SolidCommands.Help, a => Say(SolidCommands.Run(Project, a, out _)));
        Register("cascade", CascadeCommands.Usage, CascadeCommands.Help, a => Say(CascadeCommands.Run(Project, a, out _)));
        Register("panel", "panel", "панельный метод (для решётки — панельный метод решётки)", a =>
            Say(Project.IsCascade ? CascadeCommands.Run(Project, new[] { "cascade", "panel" }, out _) : Reports.Panel(PanelCase.Run(Project), Project.Panel)));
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
                if (!ApplyOptimizeOption(o, x)) throw new ArgumentException("Неизвестный параметр оптимизации: " + x);
            var r = ShapeOptimizer.Run(Project, o, st => Say(string.Create(Ci, $"  шаг {st.Iteration,3}: Cl = {st.Cl:F5}  Cd = {st.Cd:F6}  t = {st.Thickness:F4}{(st.Accepted ? "" : "  (отклонён)")}")), Say, Cancellation);
            Say(r.Report());
        });
        Register("optimize-flap", "optimize-flap [РАСЧЁТОВ] [cl|ld|cd] [lift] [flap] [gap] [overlap] [slat] [slatgap]", "оптимизация положения закрылка и предкрылка", a =>
        {
            var o = Project.HighLiftOptimizationSettings;
            CommandSyntax.ApplyFlapOptimizeOptions(o, a.Skip(1));
            var r = HighLiftOptimizer.Run(Project, o, null, Say, Cancellation);
            Say(r.Report());
        });
        Register("apply-shape", "apply-shape [cst [СТЕПЕНЬ]]", "перенести оптимизированную форму в геометрию (точками или профилем CST)", a =>
        {
            var r = Project.Optimization ?? throw new InvalidOperationException("Оптимизация формы ещё не выполнялась");
            int order = 0;
            if (a.Length > 1)
            {
                if (!a[1].Equals("cst", StringComparison.OrdinalIgnoreCase)) throw new ArgumentException("apply-shape [cst [СТЕПЕНЬ]]");
                order = a.Length > 2 ? int.Parse(a[2], Ci) : 8;
            }
            Say(ShapeOptimizer.ApplyToGeometry(Project, r, order));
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
            var t = ParseExperimentTarget(Arg(a, 2));
            var lines = ExperimentData.Load(PathArg(a, 1));
            foreach (var l in lines) Project.Experiments.Add(ExperimentCurve.From(l, t));
            Say($"Загружено кривых: {lines.Count}");
        });
        Register("export", "export vtk|csv|hist|probes|solid|wall|polar|series|sensitivity|optimization|flapopt|msh|su2|cgns ФАЙЛ", "экспорт", a => Export(Arg(a, 1).ToLowerInvariant(), PathArg(a, 2)));
        Register("save", "save ФАЙЛ.a2d", "сохранить проект (с сеткой и решением)", a => { var f = PathArg(a, 1); CaseIO.Save(f, Project); Say("Записан " + f); });
        Register("set", "set ПУТЬ ЗНАЧЕНИЕ", "задать параметр проекта, например set structured.surfacepoints 80, set bodies.0.nacacode 2412, set setup.controls.cflmax 200", a =>
        {
            var v = PropertyPath.Set(Project, Arg(a, 1), string.Join(' ', a.Skip(2)));
            Say(a[1] + " = " + v);
        });
        Register("get", "get ПУТЬ", "показать значение параметра проекта", a => Say(a[1] + " = " + PropertyPath.Get(Project, Arg(a, 1))));
        Register("echo", "echo ТЕКСТ", "вывести текст", a => Say(string.Join(' ', a.Skip(1))));
        Register("help", "help", "список команд", _ => Say(Help()));
    }
}
