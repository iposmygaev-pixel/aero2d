using System.Text.RegularExpressions;
using Aero2D.App.Services;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.LogicalTree;
using Xunit;
using Xunit.Abstractions;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 24: английский интерфейс без русских строк — на всех страницах, в ленте, журнале и строке состояния.</summary>
public class EnglishCoverageTests(ITestOutputHelper output)
{
    private static readonly Regex Cyr = new("[А-Яа-яЁё]");

    /// <summary>Все подписи под элементом: текст, кнопки, флажки, списки, подсказки.</summary>
    internal static IEnumerable<string> Texts(ILogical root)
    {
        foreach (var c in root.GetSelfAndLogicalDescendants())
        {
            switch (c)
            {
                case TextBlock { Text: { } t }: yield return t; break;
                case ContentControl { Content: string s }: yield return s; break;
                case Avalonia.Controls.Primitives.HeaderedContentControl { Header: string h }: yield return h; break;
                case ComboBox cb:
                    foreach (var it in cb.Items) if (it is string si) yield return si; else if (it is ContentControl { Content: string sc }) yield return sc;
                    break;
                case TextBox { Watermark: { } wm }: yield return wm; break;
            }
            if (c is Control ctl && ToolTip.GetTip(ctl) is string tip) yield return tip;
        }
    }

    /// <summary>Подписи, которые виды рисуют сами: заголовки графики и графиков, оси, легенда (переводятся при отрисовке).</summary>
    internal static IEnumerable<string> DrawnTexts(MainWindow w)
    {
        var g = w.GraphicsControl;
        var raw = new List<string> { g.Title, g.Subtitle };
        foreach (var pl in w.AllPlots)
        {
            raw.Add(pl.Title); raw.Add(pl.XLabel); raw.Add(pl.YLabel);
            raw.AddRange(pl.Series.Select(s => s.Name));
        }
        return raw.Where(t => !string.IsNullOrEmpty(t)).Select(Loc.T);
    }

    /// <summary>Пройти шаблоны и страницы в английском интерфейсе; вернуть строки с кириллицей.</summary>
    internal static async Task<SortedSet<string>> Collect(bool includeLog)
    {
        var found = new SortedSet<string>(StringComparer.Ordinal);
        Loc.English = true;
        try
        {
            var w = WindowTests.Create();
            var logs = new List<string>();
            void Grab(IEnumerable<string> texts) { foreach (var t in texts) foreach (var line in t.Split('\n')) if (Cyr.IsMatch(line)) found.Add(line.Trim()); }
            Grab(Texts(w));
            foreach (var (_, b) in w.RibbonControl.Commands()) Grab(Texts(b));
            async Task Visit(params string[] cmds)
            {
                // новое окно: смена шаблона в изменённом проекте спросила бы о сохранении
                logs.Add(w.ConsoleLog);
                w.Close();
                w = WindowTests.Create();
                if (cmds.Length > 0) await Run(w, cmds[0]);
                var p = w.CurrentProject;
                Coarse(p);
                p.Series.IterationsPerPoint = 20; p.PolarSettings.IterationsPerPoint = 20;
                p.OptimizationSettings.FlowIterations = 20; p.OptimizationSettings.BumpsPerSide = 2;
                p.HighLiftOptimizationSettings.FlowIterations = 20;
                await Run(w, cmds.Skip(1).ToArray());
                foreach (var tag in w.OutlineTags())
                {
                    w.Open(tag);
                    Grab(Texts(w.TaskPanelControl));
                    Grab(new[] { w.TaskTitleText, w.StatusLine });
                    Grab(DrawnTexts(w));
                }
                Grab(w.OutlineTips());
            }
            await Visit();
            await Visit("template subsonic", "mesh", "it 30");
            await Visit("template subsonic", "mesh", "it 30", "forces", "panel", "help", "template", "example", "massflow", "cp", "heat",
                "polar -2 2 2", "series mach 0.3 0.4 0.1", "sensitivity cd", "optimize 1 cd", "apply-shape", "line 0 0 1 1", "stream 5", "vectors", "contour p",
                "adapt gradient p 10", "adapt gradient p 10 coarsen", "adapt reset", "adapt reset", "queue", "autosave", "compare off", "exp clear", "undo", "redo", "fit", "foo",
                "hotkey", "hotkey mesh F5", "hotkey bogus F2", "theme", "theme light");
            await Visit("template transonic", "mesh", "it 20", "adapt shock 5");
            await Visit("template rans-sa", "mesh", "it 5");
            await Visit("template flap1", "optimize-flap 1 flap");
            await Visit("template slat");
            await Visit("template multi");
            await Visit("template cylinder-heat");
            await Visit("template sphere-axi");
            await Visit("wizard");
            await Visit("template cylinder-re100");
            await Visit("template cavity");
            await Visit("template pitching");
            await Visit("template pipe-axi");
            await Visit("template plate-transition");
            await Visit("template rans-ke", "mesh", "it 3", "contour epsilon", "set setup.methods.kepsilonsustainingterms false");
            await Visit("template cylinder-heat-inc", "mesh", "it 3", "heat", "contour t");
            await Visit("template cylinder", "set setup.energyequation true");
            await Visit("template rans-sa-wf", "mesh", "it 3", "viscous sst-wf", "viscous ke-std", "viscous ke-rlz", "viscous ke-wf");
            await Visit("template rans-ke-wf", "viscous sa", "viscous transition");
            await Visit("template cavity-natural", "set channel.nx 12", "set channel.ny 12", "mesh", "it 3", "heat", "contour t");
            await Visit("template subsonic", "mesh", "it 3", "calc", "calc cpt = (p0 - p_inf)/q_inf [-]", "calc dp = cpt*q_inf", "calc cpt = dp", "calc del cpt",
                "calc 1x = p", "calc bad = p+", "calc nope", "calc del zzz", "calc vx = u [m/s]", "calc vx = ddx(u)", "calc k2 = k", "contour cpt", "line -1 0.2 2 0.2",
                "probe add p1 0.5 0.2 vmag", "probe add p1 0 0", "probe add far 1e6 0", "probe add bad 0 0 p+", "probe add q", "it 2", "probe", "probe plot",
                "probe plot p1", "probe spectrum p1", "probe del far", "probe del zzz", "probe foo",
                "integrate zone wall p*nx", "integrate zone nowhere", "integrate line -1 -1 -1 1 rho*u", "integrate area 0 -1 1 1 1", "integrate area",
                "integrate foo", "integrate zone wall nx2", "integrate line 0 0 1");
            await Visit("template cylinder-re100", "set setup.unsteady.steps 16", "set setup.unsteady.inneriterations 1", "mesh", "probe add w 3 0.5 v", "it 1",
                "probe spectrum w", "probe plot w", "probe del all", "probe spectrum w");
            await Visit("template cascade", "mesh", "it 3", "cascade", "cascade report", "cascade panel", "panel", "cp", "cascade pitch 0", "cascade foo 1",
                "cascade pitch", "cascade pitch 1.1 inlet 1.2 outlet 1.6", "cascade report", "cascade off", "cascade", "cascade report", "cascade panel", "cascade on");
            await Visit("template flutter", "set setup.unsteady.steps 12", "mesh", "flutter", "aeroelastic", "aeroelastic report",
                "it 2", "aeroelastic report", "aeroelastic mu -1", "aeroelastic foo 1", "aeroelastic mu", "aeroelastic vstar 0.9 max 0.2", "it 30",
                "aeroelastic report", "aeroelastic off", "aeroelastic", "flutter", "aeroelastic on");
            await Visit("template isogai", "set setup.unsteady.steps 2", "mesh", "it 1");
            await Visit("template cht-tube", "mesh", "it 3", "solid", "solid report", "solid foo 1", "solid material wood", "solid k",
                "solid k -1", "solid on zone farfield", "solid off", "solid report", "solid on material copper source 100 cavity off", "it 2");
            await Visit("template cht-cylinder");
            await Visit("template cylinder-heat-inc", "mesh", "solid report", "solid material steel", "solid on", "set setup.energyequation false");
            await Visit("template cascade-euler", "set unstructured.surfacepoints 60", "set unstructured.maxcellsize 0.2", "mesh", "it 2", "cascade report", "set meshkind ogrid", "mesh");
            logs.Add(w.ConsoleLog);
            if (includeLog) Grab(logs);
        }
        finally { Loc.English = false; }
        return found;
    }

    [AvaloniaFact]
    public async Task EnglishUi_HasNoRussianText()
    {
        var s = await Collect(includeLog: true);
        foreach (var line in s) output.WriteLine(line);
        Assert.True(s.Count == 0, $"Строки без перевода ({s.Count}):\n" + string.Join("\n", s.Take(40)));
    }

    [Fact]
    public void Dictionary_EntriesAreEnglishAndConsistent()
    {
        var entries = Loc.Entries();
        Assert.True(entries.Count > 500);
        var ph = new Regex(@"\{(\d)\}");
        foreach (var (ru, en) in entries)
        {
            Assert.False(Cyr.IsMatch(en), $"В переводе кириллица: {en}");
            var a = ph.Matches(ru).Select(m => m.Value).OrderBy(x => x).ToList();
            var b = ph.Matches(en).Select(m => m.Value).OrderBy(x => x).ToList();
            Assert.True(a.SequenceEqual(b), $"Заполнители не совпадают: {ru} → {en}");
        }
        Assert.Equal(entries.Count, entries.Select(e => e.Ru).Distinct().Count());
    }

    [Fact]
    public void Translate_TemplatesSentencesUnitsAndUsage()
    {
        Loc.English = true;
        try
        {
            Assert.Equal("Iterations done: 30", Loc.T("Выполнено итераций: 30"));
            Assert.Equal("Current iteration: 5. The calculation will continue from the current field.",
                Loc.T("Текущая итерация: 5. Расчёт продолжится с текущего поля."));
            // абзац из нескольких предложений: каждое — по словарю, точка в середине восстанавливается
            Assert.Equal("Iterations: 3. Save the project first.", Loc.T("Итераций: 3. Сначала сохраните проект."));
            Assert.Equal("Fx = 25.778 N/m", Loc.T("Fx = 25.778 Н/м"));
            Assert.Equal("11520 cells", Loc.T("11520 яч."));
            Assert.Equal("0.5 m", Loc.T("0.5 м"));
            Assert.Equal("Boundary condition: farfield", Loc.T("Граничное условие: farfield"));
            Assert.Equal("Sensitivity: Cd (red — increase when moved outward)", Loc.T("Чувствительность: Cd (красный — рост при смещении наружу)"));
            Assert.Equal("compare FILE.a2d", Loc.Usage("compare ФАЙЛ.a2d"));
            Assert.Equal("Строка без перевода 12345", Loc.T("Строка без перевода 12345"));
        }
        finally { Loc.English = false; }
        Assert.Equal("Выполнено итераций: 30", Loc.T("Выполнено итераций: 30"));
    }
}
