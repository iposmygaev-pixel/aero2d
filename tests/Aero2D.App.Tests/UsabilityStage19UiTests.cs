using Aero2D.App.Services;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.LogicalTree;
using Avalonia.Threading;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 19 в интерфейсе: мастер, очередь заданий, автосохранение и восстановление, настройки, английский язык.</summary>
public class UsabilityStage19UiTests
{
    private static Button DialogButton(MainWindow w, string text) =>
        Assert.Single(w.OwnedWindows).GetLogicalDescendants().OfType<Button>().First(b => (string?)b.Content == text);

    [AvaloniaFact]
    public async Task Wizard_PageAndCommand()
    {
        var w = WindowTests.Create();
        w.Open("wizard");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Проект: NACA 0012"));
        w.Wizard.NacaCode = "x";
        w.Open("wizard");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("⚠"));
        w.Wizard.NacaCode = "2412"; w.Wizard.Mach = 0.3; w.Wizard.Model = ViscousModel.SpalartAllmaras; w.Wizard.Density = Aero2D.Core.Case.MeshDensity.Coarse;
        await w.CreateFromWizardAsync(false);
        Assert.Equal("2412", w.CurrentProject.Bodies[0].NacaCode);
        Assert.Equal(ViscousModel.SpalartAllmaras, w.CurrentProject.Setup.Viscous);
        Assert.False(w.Dirty);
        // с построением сетки (грубая сетка ради скорости)
        w.Wizard.Model = ViscousModel.Inviscid;
        await Run(w, "wizard naca=0012 mach=0.5 mesh=coarse");
        Assert.Contains("Проект мастера", w.ConsoleLog);
        Assert.Equal(120, w.CurrentProject.Structured.SurfacePoints);
        await Run(w, "wizard");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("за несколько шагов"));
        await Run(w, "wizard model=foo");
        Assert.Contains("ОШИБКА", w.ConsoleLog);
        w.Wizard.Density = Aero2D.Core.Case.MeshDensity.Coarse;
        w.Wizard.NacaCode = "0012";
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Создать и построить сетку"));
        Assert.NotNull(w.CurrentProject.Mesh);
    }

    [AvaloniaFact]
    public async Task Queue_RunsSavedProjectInBackground()
    {
        using var tmp = new TempDir();
        var w = WindowTests.Create();
        w.Dialogs = new FakeDialogs(tmp.Path);
        Coarse(w.CurrentProject);
        w.CurrentProject.IterationsToRun = 4;
        var file = tmp.File("q.a2d");
        await w.SaveAsync(file);
        w.Open("queue");
        Assert.Contains(w.TaskPanelTexts(), t => t == "Очередь пуста.");
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Добавить текущий проект"));
        File.WriteAllText(tmp.File("s.txt"), "echo из сценария");
        await Run(w, "queue add " + tmp.File("s.txt"), "queue add " + tmp.File("nope.a2d"), "queue add", "queue zzz", "queue cancel 999");
        Assert.Contains("Нет файла", w.ConsoleLog);
        Assert.Contains("Нет задания #999", w.ConsoleLog);
        await w.Queue.WhenIdle();
        for (int i = 0; i < 20; i++) { Dispatcher.UIThread.RunJobs(); await Task.Delay(10); }
        Assert.All(w.Queue.Jobs, j => Assert.Equal(JobState.Done, j.State));
        Assert.Equal(4, CaseIO.Load(file).Solver!.Iteration);
        Assert.Contains("Очередь: q.a2d — готово", w.ConsoleLog);
        await Run(w, "queue");
        Assert.Contains("s.txt — готово", w.ConsoleLog);
        Assert.Contains(w.OutlineTags(), t => t == "queue");
        // открыть результат первого задания
        w.Open("queue");
        var list = w.FindControl<Control>("TaskPanel")!.GetLogicalDescendants().OfType<ListBox>().Single();
        list.SelectedIndex = 0;
        Dispatcher.UIThread.RunJobs();
        Assert.True(w.TaskPanelTexts().Contains("Открыть результат"), string.Join("|", w.TaskPanelTexts()));
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Открыть результат"));
        Assert.Equal(4, w.CurrentProject.Solver!.Iteration);
        w.Open("queue");
        await DialogTests.Click(w, DialogTests.TaskButton(w, "Убрать завершённые"));
        Assert.Empty(w.Queue.Jobs);
        await Run(w, "queue clear", "queue cancel");
        WindowTests.AssertNoErrors(w);
    }

    [AvaloniaFact]
    public async Task Autosave_WritesAndRecovers()
    {
        using var tmp = new TempDir();
        var w = WindowTests.Create();
        w.AutosaveService = new Autosave(tmp.File("auto"), "s1");
        Assert.False(await w.AutosaveNow()); // проект не изменён
        await Run(w, "aoa 7", "autosave now");
        Assert.True(File.Exists(w.AutosaveService.ProjectFile));
        await Run(w, "autosave", "autosave x", "autosave 3", "autosave 0");
        Assert.Contains("выключено", w.ConsoleLog);
        Assert.Equal(0, AppSettings.Current.AutosaveMinutes);
        AppSettings.Current.AutosaveMinutes = 5;

        // «сбой»: новое окно видит копию другого сеанса
        var w2 = WindowTests.Create();
        w2.AutosaveService = new Autosave(tmp.File("auto"), "s2");
        var offer = w2.OfferRecoveryAsync();
        Dispatcher.UIThread.RunJobs();
        DialogButton(w2, "Позже").RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        Assert.False(await offer);
        offer = w2.OfferRecoveryAsync();
        Dispatcher.UIThread.RunJobs();
        DialogButton(w2, "Восстановить").RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        for (int i = 0; i < 200 && !offer.IsCompleted; i++) { Dispatcher.UIThread.RunJobs(); await Task.Delay(5); }
        Assert.True(await offer);
        Assert.Equal(7, w2.CurrentProject.Setup.Boundaries[0].FlowAngleDeg);
        Assert.True(w2.Dirty);
        Assert.Empty(w2.AutosaveService.Orphans());

        // «Удалить»
        await w.AutosaveNow();
        offer = w2.OfferRecoveryAsync();
        Dispatcher.UIThread.RunJobs();
        DialogButton(w2, "Удалить").RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        Assert.False(await offer);
        Assert.False(File.Exists(w.AutosaveService.ProjectFile));

        // сохранение проекта удаляет копию
        await w.AutosaveNow();
        await w.SaveAsync(tmp.File("p.a2d"));
        Assert.False(File.Exists(w.AutosaveService.ProjectFile));
        Assert.False(await w.AutosaveNow());
    }

    [AvaloniaFact]
    public async Task Preferences_RecentFiles()
    {
        using var tmp = new TempDir();
        var w = WindowTests.Create();
        AppSettings.Current.RecentFiles.Clear();
        await w.SaveAsync(tmp.File("a.a2d"));
        Assert.Equal(tmp.File("a.a2d"), AppSettings.Current.RecentFiles[0]);
        w.Open("preferences");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Файл настроек"));
        var combo = w.FindControl<Control>("TaskPanel")!.GetLogicalDescendants().OfType<ComboBox>().First();
        combo.SelectedIndex = 1;
        Dispatcher.UIThread.RunJobs();
        Assert.Equal("en", AppSettings.Current.Language);
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("после перезапуска"));
        AppSettings.Current.Language = "ru";
        Assert.Contains(w.RibbonControl.Commands(), c => Ribbon.IconOf(c.Button)?.Kind == "recent");
        Assert.Contains(w.RibbonControl.Commands(), c => Ribbon.IconOf(c.Button)?.Kind == "wizard");
    }

    [AvaloniaFact]
    public void English_RibbonOutlineAndLabels()
    {
        Loc.English = true;
        try
        {
            var w = WindowTests.Create();
            var tabs = w.RibbonControl.Commands().Select(c => c.Tab).Distinct().ToList();
            Assert.Contains("Файл", tabs); // исходные названия для кода
            var texts = w.GetLogicalDescendants().OfType<TextBlock>().Select(t => t.Text).ToList();
            Assert.Contains("Mesh", texts);
            Assert.Contains("Boundary conditions", texts);
            Assert.Contains("Project tree", texts); // подписи из разметки окна
            Assert.Equal("11520 cells", Loc.T("11520 яч."));
            Assert.Equal("Flow angle, °", Loc.Humanize("FlowAngleDeg"));
            w.Open("general");
            Assert.Equal("General settings", w.FindControl<TextBlock>("TaskTitle")!.Text);
            Assert.Equal("Iterations per point", Labels.Prop(typeof(SeriesSettings), "IterationsPerPoint"));
            Assert.Equal("k-ω SST (RANS)", Labels.Enum(ViscousModel.KOmegaSst));
            Assert.Equal("Pressure farfield", Labels.Enum(BcType.PressureFarfield));
            Assert.Equal("Boundary condition: wall", Loc.T("Граничное условие: wall"));
            Assert.Equal("без перевода", Loc.T("без перевода"));
        }
        finally { Loc.English = false; }
        Assert.Equal("Сетка", Loc.T("Сетка"));
        Assert.Equal("Iterations per point", Loc.Humanize("IterationsPerPoint"));
        Assert.Equal("Max CFL", Loc.Humanize("MaxCFL"));
        Assert.Equal("CFL max", Loc.Humanize("CFLMax"));
        Assert.Equal("", Loc.Humanize(""));
    }

    [AvaloniaFact]
    public void English_AllRibbonAndOutlineTitlesTranslated()
    {
        var w = WindowTests.Create();
        var missing = new List<string>();
        foreach (var (tab, b) in w.RibbonControl.Commands())
        {
            if (tab.Length > 0 && !Loc.Has(tab)) missing.Add(tab);
            var tb = b.GetLogicalDescendants().OfType<TextBlock>().FirstOrDefault();
            if (tb?.Text is { Length: > 0 } t && !Loc.Has(t.TrimEnd(' ', '▾'))) missing.Add(t);
        }
        Assert.True(missing.Count == 0, string.Join("|", missing.Distinct()));
    }

    [Fact]
    public void Settings_LoadSaveAndRecent()
    {
        using var tmp = new TempDir();
        var f = tmp.File("s/settings.json");
        Assert.Equal("ru", AppSettings.Load(f).Language);
        var s = new AppSettings { Language = "en", AutosaveMinutes = 2 };
        for (int i = 0; i < 12; i++) s.AddRecent(tmp.File($"p{i}.a2d"));
        s.AddRecent(tmp.File("p3.a2d"));
        Assert.Equal(AppSettings.MaxRecent, s.RecentFiles.Count);
        Assert.Equal(tmp.File("p3.a2d"), s.RecentFiles[0]);
        Assert.True(s.Save(f));
        var b = AppSettings.Load(f);
        Assert.Equal("en", b.Language);
        Assert.Equal(2, b.AutosaveMinutes);
        Assert.Equal(s.RecentFiles, b.RecentFiles);
        File.WriteAllText(f, "{\"Language\":\"xx\",\"AutosaveMinutes\":1000,\"RecentFiles\":null}");
        var c = AppSettings.Load(f);
        Assert.Equal("ru", c.Language);
        Assert.Equal(120, c.AutosaveMinutes);
        Assert.Empty(c.RecentFiles);
        File.WriteAllText(f, "{oops");
        Assert.Equal(5, AppSettings.Load(f).AutosaveMinutes);
        var old = Environment.GetEnvironmentVariable("AERO2D_SETTINGS");
        try
        {
            Environment.SetEnvironmentVariable("AERO2D_SETTINGS", f);
            Assert.Equal(f, AppSettings.DefaultPath());
            Environment.SetEnvironmentVariable("AERO2D_SETTINGS", null);
            Assert.EndsWith("settings.json", AppSettings.DefaultPath());
        }
        finally { Environment.SetEnvironmentVariable("AERO2D_SETTINGS", old); }
    }
}
