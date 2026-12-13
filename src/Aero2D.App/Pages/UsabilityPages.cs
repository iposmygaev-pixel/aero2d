using System.Globalization;
using Aero2D.App.Services;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;
using Avalonia.Threading;

namespace Aero2D.App;

// Мастер новой задачи, очередь заданий, автосохранение и восстановление, настройки программы, последние файлы.
public partial class MainWindow
{
    private readonly WizardSettings _wizard = new();
    private readonly JobQueue _queue = new();
    private Job? _queueSelected;
    private Autosave _autosave = new();
    private DispatcherTimer? _autosaveTimer;
    private bool _autosaving;

    // ======================================================================
    // Мастер новой задачи
    // ======================================================================

    private void PageWizard(string tag)
    {
        TaskTitle.Text = "Мастер новой задачи";
        Note("Обтекание профиля NACA за несколько шагов: задайте профиль, режим и модель течения — мастер подберёт C-сетку " +
             "(высоту первой ячейки — по числу Рейнольдса и y⁺), граничные условия и число итераций. Затем постройте сетку и запустите расчёт.");
        var g = NewGrid();
        g.AddHeader("1. Профиль");
        g.AddObject(_wizard, "NacaCode", "Chord");
        g.AddHeader("2. Режим обтекания");
        g.AddObject(_wizard, "Mach", "AlphaDeg", "Reynolds");
        g.AddHeader("3. Модель и сетка");
        g.AddObject(_wizard, "Model", "Density", "TargetYPlus");
        g.Changed += _ => ShowPage(tag);
        var errs = _wizard.Validate();
        if (errs.Count > 0) Note("⚠ " + string.Join("; ", errs), false);
        else
        {
            double h = TaskWizard.FirstCellHeight(_wizard);
            Note(string.Create(Ci, $"Проект: {TaskWizard.Name(_wizard)}. Высота первой ячейки {h:G3} м") +
                 (_wizard.Model == Aero2D.Core.Solvers.ViscousModel.Inviscid ? " (Re не используется)." : "."));
        }
        var r = Row();
        var create = MakeButton("Создать и построить сетку", () => CreateFromWizard(true), accent: true);
        create.IsEnabled = errs.Count == 0;
        r.Children.Add(create);
        r.Children.Add(MakeButton("Создать проект", () => CreateFromWizard(false)));
    }

    /// <summary>Новый проект по ответам мастера (с вопросом о несохранённых изменениях).</summary>
    private async Task CreateFromWizard(bool mesh)
    {
        if (_busy || !await ConfirmDiscard()) return;
        var p = TaskWizard.Create(_wizard);
        ReplaceProject(p, null);
        Log("Проект мастера: " + p.Name);
        if (mesh) await BuildMesh();
        SelectPage(mesh ? "run" : "geometry");
    }

    // ======================================================================
    // Очередь заданий
    // ======================================================================

    private void InitQueue()
    {
        _queue.ExamplesDirectory = Examples.Folder;
        _queue.Changed += j => Dispatcher.UIThread.Post(() =>
        {
            if (_currentPage == "queue") ShowPage("queue");
            if (j.State is JobState.Done or JobState.Failed or JobState.Cancelled)
                Log($"Очередь: {j.Title} — {StateText(j.State)}" + (j.Error != null ? ": " + j.Error : ""));
            if (_outlineReady) BuildOutline();
        });
    }

    private static string StateText(JobState s) => s switch
    {
        JobState.Waiting => "ждёт", JobState.Running => "идёт", JobState.Done => "готово",
        JobState.Failed => "ошибка", _ => "отменено",
    };

    private string QueueInfo()
    {
        var jobs = _queue.Jobs;
        int waiting = jobs.Count(j => j.State is JobState.Waiting or JobState.Running);
        return waiting > 0 ? $"{waiting} в работе" : jobs.Count > 0 ? $"{jobs.Count} гот." : "";
    }

    private void PageQueue(string tag)
    {
        TaskTitle.Text = "Очередь заданий";
        Note("Расчёты в фоне по одному: проект *.a2d (открыть, построить сетку, если её нет, рассчитать заданное число итераций " +
             "и сохранить в тот же файл) или сценарий пакетного режима *.txt. Пока идёт очередь, можно работать с другим проектом.");
        var r = Row();
        r.Children.Add(MakeButton("Добавить проект…", AddProjectJob));
        r.Children.Add(MakeButton("Добавить сценарий…", AddScriptJob));
        var cur = MakeButton("Добавить текущий проект", AddCurrentJob);
        cur.IsEnabled = _path != null;
        ToolTip.SetTip(cur, Loc.T(_path == null ? "Сначала сохраните проект" : "Сохранить и поставить в очередь " + Path.GetFileName(_path)));
        r.Children.Add(cur);

        var jobs = _queue.Jobs;
        if (jobs.Count == 0) { Note("Очередь пуста."); return; }
        var list = new ListBox { MaxHeight = 220, Margin = new Thickness(0, 6, 0, 0) };
        foreach (var j in jobs)
        {
            var d = j.Duration is { } t ? $"  {t:hh\\:mm\\:ss}" : "";
            list.Items.Add(new ListBoxItem { Content = $"#{j.Id}  {j.Title} — {StateText(j.State)}{d}", Tag = j });
        }
        if (_queueSelected == null || !jobs.Contains(_queueSelected)) _queueSelected = jobs.FirstOrDefault(j => j.State == JobState.Running) ?? jobs[^1];
        list.SelectedIndex = jobs.ToList().IndexOf(_queueSelected);
        list.SelectionChanged += (_, _) =>
        {
            if (list.SelectedItem is ListBoxItem { Tag: Job j } && j != _queueSelected) { _queueSelected = j; ShowPage(tag); }
        };
        TaskPanel.Children.Add(list);
        var r2 = Row();
        r2.Children.Add(MakeButton("Отменить выбранное", () => { if (_queueSelected != null) _queue.Cancel(_queueSelected); }));
        r2.Children.Add(MakeButton("Отменить всё", _queue.CancelAll));
        r2.Children.Add(MakeButton("Убрать завершённые", () => { _queue.ClearFinished(); ShowPage(tag); }));
        if (_queueSelected is { State: JobState.Done, ResultFile: { } rf } && File.Exists(rf))
            Button("Открыть результат", async () => { if (!_busy && await ConfirmDiscard()) await Safe(() => OpenFile(rf)); });
        if (_queueSelected != null) Report(_queueSelected.Log.Length > 0 ? _queueSelected.Log : "(журнал пуст)");
    }

    private async Task AddProjectJob()
    {
        if (await Dialogs.OpenAsync("Проект в очередь", "Проект Aero2D", "*.a2d") is { } f) AddJob(Job.FromProject(f));
    }

    private async Task AddScriptJob()
    {
        if (await Dialogs.OpenAsync("Сценарий в очередь", "Сценарий", "*.txt") is { } f) AddJob(Job.FromScript(f));
    }

    /// <summary>Сохранить текущий проект и поставить его в очередь (расчёт идёт в фоне по копии из файла).</summary>
    private async Task AddCurrentJob()
    {
        if (_path == null) return;
        if (IsDirty()) await SaveTo(_path);
        AddJob(Job.FromProject(_path));
    }

    private void AddJob(Job j)
    {
        _queueSelected = j;
        _queue.Add(j);
        Log("В очередь: " + j.Title);
        SelectPage("queue");
    }

    // ======================================================================
    // Автосохранение и восстановление
    // ======================================================================

    /// <summary>Запустить (или перезапустить с новым интервалом) таймер автосохранения.</summary>
    private void StartAutosaveTimer()
    {
        _autosaveTimer?.Stop();
        double min = AppSettings.Current.AutosaveMinutes;
        if (!(min > 0)) { _autosaveTimer = null; return; }
        _autosaveTimer = new DispatcherTimer { Interval = TimeSpan.FromMinutes(min) };
        _autosaveTimer.Tick += async (_, _) => await AutosaveNow();
        _autosaveTimer.Start();
    }

    /// <summary>
    /// Записать копию несохранённого проекта (пропускается во время расчёта: поле решения меняется).
    /// Чистый проект копии не требует — старая копия удаляется.
    /// </summary>
    internal async Task<bool> AutosaveNow()
    {
        if (_busy || _autosaving) return false;
        if (!IsDirty()) { TryClearAutosave(); return false; }
        _autosaving = true;
        try
        {
            var p = _p; var path = _path;
            await Task.Run(() => _autosave.Write(p, path));
            SetStatus("Автосохранение " + DateTime.Now.ToString("HH:mm", Ci));
            return true;
        }
        catch (Exception ex) { Log("Автосохранение не удалось: " + ex.Message); return false; }
        finally { _autosaving = false; }
    }

    private void TryClearAutosave()
    {
        try { _autosave.Clear(); }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException) { }
    }

    /// <summary>
    /// Предложить восстановить проекты, оставшиеся после аварийного завершения. true — проект восстановлен.
    /// </summary>
    internal async Task<bool> OfferRecovery()
    {
        List<AutosaveEntry> orphans;
        try { orphans = _autosave.Orphans(); }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException) { return false; }
        foreach (var e in orphans)
        {
            var when = e.Time.ToString("dd.MM.yyyy HH:mm", Ci);
            int a = await Ask("Восстановление проекта",
                $"Программа была закрыта без сохранения проекта «{e.ProjectName}» ({when}" +
                (e.OriginalPath != null ? ", файл " + Path.GetFileName(e.OriginalPath) : "") + "). Восстановить последнюю автокопию?",
                "Восстановить", "Удалить", "Позже");
            if (a == 1) { Autosave.Delete(e.File); continue; }
            if (a != 0) continue;
            await OpenFile(e.File);
            _path = e.OriginalPath;
            Autosave.Delete(e.File);
            _forceDirty = true; // восстановленный проект считается несохранённым
            UpdateTitle();
            Log($"Восстановлен проект «{e.ProjectName}» из автокопии {when}. Сохраните его (Ctrl+S).");
            return true;
        }
        return false;
    }

    // ======================================================================
    // Последние файлы и настройки программы
    // ======================================================================

    private void RememberRecent(string path)
    {
        if (path.StartsWith(_autosave.Directory, StringComparison.Ordinal)) return;
        if (Examples.Folder is { } ex && path.StartsWith(ex, StringComparison.Ordinal)) return;
        AppSettings.Current.AddRecent(path);
        SaveSettings();
    }

    private void SaveSettings()
    {
        if (Program.PersistSettings) AppSettings.Current.Save();
    }

    private IEnumerable<(string, string?, Action)> RecentMenu()
    {
        var files = AppSettings.Current.RecentFiles.Where(File.Exists).ToList();
        if (files.Count == 0) return new (string, string?, Action)[] { ("(список пуст)", null, () => { }) };
        return files.Select(f => (Path.GetFileName(f), (string?)f, (Action)(async () =>
        {
            if (!_busy && await ConfirmDiscard()) await Safe(() => OpenFile(f));
        })));
    }

    private static readonly string[] LanguageNames = { "Русский", "English" };

    private void PagePreferences(string tag)
    {
        TaskTitle.Text = "Параметры программы";
        var s = AppSettings.Current;
        var g = NewGrid();
        Combo(g, "Язык интерфейса", LanguageNames, s.Language == "en" ? 1 : 0, i =>
        {
            s.Language = i == 1 ? "en" : "ru";
            SaveSettings();
            ShowPage(tag);
        });
        Combo(g, "Тема", ThemeNames, Math.Max(0, Array.IndexOf(ThemeIds, s.Theme)), i => SetTheme(ThemeIds[i]));
        g.AddObject(s, "AutosaveMinutes");
        g.Changed += _ => { SaveSettings(); StartAutosaveTimer(); };
        bool pending = (s.Language == "en") != Loc.English;
        Note(pending ? "Язык сменится после перезапуска программы." :
             "Язык всего интерфейса: лента, дерево проекта, страницы, пояснения, журнал и графики. Руководство — на русском.", !pending);
        Note("Автосохранение пишет копию несохранённого проекта в " + _autosave.Directory +
             ". После сбоя программа предложит восстановить проект при следующем запуске. Копия удаляется при сохранении и при закрытии.");
        Header("Сочетания клавиш");
        var hk = NewGrid();
        PageHotkeys(hk);
        Note("Клавиша сохраняется при выходе из поля или по Enter. Ctrl и ⌘ (macOS) равноценны; Ctrl+Shift+Z — тоже повтор. " +
             "Пустое поле — действие без клавиши. Команда консоли hotkey показывает и меняет клавиши.");
        Button("Клавиши по умолчанию", () => { s.Hotkeys.Clear(); SaveSettings(); ShowPage(tag); SetStatus("Клавиши — по умолчанию"); });
        Note("Файл настроек: " + AppSettings.DefaultPath());
    }
}
