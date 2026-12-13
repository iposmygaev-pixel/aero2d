using System.Text;

namespace Aero2D.Core.Case;

public enum JobState { Waiting, Running, Done, Failed, Cancelled }

/// <summary>
/// Задание очереди: сценарий команд пакетного режима. Для проекта *.a2d сценарий — «open ФАЙЛ» и заданные
/// команды (по умолчанию — расчёт заданного в проекте числа итераций и сохранение в тот же файл).
/// </summary>
public sealed class Job
{
    private static int _next;

    public int Id { get; } = Interlocked.Increment(ref _next);
    public string Title { get; init; } = "";
    /// <summary>Текст сценария (строки команд, см. <see cref="BatchRunner"/>).</summary>
    public string Script { get; init; } = "";
    /// <summary>Файл проекта, который задание обновляет (для «Открыть результат»), если он известен.</summary>
    public string? ResultFile { get; init; }
    /// <summary>Папка, от которой считаются относительные пути сценария.</summary>
    public string BaseDirectory { get; init; } = Environment.CurrentDirectory;
    public JobState State { get; internal set; } = JobState.Waiting;
    public DateTime? Started { get; internal set; }
    public DateTime? Finished { get; internal set; }
    public string? Error { get; internal set; }
    /// <summary>Журнал задания.</summary>
    public string Log { get { lock (_log) return _log.ToString(); } }
    internal readonly StringBuilder _log = new();
    internal CancellationTokenSource? Cts;

    internal void Write(string s) { lock (_log) _log.AppendLine(s); }

    /// <summary>Длительность (до текущего момента, если задание идёт).</summary>
    public TimeSpan? Duration => Started is { } s ? (Finished ?? DateTime.Now) - s : null;

    /// <summary>Задание из файла сценария *.txt.</summary>
    public static Job FromScript(string path) => new()
    {
        Title = Path.GetFileName(path),
        Script = File.ReadAllText(path),
        BaseDirectory = Path.GetDirectoryName(Path.GetFullPath(path)) ?? Environment.CurrentDirectory,
    };

    /// <summary>
    /// Задание для проекта: открыть, выполнить команды (по умолчанию — «run» и сохранение в тот же файл).
    /// Сетка строится, если её нет в файле.
    /// </summary>
    public static Job FromProject(string path, string? commands = null)
    {
        var full = Path.GetFullPath(path);
        var cmds = string.IsNullOrWhiteSpace(commands) ? $"run\nsave \"{full}\"" : commands.Replace(";", "\n");
        return new Job
        {
            Title = Path.GetFileName(path),
            Script = $"open \"{full}\"\nmesh auto\n{cmds}",
            ResultFile = full,
            BaseDirectory = Path.GetDirectoryName(full) ?? Environment.CurrentDirectory,
        };
    }

    public override string ToString() => $"#{Id} {Title} — {State}";
}

/// <summary>
/// Очередь заданий: сценарии пакетного режима выполняются по одному в фоновом потоке. Пока идёт очередь,
/// в программе можно работать с другим проектом. Задания можно добавлять в любой момент, отменять и убирать.
/// </summary>
public sealed class JobQueue
{
    private readonly List<Job> _jobs = new();
    private readonly object _lock = new();
    private Task? _worker;

    /// <summary>Каталог примеров для команды example (как у <see cref="BatchRunner.ExamplesDirectory"/>).</summary>
    public string? ExamplesDirectory { get; set; }

    /// <summary>Изменилось состояние задания (вызывается из фонового потока).</summary>
    public event Action<Job>? Changed;

    public IReadOnlyList<Job> Jobs { get { lock (_lock) return _jobs.ToList(); } }

    public bool IsRunning { get { lock (_lock) return _worker is { IsCompleted: false }; } }

    /// <summary>Добавить задание; очередь запускается сама.</summary>
    public Job Add(Job job)
    {
        lock (_lock)
        {
            _jobs.Add(job);
            if (_worker is null or { IsCompleted: true }) _worker = Task.Run(Work);
        }
        Changed?.Invoke(job);
        return job;
    }

    /// <summary>Отменить задание: ожидающее не запустится, идущее остановится в ближайшей проверке.</summary>
    public void Cancel(Job job)
    {
        lock (_lock)
        {
            if (job.State == JobState.Waiting) { job.State = JobState.Cancelled; job.Write("Отменено до запуска"); }
            else job.Cts?.Cancel();
        }
        Changed?.Invoke(job);
    }

    /// <summary>Отменить всё.</summary>
    public void CancelAll() { foreach (var j in Jobs) if (j.State is JobState.Waiting or JobState.Running) Cancel(j); }

    /// <summary>Убрать завершённые задания из списка.</summary>
    public void ClearFinished()
    {
        lock (_lock) _jobs.RemoveAll(j => j.State is JobState.Done or JobState.Failed or JobState.Cancelled);
    }

    /// <summary>Дождаться окончания очереди (для тестов и пакетного режима).</summary>
    public Task WhenIdle() { lock (_lock) return _worker ?? Task.CompletedTask; }

    private void Work()
    {
        while (true)
        {
            Job? job;
            lock (_lock)
            {
                job = _jobs.FirstOrDefault(j => j.State == JobState.Waiting);
                if (job == null) return;
                job.State = JobState.Running;
                job.Started = DateTime.Now;
                job.Cts = new CancellationTokenSource();
            }
            Changed?.Invoke(job);
            Run(job);
            lock (_lock) { job.Cts?.Dispose(); job.Cts = null; } // отмена после окончания — без действия
            job.Finished = DateTime.Now;
            Changed?.Invoke(job);
        }
    }

    private void Run(Job job)
    {
        var runner = new BatchRunner(job.Write)
        {
            BaseDirectory = job.BaseDirectory, ExamplesDirectory = ExamplesDirectory, Cancellation = job.Cts!.Token,
        };
        try
        {
            runner.RunScript(job.Script);
            job.State = job.Cts.IsCancellationRequested ? JobState.Cancelled : JobState.Done;
        }
        catch (Exception ex) when (job.Cts.IsCancellationRequested && ex is OperationCanceledException or BatchException { InnerException: OperationCanceledException })
        {
            job.State = JobState.Cancelled;
        }
        catch (Exception ex)
        {
            job.State = JobState.Failed;
            job.Error = ex.Message;
            job.Write("ОШИБКА: " + ex.Message);
        }
        if (job.State == JobState.Cancelled) job.Write("Задание отменено");
    }
}
