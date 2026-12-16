using System.Text.Json;

namespace Aero2D.Core.Case;

/// <summary>
/// Отмена/повтор изменений постановки и признак несохранённых изменений.
/// Хранит снимки параметров проекта (JSON без сетки и поля решения). Сетка и решение
/// при отмене не меняются — после отмены изменений геометрии сетку нужно перестроить.
/// </summary>
public sealed class ProjectHistory
{
    private readonly List<string> _undo = new();
    private readonly List<string> _redo = new();
    private string _current = "";
    private string _saved = "";

    /// <summary>Наибольшее число шагов отмены.</summary>
    public int Limit { get; set; } = 100;

    public bool CanUndo => _undo.Count > 0;
    public bool CanRedo => _redo.Count > 0;

    /// <summary>Параметры отличаются от сохранённых (или от исходных для нового проекта).</summary>
    public bool IsDirty(Project p) => Snapshot(p) != _saved;

    public static string Snapshot(Project p) => JsonSerializer.Serialize(p, CaseIO.Options);

    /// <summary>Новый, открытый или сохранённый проект: история очищается, состояние считается сохранённым.</summary>
    public void Reset(Project p)
    {
        _undo.Clear(); _redo.Clear();
        _current = _saved = Snapshot(p);
    }

    /// <summary>Проект сохранён: текущее состояние — сохранённое, история сохраняется.</summary>
    public void MarkSaved(Project p)
    {
        Commit(p);
        _saved = _current;
    }

    /// <summary>Зафиксировать текущее состояние как шаг истории. Возвращает false, если ничего не изменилось.</summary>
    public bool Commit(Project p)
    {
        var s = Snapshot(p);
        if (s == _current) return false;
        _undo.Add(_current);
        if (_undo.Count > Limit) _undo.RemoveAt(0);
        _current = s;
        _redo.Clear();
        return true;
    }

    /// <summary>
    /// Дополнить последний шаг: текущее состояние заменяет зафиксированное, нового шага нет (зависимая правка,
    /// сделанная вслед за правкой пользователя, отменяется вместе с ней).
    /// </summary>
    public void Amend(Project p)
    {
        _current = Snapshot(p);
        _redo.Clear();
    }

    /// <summary>Отменить последний шаг: возвращает восстановленный проект (сетка и решение переносятся из текущего) или null.</summary>
    public Project? Undo(Project p) => Step(p, _undo, _redo);

    /// <summary>Повторить отменённый шаг.</summary>
    public Project? Redo(Project p) => Step(p, _redo, _undo);

    private Project? Step(Project p, List<string> from, List<string> to)
    {
        Commit(p); // несохранённая в истории правка тоже отменяется
        if (from.Count == 0) return null;
        to.Add(_current);
        _current = from[^1];
        from.RemoveAt(from.Count - 1);
        var r = JsonSerializer.Deserialize<Project>(_current, CaseIO.Options)!;
        // результаты сеанса (не входят в снимок) отмена не трогает
        r.Mesh = p.Mesh; r.Solver = p.Solver; r.PanelResult = p.PanelResult;
        r.Optimization = p.Optimization; r.HighLiftOptimization = p.HighLiftOptimization; r.Sensitivity = p.Sensitivity;
        return r;
    }
}
