using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>
/// Запись кадров нестационарного решения для анимации: консервативные переменные во всех ячейках
/// (одинарная точность) через каждые <see cref="Every"/> шагов по времени. При превышении
/// <see cref="MaxFrames"/> запись прореживается вдвое (каждый второй кадр), а интервал удваивается,
/// так что кадры всегда покрывают весь расчёт с постоянным шагом.
/// </summary>
public sealed class FrameRecorder
{
    public sealed record Frame(int Step, double Time, double AngleDeg, float[] Data);

    private readonly List<Frame> _frames = new();
    private int _cells = -1, _nvar = -1;

    /// <summary>Наибольшее число хранимых кадров.</summary>
    public int MaxFrames { get; set; } = 200;
    /// <summary>Интервал записи, шагов по времени (растёт при прореживании).</summary>
    public int Every { get; private set; } = 1;
    public bool Enabled { get; set; } = true;

    public IReadOnlyList<Frame> Frames => _frames;
    public int Count => _frames.Count;
    /// <summary>Объём памяти, занятой кадрами, байт.</summary>
    public long Bytes => _frames.Sum(f => (long)f.Data.Length * sizeof(float));

    public void Clear() { _frames.Clear(); Every = 1; _cells = -1; _nvar = -1; }

    /// <summary>Записать текущее состояние решателя после шага по времени (вызывается из потока расчёта).</summary>
    public void Record(FvSolver s)
    {
        if (!Enabled) return;
        int step = s.TimeStepIndex;
        if (_cells != s.Mesh.CellCount || _nvar != s.NVar)
        {
            Clear();
            _cells = s.Mesh.CellCount; _nvar = s.NVar;
        }
        if (_frames.Count > 0 && step <= _frames[^1].Step) Clear(); // расчёт начат заново
        if (_cells < 0) { _cells = s.Mesh.CellCount; _nvar = s.NVar; }
        if (step % Every != 0) return;
        var w = s.W;
        var d = new float[w.Length];
        for (int i = 0; i < w.Length; i++) d[i] = (float)w[i];
        double a = s.MotionHistory.Count > 0 ? s.MotionHistory[^1].AlphaDeg : 0;
        _frames.Add(new Frame(step, s.PhysicalTime, a, d));
        while (_frames.Count > Math.Max(MaxFrames, 2))
        {
            // оставить кадры с шагом, кратным удвоенному интервалу
            Every *= 2;
            _frames.RemoveAll(f => f.Step % Every != 0);
        }
    }

    /// <summary>Загрузить кадр в решатель (для показа полей). Текущее состояние нужно сохранить заранее.</summary>
    public void Load(FvSolver s, int index)
    {
        var f = _frames[index];
        var w = new double[f.Data.Length];
        for (int i = 0; i < w.Length; i++) w[i] = f.Data[i];
        s.ImportState(w);
    }
}
