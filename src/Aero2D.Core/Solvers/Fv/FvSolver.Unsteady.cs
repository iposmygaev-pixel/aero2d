using Aero2D.Core.Aeroelastic;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

// Конечно-объёмный решатель: нестационарный расчёт и подвижная система координат.
public sealed partial class FvSolver
{
    private MovingFrame _frame;
    private bool _frameOn;
    /// <summary>Подвижная система координат тела включена (нестационарный расчёт с движением тела).</summary>
    public bool FrameActive => _frameOn;

    /// <summary>Движение тела реализовано для границ «стенка», «дальнее поле», «симметрия» (оба решателя).</summary>
    private void CheckMotionSupported()
    {
        if (Mesh.IsPeriodic)
            throw new NotSupportedException("Движение тела в решётке (с периодическими границами) не поддерживается");
        foreach (var z in Mesh.Zones)
            if (_zone[z.Id] is not (WallBoundary or FarfieldBoundary or SymmetryBoundary))
                throw new NotSupportedException($"Движение тела: зона «{z.Name}» должна быть стенкой, симметрией или дальним полем");
    }
    public MovingFrame Frame => _frame;
    /// <summary>История движения: (время, добавка к углу атаки, °; вертикальное смещение, м).</summary>
    public List<(double Time, double AlphaDeg, double Plunge)> MotionHistory { get; } = new();

    /// <summary>Источник в уравнении импульса подвижной системы: S = −Ω×(ρu), невязка R −= A·S.</summary>
    private void AddFrameSource()
    {
        int nv = NVar; double om = _frame.OmegaZ;
        if (om == 0) return;
        Par.For(_nc, Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                double a = CellVolume[c] * om;
                double ru = W[c * nv + 1], rv = W[c * nv + 2];
                Residual[c * nv + 1] -= a * rv;
                Residual[c * nv + 2] += a * ru;
            }
        }, 2048);
    }

    // ================= нестационарный расчёт (двойной шаг по времени) =================

    private double[]? _wn, _wnm1;
    private double _dtPhys, _c0, _c1, _c2;

    /// <summary>Физическое время, с.</summary>
    public double PhysicalTime { get; private set; }
    /// <summary>Номер выполненного шага по физическому времени.</summary>
    public int TimeStepIndex { get; private set; }
    /// <summary>История сил по физическому времени: (t, силы, число внутренних итераций).</summary>
    public List<(double Time, ForceCoefficients Forces, int Inner)> TimeHistory { get; } = new();
    /// <summary>Идёт нестационарный расчёт (в невязку входит производная по физическому времени).</summary>
    public bool IsUnsteady => _wn != null;

    /// <summary>
    /// Слагаемое A·(c0·W + c1·Wⁿ + c2·Wⁿ⁻¹)/Δt. Для несжимаемой модели (искусственная сжимаемость)
    /// уравнение неразрывности производной по физическому времени не содержит.
    /// </summary>
    private void AddPhysicalTimeTerm()
    {
        int nv = NVar, k0 = Flow.IsCompressible ? 0 : 1;
        for (int c = 0; c < _nc; c++)
        {
            double a = CellVolume[c] / _dtPhys;
            for (int k = k0; k < nv; k++)
            {
                int i = c * nv + k;
                double t = _c0 * W[i] + _c1 * _wn![i] + (_c2 != 0 ? _c2 * _wnm1![i] : 0);
                Residual[i] += a * t;
            }
        }
    }

    /// <summary>
    /// Один шаг по физическому времени: внутренние итерации по псевдовремени до уменьшения невязки
    /// в 1/InnerTolerance раз или до InnerIterations. Возвращает число внутренних итераций.
    /// </summary>
    public int AdvanceTime(CancellationToken ct = default)
    {
        var u = Setup.Unsteady;
        _dtPhys = u.TimeStep;
        if (_wn == null) { _wn = (double[])W.Clone(); }
        else
        {
            _wnm1 ??= new double[W.Length];
            Array.Copy(_wn, _wnm1, W.Length);
            Array.Copy(W, _wn, W.Length);
        }
        bool bdf2 = u.Order == TimeOrder.SecondOrder && TimeStepIndex > 0;
        if (Setup.Motion.Enabled)
        {
            CheckMotionSupported();
            // положение и скорость тела — на новом временном слое
            _frame = MovingFrame.At(Setup.Motion, PhysicalTime + _dtPhys);
            _frameOn = true;
        }
        else if (Setup.Aeroelastic.Enabled)
        {
            CheckMotionSupported();
            _structure ??= CreateStructure();
            _structure.Begin(_dtPhys, u.Order == TimeOrder.SecondOrder);
            _frame = StructureFrame();
            _frameOn = true;
        }
        else _frameOn = false;
        if (!bdf2) { _c0 = 1; _c1 = -1; _c2 = 0; }
        else { _c0 = 1.5; _c1 = -2; _c2 = 0.5; }
        ForgetLastStep();
        double first = double.NaN;
        int it = 0;
        for (; it < Math.Max(1, u.InnerIterations); it++)
        {
            if (ct.IsCancellationRequested) break;
            var r = Iterate();
            if (!r.All(double.IsFinite) || W.Any(x => !double.IsFinite(x)))
                throw new InvalidOperationException("Решение разошлось. Уменьшите шаг по времени или CFL.");
            if (_frameOn && _structure != null && Setup.Aeroelastic.Enabled) UpdateStructure();
            double sum = 0; foreach (var x in r) sum += x;
            if (double.IsNaN(first)) first = sum;
            else if (sum <= u.InnerTolerance * first) { it++; break; }
        }
        if (_frameOn && _structure != null && Setup.Aeroelastic.Enabled)
        {
            UpdateStructure();
            _structure.Accept();
            var (l, m) = SectionLoads();
            AeroelasticHistory.Add(new AeroelasticSample(PhysicalTime + _dtPhys, _structure.H, _structure.Alpha, l - _load0.L, m - _load0.M));
            if (!double.IsFinite(_structure.H) || !double.IsFinite(_structure.Alpha))
                throw new InvalidOperationException("Аэроупругий расчёт разошёлся. Уменьшите шаг по времени.");
            double lim = Setup.Aeroelastic.MaxPitchDeg;
            if (lim > 0 && Math.Abs(_structure.Alpha) * 180 / Math.PI > lim)
                AeroelasticStop = string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"Угол кручения превысил {lim:G3}° (t = {PhysicalTime + _dtPhys:G4} с): колебания растут — флаттер. Расчёт остановлен.");
        }
        TimeStepIndex++;
        PhysicalTime += _dtPhys;
        TimeHistory.Add((PhysicalTime, Forces(), it));
        Probes.Record(this, PhysicalTime, byTime: true);
        if (_frameOn) MotionHistory.Add((PhysicalTime, _frame.Angle * 180 / Math.PI,
            Setup.Motion.Enabled ? Setup.Motion.Plunge(PhysicalTime) : _structure?.H ?? 0));
        return it;
    }

    /// <summary>Нестационарный расчёт на steps шагов по времени. callback(шаг, время) → false — остановка.</summary>
    public bool RunUnsteady(int steps, Func<int, double, bool>? callback = null, CancellationToken ct = default)
    {
        for (int n = 0; n < steps; n++)
        {
            if (ct.IsCancellationRequested) return false;
            AdvanceTime(ct);
            if (callback != null && !callback(TimeStepIndex, PhysicalTime)) return false;
            if (AeroelasticStop != null) return false;
        }
        return true;
    }

    /// <summary>Сбросить нестационарное состояние (следующий шаг начнётся с BDF1 от текущего поля).</summary>
    public void ResetTime()
    {
        _wn = null; _wnm1 = null; PhysicalTime = 0; TimeStepIndex = 0; TimeHistory.Clear();
        _frameOn = false; _frame = default; MotionHistory.Clear();
        _structure = null; AeroelasticHistory.Clear(); AeroelasticStop = null;
    }

    // ================= аэроупругость: профиль с двумя степенями свободы =================

    private StructuralModel? _structure;
    private (double L, double M) _load0;
    private Vec2 _axis;

    /// <summary>Отсчёт аэроупругого отклика: время, изгиб h (м, вверх), кручение α (рад, нос вверх), нагрузки L, M (Н/м, Н·м/м).</summary>
    public readonly record struct AeroelasticSample(double Time, double H, double Alpha, double Lift, double Moment);
    /// <summary>История аэроупругого расчёта (нагрузки — за вычетом начальных, если они вычитаются).</summary>
    public List<AeroelasticSample> AeroelasticHistory { get; } = new();
    /// <summary>Причина остановки аэроупругого расчёта (превышен предельный угол кручения), null — нет.</summary>
    public string? AeroelasticStop { get; private set; }
    /// <summary>Модель конструкции аэроупругого расчёта (null — ещё не начат).</summary>
    public StructuralModel? Structure => _structure;
    /// <summary>Упругая ось в координатах сетки.</summary>
    public Vec2 ElasticAxisPoint => _axis;

    private StructuralModel CreateStructure()
    {
        var ae = Setup.Aeroelastic; var rf = Setup.Reference;
        var sec = ae.Dimensional(rf.Density, rf.Velocity, rf.Length);
        _axis = ae.AxisPoint(rf.MomentCenter, rf.Length);
        _frameOn = false; // нагрузки начального состояния — в неподвижной системе
        _load0 = ae.SubtractInitialLoads ? SectionLoads() : (0, 0);
        return new StructuralModel(sec, 0, 0, ae.InitialPlunge * sec.B * sec.OmegaH, ae.InitialPitchDeg * Math.PI / 180 * sec.OmegaA);
    }

    /// <summary>Подвижная система по текущему приближению положения конструкции на новом слое.</summary>
    private MovingFrame StructureFrame()
    {
        var st = _structure!;
        double a = st.Alpha, hd = st.HDot;
        return new MovingFrame(a, -st.AlphaDot, new Vec2(-Math.Sin(a) * hd, Math.Cos(a) * hd), _axis);
    }

    private void UpdateStructure()
    {
        var (l, m) = SectionLoads();
        _structure!.Solve(l - _load0.L, m - _load0.M);
        _frame = StructureFrame();
    }

    /// <summary>
    /// Аэродинамические нагрузки на сечение: вертикальная (по оси y сетки в неподвижной системе) сила L, Н/м, и момент
    /// относительно упругой оси M (нос вверх), Н·м/м.
    /// </summary>
    public (double L, double M) SectionLoads()
    {
        double fx = 0, fy = 0, mz = 0; int nv = NVar;
        foreach (int f in ForceFaces())
        {
            int c = Mesh.Owner[f];
            var (a, b, cx, cy, m) = FaceForce(f, Q.AsSpan(c * nv, nv), Mu[c]);
            fx += a + cx; fy += b + cy; mz += m;
        }
        var d = Setup.Reference.MomentCenter - _axis;
        double mPivot = mz + d.X * fy - d.Y * fx;          // против часовой стрелки
        double ang = _frameOn ? _frame.Angle : 0;
        double lift = -Math.Sin(ang) * fx + Math.Cos(ang) * fy; // базис тела → неподвижный
        return (lift, -mPivot);
    }
}
