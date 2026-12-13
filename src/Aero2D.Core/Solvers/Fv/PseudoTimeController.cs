namespace Aero2D.Core.Solvers;

/// <summary>
/// Управление псевдовременем стационарного расчёта: адаптация CFL, отклонение шага, откат к лучшему состоянию
/// и заморозка ограничителя при застое невязки. Решатель вызывает <see cref="BeforeStep"/> после вычисления невязки
/// и <see cref="AfterStep"/> после шага; сам контроллер поле не пересчитывает — для возврата к сохранённому состоянию
/// он вызывает <see cref="FvSolver.RestoreState"/>.
/// </summary>
public sealed class PseudoTimeController
{
    /// <summary>Во сколько раз может вырасти суммарная невязка за шаг, прежде чем шаг будет отклонён.</summary>
    public const double RejectGrowth = 3;
    /// <summary>Множитель CFL после отклонённого шага.</summary>
    public const double RejectCflFactor = 0.25;
    /// <summary>Во сколько раз сумма невязок уравнений течения может превысить наименьшую, прежде чем расчёт откатится к лучшему состоянию.</summary>
    public const double RollBackGrowth = 10;
    /// <summary>
    /// Откат — только если сумма невязок течения к тому же выше начального уровня (невязки нормированы на первые итерации):
    /// физический переходный процесс (развитие турбулентности в пограничном слое, сход вихря) поднимает невязку
    /// на порядки над минимумом, но не выше начальной; расходящийся расчёт уходит выше неё.
    /// </summary>
    public const double RollBackLevel = 1;
    /// <summary>Окно (итераций), за которое проверяется застой невязки перед заморозкой ограничителя.</summary>
    public const int FreezeWindow = 50;
    /// <summary>Застой: наименьшая невязка второй половины окна не ниже этой доли наименьшей невязки первой половины.</summary>
    public const double FreezeStallRatio = 0.5;
    /// <summary>
    /// Застой: за окно невязка колеблется не больше чем в столько раз (плато или цикл ограничителя у скачка,
    /// а не сильные колебания при перестройке течения; убывание отсекает <see cref="FreezeStallRatio"/>).
    /// </summary>
    public const double FreezeSpread = 10;

    private readonly FvSolver _s;

    internal PseudoTimeController(FvSolver solver)
    {
        _s = solver;
        Cfl = StartCfl(solver.Setup.Controls);
    }

    /// <summary>Текущее число CFL.</summary>
    public double Cfl { get; private set; }
    /// <summary>Число отклонённых шагов с начала расчёта.</summary>
    public int RejectedSteps { get; private set; }
    /// <summary>Число откатов к лучшему состоянию с начала расчёта.</summary>
    public int RollBacks { get; private set; }
    /// <summary>Ограничитель заморожен: его значения в ячейках не пересчитываются (невязка дифференцируема, Ньютон сходится).</summary>
    public bool LimiterFrozen { get; private set; }
    /// <summary>Итерация, на которой ограничитель был заморожен последний раз (−1 — не замораживался).</summary>
    public int LimiterFrozenAt { get; private set; } = -1;

    // отклонение шага
    private double[]? _wBackup;
    private bool _backupSecond;
    private int _backupDiscretization;
    private double _prevResSum = double.NaN;
    /// <summary>Временный потолок CFL после отклонения шага: растёт на 2 % за итерацию до наибольшего.</summary>
    private double _cflCeiling = double.PositiveInfinity;
    // откат к лучшему состоянию
    private double[]? _wBest;
    private double _bestSum, _bestCfl;
    private bool _bestSecond;
    /// <summary>Номер дискретизации: меняется при заморозке и размораживании ограничителя (невязки до и после несравнимы).</summary>
    private int _discretization, _bestDiscretization;
    // заморозка ограничителя
    // уровень, ниже которого разрешена заморозка: NaN — из настроек (FreezeLimiterBelow), после неудачной заморозки — на порядок ниже
    private double _freezeLevel, _freezeAllowedBelow = double.NaN;
    private int _guardsAtFreeze, _freezeCheckFrom;
    // наименьшая невязка течения (второй порядок) с начала проверки заморозки
    private double _minSinceCheck = double.MaxValue;
    /// <summary>
    /// Застой выше порога заморозки тоже считается «дрожанием» ограничителя, если невязка уже опускалась
    /// в столько раз ниже порога: решение почти сошлось, а потом ограничитель у скачка или у кромки вошёл в цикл.
    /// </summary>
    public const double FreezeAfterDrop = 100;

    /// <summary>Отклонение шагов и откат — для стационарного неявного расчёта (Ньютон–Крылов) после первых итераций.</summary>
    private bool Active => _s.Integrator is NewtonKrylovIntegrator && _s.IsSteady && _s.NormsReady;

    /// <summary>Начальный CFL: заданный, но не больше наибольшего (наибольший — ограничение сверху с первого шага).</summary>
    internal static double StartCfl(SolutionControls c) => Math.Min(c.Cfl, c.CflMax);

    /// <summary>Новый расчёт: начальный CFL, счётчики и история шагов сброшены.</summary>
    public void Reset()
    {
        Cfl = StartCfl(_s.Setup.Controls);
        RejectedSteps = 0; RollBacks = 0; LimiterFrozenAt = -1; _freezeAllowedBelow = double.NaN; _minSinceCheck = double.MaxValue;
        _prevResSum = double.NaN;
        Forget();
    }

    /// <summary>Поле задано извне или начат новый шаг по физическому времени — предыдущий шаг не с чем сравнивать.</summary>
    public void Forget()
    {
        _wBackup = null; _wBest = null; _cflCeiling = double.PositiveInfinity; _prevResSum = double.NaN;
        Unfreeze();
    }

    /// <summary>
    /// Перед шагом (невязка текущего поля уже вычислена): при необходимости отклонить предыдущий шаг или откатиться
    /// к лучшему состоянию (возвращаются невязки восстановленного поля), запомнить лучшее и резервное состояние.
    /// </summary>
    public double[] BeforeStep(double[] scaled, bool second)
    {
        if (ShouldReject(scaled, second))
        {
            // Отклонение шага: невязка после шага выросла слишком сильно — возврат к состоянию до шага и повтор с меньшим CFL.
            scaled = _s.RestoreState(_wBackup!, second);
            Cfl = Math.Max(_s.Setup.Controls.Cfl * 0.1, Cfl * RejectCflFactor);
            _cflCeiling = Cfl;
            RejectedSteps++;
        }
        else if (ShouldRollBack(scaled, second))
        {
            // Откат: невязка медленно (по шагам меньше чем в RejectGrowth раз), но далеко ушла вверх от наименьшей —
            // возврат к состоянию с наименьшей невязкой и CFL вчетверо меньше, чем тогда.
            scaled = _s.RestoreState(_wBest!, second);
            Cfl = Math.Max(_s.Setup.Controls.Cfl * 0.1, _bestCfl * RejectCflFactor);
            _bestCfl = Cfl;
            // опорный уровень — фактическая невязка восстановленного состояния: повторный откат возможен,
            // только если расчёт снова уйдёт от него вверх
            _bestSum = FlowSum(scaled);
            _cflCeiling = Cfl;
            RollBacks++;
        }
        RememberBest(scaled, second);
        if (Active)
        {
            _wBackup ??= new double[_s.W.Length];
            Array.Copy(_s.W, _wBackup, _wBackup.Length);
            _backupSecond = second;
            _backupDiscretization = _discretization;
        }
        return scaled;
    }

    /// <summary>После шага (невязки шага уже в истории): адаптация CFL и заморозка ограничителя.</summary>
    public void AfterStep(double[] scaled, bool second)
    {
        AdaptCfl(scaled);
        UpdateLimiterFreeze(scaled, second);
    }

    private bool ShouldReject(double[] scaled, bool second)
    {
        if (!Active || _wBackup == null || second != _backupSecond || _backupDiscretization != _discretization
            || double.IsNaN(_prevResSum)) return false;
        double sum = Sum(scaled);
        return !double.IsFinite(sum) || sum > RejectGrowth * _prevResSum;
    }

    private bool ShouldRollBack(double[] scaled, bool second)
    {
        if (!Active || _wBest == null || second != _bestSecond || _bestDiscretization != _discretization) return false;
        double sum = FlowSum(scaled);
        return !double.IsFinite(sum) || (sum > RollBackGrowth * _bestSum && sum > RollBackLevel);
    }

    /// <summary>Запомнить состояние, если его невязка наименьшая с начала расчёта (или с перехода ко второму порядку).</summary>
    private void RememberBest(double[] scaled, bool second)
    {
        if (!Active) return;
        double sum = FlowSum(scaled);
        if (!double.IsFinite(sum)) return;
        if (_wBest != null && second == _bestSecond && _bestDiscretization == _discretization && sum >= _bestSum) return;
        _wBest ??= new double[_s.W.Length];
        Array.Copy(_s.W, _wBest, _wBest.Length);
        _bestSum = sum; _bestCfl = Cfl; _bestSecond = second; _bestDiscretization = _discretization;
    }

    /// <summary>
    /// Адаптивный CFL: рост с множителем CflRamp, пока невязка не растёт; при росте суммарной невязки
    /// более чем в 1.5 раза за итерацию CFL уменьшается вдвое (не ниже начального/10).
    /// Для метода Ньютона–Крылова CFL ограничивается и сходимостью линейного решателя: если GMRES почти не снизил
    /// невязку системы (меньше чем на 10 %), шаг слишком велик для предобуславливателя — CFL уменьшается.
    /// </summary>
    private void AdaptCfl(double[] scaled)
    {
        double sum = Sum(scaled);
        var ctl = _s.Setup.Controls;
        double lin = _s.LastLinearResidual;
        if (!double.IsNaN(_prevResSum) && sum > 1.5 * _prevResSum)
            Cfl = Math.Max(ctl.Cfl * 0.1, Cfl * 0.5);
        else if (lin > 0.9)
            Cfl = Math.Max(ctl.Cfl * 0.1, Cfl * 0.7);
        else
        {
            if (!double.IsPositiveInfinity(_cflCeiling)) _cflCeiling = _cflCeiling >= ctl.CflMax ? double.PositiveInfinity : _cflCeiling * 1.02;
            Cfl = Math.Min(Math.Min(ctl.CflMax, _cflCeiling), Cfl * ctl.CflRamp);
        }
        _prevResSum = sum;
    }

    private void Unfreeze()
    {
        if (LimiterFrozen) _discretization++;
        LimiterFrozen = false; _freezeCheckFrom = _s.Iteration; _freezeAllowedBelow = double.NaN; _minSinceCheck = double.MaxValue;
    }

    /// <summary>
    /// Ограничитель (Венкатакришнан, Барт) — недифференцируемая функция решения: у скачков его значения «переключаются»
    /// от итерации к итерации, и невязка застывает на уровне 1e-3…1e-2, хотя линейная система решается точно.
    /// При застое в стационарном расчёте второго порядка значения ограничителя фиксируются: дискретизация становится
    /// гладкой, и метод Ньютона сходится до машинной точности. Если невязка затем выросла в 10 раз или шаг был
    /// отклонён (сменился режим течения), ограничитель снова пересчитывается.
    /// </summary>
    private void UpdateLimiterFreeze(double[] scaled, bool second)
    {
        var m = _s.Setup.Methods;
        bool allowed = m.FreezeLimiter && second && _s.IsSteady && m.Limiter != LimiterKind.None;
        if (!allowed) { if (LimiterFrozen) Unfreeze(); return; }
        double r = FlowMax(scaled);
        if (LimiterFrozen)
        {
            // замороженная дискретизация неустойчива (ограничитель зафиксирован далеко от решения): снова пересчитывать,
            // следующая заморозка — только на порядок ниже
            if (!double.IsFinite(r) || r > 10 * _freezeLevel || RejectedSteps + RollBacks > _guardsAtFreeze)
            {
                double level = _freezeLevel;
                Unfreeze();
                _freezeAllowedBelow = 0.1 * level;
            }
            return;
        }
        var history = _s.ResidualHistory;
        int n = history.Count;
        double below = double.IsNaN(_freezeAllowedBelow) ? _s.Setup.Methods.FreezeLimiterBelow : _freezeAllowedBelow;
        if (_s.Iteration > Math.Max(_freezeCheckFrom, _s.Setup.Controls.FirstOrderIterations)) _minSinceCheck = Math.Min(_minSinceCheck, r);
        if (!(r < below || _minSinceCheck * FreezeAfterDrop < below) || _s.Iteration - Math.Max(_freezeCheckFrom, _s.Setup.Controls.FirstOrderIterations) < FreezeWindow || n < FreezeWindow) return;
        // застой — плато: за окно невязка колеблется не больше чем в FreezeSpread раз и вторая половина окна
        // не ниже половины первой (медленная, но идущая сходимость или сильные колебания — не застой)
        double lo = double.MaxValue, hi = 0, loFirst = double.MaxValue, loSecond = double.MaxValue;
        for (int i = n - FreezeWindow; i < n; i++)
        {
            double x = FlowMax(history[i]);
            lo = Math.Min(lo, x); hi = Math.Max(hi, x);
            if (i < n - FreezeWindow / 2) loFirst = Math.Min(loFirst, x); else loSecond = Math.Min(loSecond, x);
        }
        if (hi <= FreezeSpread * lo && loSecond >= FreezeStallRatio * loFirst)
        {
            LimiterFrozen = true; _discretization++; _freezeLevel = r; LimiterFrozenAt = _s.Iteration; _guardsAtFreeze = RejectedSteps + RollBacks;
        }
    }

    private static double Sum(double[] scaled)
    {
        double sum = 0;
        foreach (var x in scaled) sum += x;
        return sum;
    }

    /// <summary>
    /// Сумма невязок уравнений течения. Невязки уравнений турбулентности нормированы по однородному начальному полю
    /// и при развитии турбулентности законно растут на порядки — для обнаружения расхождения они не годятся.
    /// </summary>
    private double FlowSum(double[] scaled)
    {
        double r = 0;
        for (int k = 0; k < Math.Min(_s.Flow.NFlow, scaled.Length); k++) r += scaled[k];
        return r;
    }

    private double FlowMax(double[] scaled)
    {
        double r = 0;
        for (int k = 0; k < Math.Min(_s.Flow.NFlow, scaled.Length); k++) r = Math.Max(r, scaled[k]);
        return r;
    }
}
