using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

/// <summary>
/// Обработчик граничного условия: состояние на граничной грани по состоянию в прилегающей ячейке и свойства,
/// которые нужны решателю (непроницаемость, вязкий поток, теплоизоляция, учёт в силах и расстоянии до стенки).
/// Новое условие реализует этот интерфейс и регистрируется в <see cref="BoundaryHandlers"/>.
/// </summary>
public interface IBoundaryHandler
{
    BoundaryCondition Condition { get; }
    /// <summary>Непроницаемая граница: невязкий поток содержит только давление.</summary>
    bool Impermeable { get; }
    /// <summary>Учитывать вязкий поток через грань.</summary>
    bool HasViscousFlux { get; }
    /// <summary>Нулевой тепловой поток.</summary>
    bool Adiabatic { get; }
    /// <summary>
    /// Тепловое условие для вязкого потока через грань. По умолчанию у теплоизолированной стенки поток равен нулю,
    /// у остальных границ считается по градиенту температуры.
    /// </summary>
    WallHeat Heat => IsWall && Adiabatic ? WallHeat.Zero : WallHeat.Computed;
    /// <summary>Стенка (силы по умолчанию считаются по стенкам).</summary>
    bool IsWall { get; }
    /// <summary>Стенка с прилипанием (трение, расстояние до стенки для турбулентности).</summary>
    bool IsNoSlipWall { get; }
    /// <summary>Примитивное состояние на грани (n — единичная нормаль наружу из области).</summary>
    void State(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb);

    /// <summary>
    /// Состояние на грани с центром в точке <paramref name="x"/>. По умолчанию совпадает с <see cref="State"/>;
    /// дальнее поле с поправкой на циркуляцию берёт набегающий поток из поля вихря в этой точке.
    /// </summary>
    void StateAt(Vec2 x, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb) => State(n, qi, qb);

    /// <summary>
    /// Состояние на грани в подвижной системе тела: <paramref name="qi"/> и результат — со скоростями относительно грани
    /// (u − v_g). По умолчанию совпадает с <see cref="State"/>; условия с заданным потоком (дальнее поле) переводят
    /// набегающий поток в систему грани.
    /// </summary>
    void StateInFrame(Vec2 n, in MovingFrame frame, Vec2 gridVelocity, ReadOnlySpan<double> qi, Span<double> qb) => State(n, qi, qb);
}

/// <summary>Общие данные для обработчиков: модели и значения набегающего потока для данного ГУ.</summary>
public sealed class BoundaryContext
{
    public IFlowModel Flow { get; }
    public ITurbulenceModel? Turbulence { get; }
    public bool Viscous { get; }
    public int NVar { get; }

    public BoundaryContext(IFlowModel flow, ITurbulenceModel? turb, bool viscous)
    {
        Flow = flow; Turbulence = turb; Viscous = viscous;
        NVar = flow.NFlow + (turb?.NEq ?? 0);
    }

    /// <summary>Полный вектор примитивных переменных набегающего потока для ГУ.</summary>
    public double[] Freestream(BoundaryCondition bc)
    {
        var q = new double[NVar];
        Flow.Freestream(bc, q);
        Turbulence?.Freestream(bc, Flow.FreestreamKinematicViscosity(bc), Math.Sqrt(q[1] * q[1] + q[2] * q[2]), q.AsSpan(Flow.NFlow));
        return q;
    }
}

/// <summary>Реестр граничных условий.</summary>
public static class BoundaryHandlers
{
    private static readonly Dictionary<BcType, Func<BoundaryCondition, BoundaryContext, IBoundaryHandler>> Registry = new()
    {
        [BcType.Wall] = (bc, ctx) => new WallBoundary(bc, ctx),
        [BcType.Symmetry] = (bc, ctx) => new SymmetryBoundary(bc),
        [BcType.PressureFarfield] = (bc, ctx) => new FarfieldBoundary(bc, ctx),
        [BcType.VelocityInlet] = (bc, ctx) => new VelocityInletBoundary(bc, ctx),
        [BcType.PressureOutlet] = (bc, ctx) => new PressureOutletBoundary(bc, ctx),
        [BcType.PressureInlet] = (bc, ctx) => new PressureInletBoundary(bc, ctx),
        [BcType.SupersonicInlet] = (bc, ctx) => new SupersonicInletBoundary(bc, ctx),
        [BcType.MassFlowInlet] = (bc, ctx) => new MassFlowInletBoundary(bc, ctx),
    };

    /// <summary>Зарегистрировать (или заменить) обработчик для типа ГУ.</summary>
    public static void Register(BcType type, Func<BoundaryCondition, BoundaryContext, IBoundaryHandler> factory) => Registry[type] = factory;

    public static IBoundaryHandler Create(BoundaryCondition bc, BoundaryContext ctx) =>
        Registry.TryGetValue(bc.Type, out var f) ? f(bc, ctx)
            : throw new NotSupportedException($"Граничное условие {bc.Type} (зона «{bc.Zone}») не поддерживается");
}

/// <summary>Стенка: с прилипанием (вязкое течение) или со скольжением; адиабатическая или изотермическая.</summary>
public sealed class WallBoundary : IBoundaryHandler
{
    private readonly BoundaryContext _ctx;
    private readonly bool _noSlipState;
    public BoundaryCondition Condition { get; }

    public WallBoundary(BoundaryCondition bc, BoundaryContext ctx)
    {
        Condition = bc; _ctx = ctx;
        _noSlipState = !bc.SlipWall && ctx.Viscous;
    }

    public bool Impermeable => true;
    public bool HasViscousFlux => !Condition.SlipWall;
    public bool Adiabatic => Condition.Thermal == WallThermal.Adiabatic;
    public bool IsWall => true;

    public WallHeat Heat => Condition.Thermal switch
    {
        WallThermal.Adiabatic => WallHeat.Zero,
        WallThermal.HeatFlux => new WallHeat(WallHeatMode.Fixed, Condition.WallHeatFlux),
        WallThermal.Convection => new WallHeat(WallHeatMode.Robin, 0, Condition.EffectiveHeatTransfer, Condition.ExternalTemperature),
        _ => WallHeat.Computed,
    };
    public bool IsNoSlipWall => !Condition.SlipWall;

    public void State(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qi.CopyTo(qb);
        if (_noSlipState)
        {
            _ctx.Flow.NoSlipWallState(Condition, qi, qb);
            if (Condition.WallSpeed != 0)
            {
                // подвижная стенка: касательная составляющая заданной скорости (стенка остаётся непроницаемой)
                var uw = Condition.WallVelocity;
                double un = uw.X * n.X + uw.Y * n.Y;
                qb[1] = uw.X - un * n.X; qb[2] = uw.Y - un * n.Y;
            }
            _ctx.Turbulence?.WallValue(qb[_ctx.Flow.NFlow..]);
        }
        else SymmetryBoundary.Reflect(n, qi, qb);
    }
}

/// <summary>Симметрия: нормальная скорость равна нулю, вязкий поток не учитывается.</summary>
public sealed class SymmetryBoundary : IBoundaryHandler
{
    public BoundaryCondition Condition { get; }
    public SymmetryBoundary(BoundaryCondition bc) => Condition = bc;

    public bool Impermeable => true;
    public bool HasViscousFlux => false;
    public bool Adiabatic => true;
    public bool IsWall => false;
    public bool IsNoSlipWall => false;

    public void State(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qi.CopyTo(qb);
        Reflect(n, qi, qb);
    }

    /// <summary>Убрать нормальную составляющую скорости (компоненты 1, 2).</summary>
    internal static void Reflect(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double vn = qi[1] * n.X + qi[2] * n.Y;
        qb[1] = qi[1] - vn * n.X; qb[2] = qi[2] - vn * n.Y;
    }
}

/// <summary>Дальнее поле: характеристическое условие модели течения; скаляры — из потока на входе.</summary>
public sealed class FarfieldBoundary : IBoundaryHandler
{
    private readonly BoundaryContext _ctx;
    private readonly double[] _qf;
    public BoundaryCondition Condition { get; }

    public FarfieldBoundary(BoundaryCondition bc, BoundaryContext ctx) { Condition = bc; _ctx = ctx; _qf = ctx.Freestream(bc); }

    public bool Impermeable => false;
    public bool HasViscousFlux => true;
    public bool Adiabatic => false;
    public bool IsWall => false;
    public bool IsNoSlipWall => false;

    /// <summary>Поправка на циркуляцию (null — набегающий поток однороден).</summary>
    public PointVortex? Vortex { get; set; }

    /// <summary>Набегающий поток (примитивные переменные).</summary>
    public ReadOnlySpan<double> Freestream => _qf;

    public void State(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb) => Characteristic(_qf, n, qi, qb);

    public void StateAt(Vec2 x, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        if (Vortex == null) { Characteristic(_qf, n, qi, qb); return; }
        Span<double> qf = stackalloc double[_qf.Length];
        Vortex.State(x, _qf, qf);
        Characteristic(qf, n, qi, qb);
    }

    private void Characteristic(ReadOnlySpan<double> qf, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qi.CopyTo(qb);
        int nf = _ctx.Flow.NFlow;
        bool inflow = _ctx.Flow.FarfieldState(qf, n, qi, qb);
        if (inflow) for (int k = nf; k < qb.Length; k++) qb[k] = qf[k];
    }

    /// <summary>Набегающий поток в базисе тела (повёрнут на угол качания) минус скорость грани.</summary>
    public void StateInFrame(Vec2 n, in MovingFrame frame, Vec2 vg, ReadOnlySpan<double> qi, Span<double> qb)
    {
        Span<double> qf = stackalloc double[_qf.Length];
        _qf.CopyTo(qf);
        var u = frame.ToBody(new Vec2(_qf[1], _qf[2]));
        qf[1] = u.X - vg.X; qf[2] = u.Y - vg.Y;
        qi.CopyTo(qb);
        int nf = _ctx.Flow.NFlow;
        bool inflow = _ctx.Flow.FarfieldState(qf, n, qi, qb);
        if (inflow) for (int k = nf; k < qb.Length; k++) qb[k] = _qf[k];
    }
}

/// <summary>Вход с заданной скоростью (и температурой для сжимаемой модели).</summary>
public sealed class VelocityInletBoundary : IBoundaryHandler
{
    private readonly BoundaryContext _ctx;
    private readonly double[] _qf;
    public BoundaryCondition Condition { get; }

    public VelocityInletBoundary(BoundaryCondition bc, BoundaryContext ctx) { Condition = bc; _ctx = ctx; _qf = ctx.Freestream(bc); }

    public bool Impermeable => false;
    public bool HasViscousFlux => true;
    public bool Adiabatic => false;
    public bool IsWall => false;
    public bool IsNoSlipWall => false;

    public void State(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qi.CopyTo(qb);
        _ctx.Flow.VelocityInletState(Condition, _qf, qi, qb);
        for (int k = _ctx.Flow.NFlow; k < qb.Length; k++) qb[k] = _qf[k];
    }
}

/// <summary>Выход с заданным статическим давлением; при обратном токе скаляры — из параметров ГУ.</summary>
public sealed class PressureOutletBoundary : IBoundaryHandler
{
    private readonly BoundaryContext _ctx;
    private readonly double[] _qf;
    public BoundaryCondition Condition { get; }

    public PressureOutletBoundary(BoundaryCondition bc, BoundaryContext ctx) { Condition = bc; _ctx = ctx; _qf = ctx.Freestream(bc); }

    public bool Impermeable => false;
    public bool HasViscousFlux => true;
    public bool Adiabatic => false;
    public bool IsWall => false;
    public bool IsNoSlipWall => false;

    public void State(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qi.CopyTo(qb);
        _ctx.Flow.PressureOutletState(Condition, n, qi, qb);
        if ((qi[1] * n.X + qi[2] * n.Y) < 0)
            for (int k = _ctx.Flow.NFlow; k < qb.Length; k++) qb[k] = _qf[k];
    }
}

/// <summary>Вход по полному давлению и температуре (дозвуковой); скаляры — из параметров ГУ.</summary>
public sealed class PressureInletBoundary : IBoundaryHandler
{
    private readonly BoundaryContext _ctx;
    private readonly double[] _qf;
    public BoundaryCondition Condition { get; }

    public PressureInletBoundary(BoundaryCondition bc, BoundaryContext ctx) { Condition = bc; _ctx = ctx; _qf = ctx.Freestream(bc); }

    public bool Impermeable => false;
    public bool HasViscousFlux => true;
    public bool Adiabatic => false;
    public bool IsWall => false;
    public bool IsNoSlipWall => false;

    public void State(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qi.CopyTo(qb);
        _ctx.Flow.PressureInletState(Condition, n, qi, qb);
        for (int k = _ctx.Flow.NFlow; k < qb.Length; k++) qb[k] = _qf[k];
    }
}

/// <summary>Вход по массовому расходу (плотность потока массы и полная температура); скаляры — из параметров ГУ.</summary>
public sealed class MassFlowInletBoundary : IBoundaryHandler
{
    private readonly BoundaryContext _ctx;
    private readonly double[] _qf;
    public BoundaryCondition Condition { get; }

    public MassFlowInletBoundary(BoundaryCondition bc, BoundaryContext ctx)
    {
        if (bc.MassFlux <= 0) throw new ArgumentException($"Вход по расходу (зона «{bc.Zone}»): расход должен быть положительным");
        Condition = bc; _ctx = ctx; _qf = ctx.Freestream(bc);
    }

    public bool Impermeable => false;
    public bool HasViscousFlux => true;
    public bool Adiabatic => false;
    public bool IsWall => false;
    public bool IsNoSlipWall => false;

    public void State(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qi.CopyTo(qb);
        _ctx.Flow.MassFlowInletState(Condition, n, qi, qb);
        for (int k = _ctx.Flow.NFlow; k < qb.Length; k++) qb[k] = _qf[k];
    }
}

/// <summary>Сверхзвуковой вход: состояние на грани полностью задано (число Маха, p, T, направление).</summary>
public sealed class SupersonicInletBoundary : IBoundaryHandler
{
    private readonly double[] _qf;
    public BoundaryCondition Condition { get; }

    public SupersonicInletBoundary(BoundaryCondition bc, BoundaryContext ctx)
    {
        if (!ctx.Flow.IsCompressible)
            throw new NotSupportedException($"Сверхзвуковой вход (зона «{bc.Zone}») доступен только для сжимаемого решателя");
        Condition = bc; _qf = ctx.Freestream(bc);
    }

    public bool Impermeable => false;
    public bool HasViscousFlux => true;
    public bool Adiabatic => false;
    public bool IsWall => false;
    public bool IsNoSlipWall => false;

    public void State(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb) => _qf.CopyTo(qb);
}
