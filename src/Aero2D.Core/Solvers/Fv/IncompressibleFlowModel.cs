using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

/// <summary>
/// Несжимаемая жидкость, метод искусственной сжимаемости: q = w = (p/ρ, u, v[, T]). С уравнением энергии
/// (<see cref="FlowSetup.EnergyEquation"/>) четвёртая переменная — температура T, К, переносимая как пассивный скаляр:
/// ∂T/∂t + ∇·(uT) = ∇·((ν/Pr + νt/Prt)∇T). Тепловой поток q = ρ·cp·(ν/Pr + νt/Prt)·∂T/∂n.
/// </summary>
public sealed class IncompressibleFlowModel : IFlowModel
{
    private readonly Material _mat;
    private readonly double _rho, _beta, _tScale, _uBuoy, _t0;
    private readonly bool _energy, _buoy;
    private readonly Vec2 _gBeta;

    public IncompressibleFlowModel(FlowSetup setup, BoundaryCondition free)
    {
        _mat = setup.Material; _rho = setup.Material.Density;
        _energy = setup.EnergyEquation;
        _tScale = TemperatureScale(setup);
        _buoy = setup.BuoyancyActive;
        if (_buoy)
        {
            _t0 = setup.BuoyancyTemperatures().T0;
            _gBeta = setup.Gravity * setup.Material.ThermalExpansion;
            _uBuoy = setup.BuoyancyVelocity();
        }
        // скорость отсчёта — набегающий поток (или подвижная стенка каверны). С плавучестью скорости естественной конвекции
        // ~0.1–0.3·U_b (U_b = √(|g|βΔT·L)): β не меньше AC·4·U_b², а в замкнутой области без потока — ровно столько
        double uref = Math.Abs(free.Velocity);
        if (_buoy)
        {
            bool through = free.Type is not BcType.Wall and not BcType.Symmetry and not BcType.Interior;
            uref = through ? Math.Max(uref, 2 * _uBuoy) : 2 * _uBuoy;
        }
        uref = Math.Max(uref, 1e-3);
        _beta = setup.Controls.ArtificialCompressibility * uref * uref;
        EquationNames = _energy
            ? new[] { "continuity", "x-velocity", "y-velocity", "energy" }
            : new[] { "continuity", "x-velocity", "y-velocity" };
    }

    /// <summary>
    /// Масштаб температуры (нормировка невязки, ограничитель): разброс температур на границах, не меньше 1 К —
    /// абсолютная температура (~300 К) делала бы невязку уравнения энергии малой при неустановившемся теплообмене.
    /// </summary>
    private static double TemperatureScale(FlowSetup s)
    {
        var (lo, hi) = s.BoundaryTemperatureRange();
        return hi > lo ? Math.Max(hi - lo, 1) : 1;
    }

    /// <summary>Плавучесть (Буссинеск) действует.</summary>
    public bool HasBuoyancy => _buoy;
    /// <summary>Опорная температура Буссинеска T₀, К.</summary>
    public double BuoyancyReferenceTemperature => _t0;
    /// <summary>β·g, м/(с²·К): источник импульса −β·(T − T₀)·g.</summary>
    public Vec2 GravityExpansion => _gBeta;

    /// <summary>Параметр искусственной сжимаемости β, м²/с².</summary>
    public double Beta => _beta;
    /// <summary>Решается уравнение энергии (четвёртая переменная — температура).</summary>
    public bool HasEnergy => _energy;
    public bool IsCompressible => false;
    public int NFlow => _energy ? 4 : 3;
    public string[] EquationNames { get; }

    public double Density(ReadOnlySpan<double> q) => _rho;
    public double Pressure(ReadOnlySpan<double> q) => q[0] * _rho;
    public double MomentumPressure(ReadOnlySpan<double> q) => q[0];
    public double Temperature(ReadOnlySpan<double> q) => _energy ? q[3] : 288.15;
    public double Mach(ReadOnlySpan<double> q) => 0;
    public double ScalarCarrier(ReadOnlySpan<double> q) => 1;
    public bool IsAdmissible(ReadOnlySpan<double> q) => !_energy || q[3] > 0;

    public void PrimToCons(ReadOnlySpan<double> q, Span<double> w) { for (int k = 0; k < NFlow; k++) w[k] = q[k]; }
    public void ConsToPrim(ReadOnlySpan<double> w, Span<double> q) { for (int k = 0; k < NFlow; k++) q[k] = w[k]; }

    public void PhysicalFlux(ReadOnlySpan<double> q, double nx, double ny, Span<double> F)
    {
        double P = q[0], u = q[1], v = q[2], vn = u * nx + v * ny;
        F[0] = _beta * vn; F[1] = u * vn + P * nx; F[2] = v * vn + P * ny;
        if (_energy) F[3] = q[3] * vn;
    }

    /// <summary>
    /// Коэффициент температуропроводности ν/Pr + νt/Prt, м²/с (кинематическая форма уравнения энергии);
    /// теплопроводность λ = ρ·cp·α.
    /// </summary>
    private double Diffusivity(double mu, double mut) => (mu / _mat.Prandtl + mut / _mat.TurbulentPrandtl) / _rho;

    /// <summary>Тепловой поток стенки в кинематической форме q/(ρcp) по тепловому условию (dn — расстояние до центра ячейки).</summary>
    private double WallTemperatureFlux(WallHeat heat, double tInner, double alpha, double dn)
    {
        double rc = _rho * _mat.SpecificHeat;
        return heat.Flux(tInner, dn > 0 ? rc * alpha / dn : 0) / rc;
    }

    public double SpectralRadius(ReadOnlySpan<double> q, double nx, double ny)
    {
        double vn = q[1] * nx + q[2] * ny;
        return Math.Abs(vn) + Math.Sqrt(vn * vn + _beta);
    }

    public double MassFlux(ReadOnlySpan<double> f) => f[0] / _beta;

    public IFluxScheme CreateFluxScheme(FluxScheme kind) => kind switch
    {
        FluxScheme.Roe => new ArtificialCompressibilityRoeFlux(_beta),
        FluxScheme.Rusanov => new RusanovFlux(),
        // AUSM+-up и HLLC построены для сжимаемого газа; для искусственной сжимаемости — поток типа Роу
        FluxScheme.AusmPlusUp or FluxScheme.Hllc => new ArtificialCompressibilityRoeFlux(_beta),
        _ => throw new NotSupportedException($"Схема {kind} не поддерживается несжимаемой моделью"),
    };

    public double LaminarViscosity(ReadOnlySpan<double> q) => _mat.Viscosity;
    public double ViscousLambdaFactor => 1.0;

    public void ViscousFlux(in ViscousFace f, Span<double> Fv)
    {
        double ux = f.Gx[1], uy = f.Gy[1], vx = f.Gx[2], vy = f.Gy[2];
        double nue = (f.Mu + f.MuT) / _rho;
        Fv[0] = 0;
        Fv[1] = nue * (2 * ux * f.Nx + (uy + vx) * f.Ny);
        Fv[2] = nue * ((uy + vx) * f.Nx + 2 * vy * f.Ny);
        if (!_energy) return;
        double a = Diffusivity(f.Mu, f.MuT);
        Fv[3] = f.Heat.Mode == WallHeatMode.Computed
            ? a * (f.Gx[3] * f.Nx + f.Gy[3] * f.Ny)
            : WallTemperatureFlux(f.Heat, f.QInner.Length > 0 ? f.QInner[3] : f.Q[3], a, f.Dn);
    }

    public void CompactViscousFlux(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, double dn,
        double mu, double mut, WallHeat heat, Span<double> Fv)
    {
        double du = (qR[1] - qL[1]) / dn, dvv = (qR[2] - qL[2]) / dn;
        double ux = du * nx, uy = du * ny, vx = dvv * nx, vy = dvv * ny;
        double nue = (mu + mut) / _rho;
        Fv[0] = 0;
        Fv[1] = nue * (2 * ux * nx + (uy + vx) * ny);
        Fv[2] = nue * ((uy + vx) * nx + 2 * vy * ny);
        if (!_energy) return;
        double a = Diffusivity(mu, mut);
        Fv[3] = heat.Mode == WallHeatMode.Computed ? a * (qR[3] - qL[3]) / dn : WallTemperatureFlux(heat, qL[3], a, dn);
    }

    public void Freestream(BoundaryCondition bc, Span<double> q)
    {
        var dir = bc.Direction;
        double V = bc.Type is BcType.VelocityInlet or BcType.PressureFarfield or BcType.SupersonicInlet ? bc.Velocity : 0;
        q[0] = bc.Type is BcType.PressureOutlet or BcType.PressureFarfield ? bc.Pressure / _rho : 0;
        if (bc.Type == BcType.PressureInlet)
        {
            double P = bc.Pressure / _rho, P0 = bc.TotalPressure / _rho;
            V = Math.Sqrt(Math.Max(2 * (P0 - P), 0));
            q[0] = P;
        }
        if (bc.Type == BcType.MassFlowInlet) { V = bc.MassFlux / _rho; q[0] = bc.Pressure / _rho; }
        q[1] = V * dir.X; q[2] = V * dir.Y;
        // замкнутая область с плавучестью: начальная температура — опорная T₀ (у стенок своей температуры потока нет)
        if (_energy) q[3] = _buoy && bc.Type == BcType.Wall ? _t0 : InflowTemperature(bc);
    }

    /// <summary>Температура втекающей жидкости: на входах по давлению и расходу — полная (в несжимаемой жидкости равна статической).</summary>
    private static double InflowTemperature(BoundaryCondition bc) =>
        bc.Type is BcType.PressureInlet or BcType.MassFlowInlet ? bc.TotalTemperature : bc.Temperature;

    public double FreestreamKinematicViscosity(BoundaryCondition bc) => _mat.Viscosity / _rho;

    public void Scales(ReadOnlySpan<double> qf, Span<double> qs, Span<double> ws)
    {
        double vref = Math.Max(Math.Max(Math.Sqrt(qf[1] * qf[1] + qf[2] * qf[2]), _uBuoy), 1e-3);
        qs[0] = vref * vref; qs[1] = qs[2] = vref;
        if (_energy) qs[3] = _tScale;
        for (int k = 0; k < NFlow; k++) ws[k] = qs[k];
    }

    public double UpdateRelaxation(ReadOnlySpan<double> w, ReadOnlySpan<double> dw, double relax) => relax;

    /// <summary>Вход: скорость из набегающего потока, давление изнутри; выход: давление задано.</summary>
    public bool FarfieldState(ReadOnlySpan<double> qf, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double vnf = qf[1] * n.X + qf[2] * n.Y;
        if (vnf < 0)
        {
            qb[1] = qf[1]; qb[2] = qf[2];
            if (_energy) qb[3] = qf[3];
            return true;
        }
        qb[0] = qf[0];
        return false;
    }

    public void VelocityInletState(BoundaryCondition bc, ReadOnlySpan<double> qf, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qb[1] = qf[1]; qb[2] = qf[2];
        if (_energy) qb[3] = qf[3];
    }

    /// <summary>Выход: давление задано; температура изнутри, при обратном токе — заданная.</summary>
    public void PressureOutletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qb[0] = bc.Pressure / _rho;
        if (_energy && qi[1] * n.X + qi[2] * n.Y < 0) qb[3] = bc.Temperature;
    }

    /// <summary>Стенка: прилипание; у изотермической стенки T — заданная (иначе поток задаётся тепловым условием).</summary>
    public void NoSlipWallState(BoundaryCondition bc, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qb[1] = 0; qb[2] = 0;
        if (_energy && bc.Thermal == WallThermal.Temperature) qb[3] = bc.WallTemperature;
    }

    /// <summary>Вход по полному давлению: P изнутри, |V| = √(2(P0 − P)) по направлению потока (уравнение Бернулли).</summary>
    public void PressureInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double P0 = bc.TotalPressure / _rho, P = Math.Min(qi[0], P0);
        double V = Math.Sqrt(2 * (P0 - P));
        var dir = bc.Direction;
        if (Vec2.Dot(dir, n) > 0) dir = -n;
        qb[0] = P; qb[1] = V * dir.X; qb[2] = V * dir.Y;
        if (_energy) qb[3] = bc.TotalTemperature;
    }

    /// <summary>Вход по расходу: P изнутри, |V| = G/ρ (нормальная составляющая равна заданной).</summary>
    public void MassFlowInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        var (dir, scale) = MassFlowVelocity.Direction(bc, n);
        double V = bc.MassFlux * scale / _rho;
        qb[1] = V * dir.X; qb[2] = V * dir.Y;
        if (_energy) qb[3] = bc.TotalTemperature;
    }
}
