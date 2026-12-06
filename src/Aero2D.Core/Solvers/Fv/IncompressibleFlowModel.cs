using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

public sealed class IncompressibleFlowModel : IFlowModel
{
    private readonly Material _mat;
    private readonly double _rho, _beta;

    public IncompressibleFlowModel(FlowSetup setup, BoundaryCondition free)
    {
        _mat = setup.Material; _rho = setup.Material.Density;
        double uref = Math.Max(Math.Abs(free.Velocity), 1e-3);
        _beta = setup.Controls.ArtificialCompressibility * uref * uref;
    }

    /// <summary>Параметр искусственной сжимаемости β, м²/с².</summary>
    public double Beta => _beta;
    public bool IsCompressible => false;
    public int NFlow => 3;
    public string[] EquationNames { get; } = { "continuity", "x-velocity", "y-velocity" };

    public double Density(ReadOnlySpan<double> q) => _rho;
    public double Pressure(ReadOnlySpan<double> q) => q[0] * _rho;
    public double MomentumPressure(ReadOnlySpan<double> q) => q[0];
    public double Temperature(ReadOnlySpan<double> q) => 288.15;
    public double Mach(ReadOnlySpan<double> q) => 0;
    public double ScalarCarrier(ReadOnlySpan<double> q) => 1;
    public bool IsAdmissible(ReadOnlySpan<double> q) => true;

    public void PrimToCons(ReadOnlySpan<double> q, Span<double> w) { w[0] = q[0]; w[1] = q[1]; w[2] = q[2]; }
    public void ConsToPrim(ReadOnlySpan<double> w, Span<double> q) { q[0] = w[0]; q[1] = w[1]; q[2] = w[2]; }

    public void PhysicalFlux(ReadOnlySpan<double> q, double nx, double ny, Span<double> F)
    {
        double P = q[0], u = q[1], v = q[2], vn = u * nx + v * ny;
        F[0] = _beta * vn; F[1] = u * vn + P * nx; F[2] = v * vn + P * ny;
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
    }

    public void CompactViscousFlux(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, double dn,
        double mu, double mut, bool adiabatic, Span<double> Fv)
    {
        double du = (qR[1] - qL[1]) / dn, dvv = (qR[2] - qL[2]) / dn;
        double ux = du * nx, uy = du * ny, vx = dvv * nx, vy = dvv * ny;
        double nue = (mu + mut) / _rho;
        Fv[0] = 0;
        Fv[1] = nue * (2 * ux * nx + (uy + vx) * ny);
        Fv[2] = nue * ((uy + vx) * nx + 2 * vy * ny);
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
    }

    public double FreestreamKinematicViscosity(BoundaryCondition bc) => _mat.Viscosity / _rho;

    public void Scales(ReadOnlySpan<double> qf, Span<double> qs, Span<double> ws)
    {
        double vref = Math.Max(Math.Sqrt(qf[1] * qf[1] + qf[2] * qf[2]), 1e-3);
        qs[0] = vref * vref; qs[1] = qs[2] = vref;
        for (int k = 0; k < 3; k++) ws[k] = qs[k];
    }

    public double UpdateRelaxation(ReadOnlySpan<double> w, ReadOnlySpan<double> dw, double relax) => relax;

    /// <summary>Вход: скорость из набегающего потока, давление изнутри; выход: давление задано.</summary>
    public bool FarfieldState(ReadOnlySpan<double> qf, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double vnf = qf[1] * n.X + qf[2] * n.Y;
        if (vnf < 0) { qb[1] = qf[1]; qb[2] = qf[2]; return true; }
        qb[0] = qf[0];
        return false;
    }

    public void VelocityInletState(BoundaryCondition bc, ReadOnlySpan<double> qf, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qb[1] = qf[1]; qb[2] = qf[2];
    }

    public void PressureOutletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb) =>
        qb[0] = bc.Pressure / _rho;

    public void NoSlipWallState(BoundaryCondition bc, ReadOnlySpan<double> qi, Span<double> qb) { qb[1] = 0; qb[2] = 0; }

    /// <summary>Вход по полному давлению: P изнутри, |V| = √(2(P0 − P)) по направлению потока (уравнение Бернулли).</summary>
    public void PressureInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double P0 = bc.TotalPressure / _rho, P = Math.Min(qi[0], P0);
        double V = Math.Sqrt(2 * (P0 - P));
        var dir = bc.Direction;
        if (Vec2.Dot(dir, n) > 0) dir = -n;
        qb[0] = P; qb[1] = V * dir.X; qb[2] = V * dir.Y;
    }

    /// <summary>Вход по расходу: P изнутри, |V| = G/ρ (нормальная составляющая равна заданной).</summary>
    public void MassFlowInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        var (dir, scale) = MassFlowVelocity.Direction(bc, n);
        double V = bc.MassFlux * scale / _rho;
        qb[1] = V * dir.X; qb[2] = V * dir.Y;
    }
}
