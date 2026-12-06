using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

public sealed class CompressibleFlowModel : IFlowModel
{
    private readonly Material _mat;
    private readonly double _g, _R;

    private readonly bool _lowMach;
    private readonly double _machInf;
    public CompressibleFlowModel(Material mat, bool lowMachCorrection = false, double machInf = 0.3)
    {
        _mat = mat; _g = mat.Gamma; _R = mat.R; _lowMach = lowMachCorrection; _machInf = machInf;
    }

    public bool IsCompressible => true;
    public int NFlow => 4;
    public string[] EquationNames { get; } = { "continuity", "x-velocity", "y-velocity", "energy" };
    public double Gamma => _g;

    public double Density(ReadOnlySpan<double> q) => q[0];
    public double Pressure(ReadOnlySpan<double> q) => q[3];
    public double MomentumPressure(ReadOnlySpan<double> q) => q[3];
    public double Temperature(ReadOnlySpan<double> q) => q[3] / (q[0] * _R);
    public double Mach(ReadOnlySpan<double> q) => Math.Sqrt(q[1] * q[1] + q[2] * q[2]) / Math.Sqrt(_g * q[3] / q[0]);
    public double ScalarCarrier(ReadOnlySpan<double> q) => q[0];
    public bool IsAdmissible(ReadOnlySpan<double> q) => q[0] > 0 && q[3] > 0;

    public void PrimToCons(ReadOnlySpan<double> q, Span<double> w)
    {
        double r = q[0], u = q[1], v = q[2], p = q[3];
        w[0] = r; w[1] = r * u; w[2] = r * v; w[3] = p / (_g - 1) + 0.5 * r * (u * u + v * v);
    }

    /// <summary>
    /// Предобусловливание Вайсса–Смита: Γ отличается от ∂W/∂Q только столбцом производных по давлению, где ∂ρ/∂p = 1/(RT)
    /// заменено на θ = 1/U_r² + 1/(c_p T). Отсюда Γ·(∂W/∂Q)⁻¹ = I + (1/U_r² − 1/c²)·e·(∂p/∂W)ᵀ, e = (1, u, v, H).
    /// При U_r = c (большие числа Маха) матрица единичная.
    /// </summary>
    public bool PseudoTimeMatrix(ReadOnlySpan<double> q, double uRef, Span<double> m)
    {
        double r = q[0], u = q[1], v = q[2], p = q[3];
        double c2 = _g * p / r, ur2 = Math.Min(uRef * uRef, c2);
        double k = 1 / ur2 - 1 / c2;
        double q2 = u * u + v * v, H = c2 / (_g - 1) + 0.5 * q2;
        Span<double> e = stackalloc double[] { 1, u, v, H };
        Span<double> pw = stackalloc double[] { (_g - 1) * 0.5 * q2, -(_g - 1) * u, -(_g - 1) * v, _g - 1 };
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                m[i * 4 + j] = (i == j ? 1 : 0) + k * e[i] * pw[j];
        return true;
    }

    /// <summary>Собственные числа Вайсса–Смита: u′ ± c′, u′ = vₙ(1 − α), c′ = √(α²vₙ² + U_r²), α = (1 − U_r²/c²)/2.</summary>
    public double PreconditionedSpectralRadius(ReadOnlySpan<double> q, double nx, double ny, double uRef)
    {
        double vn = q[1] * nx + q[2] * ny;
        double c2 = _g * Math.Max(q[3], 1e-30) / Math.Max(q[0], 1e-30);
        double ur2 = Math.Min(uRef * uRef, c2);
        double a = 0.5 * (1 - ur2 / c2);
        return Math.Abs(vn) * (1 - a) + Math.Sqrt(a * a * vn * vn + ur2);
    }

    public void ConsToPrim(ReadOnlySpan<double> w, Span<double> q)
    {
        double r = w[0], u = w[1] / r, v = w[2] / r;
        q[0] = r; q[1] = u; q[2] = v; q[3] = (_g - 1) * (w[3] - 0.5 * r * (u * u + v * v));
    }

    public void PhysicalFlux(ReadOnlySpan<double> q, double nx, double ny, Span<double> F)
    {
        double r = q[0], u = q[1], v = q[2], p = q[3];
        double vn = u * nx + v * ny;
        double E = p / (_g - 1) + 0.5 * r * (u * u + v * v);
        F[0] = r * vn; F[1] = r * u * vn + p * nx; F[2] = r * v * vn + p * ny; F[3] = (E + p) * vn;
    }

    public double SpectralRadius(ReadOnlySpan<double> q, double nx, double ny)
    {
        double vn = q[1] * nx + q[2] * ny;
        return Math.Abs(vn) + Math.Sqrt(_g * Math.Max(q[3], 1e-30) / Math.Max(q[0], 1e-30));
    }

    public double MassFlux(ReadOnlySpan<double> f) => f[0];

    public IFluxScheme CreateFluxScheme(FluxScheme kind) => kind switch
    {
        FluxScheme.Roe => new RoeFlux(_g, _lowMach),
        FluxScheme.Rusanov => new RusanovFlux(),
        FluxScheme.AusmPlusUp => new AusmPlusUpFlux(_g, _machInf),
        FluxScheme.Hllc => new HllcFlux(_g),
        _ => throw new NotSupportedException($"Схема {kind} не поддерживается сжимаемой моделью"),
    };

    public double LaminarViscosity(ReadOnlySpan<double> q) => _mat.Mu(Temperature(q));
    public double ViscousLambdaFactor => Math.Max(4.0 / 3.0, _g / _mat.Prandtl);

    public void ViscousFlux(in ViscousFace f, Span<double> Fv)
    {
        double ux = f.Gx[1], uy = f.Gy[1], vx = f.Gx[2], vy = f.Gy[2];
        double nx = f.Nx, ny = f.Ny, mu = f.Mu, mut = f.MuT;
        double uf = f.Q[1], vf = f.Q[2];
        double me = mu + mut, div = ux + vy;
        double txx = me * (2 * ux - 2.0 / 3.0 * div), tyy = me * (2 * vy - 2.0 / 3.0 * div), txy = me * (uy + vx);
        // ∇T из ∇p и ∇ρ: T = p/(ρR)
        double rx = f.Gx[0], ry = f.Gy[0], px = f.Gx[3], py = f.Gy[3];
        double rf = f.Q[0], pf = f.Q[3];
        double Tf = pf / (rf * _R);
        double Tx = (px - Tf * _R * rx) / (rf * _R), Ty = (py - Tf * _R * ry) / (rf * _R);
        double k = _mat.Cp * (mu / _mat.Prandtl + mut / _mat.TurbulentPrandtl);
        double qn = k * (Tx * nx + Ty * ny);
        if (f.Adiabatic) qn = 0;
        double sx = txx * nx + txy * ny, sy = txy * nx + tyy * ny;
        Fv[0] = 0; Fv[1] = sx; Fv[2] = sy; Fv[3] = uf * sx + vf * sy + qn;
    }

    public void CompactViscousFlux(ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, double dn,
        double mu, double mut, bool adiabatic, Span<double> Fv)
    {
        double du = (qR[1] - qL[1]) / dn, dvv = (qR[2] - qL[2]) / dn;
        double ux = du * nx, uy = du * ny, vx = dvv * nx, vy = dvv * ny;
        double uf = 0.5 * (qL[1] + qR[1]), vf = 0.5 * (qL[2] + qR[2]);
        double me = mu + mut, div = ux + vy;
        double txx = me * (2 * ux - 2.0 / 3.0 * div), tyy = me * (2 * vy - 2.0 / 3.0 * div), txy = me * (uy + vx);
        double sx = txx * nx + txy * ny, sy = txy * nx + tyy * ny;
        double TL = qL[3] / (qL[0] * _R), TR = qR[3] / (qR[0] * _R);
        double k = _mat.Cp * (mu / _mat.Prandtl + mut / _mat.TurbulentPrandtl);
        double qn = k * (TR - TL) / dn;
        if (adiabatic) qn = 0;
        Fv[0] = 0; Fv[1] = sx; Fv[2] = sy; Fv[3] = uf * sx + vf * sy + qn;
    }

    public void Freestream(BoundaryCondition bc, Span<double> q)
    {
        var dir = bc.Direction;
        double rho = bc.Pressure / (_R * bc.Temperature);
        double c = Math.Sqrt(_g * _R * bc.Temperature);
        double V = bc.Type == BcType.VelocityInlet ? bc.Velocity : bc.Type is BcType.PressureFarfield or BcType.SupersonicInlet ? bc.Mach * c : 0;
        q[0] = rho; q[1] = V * dir.X; q[2] = V * dir.Y; q[3] = bc.Pressure;
        if (bc.Type == BcType.PressureInlet)
        {
            double pr = Math.Min(bc.Pressure / bc.TotalPressure, 1);
            double m2 = 2 / (_g - 1) * (Math.Pow(pr, -(_g - 1) / _g) - 1), T = bc.TotalTemperature / (1 + 0.5 * (_g - 1) * m2);
            double Vi = Math.Sqrt(m2 * _g * _R * T);
            q[0] = bc.Pressure / (_R * T); q[1] = Vi * dir.X; q[2] = Vi * dir.Y;
        }
        if (bc.Type == BcType.MassFlowInlet)
        {
            double Vi = MassFlowVelocity.Compressible(bc.MassFlux, bc.Pressure, bc.TotalTemperature, _R, _g);
            double T = bc.TotalTemperature - Vi * Vi * (_g - 1) / (2 * _g * _R);
            q[0] = bc.Pressure / (_R * T); q[1] = Vi * dir.X; q[2] = Vi * dir.Y;
        }
    }

    public double FreestreamKinematicViscosity(BoundaryCondition bc) =>
        _mat.Mu(bc.Temperature) / (bc.Pressure / (_R * bc.Temperature));

    public void Scales(ReadOnlySpan<double> qf, Span<double> qs, Span<double> ws)
    {
        double vref = Math.Max(Math.Sqrt(qf[1] * qf[1] + qf[2] * qf[2]), 1e-3);
        double cref = Math.Sqrt(_g * qf[3] / qf[0]);
        vref = Math.Max(vref, 0.1 * cref);
        qs[0] = qf[0]; qs[1] = qs[2] = vref; qs[3] = qf[3] * 0.1 + qf[0] * vref * vref;
        ws[0] = qf[0]; ws[1] = ws[2] = qf[0] * qs[1];
        ws[3] = qf[3] / (_g - 1) + 0.5 * qf[0] * qs[1] * qs[1];
    }

    /// <summary>Относительное изменение плотности и давления за итерацию — не более 50 %.</summary>
    public double UpdateRelaxation(ReadOnlySpan<double> w, ReadOnlySpan<double> dw, double a)
    {
        double r0 = w[0], dr = dw[0];
        if (Math.Abs(dr) > 0.5 * r0) a = Math.Min(a, 0.5 * r0 / Math.Abs(dr));
        // давление тоже меняется за шаг не более чем вдвое: иначе в ячейке, из которой поток выносит массу,
        // плотность за десятки шагов падает до 1e-9 при прежнем давлении (T → ∞) и расчёт останавливается
        double p0 = Pressure(w[0], w[1], w[2], w[3]);
        for (int i = 0; i < 8 && p0 > 0; i++)
        {
            double p1 = Pressure(w[0] + a * dw[0], w[1] + a * dw[1], w[2] + a * dw[2], w[3] + a * dw[3]);
            if (Math.Abs(p1 - p0) <= 0.5 * p0) break;
            a *= 0.5;
        }
        return a;
    }

    private double Pressure(double r, double mx, double my, double e) =>
        r > 0 ? (_g - 1) * (e - 0.5 * (mx * mx + my * my) / r) : -1;

    /// <summary>Характеристическое условие по инвариантам Римана.</summary>
    public bool FarfieldState(ReadOnlySpan<double> qf, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double g = _g;
        double ci = Math.Sqrt(g * qi[3] / qi[0]), cf = Math.Sqrt(g * qf[3] / qf[0]);
        double vni = qi[1] * n.X + qi[2] * n.Y, vnf = qf[1] * n.X + qf[2] * n.Y;
        double machN = vnf / cf;
        if (machN <= -1) { for (int k = 0; k < 4; k++) qb[k] = qf[k]; return true; }  // сверхзвуковой вход
        if (machN >= 1) { for (int k = 0; k < 4; k++) qb[k] = qi[k]; return false; }  // сверхзвуковой выход
        double rp = vni + 2 * ci / (g - 1), rm = vnf - 2 * cf / (g - 1);
        double vn = 0.5 * (rp + rm), c = 0.25 * (g - 1) * (rp - rm);
        ReadOnlySpan<double> src = vn > 0 ? qi : qf;
        double s = src[3] / Math.Pow(src[0], g);
        double rho = Math.Pow(c * c / (g * s), 1 / (g - 1));
        double ut = src[1] - (src[1] * n.X + src[2] * n.Y) * n.X, vt = src[2] - (src[1] * n.X + src[2] * n.Y) * n.Y;
        qb[0] = rho; qb[1] = ut + vn * n.X; qb[2] = vt + vn * n.Y; qb[3] = rho * c * c / g;
        return !(vn > 0);
    }

    /// <summary>Скорость и температура заданы, давление — изнутри.</summary>
    public void VelocityInletState(BoundaryCondition bc, ReadOnlySpan<double> qf, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qb[1] = qf[1]; qb[2] = qf[2];
        qb[0] = qi[3] / (_R * bc.Temperature);
    }

    /// <summary>Дозвуковой выход: задано статическое давление, плотность — по изэнтропе.</summary>
    public void PressureOutletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double c = Math.Sqrt(_g * qi[3] / qi[0]);
        double vn = qi[1] * n.X + qi[2] * n.Y;
        if (vn < c) { qb[3] = bc.Pressure; qb[0] = qi[0] * Math.Pow(bc.Pressure / qi[3], 1 / _g); }
    }

    public void NoSlipWallState(BoundaryCondition bc, ReadOnlySpan<double> qi, Span<double> qb)
    {
        qb[1] = 0; qb[2] = 0;
        if (!double.IsNaN(bc.WallTemperature)) qb[0] = qi[3] / (_R * bc.WallTemperature);
    }

    /// <summary>
    /// Дозвуковой вход: p — изнутри (не выше p0), число Маха из изэнтропы p/p0, T = T0/(1 + (γ−1)/2·M²),
    /// скорость направлена по углу потока.
    /// </summary>
    public void PressureInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        double g = _g, p0 = bc.TotalPressure, T0 = bc.TotalTemperature;
        double p = Math.Min(qi[3], p0);
        double m2 = 2 / (g - 1) * (Math.Pow(p / p0, -(g - 1) / g) - 1);
        double T = T0 / (1 + 0.5 * (g - 1) * m2);
        double V = Math.Sqrt(m2 * g * _R * T);
        var dir = bc.Direction;
        if (Vec2.Dot(dir, n) > 0) dir = -n; // направление должно быть внутрь области
        qb[0] = p / (_R * T); qb[1] = V * dir.X; qb[2] = V * dir.Y; qb[3] = p;
    }

    /// <summary>
    /// Дозвуковой вход по расходу: p — изнутри, T0 задана; модуль скорости — из G·(1/cos) = ρV при T = T0 − V²/(2cp).
    /// Заданный расход — нормальная к границе составляющая.
    /// </summary>
    public void MassFlowInletState(BoundaryCondition bc, Vec2 n, ReadOnlySpan<double> qi, Span<double> qb)
    {
        var (dir, scale) = MassFlowVelocity.Direction(bc, n);
        double p = qi[3];
        double V = MassFlowVelocity.Compressible(bc.MassFlux * scale, p, bc.TotalTemperature, _R, _g);
        double T = bc.TotalTemperature - V * V * (_g - 1) / (2 * _g * _R);
        qb[0] = p / (_R * T); qb[1] = V * dir.X; qb[2] = V * dir.Y; qb[3] = p;
    }
}

// =====================================================================================
// Несжимаемая жидкость, метод искусственной сжимаемости Чорина: q = w = (P = p/ρ, u, v)
// =====================================================================================
