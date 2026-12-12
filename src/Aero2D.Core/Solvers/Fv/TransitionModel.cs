namespace Aero2D.Core.Solvers;

/// <summary>
/// Модель ламинарно-турбулентного перехода γ–Re_θt (Langtry &amp; Menter, AIAA J. 47(12), 2009) поверх k-ω SST:
/// четыре уравнения — k, ω, перемежаемость γ и число Рейнольдса начала перехода Re_θt. Перемежаемость гасит порождение k
/// в ламинарной части пограничного слоя; Re_θt переносит из набегающего потока критерий начала перехода
/// (по интенсивности турбулентности Tu и градиенту давления λθ). Учтены отрывной переход (γ_sep) и поправка F1 (F3).
/// На стенке у γ и Re_θt нулевой поток, во входе γ = 1 и Re_θt — по корреляции для Tu входа.
/// </summary>
public sealed class TransitionSstModel : ITurbulenceModel
{
    public const double Ca1 = 2, Ce1 = 1, Ca2 = 0.06, Ce2 = 50, SigmaF = 1, CThetaT = 0.03, SigmaThetaT = 2, S1 = 2;

    /// <summary>Поддерживающие члены SST (см. <see cref="KOmegaSstModel.Sustaining"/>).</summary>
    public bool Sustaining { get; init; }

    private double[] _f1 = Array.Empty<double>(), _f2 = Array.Empty<double>(), _s = Array.Empty<double>(), _g = Array.Empty<double>();
    private double[] _f1c = Array.Empty<double>(), _f2c = Array.Empty<double>(), _sc = Array.Empty<double>(), _gc = Array.Empty<double>();

    public int NEq => 4;
    public string[] EquationNames { get; } = { "k", "omega", "gamma", "ReThetaT" };
    public bool NeedsWallDistance => true;

    /// <summary>Эффективная перемежаемость γ_eff = max(γ, γ_sep) в ячейке по последнему расчёту источников.</summary>
    public double EffectiveIntermittency(int c) => c < _gc.Length ? _gc[c] : 1;

    public void Commit()
    {
        if (_f1.Length == 0) return;
        int n = _f1.Length;
        if (_f1c.Length != n) { _f1c = new double[n]; _f2c = new double[n]; _sc = new double[n]; _gc = new double[n]; }
        Array.Copy(_f1, _f1c, n); Array.Copy(_f2, _f2c, n); Array.Copy(_s, _sc, n); Array.Copy(_g, _gc, n);
    }

    public void Freestream(BoundaryCondition bc, double nu, double speed, Span<double> qt)
    {
        double u = Math.Max(speed, 1e-3);
        double k = Math.Max(1.5 * Math.Pow(bc.TurbIntensity / 100 * u, 2), 1e-12);
        double ratio = Math.Max(bc.TurbViscosityRatio, 1e-4);
        qt[0] = k; qt[1] = k / (ratio * nu);
        qt[2] = 1;
        qt[3] = ReThetaTEquilibrium(bc.TurbIntensity, 0);
    }

    // у γ и Re_θt на стенке нулевой поток: значения внутренней ячейки сохраняются
    public void WallValue(Span<double> qt) => qt[0] = 0;

    public void WallValue(Span<double> qt, double nu, double d)
    {
        qt[0] = 0;
        qt[1] = 60 * nu / (KOmegaSstModel.Beta1 * d * d);
    }

    public bool InitialValue(Span<double> qt, double nu, double d)
    {
        if (!(d > 0) || !double.IsFinite(d)) return false;
        double wWall = 6 * nu / (KOmegaSstModel.Beta1 * d * d);
        if (!(wWall > qt[1])) return false;
        qt[1] = wWall;
        return true;
    }

    public void Scales(ReadOnlySpan<double> qtFree, Span<double> qs)
    {
        qs[0] = Math.Max(qtFree[0], 1e-12) * 10;
        qs[1] = Math.Max(qtFree[1], 1e-12) * 10;
        qs[2] = 1;
        qs[3] = Math.Max(qtFree[3], 20);
    }

    public double EddyViscosity(int c, double rho, double mu, ReadOnlySpan<double> qt)
    {
        double k = Math.Max(qt[0], 0), w = Math.Max(qt[1], 1e-30);
        double sf2 = c < _sc.Length ? _sc[c] * _f2c[c] : 0;
        return rho * KOmegaSstModel.A1 * k / Math.Max(KOmegaSstModel.A1 * w, sf2);
    }

    private double Blend(int cL, int cR) =>
        cR >= 0 && cR < _f1c.Length && cL < _f1c.Length ? 0.5 * (_f1c[cL] + _f1c[cR]) : cL < _f1c.Length ? _f1c[cL] : 1;

    private void Coefficients(int cL, int cR, double mu, double mut, Span<double> d)
    {
        double f1 = Blend(cL, cR);
        double sk = f1 * KOmegaSstModel.SigmaK1 + (1 - f1) * KOmegaSstModel.SigmaK2;
        double sw = f1 * KOmegaSstModel.SigmaW1 + (1 - f1) * KOmegaSstModel.SigmaW2;
        d[0] = mu + sk * mut; d[1] = mu + sw * mut;
        d[2] = mu + mut / SigmaF; d[3] = SigmaThetaT * (mu + mut);
    }

    public void DiffusionFlux(IFlowModel flow, int cL, int cR, double rhoF, double mu, double mut, ReadOnlySpan<double> qtF,
        ReadOnlySpan<double> gx, ReadOnlySpan<double> gy, double nx, double ny, Span<double> fv)
    {
        Span<double> d = stackalloc double[4];
        Coefficients(cL, cR, mu, mut, d);
        double div = flow.IsCompressible ? 1 : 1 / rhoF;
        for (int e = 0; e < 4; e++) fv[e] = d[e] * div * (gx[e] * nx + gy[e] * ny);
    }

    public void CompactDiffusionFlux(IFlowModel flow, int cL, int cR, double rhoF, double mu, double mut,
        ReadOnlySpan<double> qtL, ReadOnlySpan<double> qtR, double dn, Span<double> fv)
    {
        Span<double> d = stackalloc double[4];
        Coefficients(cL, cR, mu, mut, d);
        double div = flow.IsCompressible ? 1 : 1 / rhoF;
        for (int e = 0; e < 4; e++) fv[e] = d[e] * div * (qtR[e] - qtL[e]) / dn;
    }

    public void AddSources(FvSolver s, double[] res, double[] srcJac)
    {
        var mesh = s.Mesh; var flow = s.Flow; var Q = s.Q; var grad = s.Gradients;
        int nv = s.NVar, kk = flow.NFlow, kw = kk + 1, kg = kk + 2, kr = kk + 3, nc = mesh.CellCount;
        if (_f1.Length != nc)
        {
            _f1 = new double[nc]; _f2 = new double[nc]; _s = new double[nc]; _g = new double[nc];
            Array.Fill(_f1, 1); Array.Fill(_g, 1);
        }
        var f1a = _f1; var f2a = _f2; var sa = _s; var ga = _g;
        double kAmb = Sustaining ? Math.Max(s.FreestreamValue(kk), 0) : 0, wAmb = Sustaining ? Math.Max(s.FreestreamValue(kw), 0) : 0;
        const double bs = KOmegaSstModel.BetaStar, sw2 = KOmegaSstModel.SigmaW2;
        Par.For(nc, s.Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                var q = Q.AsSpan(c * nv, nv);
                double rho = flow.Density(q), carrier = flow.ScalarCarrier(q);
                double mu = s.Mu[c], nu = mu / rho;
                double k = Math.Max(q[kk], 0), w = Math.Max(q[kw], 1e-20);
                double gam = Math.Clamp(q[kg], 0, 1), ret = Math.Max(q[kr], 20);
                double y = Math.Max(s.WallDistance[c], 1e-12);
                double u = q[1], v = q[2], U = Math.Max(Math.Sqrt(u * u + v * v), 1e-10);
                double ux = grad[(c * nv + 1) * 2], uy = grad[(c * nv + 1) * 2 + 1];
                double vx = grad[(c * nv + 2) * 2], vy = grad[(c * nv + 2) * 2 + 1];
                double kx = grad[(c * nv + kk) * 2], ky = grad[(c * nv + kk) * 2 + 1];
                double wx = grad[(c * nv + kw) * 2], wy = grad[(c * nv + kw) * 2 + 1];
                double div = ux + vy;
                double S2 = 2 * (ux * ux + vy * vy) + (uy + vx) * (uy + vx);
                double S = Math.Sqrt(S2), Om = Math.Abs(vx - uy);

                // --- перемежаемость
                double rev = y * y * S / nu, rt = k / (nu * w);
                double reThc = CriticalReynolds(ret), fLength = LengthFunction(ret);
                double rw = y * y * w / (500 * nu), fSub = Math.Exp(-(rw / 0.4) * (rw / 0.4));
                fLength = fLength * (1 - fSub) + 40 * fSub;
                double fOn1 = rev / (2.193 * reThc);
                double fOn2 = Math.Min(Math.Max(fOn1, fOn1 * fOn1 * fOn1 * fOn1), 2);
                double fOn3 = Math.Max(1 - Math.Pow(rt / 2.5, 3), 0);
                double fOnset = Math.Max(fOn2 - fOn3, 0);
                double fTurb = Math.Exp(-Math.Pow(rt / 4, 4));
                double sq = Math.Sqrt(gam * fOnset);
                double pg = fLength * Ca1 * S * sq * (1 - Ce1 * gam);
                double eg = Ca2 * Om * gam * fTurb * (Ce2 * gam - 1);

                // --- Re_θt: равновесное значение по местным Tu и λθ
                double tu = Math.Max(100 * Math.Sqrt(2 * k / 3) / U, 0.027);
                double dUds = (u * u * ux + u * v * (uy + vx) + v * v * vy) / (U * U);
                double reEq = ReThetaTEquilibrium(tu, dUds * nu / (U * U));
                double thetaBl = ret * nu / U, deltaBl = 7.5 * thetaBl, delta = 50 * Om * y / U * deltaBl;
                double rw2 = y * y * w / nu, fWake = Math.Exp(-(rw2 / 1e5) * (rw2 / 1e5));
                double yd = delta > 0 ? y / delta : 1e3;
                double eArg = (Ce2 * gam - 1) / (Ce2 - 1);
                double fTheta = Math.Min(Math.Max(fWake * Math.Exp(-yd * yd * yd * yd), 1 - eArg * eArg), 1);
                double tScale = 500 * nu / (U * U);
                double pr = CThetaT / tScale * (reEq - q[kr]) * (1 - fTheta);

                // --- отрывной переход и эффективная перемежаемость
                double fReattach = Math.Exp(-Math.Pow(rt / 20, 4));
                double gSep = Math.Min(S1 * Math.Max(0, rev / (3.235 * reThc) - 1) * fReattach, 2) * fTheta;
                double gEff = Math.Max(gam, gSep);
                ga[c] = gEff;

                // --- SST с поправками перехода
                double gkw = kx * wx + ky * wy;
                double cdkw = Math.Max(2 * sw2 / w * gkw, 1e-20);
                double sqk = Math.Sqrt(k);
                double a1 = Math.Max(sqk / (bs * w * y), 500 * nu / (y * y * w));
                double arg1 = Math.Min(a1, 4 * sw2 * k / (cdkw * y * y));
                double f1 = Math.Tanh(arg1 * arg1 * arg1 * arg1);
                double ry = y * sqk / nu, f3 = Math.Exp(-Math.Pow(ry / 120, 8));
                f1 = Math.Max(f1, f3);
                double arg2 = Math.Max(2 * sqk / (bs * w * y), 500 * nu / (y * y * w));
                double f2 = Math.Tanh(arg2 * arg2);
                f1a[c] = f1; f2a[c] = f2; sa[c] = S;

                double nut = KOmegaSstModel.A1 * k / Math.Max(KOmegaSstModel.A1 * w, S * f2);
                double beta = f1 * KOmegaSstModel.Beta1 + (1 - f1) * KOmegaSstModel.Beta2;
                double gamma = f1 * KOmegaSstModel.Gamma1 + (1 - f1) * KOmegaSstModel.Gamma2;
                double P = nut * (S2 - 2.0 / 3.0 * div * div) - 2.0 / 3.0 * k * div;
                P = Math.Clamp(P, 0, 10 * bs * k * w);
                double Pw = nut > 1e-30 ? gamma / nut * P : gamma * S2;
                double dFac = Math.Min(Math.Max(gEff, 0.1), 1);
                double srcK = gEff * P - dFac * bs * k * w + bs * kAmb * wAmb;
                double srcW = Pw - beta * (w * w - wAmb * wAmb) + 2 * (1 - f1) * sw2 / w * gkw;

                double a = s.CellVolume[c];
                res[c * nv + kk] -= carrier * srcK * a;
                res[c * nv + kw] -= carrier * srcW * a;
                res[c * nv + kg] -= carrier * (pg - eg) * a;
                res[c * nv + kr] -= carrier * pr * a;
                int j = c * 4;
                srcJac[j] = dFac * bs * w;
                srcJac[j + 1] = 2 * beta * w + Math.Max(-2 * (1 - f1) * sw2 / (w * w) * gkw, 0);
                srcJac[j + 2] = fLength * Ca1 * S * sq * Ce1 + Ca2 * Om * fTurb * Math.Max(2 * Ce2 * gam - 1, 0);
                srcJac[j + 3] = CThetaT / tScale * (1 - fTheta);
            }
        }, 1024);
    }

    /// <summary>
    /// Равновесное Re_θt по интенсивности турбулентности Tu (%) и параметру градиента давления λθ = θ²/ν·dU/ds
    /// (корреляция Лэнгтри–Ментера; λθ ∈ [−0.1, 0.1], Tu ≥ 0.027 %, Re_θt ≥ 20). Здесь λθ задаётся как
    /// ν/U²·dU/ds, и θ находится итерациями по самой корреляции: λθ = (Re_θt)²·ν/U²·dU/ds.
    /// </summary>
    public static double ReThetaTEquilibrium(double tu, double kappa)
    {
        tu = Math.Max(tu, 0.027);
        double baseRe = tu <= 1.3 ? 1173.51 - 589.428 * tu + 0.2196 / (tu * tu) : 331.5 * Math.Pow(tu - 0.5658, -0.671);
        double re = Math.Max(baseRe, 20);
        if (kappa == 0) return re;
        for (int it = 0; it < 10; it++)
        {
            double lam = Math.Clamp(re * re * kappa, -0.1, 0.1);
            double f = lam <= 0
                ? 1 - (-12.986 * lam - 123.66 * lam * lam - 405.689 * lam * lam * lam) * Math.Exp(-Math.Pow(tu / 1.5, 1.5))
                : 1 + 0.275 * (1 - Math.Exp(-35 * lam)) * Math.Exp(-tu / 0.5);
            double next = Math.Max(baseRe * f, 20);
            if (Math.Abs(next - re) < 1e-6 * re) { re = next; break; }
            re = 0.5 * (re + next);
        }
        return re;
    }

    /// <summary>Критическое Re_θc (где начинает расти перемежаемость) по переносимому Re_θt.</summary>
    public static double CriticalReynolds(double r) =>
        r <= 1870
            ? r - (396.035e-2 - 120.656e-4 * r + 868.230e-6 * r * r - 696.506e-9 * r * r * r + 174.105e-12 * r * r * r * r)
            : r - (593.11 + 0.482 * (r - 1870));

    /// <summary>Функция длины зоны перехода F_length.</summary>
    public static double LengthFunction(double r) =>
        r < 400 ? 398.189e-1 - 119.270e-4 * r - 132.567e-6 * r * r
        : r < 596 ? 263.404 - 123.939e-2 * r + 194.548e-5 * r * r - 101.695e-8 * r * r * r
        : r < 1200 ? 0.5 - (r - 596) * 3e-4
        : 0.3188;

    public double ClampIncrement(int eq, double cur, double d, double wScale)
    {
        if (eq == 2) return Math.Clamp(d, -0.5 * wScale, 0.5 * wScale);
        if (eq == 3) return Math.Clamp(d, -0.3 * Math.Max(cur, wScale * 0.05), 0.3 * Math.Max(cur, wScale * 0.05));
        double lim = 0.5 * Math.Max(cur, wScale * 0.01);
        return Math.Clamp(d, -0.5 * Math.Max(cur, 0), lim);
    }

    public bool IsPositive(int eq) => true;
}
