namespace Aero2D.Core.Solvers;

/// <summary>
/// Численный невязкий поток через грань для переменных течения (первые NFlow компонент).
/// Переносимые скаляры (турбулентность) решатель переносит противопоточно по массовому потоку.
/// Новая схема реализует этот интерфейс; модель течения выбирает её в <see cref="IFlowModel.CreateFluxScheme"/>.
/// </summary>
public interface IFluxScheme
{
    void Flux(IFlowModel model, ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> f);
}

/// <summary>Схема Русанова (локальный Лакс–Фридрихс) — подходит для любой модели течения.</summary>
public sealed class RusanovFlux : IFluxScheme
{
    public void Flux(IFlowModel m, ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> F)
    {
        int n = m.NFlow;
        Span<double> fl = stackalloc double[n], fr = stackalloc double[n], wl = stackalloc double[n], wr = stackalloc double[n];
        m.PhysicalFlux(qL, nx, ny, fl); m.PhysicalFlux(qR, nx, ny, fr);
        m.PrimToCons(qL, wl); m.PrimToCons(qR, wr);
        double lam = Math.Max(m.SpectralRadius(qL, nx, ny), m.SpectralRadius(qR, nx, ny));
        for (int k = 0; k < n; k++) F[k] = 0.5 * (fl[k] + fr[k]) - 0.5 * lam * (wr[k] - wl[k]);
    }
}

/// <summary>Схема Роу для совершенного газа с энтропийной поправкой Хартена.</summary>
public sealed class RoeFlux : IFluxScheme
{
    private readonly double _g;
    private readonly bool _lowMach;
    /// <param name="lowMach">Поправка Рипера (LMRoe): скачок нормальной скорости в диссипации масштабируется
    /// на min(1, M_лок). Убирает избыточную диссипацию при M &lt; 0.3, на трансзвуке не влияет.</param>
    public RoeFlux(double gamma, bool lowMach = false) { _g = gamma; _lowMach = lowMach; }

    public void Flux(IFlowModel m, ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> F)
    {
        double g = _g;
        double rL = qL[0], uL = qL[1], vL = qL[2], pL = qL[3];
        double rR = qR[0], uR = qR[1], vR = qR[2], pR = qR[3];
        double HL = g / (g - 1) * pL / rL + 0.5 * (uL * uL + vL * vL);
        double HR = g / (g - 1) * pR / rR + 0.5 * (uR * uR + vR * vR);
        double sL = Math.Sqrt(rL), sR = Math.Sqrt(rR), sw = 1 / (sL + sR);
        double r = sL * sR, u = (sL * uL + sR * uR) * sw, v = (sL * vL + sR * vR) * sw, H = (sL * HL + sR * HR) * sw;
        double q2 = u * u + v * v;
        double c = Math.Sqrt(Math.Max((g - 1) * (H - 0.5 * q2), 1e-12));
        double vn = u * nx + v * ny, vt = -u * ny + v * nx;
        double vnL = uL * nx + vL * ny, vnR = uR * nx + vR * ny;
        double dp = pR - pL, dr = rR - rL, dvn = vnR - vnL, dvt = (-uR * ny + vR * nx) - (-uL * ny + vL * nx);
        if (_lowMach)
        {
            double mL = Math.Sqrt((uL * uL + vL * vL) * rL / (g * pL)), mR = Math.Sqrt((uR * uR + vR * vR) * rR / (g * pR));
            dvn *= Math.Min(1, Math.Max(mL, mR));
        }
        double l1 = Math.Abs(vn - c), l2 = Math.Abs(vn), l3 = Math.Abs(vn + c);
        double delta = 0.1 * c; // энтропийная поправка Хартена
        if (l1 < delta) l1 = (l1 * l1 + delta * delta) / (2 * delta);
        if (l3 < delta) l3 = (l3 * l3 + delta * delta) / (2 * delta);
        double a1 = (dp - r * c * dvn) / (2 * c * c), a2 = dr - dp / (c * c), a3 = (dp + r * c * dvn) / (2 * c * c);
        double d0 = l1 * a1 + l2 * a2 + l3 * a3;
        double d1 = l1 * a1 * (u - c * nx) + l2 * (a2 * u - r * dvt * ny) + l3 * a3 * (u + c * nx);
        double d2 = l1 * a1 * (v - c * ny) + l2 * (a2 * v + r * dvt * nx) + l3 * a3 * (v + c * ny);
        double d3 = l1 * a1 * (H - c * vn) + l2 * (a2 * 0.5 * q2 + r * dvt * vt) + l3 * a3 * (H + c * vn);
        F[0] = 0.5 * (rL * vnL + rR * vnR - d0);
        F[1] = 0.5 * (rL * uL * vnL + pL * nx + rR * uR * vnR + pR * nx - d1);
        F[2] = 0.5 * (rL * vL * vnL + pL * ny + rR * vR * vnR + pR * ny - d2);
        F[3] = 0.5 * (rL * HL * vnL + rR * HR * vnR - d3);
    }
}

/// <summary>Поток типа Роу для искусственной сжимаемости: |A| по формуле Сильвестра.</summary>
public sealed class ArtificialCompressibilityRoeFlux : IFluxScheme
{
    private readonly double _beta;
    public ArtificialCompressibilityRoeFlux(double beta) => _beta = beta;

    public void Flux(IFlowModel m, ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> F)
    {
        double u = 0.5 * (qL[1] + qR[1]), v = 0.5 * (qL[2] + qR[2]);
        double vn = u * nx + v * ny, c = Math.Sqrt(vn * vn + _beta);
        Span<double> A = stackalloc double[9];
        A[0] = 0; A[1] = _beta * nx; A[2] = _beta * ny;
        A[3] = nx; A[4] = vn + u * nx; A[5] = u * ny;
        A[6] = ny; A[7] = v * nx; A[8] = vn + v * ny;
        Span<double> lam = stackalloc double[3]; lam[0] = vn; lam[1] = vn + c; lam[2] = vn - c;
        Span<double> dW = stackalloc double[3];
        for (int k = 0; k < 3; k++) dW[k] = qR[k] - qL[k];
        // |A| dW = Σ_k |λ_k| Π_{j≠k} (A - λ_j I) dW / (λ_k - λ_j)
        Span<double> acc = stackalloc double[3]; acc.Clear();
        Span<double> t = stackalloc double[3]; Span<double> t2 = stackalloc double[3];
        for (int k = 0; k < 3; k++)
        {
            dW.CopyTo(t);
            double den = 1;
            for (int j = 0; j < 3; j++)
            {
                if (j == k) continue;
                for (int r = 0; r < 3; r++) t2[r] = A[3 * r] * t[0] + A[3 * r + 1] * t[1] + A[3 * r + 2] * t[2] - lam[j] * t[r];
                t2.CopyTo(t);
                den *= lam[k] - lam[j];
            }
            double s = Math.Abs(lam[k]) / den;
            for (int r = 0; r < 3; r++) acc[r] += s * t[r];
        }
        int nf = m.NFlow;
        Span<double> fl = stackalloc double[nf], fr = stackalloc double[nf];
        m.PhysicalFlux(qL, nx, ny, fl); m.PhysicalFlux(qR, nx, ny, fr);
        for (int k = 0; k < 3; k++) F[k] = 0.5 * (fl[k] + fr[k] - acc[k]);
        // температура (уравнение энергии) — против потока по объёмному расходу, как переносимые скаляры
        if (nf > 3) { double vol = F[0] / _beta; F[3] = vol * (vol >= 0 ? qL[3] : qR[3]); }
    }
}

/// <summary>
/// AUSM+-up (Liou, 2006) для совершенного газа: расщепление на конвективную и «давленческую» части
/// с поправками для малых чисел Маха (масштаб fa по числу Маха набегающего потока).
/// Хорошо разрешает скачки и контактные разрывы, не требует энтропийной поправки.
/// </summary>
public sealed class AusmPlusUpFlux : IFluxScheme
{
    private readonly double _g, _minf2;
    private const double Kp = 0.25, Ku = 0.75, Sigma = 1.0, Beta = 1.0 / 8.0;

    public AusmPlusUpFlux(double gamma, double machInf)
    {
        _g = gamma;
        double m = Math.Max(machInf, 0.05);
        _minf2 = m * m;
    }

    private static double M1p(double m) => 0.5 * (m + Math.Abs(m));
    private static double M1m(double m) => 0.5 * (m - Math.Abs(m));
    private static double M2p(double m) => 0.25 * (m + 1) * (m + 1);
    private static double M2m(double m) => -0.25 * (m - 1) * (m - 1);
    private static double M4p(double m) => Math.Abs(m) >= 1 ? M1p(m) : M2p(m) * (1 - 16 * Beta * M2m(m));
    private static double M4m(double m) => Math.Abs(m) >= 1 ? M1m(m) : M2m(m) * (1 + 16 * Beta * M2p(m));
    private static double P5p(double m, double a) => Math.Abs(m) >= 1 ? M1p(m) / m : M2p(m) * ((2 - m) - 16 * a * m * M2m(m));
    private static double P5m(double m, double a) => Math.Abs(m) >= 1 ? M1m(m) / m : M2m(m) * ((-2 - m) + 16 * a * m * M2p(m));

    public void Flux(IFlowModel model, ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> F)
    {
        double g = _g;
        double rL = qL[0], uL = qL[1], vL = qL[2], pL = qL[3];
        double rR = qR[0], uR = qR[1], vR = qR[2], pR = qR[3];
        double vnL = uL * nx + vL * ny, vnR = uR * nx + vR * ny;
        double HL = g / (g - 1) * pL / rL + 0.5 * (uL * uL + vL * vL);
        double HR = g / (g - 1) * pR / rR + 0.5 * (uR * uR + vR * vR);
        // скорость звука на грани по критической (Liou)
        double asL = Math.Sqrt(2 * (g - 1) / (g + 1) * HL), asR = Math.Sqrt(2 * (g - 1) / (g + 1) * HR);
        double ahL = asL * asL / Math.Max(asL, vnL), ahR = asR * asR / Math.Max(asR, -vnR);
        double a = Math.Min(ahL, ahR);
        double ML = vnL / a, MR = vnR / a;
        double mb2 = 0.5 * (vnL * vnL + vnR * vnR) / (a * a);
        double m02 = Math.Min(1, Math.Max(mb2, _minf2));
        double m0 = Math.Sqrt(m02);
        double fa = m0 * (2 - m0);
        double alpha = 3.0 / 16.0 * (-4 + 5 * fa * fa);
        double rh = 0.5 * (rL + rR);
        double mp = -Kp / fa * Math.Max(1 - Sigma * mb2, 0) * (pR - pL) / (rh * a * a);
        double mh = M4p(ML) + M4m(MR) + mp;
        double p5p = P5p(ML, alpha), p5m = P5m(MR, alpha);
        double pu = -Ku * p5p * p5m * (rL + rR) * fa * a * (vnR - vnL);
        double ph = p5p * pL + p5m * pR + pu;
        double mdot = a * mh * (mh > 0 ? rL : rR);
        if (mdot >= 0) { F[0] = mdot; F[1] = mdot * uL; F[2] = mdot * vL; F[3] = mdot * HL; }
        else { F[0] = mdot; F[1] = mdot * uR; F[2] = mdot * vR; F[3] = mdot * HR; }
        F[1] += ph * nx; F[2] += ph * ny;
    }
}

/// <summary>
/// HLLC (Toro) для совершенного газа: приближённый решатель Римана с восстановлением контактного разрыва.
/// Оценки скоростей волн — по Эйнфельдту (среднее по Роу). Положительно-сохраняющая, надёжна на сильных скачках.
/// </summary>
public sealed class HllcFlux : IFluxScheme
{
    private readonly double _g;
    public HllcFlux(double gamma) => _g = gamma;

    public void Flux(IFlowModel model, ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, double nx, double ny, Span<double> F)
    {
        double g = _g;
        double rL = qL[0], uL = qL[1], vL = qL[2], pL = qL[3];
        double rR = qR[0], uR = qR[1], vR = qR[2], pR = qR[3];
        double vnL = uL * nx + vL * ny, vnR = uR * nx + vR * ny;
        double EL = pL / (g - 1) + 0.5 * rL * (uL * uL + vL * vL), ER = pR / (g - 1) + 0.5 * rR * (uR * uR + vR * vR);
        double cL = Math.Sqrt(g * pL / rL), cR = Math.Sqrt(g * pR / rR);
        double sL = Math.Sqrt(rL), sR = Math.Sqrt(rR), sw = 1 / (sL + sR);
        double ut = (sL * uL + sR * uR) * sw, vt = (sL * vL + sR * vR) * sw;
        double Ht = (sL * (EL + pL) / rL + sR * (ER + pR) / rR) * sw;
        double ct = Math.Sqrt(Math.Max((g - 1) * (Ht - 0.5 * (ut * ut + vt * vt)), 1e-12));
        double vnt = ut * nx + vt * ny;
        double SL = Math.Min(vnL - cL, vnt - ct), SR = Math.Max(vnR + cR, vnt + ct);
        double den = rL * (SL - vnL) - rR * (SR - vnR);
        double Ss = (pR - pL + rL * vnL * (SL - vnL) - rR * vnR * (SR - vnR)) / den;

        if (SL >= 0) { Phys(rL, uL, vL, pL, EL, vnL, nx, ny, F); return; }
        if (SR <= 0) { Phys(rR, uR, vR, pR, ER, vnR, nx, ny, F); return; }
        bool left = Ss >= 0;
        double r = left ? rL : rR, u = left ? uL : uR, v = left ? vL : vR, p = left ? pL : pR, E = left ? EL : ER;
        double vn = left ? vnL : vnR, S = left ? SL : SR;
        Phys(r, u, v, p, E, vn, nx, ny, F);
        double f = r * (S - vn) / (S - Ss);
        double us0 = f, us1 = f * (u + (Ss - vn) * nx), us2 = f * (v + (Ss - vn) * ny);
        double us3 = f * (E / r + (Ss - vn) * (Ss + p / (r * (S - vn))));
        F[0] += S * (us0 - r); F[1] += S * (us1 - r * u); F[2] += S * (us2 - r * v); F[3] += S * (us3 - E);
    }

    private static void Phys(double r, double u, double v, double p, double E, double vn, double nx, double ny, Span<double> F)
    {
        F[0] = r * vn; F[1] = r * u * vn + p * nx; F[2] = r * v * vn + p * ny; F[3] = (E + p) * vn;
    }
}
