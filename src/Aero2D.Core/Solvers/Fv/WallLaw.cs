namespace Aero2D.Core.Solvers;

/// <summary>
/// Закон стенки Сполдинга (Spalding, J. Appl. Mech. 28, 1961) — одна формула для вязкого подслоя, буферной зоны
/// и логарифмического слоя:
/// y⁺ = u⁺ + e^(−κB)·[e^(κu⁺) − 1 − κu⁺ − (κu⁺)²/2 − (κu⁺)³/6], κ = 0.41, B = 5.2.
/// По скорости u в центре пристенной ячейки и её расстоянию y до стенки известно R = u·y/ν = u⁺·y⁺; u⁺ находится
/// методом Ньютона с отрезком [0, √R] (y⁺ ≥ u⁺, поэтому u⁺ ≤ √R), затем u_τ = u/u⁺ и τ_w = ρu_τ².
/// Эффективная вязкость стенки μ_w = τ_w·y/u = μ·R/u⁺² (не меньше μ): с ней двухточечный вязкий поток μ_w·u/y
/// между стенкой и центром ячейки даёт напряжение по закону стенки при любом y⁺ — в подслое μ_w = μ.
/// </summary>
public static class WallLaw
{
    public const double Kappa = 0.41, B = 5.2;
    private static readonly double EkB = Math.Exp(-Kappa * B);

    /// <summary>y⁺ по u⁺ (формула Сполдинга).</summary>
    public static double YPlus(double uPlus)
    {
        double k = Kappa * uPlus;
        return uPlus + EkB * (ExpTail(k));
    }

    /// <summary>dy⁺/du⁺: 1 в подслое, растёт как e^(κu⁺) в логарифмическом слое.</summary>
    public static double DyPlusDuPlus(double uPlus)
    {
        double k = Kappa * uPlus;
        // d/du [e^k − 1 − k − k²/2 − k³/6] = κ·(e^k − 1 − k − k²/2)
        return 1 + EkB * Kappa * ExpTail2(k);
    }

    // e^k − 1 − k − k²/2 − k³/6 без потери точности при малых k (ряд с k⁴/24)
    private static double ExpTail(double k)
    {
        if (k < 0.5)
        {
            double t = k * k * k * k / 24, s = t, n = 4;
            for (int i = 0; i < 12; i++) { n++; t *= k / n; s += t; }
            return s;
        }
        return Math.Exp(k) - 1 - k - k * k / 2 - k * k * k / 6;
    }

    // e^k − 1 − k − k²/2 (производная хвоста по k)
    private static double ExpTail2(double k)
    {
        if (k < 0.5)
        {
            double t = k * k * k / 6, s = t, n = 3;
            for (int i = 0; i < 12; i++) { n++; t *= k / n; s += t; }
            return s;
        }
        return Math.Exp(k) - 1 - k - k * k / 2;
    }

    /// <summary>u⁺ по R = u·y/ν (≥ 0). Сходится до машинной точности: результат дифференцируется конечными разностями.</summary>
    public static double UPlus(double r)
    {
        if (!(r > 0)) return 0;
        double hi = Math.Sqrt(r), lo = 0;
        // начальное приближение: подслой (u⁺ = √R) или логарифмический закон u⁺ = ln(y⁺)/κ + B, y⁺ = R/u⁺
        double u = hi;
        if (r > 100)
        {
            u = 20;
            for (int i = 0; i < 4; i++) u = Math.Log(Math.Max(r / u, 1)) / Kappa + B;
            u = Math.Clamp(u, 1e-3 * hi, hi);
        }
        for (int it = 0; it < 60; it++)
        {
            // h(u) = u·y⁺(u) − R, h' = y⁺ + u·dy⁺/du⁺ > 0
            double yp = YPlus(u), h = u * yp - r;
            if (h > 0) hi = u; else lo = u;
            double dh = yp + u * DyPlusDuPlus(u);
            double un = u - h / dh;
            if (!(un > lo && un < hi)) un = 0.5 * (lo + hi);
            if (Math.Abs(un - u) <= 1e-15 * u) { u = un; break; }
            u = un;
        }
        return u;
    }

    /// <summary>u⁺ по y⁺ (обращение формулы Сполдинга; u⁺ ≤ y⁺).</summary>
    public static double UPlusOfYPlus(double yPlus)
    {
        if (!(yPlus > 0)) return 0;
        double lo = 0, hi = yPlus;
        double u = yPlus < 5 ? yPlus : Math.Min(Math.Log(yPlus) / Kappa + B, yPlus);
        for (int it = 0; it < 60; it++)
        {
            double h = YPlus(u) - yPlus;
            if (h > 0) hi = u; else lo = u;
            double un = u - h / DyPlusDuPlus(u);
            if (!(un > lo && un < hi)) un = 0.5 * (lo + hi);
            if (Math.Abs(un - u) <= 1e-15 * u) { u = un; break; }
            u = un;
        }
        return u;
    }

    /// <summary>
    /// Эффективная вязкость стенки μ_w = μ·R/u⁺², R = ρ·u·y/μ (u — касательная скорость относительно стенки в центре
    /// пристенной ячейки, y — её расстояние до стенки). Не меньше μ.
    /// </summary>
    public static double EffectiveViscosity(double mu, double rho, double u, double y)
    {
        double r = rho * Math.Abs(u) * y / mu;
        if (r < 1e-8) return mu; // подслой: u⁺ = √R, μ_w = μ
        double up = UPlus(r);
        return Math.Max(mu * r / (up * up), mu);
    }

    /// <summary>Скорость трения u_τ = u/u⁺ по закону стенки (u — касательная скорость в центре пристенной ячейки).</summary>
    public static double FrictionVelocity(double nu, double u, double y)
    {
        double r = Math.Abs(u) * y / nu;
        if (r < 1e-12) return Math.Sqrt(nu * Math.Abs(u) / y);
        return Math.Abs(u) / UPlus(r);
    }
}
