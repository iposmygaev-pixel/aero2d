using System.Numerics;

namespace Aero2D.Core.Aeroelastic;

/// <summary>
/// Нестационарная аэродинамика тонкого профиля в несжимаемом потоке: функция Теодорсена C(k) (гармоническое
/// движение) и её приближение Джонса (функция Вагнера φ(τ) ≈ 1 − A₁e^{−β₁τ} − A₂e^{−β₂τ}, τ = Ut/b).
/// Приведённая частота k = ωb/U (b — полухорда).
/// </summary>
public static class Theodorsen
{
    /// <summary>Коэффициенты приближения Джонса функции Вагнера.</summary>
    public const double A1 = 0.165, B1 = 0.0455, A2 = 0.335, B2 = 0.3;

    /// <summary>C(k) = H₁⁽²⁾(k) / (H₁⁽²⁾(k) + i·H₀⁽²⁾(k)); C(0) = 1, C(∞) = 1/2.</summary>
    public static Complex C(double k)
    {
        if (k < 0) k = -k;
        if (k == 0) return Complex.One;
        if (k > 1e6) return new Complex(0.5, 0);
        var h0 = new Complex(Bessel.J0(k), -Bessel.Y0(k));
        var h1 = new Complex(Bessel.J1(k), -Bessel.Y1(k));
        return h1 / (h1 + Complex.ImaginaryOne * h0);
    }

    /// <summary>Приближение Джонса: C(p) = 1/2 + A₁β₁/(p + β₁) + A₂β₂/(p + β₂), p = ik для гармонического движения.</summary>
    public static Complex Jones(Complex p) => 0.5 + A1 * B1 / (p + B1) + A2 * B2 / (p + B2);

    /// <summary>Функция Вагнера в приближении Джонса: рост подъёмной силы после мгновенного изменения угла атаки.</summary>
    public static double Wagner(double tau) => tau < 0 ? 0 : 1 - A1 * Math.Exp(-B1 * tau) - A2 * Math.Exp(-B2 * tau);
}

/// <summary>Функции Бесселя J₀, J₁, Y₀, Y₁ (рациональные приближения, точность ~10⁻⁸) для x &gt; 0.</summary>
public static class Bessel
{
    public static double J0(double x)
    {
        double ax = Math.Abs(x);
        if (ax < 8)
        {
            double y = x * x;
            double a1 = 57568490574.0 + y * (-13362590354.0 + y * (651619640.7 + y * (-11214424.18 + y * (77392.33017 + y * -184.9052456))));
            double a2 = 57568490411.0 + y * (1029532985.0 + y * (9494680.718 + y * (59272.64853 + y * (267.8532712 + y))));
            return a1 / a2;
        }
        var (p, q, xx, z) = Far0(ax);
        return Math.Sqrt(0.636619772 / ax) * (Math.Cos(xx) * p - z * Math.Sin(xx) * q);
    }

    public static double Y0(double x)
    {
        if (x <= 0) throw new ArgumentOutOfRangeException(nameof(x));
        if (x < 8)
        {
            double y = x * x;
            double a1 = -2957821389.0 + y * (7062834065.0 + y * (-512359803.6 + y * (10879881.29 + y * (-86327.92757 + y * 228.4622733))));
            double a2 = 40076544269.0 + y * (745249964.8 + y * (7189466.438 + y * (47447.26470 + y * (226.1030244 + y))));
            return a1 / a2 + 0.636619772 * J0(x) * Math.Log(x);
        }
        var (p, q, xx, z) = Far0(x);
        return Math.Sqrt(0.636619772 / x) * (Math.Sin(xx) * p + z * Math.Cos(xx) * q);
    }

    public static double J1(double x)
    {
        double ax = Math.Abs(x);
        if (ax < 8)
        {
            double y = x * x;
            double a1 = x * (72362614232.0 + y * (-7895059235.0 + y * (242396853.1 + y * (-2972611.439 + y * (15704.48260 + y * -30.16036606)))));
            double a2 = 144725228442.0 + y * (2300535178.0 + y * (18583304.74 + y * (99447.43394 + y * (376.9991397 + y))));
            return a1 / a2;
        }
        var (p, q, xx, z) = Far1(ax);
        double r = Math.Sqrt(0.636619772 / ax) * (Math.Cos(xx) * p - z * Math.Sin(xx) * q);
        return x < 0 ? -r : r;
    }

    public static double Y1(double x)
    {
        if (x <= 0) throw new ArgumentOutOfRangeException(nameof(x));
        if (x < 8)
        {
            double y = x * x;
            double a1 = x * (-0.4900604943e13 + y * (0.1275274390e13 + y * (-0.5153438139e11 + y * (0.7349264551e9 + y * (-0.4237922726e7 + y * 0.8511937935e4)))));
            double a2 = 0.2499580570e14 + y * (0.4244419664e12 + y * (0.3733650367e10 + y * (0.2245904002e8 + y * (0.1020426050e6 + y * (0.3549632885e3 + y)))));
            return a1 / a2 + 0.636619772 * (J1(x) * Math.Log(x) - 1 / x);
        }
        var (p, q, xx, z) = Far1(x);
        return Math.Sqrt(0.636619772 / x) * (Math.Sin(xx) * p + z * Math.Cos(xx) * q);
    }

    private static (double P, double Q, double Xx, double Z) Far0(double ax)
    {
        double z = 8 / ax, y = z * z, xx = ax - 0.785398164;
        double p = 1 + y * (-0.1098628627e-2 + y * (0.2734510407e-4 + y * (-0.2073370639e-5 + y * 0.2093887211e-6)));
        double q = -0.1562499995e-1 + y * (0.1430488765e-3 + y * (-0.6911147651e-5 + y * (0.7621095161e-6 - y * 0.934935152e-7)));
        return (p, q, xx, z);
    }

    private static (double P, double Q, double Xx, double Z) Far1(double ax)
    {
        double z = 8 / ax, y = z * z, xx = ax - 2.356194491;
        double p = 1 + y * (0.183105e-2 + y * (-0.3516396496e-4 + y * (0.2457520174e-5 + y * -0.240337019e-6)));
        double q = 0.04687499995 + y * (-0.2002690873e-3 + y * (0.8449199096e-5 + y * (-0.88228987e-6 + y * 0.105787412e-6)));
        return (p, q, xx, z);
    }
}
