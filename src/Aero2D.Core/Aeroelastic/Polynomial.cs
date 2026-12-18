using System.Numerics;

namespace Aero2D.Core.Aeroelastic;

/// <summary>Многочлен с комплексными коэффициентами (по возрастанию степеней) и его корни (метод Эрлиха–Аберта).</summary>
public sealed class Polynomial
{
    public Complex[] C { get; }
    public Polynomial(params Complex[] c) => C = Trim(c);
    public static Polynomial Real(params double[] c) => new(c.Select(x => new Complex(x, 0)).ToArray());
    public int Degree => C.Length - 1;

    private static Complex[] Trim(Complex[] c)
    {
        int n = c.Length;
        while (n > 1 && c[n - 1] == Complex.Zero) n--;
        return n == 0 ? new[] { Complex.Zero } : c[..n];
    }

    public Complex At(Complex z)
    {
        Complex s = 0;
        for (int i = C.Length - 1; i >= 0; i--) s = s * z + C[i];
        return s;
    }

    public static Polynomial operator +(Polynomial a, Polynomial b)
    {
        var r = new Complex[Math.Max(a.C.Length, b.C.Length)];
        for (int i = 0; i < a.C.Length; i++) r[i] += a.C[i];
        for (int i = 0; i < b.C.Length; i++) r[i] += b.C[i];
        return new Polynomial(r);
    }
    public static Polynomial operator -(Polynomial a, Polynomial b) => a + b * -1;
    public static Polynomial operator *(Polynomial a, Complex s) => new(a.C.Select(x => x * s).ToArray());
    public static Polynomial operator *(Polynomial a, Polynomial b)
    {
        var r = new Complex[a.C.Length + b.C.Length - 1];
        for (int i = 0; i < a.C.Length; i++)
            for (int j = 0; j < b.C.Length; j++) r[i + j] += a.C[i] * b.C[j];
        return new Polynomial(r);
    }

    /// <summary>Все корни (с учётом кратности). Итерации Эрлиха–Аберта, затем уточнение Ньютоном.</summary>
    public Complex[] Roots()
    {
        int n = Degree;
        if (n < 1) return Array.Empty<Complex>();
        var a = C.Select(x => x / C[n]).ToArray(); // приведённый многочлен
        if (n == 1) return new[] { -a[0] };
        if (n == 2)
        {
            var d = Complex.Sqrt(a[1] * a[1] - 4 * a[0]);
            var q = -0.5 * (a[1] + (Complex.Abs(a[1] + d) >= Complex.Abs(a[1] - d) ? d : -d));
            return q == Complex.Zero ? new[] { Complex.Zero, Complex.Zero } : new[] { q, a[0] / q };
        }
        // начальные приближения на окружности радиуса оценки Коши (с поворотом, чтобы не попасть на симметрию)
        double rad = 0;
        for (int i = 0; i < n; i++) rad = Math.Max(rad, Math.Pow(Complex.Abs(a[i]), 1.0 / (n - i)));
        rad = Math.Max(rad, 1e-12);
        var z = new Complex[n];
        for (int i = 0; i < n; i++) z[i] = Complex.FromPolarCoordinates(rad, 2 * Math.PI * i / n + 0.4);
        var p = new Polynomial(a);
        for (int it = 0; it < 500; it++)
        {
            double worst = 0;
            for (int i = 0; i < n; i++)
            {
                var (v, dv) = p.ValueAndDerivative(z[i]);
                if (v == Complex.Zero) continue;
                var ratio = v / dv;
                Complex s = 0;
                for (int j = 0; j < n; j++) if (j != i) s += 1 / (z[i] - z[j]);
                var w = ratio / (1 - ratio * s);
                if (!double.IsFinite(w.Real) || !double.IsFinite(w.Imaginary)) w = ratio;
                z[i] -= w;
                worst = Math.Max(worst, Complex.Abs(w) / Math.Max(Complex.Abs(z[i]), 1e-300));
            }
            if (worst < 1e-15) break;
        }
        for (int i = 0; i < n; i++)
            for (int it = 0; it < 3; it++)
            {
                var (v, dv) = p.ValueAndDerivative(z[i]);
                if (dv == Complex.Zero) break;
                z[i] -= v / dv;
            }
        return z;
    }

    private (Complex V, Complex D) ValueAndDerivative(Complex z)
    {
        Complex v = 0, d = 0;
        for (int i = C.Length - 1; i >= 0; i--) { d = d * z + v; v = v * z + C[i]; }
        return (v, d);
    }
}
