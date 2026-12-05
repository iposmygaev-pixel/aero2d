namespace Aero2D.Core.Geometry;

/// <summary>Кубический сплайн (естественный или периодический) по возрастающим узлам.</summary>
public sealed class CubicSpline
{
    private readonly double[] _x, _y, _m; // _m — вторые производные в узлах

    private CubicSpline(double[] x, double[] y, double[] m) { _x = x; _y = y; _m = m; }

    public static CubicSpline Build(double[] x, double[] y, bool periodic)
    {
        int n = x.Length;
        if (n < 3) return new CubicSpline(x, y, new double[n]);
        var h = new double[n - 1];
        for (int i = 0; i < n - 1; i++) h[i] = Math.Max(x[i + 1] - x[i], 1e-300);
        double[] m;
        if (!periodic)
        {
            m = new double[n];
            int k = n - 2;
            var a = new double[k]; var b = new double[k]; var c = new double[k]; var d = new double[k];
            for (int i = 1; i < n - 1; i++)
            {
                a[i - 1] = h[i - 1]; b[i - 1] = 2 * (h[i - 1] + h[i]); c[i - 1] = h[i];
                d[i - 1] = 6 * ((y[i + 1] - y[i]) / h[i] - (y[i] - y[i - 1]) / h[i - 1]);
            }
            var sol = Tridiag.Solve(a, b, c, d);
            for (int i = 0; i < k; i++) m[i + 1] = sol[i];
        }
        else
        {
            // y[n-1] == y[0]; неизвестные m[0..n-2], m[n-1] = m[0]
            int k = n - 1;
            var a = new double[k]; var b = new double[k]; var c = new double[k]; var d = new double[k];
            for (int i = 0; i < k; i++)
            {
                double hp = h[(i - 1 + k) % k], hi = h[i];
                double yp = i == 0 ? y[k - 1] : y[i - 1];
                a[i] = hp; b[i] = 2 * (hp + hi); c[i] = hi;
                d[i] = 6 * ((y[i + 1] - y[i]) / hi - (y[i] - yp) / hp);
            }
            var sol = Tridiag.SolveCyclic(a, b, c, d);
            m = new double[n];
            for (int i = 0; i < k; i++) m[i] = sol[i];
            m[n - 1] = m[0];
        }
        return new CubicSpline(x, y, m);
    }

    public double Eval(double t)
    {
        int n = _x.Length;
        if (n == 1) return _y[0];
        int lo = 0, hi = n - 1;
        if (t <= _x[0]) hi = 1;
        else if (t >= _x[^1]) lo = n - 2;
        else while (hi - lo > 1) { int mid = (lo + hi) / 2; if (_x[mid] <= t) lo = mid; else hi = mid; }
        hi = lo + 1;
        double h = _x[hi] - _x[lo];
        if (h <= 0) return _y[lo];
        double A = (_x[hi] - t) / h, B = (t - _x[lo]) / h;
        return A * _y[lo] + B * _y[hi] + ((A * A * A - A) * _m[lo] + (B * B * B - B) * _m[hi]) * h * h / 6.0;
    }
}

public static class Tridiag
{
    /// <summary>Метод прогонки: a — поддиагональ (a[0] не используется), c — наддиагональ.</summary>
    public static double[] Solve(double[] a, double[] b, double[] c, double[] d)
    {
        int n = d.Length;
        var cp = new double[n]; var dp = new double[n]; var x = new double[n];
        cp[0] = c[0] / b[0]; dp[0] = d[0] / b[0];
        for (int i = 1; i < n; i++)
        {
            double den = b[i] - a[i] * cp[i - 1];
            cp[i] = c[i] / den;
            dp[i] = (d[i] - a[i] * dp[i - 1]) / den;
        }
        x[n - 1] = dp[n - 1];
        for (int i = n - 2; i >= 0; i--) x[i] = dp[i] - cp[i] * x[i + 1];
        return x;
    }

    /// <summary>Циклическая прогонка (Шерман–Моррисон): a[0] связывает с x[n-1], c[n-1] — с x[0].</summary>
    public static double[] SolveCyclic(double[] a, double[] b, double[] c, double[] d)
    {
        int n = d.Length;
        if (n == 1) return new[] { d[0] / (b[0] + a[0] + c[0]) };
        if (n == 2)
        {
            double a11 = b[0], a12 = c[0] + a[0], a21 = a[1] + c[1], a22 = b[1];
            double det = a11 * a22 - a12 * a21;
            return new[] { (d[0] * a22 - a12 * d[1]) / det, (a11 * d[1] - a21 * d[0]) / det };
        }
        double alpha = c[n - 1], beta = a[0];
        double gamma = -b[0];
        var bb = (double[])b.Clone();
        bb[0] = b[0] - gamma;
        bb[n - 1] = b[n - 1] - alpha * beta / gamma;
        var x = Solve(a, bb, c, d);
        var u = new double[n]; u[0] = gamma; u[n - 1] = alpha;
        var z = Solve(a, bb, c, u);
        double fact = (x[0] + beta * x[n - 1] / gamma) / (1.0 + z[0] + beta * z[n - 1] / gamma);
        for (int i = 0; i < n; i++) x[i] -= fact * z[i];
        return x;
    }
}
