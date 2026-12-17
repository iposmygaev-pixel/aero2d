namespace Aero2D.Core.Post;

/// <summary>
/// Амплитудный спектр сигнала (история зонда, сил) по быстрому преобразованию Фурье: участок после переходного процесса,
/// равномерная сетка по времени (неравномерная пересчитывается линейной интерполяцией), вычитание среднего,
/// окно Ханна, дополнение нулями до степени двойки ×4. Пик уточняется параболой по логарифму амплитуды трёх соседних
/// отсчётов (для окна Ханна погрешность частоты — доли процента шага спектра).
/// </summary>
public static class Spectrum
{
    public sealed record Result(double[] Frequency, double[] Amplitude, double PeakFrequency, double PeakAmplitude,
        double Mean, int Samples, double Duration)
    {
        /// <summary>Число Струхаля по пику: St = f·L/V.</summary>
        public double Strouhal(double length, double velocity) => velocity > 0 ? PeakFrequency * length / velocity : double.NaN;
    }

    /// <summary>
    /// Спектр участка сигнала начиная с доли <paramref name="fromFraction"/> его длительности. Нужно не меньше 16 отсчётов.
    /// </summary>
    public static Result Compute(IReadOnlyList<double> t, IReadOnlyList<double> y, double fromFraction = 0.5)
    {
        if (t.Count != y.Count) throw new ArgumentException("Длины времени и значений не совпадают");
        var pts = new List<(double T, double Y)>();
        for (int i = 0; i < t.Count; i++) if (double.IsFinite(t[i]) && double.IsFinite(y[i])) pts.Add((t[i], y[i]));
        if (pts.Count < 2) throw new InvalidOperationException("Мало отсчётов для спектра");
        double t0 = pts[0].T + Math.Clamp(fromFraction, 0, 0.95) * (pts[^1].T - pts[0].T);
        pts = pts.Where(p => p.T >= t0 - 1e-12 * Math.Abs(t0)).ToList();
        if (pts.Count < 16) throw new InvalidOperationException($"Мало отсчётов для спектра: {pts.Count} (нужно не меньше 16 после переходного участка)");
        // шаг — медиана интервалов; сигнал пересчитывается на равномерную сетку
        var dts = new List<double>();
        for (int i = 1; i < pts.Count; i++) dts.Add(pts[i].T - pts[i - 1].T);
        dts.Sort();
        double dt = dts[dts.Count / 2];
        if (!(dt > 0)) throw new InvalidOperationException("Время не возрастает");
        double dur = pts[^1].T - pts[0].T;
        int n = Math.Max((int)Math.Floor(dur / dt + 1e-9) + 1, 2);
        var u = new double[n];
        int j = 0;
        for (int i = 0; i < n; i++)
        {
            double ti = pts[0].T + i * dt;
            while (j < pts.Count - 2 && pts[j + 1].T < ti) j++;
            var (ta, ya) = pts[j]; var (tb, yb) = pts[Math.Min(j + 1, pts.Count - 1)];
            u[i] = tb > ta ? ya + (yb - ya) * Math.Clamp((ti - ta) / (tb - ta), 0, 1) : ya;
        }
        double mean = u.Average();
        int m = 1;
        while (m < n) m <<= 1;
        m *= 4;
        var re = new double[m]; var im = new double[m];
        double wsum = 0;
        for (int i = 0; i < n; i++)
        {
            double w = n > 1 ? 0.5 - 0.5 * Math.Cos(2 * Math.PI * i / (n - 1)) : 1;
            re[i] = (u[i] - mean) * w; wsum += w;
        }
        Fft(re, im);
        int half = m / 2;
        var f = new double[half + 1]; var a = new double[half + 1];
        double df = 1 / (m * dt);
        for (int k = 0; k <= half; k++)
        {
            f[k] = k * df;
            a[k] = (k == 0 || k == half ? 1 : 2) * Math.Sqrt(re[k] * re[k] + im[k] * im[k]) / wsum;
        }
        int pk = 1;
        for (int k = 2; k < half; k++) if (a[k] > a[pk]) pk = k;
        double fp = f[pk], ap = a[pk];
        if (pk > 0 && pk < half && a[pk - 1] > 0 && a[pk + 1] > 0 && ap > 0)
        {
            double l0 = Math.Log(a[pk - 1]), l1 = Math.Log(ap), l2 = Math.Log(a[pk + 1]);
            double den = l0 - 2 * l1 + l2;
            if (den < 0)
            {
                double d = 0.5 * (l0 - l2) / den;
                if (Math.Abs(d) <= 1) { fp = (pk + d) * df; ap = Math.Exp(l1 - 0.25 * (l0 - l2) * d); }
            }
        }
        return new Result(f, a, fp, ap, mean, n, (n - 1) * dt);
    }

    /// <summary>БПФ на месте (длина — степень двойки), прямое: X_k = Σ x_n·e^(−2πikn/N).</summary>
    public static void Fft(double[] re, double[] im)
    {
        int n = re.Length;
        if (n == 0 || (n & (n - 1)) != 0) throw new ArgumentException("Длина БПФ — степень двойки");
        for (int i = 1, j = 0; i < n; i++)
        {
            int bit = n >> 1;
            for (; (j & bit) != 0; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) { (re[i], re[j]) = (re[j], re[i]); (im[i], im[j]) = (im[j], im[i]); }
        }
        for (int len = 2; len <= n; len <<= 1)
        {
            double ang = -2 * Math.PI / len, wr = Math.Cos(ang), wi = Math.Sin(ang);
            for (int i = 0; i < n; i += len)
            {
                double cr = 1, ci = 0;
                for (int k = 0; k < len / 2; k++)
                {
                    int a = i + k, b = a + len / 2;
                    double xr = re[b] * cr - im[b] * ci, xi = re[b] * ci + im[b] * cr;
                    re[b] = re[a] - xr; im[b] = im[a] - xi;
                    re[a] += xr; im[a] += xi;
                    double t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
                }
            }
        }
    }
}
