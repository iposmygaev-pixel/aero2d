namespace Aero2D.Core.Post;

/// <summary>Обработка временных рядов (силы в нестационарном расчёте).</summary>
public static class TimeSeries
{
    /// <summary>
    /// Основная частота периодического сигнала по пересечениям среднего уровня (вверх) на второй половине ряда,
    /// с линейной интерполяцией момента пересечения. NaN — менее двух полных периодов.
    /// </summary>
    public static double Frequency(IReadOnlyList<double> t, IReadOnlyList<double> y, double fromFraction = 0.5)
    {
        int n = t.Count, i0 = (int)(n * fromFraction);
        if (n - i0 < 8) return double.NaN;
        double mean = 0;
        for (int i = i0; i < n; i++) mean += y[i];
        mean /= n - i0;
        double amp = 0;
        for (int i = i0; i < n; i++) amp = Math.Max(amp, Math.Abs(y[i] - mean));
        if (amp < 1e-12) return double.NaN;
        var cross = new List<double>();
        for (int i = i0 + 1; i < n; i++)
        {
            double a = y[i - 1] - mean, b = y[i] - mean;
            if (a < 0 && b >= 0) cross.Add(t[i - 1] + (t[i] - t[i - 1]) * (-a / (b - a)));
        }
        if (cross.Count < 3) return double.NaN;
        return (cross.Count - 1) / (cross[^1] - cross[0]);
    }

    /// <summary>Среднее и амплитуда (половина размаха) на второй половине ряда.</summary>
    public static (double Mean, double Amplitude) MeanAmplitude(IReadOnlyList<double> y, double fromFraction = 0.5)
    {
        int n = y.Count, i0 = (int)(n * fromFraction);
        if (n - i0 < 1) return (double.NaN, double.NaN);
        double mn = double.MaxValue, mx = double.MinValue, s = 0;
        for (int i = i0; i < n; i++) { mn = Math.Min(mn, y[i]); mx = Math.Max(mx, y[i]); s += y[i]; }
        return (s / (n - i0), 0.5 * (mx - mn));
    }

    /// <summary>
    /// Первая гармоника на известной частоте по последним целым периодам: y ≈ y₀ + A·sin(ωt + φ).
    /// Возвращает среднее, амплитуду и фазу (рад); NaN, если записано меньше одного периода.
    /// </summary>
    public static (double Mean, double Amplitude, double Phase) Harmonic(IReadOnlyList<double> t, IReadOnlyList<double> y, double omega, int periods = int.MaxValue)
    {
        int n = t.Count;
        if (n < 4 || omega <= 0) return (double.NaN, double.NaN, double.NaN);
        double T = 2 * Math.PI / omega, end = t[n - 1];
        int whole = Math.Min(periods, (int)Math.Floor((end - t[0]) / T + 1e-9));
        if (whole < 1) return (double.NaN, double.NaN, double.NaN);
        double start = end - whole * T;
        // трапеции по [start, end] с линейной интерполяцией на левом конце
        double s0 = 0, ss = 0, sc = 0;
        for (int i = 1; i < n; i++)
        {
            double ta = t[i - 1], tb = t[i];
            if (tb <= start + 1e-12 * T) continue;
            double ya = y[i - 1], yb = y[i];
            if (ta < start) { ya += (yb - ya) * (start - ta) / (tb - ta); ta = start; }
            double h = tb - ta;
            s0 += 0.5 * h * (ya + yb);
            ss += 0.5 * h * (ya * Math.Sin(omega * ta) + yb * Math.Sin(omega * tb));
            sc += 0.5 * h * (ya * Math.Cos(omega * ta) + yb * Math.Cos(omega * tb));
        }
        double L = end - start, a = 2 * ss / L, b = 2 * sc / L;
        return (s0 / L, Math.Sqrt(a * a + b * b), Math.Atan2(b, a));
    }
}
