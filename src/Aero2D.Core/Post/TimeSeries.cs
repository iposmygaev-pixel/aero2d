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
}
