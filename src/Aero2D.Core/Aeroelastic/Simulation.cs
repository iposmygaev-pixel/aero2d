namespace Aero2D.Core.Aeroelastic;

/// <summary>
/// Отклик профиля с двумя степенями свободы по времени с аэродинамикой Вагнера (приближение Джонса):
/// 6 переменных состояния [ξ, α, ξ', α', z₁, z₂], интегрирование Рунге–Кутты 4-го порядка по τ = Ut/b.
/// Начальное возмущение — как в расчёте с решателем: скорости α̇₀ = θ₀ω_α, ḣ₀ = h₀bω_h.
/// </summary>
public static class TheorySimulation
{
    /// <summary>Отклик: τ, ξ = h/b, α (рад).</summary>
    public sealed record Response(double[] Tau, double[] Xi, double[] Alpha);

    public static Response Run(AeroelasticSettings s, double vStar, double tauEnd, double dTau)
    {
        double mu = s.MassRatio, a = s.ElasticAxis, sv = vStar * Math.Sqrt(mu);
        var (M, C, K) = FlutterAnalysis.Structure(s, vStar);
        double[,] Mt = { { M[0, 0] + 1 / mu, M[0, 1] + a / mu }, { M[1, 0] + a / mu, M[1, 1] + (0.125 + a * a) / mu } };
        double det = Mt[0, 0] * Mt[1, 1] - Mt[0, 1] * Mt[1, 0];
        const double A1 = Theodorsen.A1, B1 = Theodorsen.B1, A2 = Theodorsen.A2, B2 = Theodorsen.B2;
        void F(ReadOnlySpan<double> y, Span<double> d)
        {
            double xi = y[0], al = y[1], xd = y[2], ad = y[3];
            double w = -xd + al + (0.5 - a) * ad;
            double we = 0.5 * w + A1 * B1 * y[4] + A2 * B2 * y[5];
            double r1 = -C[0, 0] * xd - K[0, 0] * xi + ad / mu + 2 / mu * we;
            double r2 = -C[1, 1] * ad - K[1, 1] * al - (0.5 - a) * ad / mu + 2 * (a + 0.5) / mu * we;
            d[0] = xd; d[1] = ad;
            d[2] = (Mt[1, 1] * r1 - Mt[0, 1] * r2) / det;
            d[3] = (-Mt[1, 0] * r1 + Mt[0, 0] * r2) / det;
            d[4] = -B1 * y[4] + w; d[5] = -B2 * y[5] + w;
        }
        int n = (int)Math.Ceiling(tauEnd / dTau);
        var tau = new double[n + 1]; var xs = new double[n + 1]; var als = new double[n + 1];
        // скорости в единицах τ: α' = α̇·b/U = θ₀·ω_α·b/U = θ₀/(V*√μ), ξ' = h₀·σ/(V*√μ)
        var y = new double[6];
        y[2] = s.InitialPlunge * s.FrequencyRatio / sv;
        y[3] = s.InitialPitchDeg * Math.PI / 180 / sv;
        Span<double> k1 = stackalloc double[6], k2 = stackalloc double[6], k3 = stackalloc double[6], k4 = stackalloc double[6], t = stackalloc double[6];
        for (int i = 1; i <= n; i++)
        {
            F(y, k1);
            for (int j = 0; j < 6; j++) t[j] = y[j] + 0.5 * dTau * k1[j];
            F(t, k2);
            for (int j = 0; j < 6; j++) t[j] = y[j] + 0.5 * dTau * k2[j];
            F(t, k3);
            for (int j = 0; j < 6; j++) t[j] = y[j] + dTau * k3[j];
            F(t, k4);
            for (int j = 0; j < 6; j++) y[j] += dTau / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
            tau[i] = i * dTau; xs[i] = y[0]; als[i] = y[1];
        }
        return new Response(tau, xs, als);
    }
}

/// <summary>Оценка частоты и демпфирования колебательного отклика по экстремумам.</summary>
public static class ResponseEstimate
{
    /// <summary>Частота (в единицах 1/t), скорость роста σ (ln амплитуды за единицу t; &lt; 0 — затухание), ζ ≈ −σ/ω, число полупериодов.</summary>
    public readonly record struct Result(double Frequency, double Growth, double Damping, int HalfCycles);

    /// <summary>
    /// По экстремумам на интервале [t₀, конец] (t₀ — доля <paramref name="fromFraction"/> длительности): размахи между
    /// соседними экстремумами |yᵢ₊₁ − yᵢ| (не зависят от среднего уровня), ln размаха аппроксимируется прямой по времени.
    /// </summary>
    public static Result? From(IReadOnlyList<double> t, IReadOnlyList<double> y, double fromFraction = 0.3)
    {
        int n = Math.Min(t.Count, y.Count);
        if (n < 8) return null;
        double t0 = t[0] + fromFraction * (t[n - 1] - t[0]);
        var ext = new List<(double T, double Y)>();
        for (int i = 1; i < n - 1; i++)
        {
            if (t[i] < t0) continue;
            double a = y[i] - y[i - 1], b = y[i + 1] - y[i];
            if (a * b < 0 || (a != 0 && b == 0))
            {
                // вершина параболы по трём точкам
                double h1 = t[i] - t[i - 1], h2 = t[i + 1] - t[i];
                double d1 = a / h1, d2 = b / h2, c2 = (d2 - d1) / (h1 + h2);
                double tv = c2 != 0 ? t[i] - (d1 * h2 + d2 * h1) / (h1 + h2) / (2 * c2) : t[i];
                if (Math.Abs(tv - t[i]) > Math.Max(h1, h2)) tv = t[i];
                double yv = y[i] + (d1 * h2 + d2 * h1) / (h1 + h2) * (tv - t[i]) + c2 * (tv - t[i]) * (tv - t[i]);
                ext.Add((tv, yv));
            }
        }
        if (ext.Count < 4) return null;
        var tt = new List<double>(); var ly = new List<double>();
        for (int i = 0; i + 1 < ext.Count; i++)
        {
            double r = Math.Abs(ext[i + 1].Y - ext[i].Y);
            if (r <= 0) continue;
            tt.Add(0.5 * (ext[i].T + ext[i + 1].T)); ly.Add(Math.Log(r));
        }
        if (tt.Count < 3) return null;
        double mt = tt.Average(), ml = ly.Average(), sxy = 0, sxx = 0;
        for (int i = 0; i < tt.Count; i++) { sxy += (tt[i] - mt) * (ly[i] - ml); sxx += (tt[i] - mt) * (tt[i] - mt); }
        double growth = sxx > 0 ? sxy / sxx : 0;
        double half = (ext[^1].T - ext[0].T) / (ext.Count - 1);
        double f = 1 / (2 * half), w = 2 * Math.PI * f;
        return new Result(f, growth, -growth / Math.Sqrt(w * w + growth * growth), ext.Count - 1);
    }
}

/// <summary>
/// Конструкция с двумя степенями свободы для связанного расчёта: неявная схема BDF (первого порядка на первом шаге,
/// затем второго — как у решателя), нагрузки на новом слое. Внутри шага по времени положение уточняется на
/// каждой внутренней итерации решателя (сильная связь).
/// </summary>
public sealed class StructuralModel
{
    public SectionStructure Section { get; }
    private double _h, _a, _hd, _ad;           // слой n
    private double _hm, _am, _hdm, _adm;       // слой n − 1
    private double _dt, _c0, _c1, _c2;
    private bool _hasPrev;
    /// <summary>Положение и скорости на новом слое (текущее приближение).</summary>
    public double H { get; private set; }
    public double Alpha { get; private set; }
    public double HDot { get; private set; }
    public double AlphaDot { get; private set; }

    public StructuralModel(SectionStructure s, double h0, double a0, double hd0, double ad0)
    {
        Section = s; _h = H = h0; _a = Alpha = a0; _hd = HDot = hd0; _ad = AlphaDot = ad0;
    }

    /// <summary>Начать шаг Δt: BDF2, если есть предыдущий слой и <paramref name="secondOrder"/>; прогноз — по скоростям.</summary>
    public void Begin(double dt, bool secondOrder)
    {
        _dt = dt;
        if (secondOrder && _hasPrev) { _c0 = 1.5; _c1 = -2; _c2 = 0.5; }
        else { _c0 = 1; _c1 = -1; _c2 = 0; }
        H = _h + dt * _hd; Alpha = _a + dt * _ad; HDot = _hd; AlphaDot = _ad;
    }

    /// <summary>Положение на новом слое при нагрузках L (вверх) и M (нос вверх, относительно упругой оси).</summary>
    public void Solve(double lift, double moment)
    {
        var s = Section; double dt = _dt, c0 = _c0;
        double rvh = (_c1 * _h + _c2 * _hm) / dt, rva = (_c1 * _a + _c2 * _am) / dt;
        double rah = (_c1 * _hd + _c2 * _hdm) / dt, raa = (_c1 * _ad + _c2 * _adm) / dt;
        double q = c0 * c0 / (dt * dt), l = c0 / dt;
        // (q·M + l·C + K)·x = F − M·(l·rv + ra) − C·rv;  M = [[m, −S], [−S, I]], C = diag(c_h, c_α), K = diag(K_h, K_α)
        double a11 = q * s.Mass + l * s.Ch + s.Kh, a12 = -q * s.S, a21 = -q * s.S, a22 = q * s.Inertia + l * s.Ca + s.Ka;
        double eh = l * rvh + rah, ea = l * rva + raa;
        double f1 = lift - (s.Mass * eh - s.S * ea) - s.Ch * rvh;
        double f2 = moment - (-s.S * eh + s.Inertia * ea) - s.Ca * rva;
        double det = a11 * a22 - a12 * a21;
        H = (a22 * f1 - a12 * f2) / det; Alpha = (-a21 * f1 + a11 * f2) / det;
        HDot = l * H + rvh; AlphaDot = l * Alpha + rva;
    }

    /// <summary>Принять новый слой.</summary>
    public void Accept()
    {
        (_hm, _am, _hdm, _adm) = (_h, _a, _hd, _ad);
        (_h, _a, _hd, _ad) = (H, Alpha, HDot, AlphaDot);
        _hasPrev = true;
    }
}
