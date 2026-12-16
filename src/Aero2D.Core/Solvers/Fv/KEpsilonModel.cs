namespace Aero2D.Core.Solvers;

/// <summary>
/// Низкорейнольдсовая модель k-ε Абэ–Кондо–Нагано (Abe, Kondoh, Nagano, Int. J. Heat Mass Transfer 37, 1994).
/// Уравнения k и ε интегрируются до стенки — сетка с y⁺ ≈ 1, без пристенных функций. Демпфирующие функции зависят
/// от y* = (νε)^¼·d/ν и Re_t = k²/(νε): только от местных величин и расстояния до стенки, без скорости трения, поэтому
/// модель применима и в отрывных зонах. На стенке k = 0, ε = 2ν(∂√k/∂y)² ≈ 2ν·k₁/d₁² по пристенной ячейке.
/// <para>
/// Регуляризация. Уничтожения в обоих уравнениях записаны через один масштаб времени: k/T и C_ε2·f_ε·ε/T,
/// T = max((k + k_min)/ε, √(ν/ε)), k_min = 10⁻⁴·k∞. При Re_t &gt; 1 это исходная модель (k/T = ε). Колмогоровская
/// граница действует только при Re_t &lt; 1 (вязкий подслой y⁺ ≲ 3, ламинарные участки, затухающий набегающий поток)
/// и снимает жёсткость ε²/k там, где k ≈ 0 при конечной ε (например, сход ε пристенного слоя с задней кромки):
/// без неё безматричное произведение на якобиан теряет смысл и GMRES не сходится. Уничтожение k при этом стремится
/// к нулю вместе с k, иначе невязка уравнения k при k = 0 осталась бы равной ε. Проверка: турбулентная пластина
/// Re_x = 5·10⁶ — Cf в пределах 2–3 % от корреляции Уайта, пик k⁺ ≈ 4.2, ε⁺ на стенке ≈ 0.27.
/// </para>
/// <para>
/// Как все низкорейнольдсовые модели k-ε, при малой турбулентности набегающего потока (Tu ≈ 0.1 %) модель держит
/// пограничный слой ламинарным, вплоть до ламинарного отрыва. Для «полностью турбулентного» расчёта нужны
/// Tu ≈ 1 %, μt/μ ≈ 10 и поддерживающие члены (шаблон «rans-ke», мастер задачи).
/// </para>
/// </summary>
public sealed class KEpsilonModel : ITurbulenceModel
{
    public const double Cmu = 0.09, SigmaK = 1.4, SigmaE = 1.4, Ce1 = 1.5, Ce2 = 1.9;
    /// <summary>Наибольшее отношение μt/μ: ограничение там, где ε вырождается.</summary>
    public const double MaxViscosityRatio = 1e5;

    /// <summary>
    /// Поддерживающие члены (Спаларт–Рамзи): к источникам добавляются уничтожения k и ε в набегающем потоке, и он
    /// становится точным решением — k и ε не затухают на пути от границы к телу.
    /// </summary>
    public bool Sustaining { get; init; }

    private double[] _d = Array.Empty<double>();
    private double _skAmb, _seAmb, _kMin = 1e-20;

    /// <summary>Регуляризация k в знаменателях, м²/с² (10⁻⁴ кинетической энергии набегающего потока).</summary>
    public double KMin => _kMin;

    public int NEq => 2;
    public string[] EquationNames { get; } = { "k", "epsilon" };
    public bool NeedsWallDistance => true;

    public void Attach(FvSolver s)
    {
        _d = s.WallDistance;
        _skAmb = _seAmb = 0;
        int kk = s.Flow.NFlow;
        var q = new double[s.NVar];
        for (int i = 0; i < q.Length; i++) q[i] = s.FreestreamValue(i);
        double k = Math.Max(q[kk], 0), e = Math.Max(q[kk + 1], 1e-30);
        _kMin = Math.Max(1e-4 * k, 1e-20);
        if (!Sustaining) return;
        double nu = s.Flow.LaminarViscosity(q) / s.Flow.Density(q);
        // источники, точно уравновешивающие уничтожение в набегающем потоке
        double kr = TimeScaleK(k, e, nu, _kMin);
        _skAmb = e * k / kr;
        _seAmb = Ce2 * FEps(double.PositiveInfinity, k * k / (nu * e)) * e * e / kr;
    }

    /// <summary>f_μ = (1 − e^(−y*/14))²·[1 + 5·Re_t^(−¾)·e^(−(Re_t/200)²)].</summary>
    public static double FMu(double yStar, double rt)
    {
        double a = double.IsPositiveInfinity(yStar) ? 1 : 1 - Math.Exp(-yStar / 14);
        rt = Math.Max(rt, 1e-12);
        double r = rt / 200;
        return a * a * (1 + 5 / Math.Pow(rt, 0.75) * Math.Exp(-r * r));
    }

    /// <summary>f_ε = (1 − e^(−y*/3.1))²·[1 − 0.3·e^(−(Re_t/6.5)²)].</summary>
    public static double FEps(double yStar, double rt)
    {
        double a = double.IsPositiveInfinity(yStar) ? 1 : 1 - Math.Exp(-yStar / 3.1);
        double r = rt / 6.5;
        return a * a * (1 - 0.3 * Math.Exp(-r * r));
    }

    /// <summary>T·ε — «k» в масштабе времени T = max((k + k_min)/ε, √(ν/ε)).</summary>
    public static double TimeScaleK(double k, double eps, double nu, double kMin) => Math.Max(k + kMin, Math.Sqrt(nu * eps));

    private static double YStar(double nu, double eps, double d) =>
        double.IsFinite(d) ? Math.Pow(nu * eps, 0.25) * d / nu : double.PositiveInfinity;

    /// <summary>
    /// k = 1.5·(Tu·U)²; ε — из заданного μt/μ вдали от стенки: C_μ·f_μ(Re_t)·Re_t = μt/μ (f_μ зависит от Re_t,
    /// поэтому Re_t ищется делением отрезка в логарифмах), ε = k²/(ν·Re_t).
    /// </summary>
    public void Freestream(BoundaryCondition bc, double nu, double speed, Span<double> qt)
    {
        double u = Math.Max(speed, 1e-3);
        double k = Math.Max(1.5 * Math.Pow(bc.TurbIntensity / 100 * u, 2), 1e-12);
        double ratio = Math.Max(bc.TurbViscosityRatio, 1e-6);
        double lo = Math.Log(1e-14), hi = Math.Log(1e9);
        for (int it = 0; it < 100; it++)
        {
            double mid = 0.5 * (lo + hi), rt = Math.Exp(mid);
            if (Cmu * FMu(double.PositiveInfinity, rt) * rt < ratio) lo = mid; else hi = mid;
        }
        double rtF = Math.Exp(0.5 * (lo + hi));
        qt[0] = k; qt[1] = k * k / (nu * rtF);
    }

    /// <summary>k = 0; ε без пристенной ячейки не задаётся (см. перегрузку с её значениями).</summary>
    public void WallValue(Span<double> qt) => qt[0] = 0;

    public void WallValue(Span<double> qt, ReadOnlySpan<double> qtInner, double nu, double d)
    {
        qt[0] = 0;
        qt[1] = 2 * nu * Math.Max(qtInner[0], 0) / (d * d);
    }

    public void Scales(ReadOnlySpan<double> qtFree, Span<double> qs)
    {
        qs[0] = Math.Max(qtFree[0], 1e-12) * 10;
        qs[1] = Math.Max(qtFree[1], 1e-12) * 10;
    }

    /// <summary>Кинематическая турбулентная вязкость ν_t = C_μ·f_μ·k²/ε (без ограничения μt/μ).</summary>
    private static double Nut(double k, double eps, double nu, double d)
    {
        if (k <= 0) return 0;
        double rt = k * k / (nu * eps);
        return Cmu * FMu(YStar(nu, eps, d), rt) * k * k / eps;
    }

    public double EddyViscosity(int c, double rho, double mu, ReadOnlySpan<double> qt)
    {
        double k = Math.Max(qt[0], 0), e = Math.Max(qt[1], 1e-30);
        double d = c < _d.Length ? _d[c] : double.PositiveInfinity;
        return Math.Min(rho * Nut(k, e, mu / rho, d), MaxViscosityRatio * mu);
    }

    public void DiffusionFlux(IFlowModel flow, int cL, int cR, double rhoF, double mu, double mut, ReadOnlySpan<double> qtF,
        ReadOnlySpan<double> gx, ReadOnlySpan<double> gy, double nx, double ny, Span<double> fv)
    {
        double div = flow.IsCompressible ? 1 : 1 / rhoF; // несжимаемая форма — кинематическая
        fv[0] = (mu + mut / SigmaK) * div * (gx[0] * nx + gy[0] * ny);
        fv[1] = (mu + mut / SigmaE) * div * (gx[1] * nx + gy[1] * ny);
    }

    public void CompactDiffusionFlux(IFlowModel flow, int cL, int cR, double rhoF, double mu, double mut,
        ReadOnlySpan<double> qtL, ReadOnlySpan<double> qtR, double dn, Span<double> fv)
    {
        double div = flow.IsCompressible ? 1 : 1 / rhoF;
        fv[0] = (mu + mut / SigmaK) * div * (qtR[0] - qtL[0]) / dn;
        fv[1] = (mu + mut / SigmaE) * div * (qtR[1] - qtL[1]) / dn;
    }

    public void AddSources(FvSolver s, double[] res, double[] srcJac)
    {
        var mesh = s.Mesh; var flow = s.Flow; var Q = s.Q; var grad = s.Gradients;
        int nv = s.NVar, kk = flow.NFlow, ke = kk + 1;
        double skAmb = _skAmb, seAmb = _seAmb, kMin = _kMin;
        // ячейки независимы: параллельно, результат не зависит от числа потоков
        Par.For(mesh.CellCount, s.Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                var q = Q.AsSpan(c * nv, nv);
                double rho = flow.Density(q), carrier = flow.ScalarCarrier(q);
                double mu = s.Mu[c], nu = mu / rho;
                double k = Math.Max(q[kk], 0), e = Math.Max(q[ke], 1e-30);
                double d = s.WallDistance[c];
                double ux = grad[(c * nv + 1) * 2], uy = grad[(c * nv + 1) * 2 + 1];
                double vx = grad[(c * nv + 2) * 2], vy = grad[(c * nv + 2) * 2 + 1];
                double div = ux + vy;
                double S2 = 2 * (ux * ux + vy * vy) + (uy + vx) * (uy + vx);

                double nut = Math.Min(Nut(k, e, nu, d), MaxViscosityRatio * nu);
                // порождение с ограничением 10·ε (Ментер): иначе в точке торможения k растёт неограниченно
                double P = nut * (S2 - 2.0 / 3.0 * div * div) - 2.0 / 3.0 * k * div;
                P = Math.Clamp(P, 0, 10 * e);
                double kr = TimeScaleK(k, e, nu, kMin); // T = kr/ε
                double fe = FEps(YStar(nu, e, d), k * k / (nu * e));
                double srcK = P - e * k / kr + skAmb;
                double srcE = (Ce1 * P - Ce2 * fe * e) * e / kr + seAmb;
                double a = s.CellVolume[c];
                res[c * nv + kk] -= carrier * srcK * a;
                res[c * nv + ke] -= carrier * srcE * a;
                // неявная часть: уничтожение как (ε/k)·k и C_ε2·f_ε·ε²/k, линеаризованные положительно
                srcJac[c * 2] = e / kr;
                srcJac[c * 2 + 1] = 2 * Ce2 * fe * e / kr;
            }
        }, 1024);
    }

    /// <summary>k и ε растут не более чем в 1.5 раза и убывают не более чем вдвое за итерацию (как в SST).</summary>
    public double ClampIncrement(int eq, double cur, double d, double wScale)
    {
        double lim = 0.5 * Math.Max(cur, wScale * 0.01);
        return Math.Clamp(d, -0.5 * Math.Max(cur, 0), lim);
    }

    public bool IsPositive(int eq) => true;
}
