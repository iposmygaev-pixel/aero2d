namespace Aero2D.Core.Solvers;

/// <summary>
/// Модель турбулентности: добавляет NEq переносимых уравнений после переменных течения.
/// Примитивные переменные — удельные величины (ν̃, k, ω…), консервативные — их произведение на
/// <see cref="IFlowModel.ScalarCarrier"/> (ρ для сжимаемой модели). Конвекция — противопоточно по массовому
/// потоку (делает решатель), диффузия и источники — здесь. Новая модель (k-ω SST и т. п.) реализует этот
/// интерфейс и регистрируется в <see cref="TurbulenceModels"/>.
/// </summary>
public interface ITurbulenceModel
{
    int NEq { get; }
    string[] EquationNames { get; }
    bool NeedsWallDistance { get; }

    /// <summary>Значения на входе / в набегающем потоке по ГУ (ν — кинематическая вязкость, speed — модуль скорости потока).</summary>
    void Freestream(BoundaryCondition bc, double nu, double speed, Span<double> qt);
    /// <summary>Значения на стенке с прилипанием.</summary>
    void WallValue(Span<double> qt);
    /// <summary>Значения на стенке с учётом ν и расстояния d от центра пристенной ячейки (ω в моделях k-ω).</summary>
    void WallValue(Span<double> qt, double nu, double d) => WallValue(qt);
    /// <summary>
    /// Начальное значение в ячейке на расстоянии d от стенки (ν — кинематическая вязкость) по пристенному решению модели;
    /// qt на входе — значение набегающего потока. Возвращает true, если значение изменено.
    /// </summary>
    bool InitialValue(Span<double> qt, double nu, double d) => false;
    /// <summary>Масштабы примитивных переменных (ограничитель, конечные разности).</summary>
    void Scales(ReadOnlySpan<double> qtFree, Span<double> qs);
    /// <summary>Турбулентная вязкость μt в ячейке c.</summary>
    double EddyViscosity(int c, double rho, double mu, ReadOnlySpan<double> qt);

    /// <summary>
    /// Диффузионный поток по градиентам на грани между ячейками cL и cR (cR &lt; 0 — граничная грань);
    /// mu, mut — молекулярная и турбулентная вязкость на грани.
    /// </summary>
    void DiffusionFlux(IFlowModel flow, int cL, int cR, double rhoF, double mu, double mut, ReadOnlySpan<double> qtF,
        ReadOnlySpan<double> gx, ReadOnlySpan<double> gy, double nx, double ny, Span<double> fv);
    /// <summary>Двухточечный диффузионный поток (для якобиана).</summary>
    void CompactDiffusionFlux(IFlowModel flow, int cL, int cR, double rhoF, double mu, double mut,
        ReadOnlySpan<double> qtL, ReadOnlySpan<double> qtR, double dn, Span<double> fv);

    /// <summary>
    /// Источники: вычитает S·A из невязки res[c·NVar + NFlow + e] и записывает в srcJac[c·NEq + e]
    /// положительную диагональ якобиана −∂S/∂(консерв.) на единицу площади.
    /// </summary>
    void AddSources(FvSolver s, double[] res, double[] srcJac);

    /// <summary>
    /// Зафиксировать вспомогательные поля модели (функции смешения и т. п.), вычисленные при последнем расчёте источников,
    /// для турбулентной вязкости и диффузии на следующую итерацию. Вызывается решателем вне дифференцирования невязки,
    /// чтобы безматричное умножение на якобиан было согласованным.
    /// </summary>
    void Commit() { }

    /// <summary>Ограничение приращения консервативной переменной за итерацию (уравнения турбулентности жёсткие).</summary>
    double ClampIncrement(int eq, double current, double increment, double wScale);
    /// <summary>Переменная неотрицательна (обрезается нулём при обновлении и реконструкции).</summary>
    bool IsPositive(int eq);
}

/// <summary>Реестр моделей турбулентности (ламинарное и невязкое течение — без модели).</summary>
public static class TurbulenceModels
{
    private static readonly Dictionary<ViscousModel, Func<FlowSetup, ITurbulenceModel>> Registry = new()
    {
        [ViscousModel.SpalartAllmaras] = s => new SpalartAllmarasModel(),
        [ViscousModel.KOmegaSst] = s => new KOmegaSstModel { Sustaining = s.Methods.SstSustainingTerms },
    };

    /// <summary>Зарегистрировать (или заменить) модель турбулентности для значения <see cref="ViscousModel"/>.</summary>
    public static void Register(ViscousModel kind, Func<FlowSetup, ITurbulenceModel> factory) => Registry[kind] = factory;

    public static ITurbulenceModel? Create(FlowSetup setup) =>
        Registry.TryGetValue(setup.Viscous, out var f) ? f(setup) : null;
}

/// <summary>Однопараметрическая модель Спаларта–Аллмараса (стандартный вариант, без f_t2).</summary>
public sealed class SpalartAllmarasModel : ITurbulenceModel
{
    public const double Cb1 = 0.1355, Cb2 = 0.622, Sigma = 2.0 / 3.0, Kappa = 0.41, Cw2 = 0.3, Cw3 = 2.0, Cv1 = 7.1;
    public static readonly double Cw1 = Cb1 / (Kappa * Kappa) + (1 + Cb2) / Sigma;

    public int NEq => 1;
    public string[] EquationNames { get; } = { "nut" };
    public bool NeedsWallDistance => true;

    /// <summary>ν̃ по отношению μt/μ: решаем ν̃·fv1(ν̃/ν) = ratio·ν.</summary>
    public void Freestream(BoundaryCondition bc, double nu, double speed, Span<double> qt)
    {
        double target = bc.TurbViscosityRatio, chi = Math.Max(target, 1e-3);
        for (int it = 0; it < 50; it++)
        {
            double c3 = chi * chi * chi, fv1 = c3 / (c3 + Cv1 * Cv1 * Cv1);
            double f = chi * fv1 - target;
            double df = fv1 + chi * (3 * chi * chi * Cv1 * Cv1 * Cv1) / Math.Pow(c3 + Cv1 * Cv1 * Cv1, 2);
            chi = Math.Max(1e-6, chi - f / df);
        }
        qt[0] = chi * nu;
    }

    public void WallValue(Span<double> qt) => qt[0] = 0;

    public void Scales(ReadOnlySpan<double> qtFree, Span<double> qs) => qs[0] = Math.Max(qtFree[0], 1e-10) * 10;

    public double EddyViscosity(int c, double rho, double mu, ReadOnlySpan<double> qt)
    {
        double nut = Math.Max(qt[0], 0);
        double chi = nut * rho / mu, c3 = chi * chi * chi;
        return rho * nut * c3 / (c3 + Cv1 * Cv1 * Cv1);
    }

    public void DiffusionFlux(IFlowModel flow, int cL, int cR, double rhoF, double mu, double mut, ReadOnlySpan<double> qtF,
        ReadOnlySpan<double> gx, ReadOnlySpan<double> gy, double nx, double ny, Span<double> fv)
    {
        double nut = qtF[0];
        double dnu = gx[0] * nx + gy[0] * ny;
        // сжимаемая форма: ∇·((μ + ρν̃)/σ ∇ν̃); несжимаемая (кинематическая): ∇·((ν + ν̃)/σ ∇ν̃)
        fv[0] = flow.IsCompressible
            ? (mu + rhoF * Math.Max(nut, 0)) / Sigma * dnu
            : (mu / rhoF + Math.Max(nut, 0)) / Sigma * dnu;
    }

    public void CompactDiffusionFlux(IFlowModel flow, int cL, int cR, double rhoF, double mu, double mut,
        ReadOnlySpan<double> qtL, ReadOnlySpan<double> qtR, double dn, Span<double> fv)
    {
        double nut = Math.Max(0.5 * (qtL[0] + qtR[0]), 0);
        fv[0] = flow.IsCompressible
            ? (mu + rhoF * nut) / Sigma * (qtR[0] - qtL[0]) / dn
            : (mu / rhoF + nut) / Sigma * (qtR[0] - qtL[0]) / dn;
    }

    public void AddSources(FvSolver s, double[] res, double[] srcJac)
    {
        var mesh = s.Mesh; var flow = s.Flow; var Q = s.Q; var grad = s.Gradients;
        int nv = s.NVar, k = flow.NFlow;
        const double cw36 = Cw3 * Cw3 * Cw3 * Cw3 * Cw3 * Cw3, cv13 = Cv1 * Cv1 * Cv1;
        // ячейки независимы: параллельно, результат не зависит от числа потоков
        Par.For(mesh.CellCount, s.Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                var q = Q.AsSpan(c * nv, nv);
                double rho = flow.Density(q);
                double nu = s.Mu[c] / rho;
                double nut = Math.Max(q[k], 0);
                double d = Math.Max(s.WallDistance[c], 1e-10);
                double uy = grad[(c * nv + 1) * 2 + 1], vx = grad[(c * nv + 2) * 2];
                double omega = Math.Abs(vx - uy);
                double chi = nut / nu, c3 = chi * chi * chi;
                double fv1 = c3 / (c3 + cv13), fv2 = 1 - chi / (1 + chi * fv1);
                double kd2 = Kappa * Kappa * d * d;
                double S = Math.Max(omega + nut / kd2 * fv2, 0.3 * omega);
                double r = S > 0 ? Math.Min(nut / (S * kd2), 10) : 10;
                double r2 = r * r, r6 = r2 * r2 * r2;
                double g = r + Cw2 * (r6 - r);
                double g2 = g * g, g6 = g2 * g2 * g2;
                double fw = g * Math.Cbrt(Math.Sqrt((1 + cw36) / (g6 + cw36)));
                double prod = Cb1 * S * nut;
                double dest = Cw1 * fw * (nut / d) * (nut / d);
                double gx = grad[(c * nv + k) * 2], gy = grad[(c * nv + k) * 2 + 1];
                double cross = Cb2 / Sigma * (gx * gx + gy * gy);
                double src = rho * (prod - dest + cross);
                res[c * nv + k] -= src * mesh.CellArea[c];
                // Неявная часть: производная уничтожения
                srcJac[c] = 2 * Cw1 * fw * nut / (d * d);
            }
        }, 1024);
    }

    /// <summary>ν̃ меняется не более чем в 1.5 раза за итерацию.</summary>
    public double ClampIncrement(int eq, double cur, double d, double wScale)
    {
        double lim = 0.5 * Math.Max(cur, wScale * 0.01);
        return Math.Clamp(d, -lim * 1.5, lim);
    }

    public bool IsPositive(int eq) => true;
}


/// <summary>
/// Двухпараметрическая модель k-ω SST Ментера (вариант SST-2003, Menter, Kuntz &amp; Langtry 2003):
/// смешение k-ω у стенки и k-ε во внешнем потоке функцией F1, ограничение μt по сдвигу (F2),
/// ограничение порождения 10·β*·ρkω. На стенке k = 0, ω = 60ν/(β1·d²).
/// </summary>
public sealed class KOmegaSstModel : ITurbulenceModel
{
    public const double SigmaK1 = 0.85, SigmaW1 = 0.5, Beta1 = 0.075, Gamma1 = 5.0 / 9.0;
    public const double SigmaK2 = 1.0, SigmaW2 = 0.856, Beta2 = 0.0828, Gamma2 = 0.44;
    public const double BetaStar = 0.09, A1 = 0.31;

    /// <summary>
    /// Поддерживающие члены (Спаларт–Рамзи, вариант SST-sust): к источникам добавляются β*·k∞·ω∞ и β·ω∞², и набегающий поток
    /// становится точным решением. Без них k и ω вырождаются на пути от границы к телу, и результат зависит от размера области.
    /// </summary>
    public bool Sustaining { get; init; } = true;

    // последние вычисленные (рабочие) и зафиксированные на итерацию значения F1, F2 и модуля тензора скоростей деформации
    private double[] _f1 = Array.Empty<double>(), _f2 = Array.Empty<double>(), _s = Array.Empty<double>();
    private double[] _f1c = Array.Empty<double>(), _f2c = Array.Empty<double>(), _sc = Array.Empty<double>();

    public void Commit()
    {
        if (_f1.Length == 0) return;
        if (_f1c.Length != _f1.Length) { _f1c = new double[_f1.Length]; _f2c = new double[_f1.Length]; _sc = new double[_f1.Length]; }
        Array.Copy(_f1, _f1c, _f1.Length); Array.Copy(_f2, _f2c, _f2.Length); Array.Copy(_s, _sc, _s.Length);
    }

    public int NEq => 2;
    public string[] EquationNames { get; } = { "k", "omega" };
    public bool NeedsWallDistance => true;

    /// <summary>Функция смешения F1 в ячейке (1 — k-ω у стенки, 0 — k-ε).</summary>
    public double F1(int c) => c < _f1c.Length ? _f1c[c] : 1;

    /// <summary>k = 1.5·(Tu·U)², ω = k/(ν·μt/μ).</summary>
    public void Freestream(BoundaryCondition bc, double nu, double speed, Span<double> qt)
    {
        double u = Math.Max(speed, 1e-3);
        double k = Math.Max(1.5 * Math.Pow(bc.TurbIntensity / 100 * u, 2), 1e-12);
        double ratio = Math.Max(bc.TurbViscosityRatio, 1e-4);
        qt[0] = k; qt[1] = k / (ratio * nu);
    }

    public void WallValue(Span<double> qt) => qt[0] = 0;

    public void WallValue(Span<double> qt, double nu, double d)
    {
        qt[0] = 0;
        qt[1] = 60 * nu / (Beta1 * d * d);
    }

    /// <summary>ω = max(ω∞, 6ν/(β₁d²)) — пристенное решение уравнения ω (Ментер).</summary>
    public bool InitialValue(Span<double> qt, double nu, double d)
    {
        if (!(d > 0) || !double.IsFinite(d)) return false;
        double wWall = 6 * nu / (Beta1 * d * d);
        if (!(wWall > qt[1])) return false;
        qt[1] = wWall;
        return true;
    }

    public void Scales(ReadOnlySpan<double> qtFree, Span<double> qs)
    {
        qs[0] = Math.Max(qtFree[0], 1e-12) * 10;
        qs[1] = Math.Max(qtFree[1], 1e-12) * 10;
    }

    public double EddyViscosity(int c, double rho, double mu, ReadOnlySpan<double> qt)
    {
        double k = Math.Max(qt[0], 0), w = Math.Max(qt[1], 1e-30);
        double sf2 = c < _sc.Length ? _sc[c] * _f2c[c] : 0;
        return rho * A1 * k / Math.Max(A1 * w, sf2);
    }

    private double Blend(int cL, int cR) =>
        cR >= 0 && cR < _f1c.Length && cL < _f1c.Length ? 0.5 * (_f1c[cL] + _f1c[cR]) : F1(cL);

    public void DiffusionFlux(IFlowModel flow, int cL, int cR, double rhoF, double mu, double mut, ReadOnlySpan<double> qtF,
        ReadOnlySpan<double> gx, ReadOnlySpan<double> gy, double nx, double ny, Span<double> fv)
    {
        double f1 = Blend(cL, cR);
        double sk = f1 * SigmaK1 + (1 - f1) * SigmaK2, sw = f1 * SigmaW1 + (1 - f1) * SigmaW2;
        double dk = gx[0] * nx + gy[0] * ny, dw = gx[1] * nx + gy[1] * ny;
        double div = flow.IsCompressible ? 1 : 1 / rhoF; // несжимаемая форма — кинематическая
        fv[0] = (mu + sk * mut) * div * dk;
        fv[1] = (mu + sw * mut) * div * dw;
    }

    public void CompactDiffusionFlux(IFlowModel flow, int cL, int cR, double rhoF, double mu, double mut,
        ReadOnlySpan<double> qtL, ReadOnlySpan<double> qtR, double dn, Span<double> fv)
    {
        double f1 = Blend(cL, cR);
        double sk = f1 * SigmaK1 + (1 - f1) * SigmaK2, sw = f1 * SigmaW1 + (1 - f1) * SigmaW2;
        double div = flow.IsCompressible ? 1 : 1 / rhoF;
        fv[0] = (mu + sk * mut) * div * (qtR[0] - qtL[0]) / dn;
        fv[1] = (mu + sw * mut) * div * (qtR[1] - qtL[1]) / dn;
    }

    public void AddSources(FvSolver s, double[] res, double[] srcJac)
    {
        var mesh = s.Mesh; var flow = s.Flow; var Q = s.Q; var grad = s.Gradients;
        int nv = s.NVar, kk = flow.NFlow, kw = kk + 1, nc = mesh.CellCount;
        if (_f1.Length != nc) { _f1 = new double[nc]; _f2 = new double[nc]; _s = new double[nc]; Array.Fill(_f1, 1); }
        var f1a = _f1; var f2a = _f2; var sa = _s;
        double kAmb = Sustaining ? Math.Max(s.FreestreamValue(kk), 0) : 0, wAmb = Sustaining ? Math.Max(s.FreestreamValue(kw), 0) : 0;
        // ячейки независимы: параллельно, результат не зависит от числа потоков
        Par.For(nc, s.Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                var q = Q.AsSpan(c * nv, nv);
                double rho = flow.Density(q), carrier = flow.ScalarCarrier(q);
                double nu = s.Mu[c] / rho;
                double k = Math.Max(q[kk], 0), w = Math.Max(q[kw], 1e-20);
                double d = Math.Max(s.WallDistance[c], 1e-12);
                double ux = grad[(c * nv + 1) * 2], uy = grad[(c * nv + 1) * 2 + 1];
                double vx = grad[(c * nv + 2) * 2], vy = grad[(c * nv + 2) * 2 + 1];
                double kx = grad[(c * nv + kk) * 2], ky = grad[(c * nv + kk) * 2 + 1];
                double wx = grad[(c * nv + kw) * 2], wy = grad[(c * nv + kw) * 2 + 1];
                double div = ux + vy;
                double S2 = 2 * (ux * ux + vy * vy) + (uy + vx) * (uy + vx);
                double S = Math.Sqrt(S2);

                // функции смешения (в кинематической форме)
                double gkw = kx * wx + ky * wy;
                double cdkw = Math.Max(2 * SigmaW2 / w * gkw, 1e-20);
                double sqk = Math.Sqrt(k);
                double a1 = Math.Max(sqk / (BetaStar * w * d), 500 * nu / (d * d * w));
                double arg1 = Math.Min(a1, 4 * SigmaW2 * k / (cdkw * d * d));
                double f1 = Math.Tanh(arg1 * arg1 * arg1 * arg1);
                double arg2 = Math.Max(2 * sqk / (BetaStar * w * d), 500 * nu / (d * d * w));
                double f2 = Math.Tanh(arg2 * arg2);
                f1a[c] = f1; f2a[c] = f2; sa[c] = S;

                double nut = A1 * k / Math.Max(A1 * w, S * f2);
                double beta = f1 * Beta1 + (1 - f1) * Beta2, gamma = f1 * Gamma1 + (1 - f1) * Gamma2;

                // порождение (кинематическое), с ограничением 10·β*·k·ω
                double P = nut * (S2 - 2.0 / 3.0 * div * div) - 2.0 / 3.0 * k * div;
                P = Math.Clamp(P, 0, 10 * BetaStar * k * w);
                double Pw = nut > 1e-30 ? gamma / nut * P : gamma * S2;
                double srcK = P - BetaStar * (k * w - kAmb * wAmb);
                double srcW = Pw - beta * (w * w - wAmb * wAmb) + 2 * (1 - f1) * SigmaW2 / w * gkw;
                double a = mesh.CellArea[c];
                res[c * nv + kk] -= carrier * srcK * a;
                res[c * nv + kw] -= carrier * srcW * a;
                // неявная часть: производные уничтожения по ρk и ρω
                srcJac[c * 2] = BetaStar * w;
                srcJac[c * 2 + 1] = 2 * beta * w + Math.Max(-2 * (1 - f1) * SigmaW2 / (w * w) * gkw, 0);
            }
        }, 1024);
    }

    /// <summary>
    /// k и ω растут не более чем в 1.5 раза и убывают не более чем вдвое за итерацию. Относительное ограничение спада
    /// не даёт ω обнулиться в ячейке за один шаг (иначе μt = ρk/ω неограниченно растёт и расчёт расходится).
    /// </summary>
    public double ClampIncrement(int eq, double cur, double d, double wScale)
    {
        double lim = 0.5 * Math.Max(cur, wScale * 0.01);
        return Math.Clamp(d, -0.5 * Math.Max(cur, 0), lim);
    }

    public bool IsPositive(int eq) => true;
}
