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

    /// <summary>Значения на входе / в набегающем потоке по ГУ (ν — кинематическая вязкость потока).</summary>
    void Freestream(BoundaryCondition bc, double nu, Span<double> qt);
    /// <summary>Значения на стенке с прилипанием.</summary>
    void WallValue(Span<double> qt);
    /// <summary>Масштабы примитивных переменных (ограничитель, конечные разности).</summary>
    void Scales(ReadOnlySpan<double> qtFree, Span<double> qs);
    /// <summary>Турбулентная вязкость μt.</summary>
    double EddyViscosity(double rho, double mu, ReadOnlySpan<double> qt);

    /// <summary>Диффузионный поток по градиентам на грани (второй порядок).</summary>
    void DiffusionFlux(IFlowModel flow, double rhoF, double mu, ReadOnlySpan<double> qtF,
        ReadOnlySpan<double> gx, ReadOnlySpan<double> gy, double nx, double ny, Span<double> fv);
    /// <summary>Двухточечный диффузионный поток (для якобиана).</summary>
    void CompactDiffusionFlux(IFlowModel flow, double rhoF, double mu, ReadOnlySpan<double> qtL, ReadOnlySpan<double> qtR,
        double dn, Span<double> fv);

    /// <summary>
    /// Источники: вычитает S·A из невязки res[c·NVar + NFlow + e] и записывает в srcJac[c·NEq + e]
    /// положительную диагональ якобиана −∂S/∂(консерв.) на единицу площади.
    /// </summary>
    void AddSources(FvSolver s, double[] res, double[] srcJac);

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
    public void Freestream(BoundaryCondition bc, double nu, Span<double> qt)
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

    public double EddyViscosity(double rho, double mu, ReadOnlySpan<double> qt)
    {
        double nut = Math.Max(qt[0], 0);
        double chi = nut * rho / mu, c3 = chi * chi * chi;
        return rho * nut * c3 / (c3 + Cv1 * Cv1 * Cv1);
    }

    public void DiffusionFlux(IFlowModel flow, double rhoF, double mu, ReadOnlySpan<double> qtF,
        ReadOnlySpan<double> gx, ReadOnlySpan<double> gy, double nx, double ny, Span<double> fv)
    {
        double nut = qtF[0];
        double dnu = gx[0] * nx + gy[0] * ny;
        // сжимаемая форма: ∇·((μ + ρν̃)/σ ∇ν̃); несжимаемая (кинематическая): ∇·((ν + ν̃)/σ ∇ν̃)
        fv[0] = flow.IsCompressible
            ? (mu + rhoF * Math.Max(nut, 0)) / Sigma * dnu
            : (mu / rhoF + Math.Max(nut, 0)) / Sigma * dnu;
    }

    public void CompactDiffusionFlux(IFlowModel flow, double rhoF, double mu, ReadOnlySpan<double> qtL, ReadOnlySpan<double> qtR,
        double dn, Span<double> fv)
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
        for (int c = 0; c < mesh.CellCount; c++)
        {
            var q = Q.AsSpan(c * nv, nv);
            double rho = flow.Density(q);
            double nu = s.Mu[c] / rho;
            double nut = Math.Max(q[k], 0);
            double d = Math.Max(s.WallDistance[c], 1e-10);
            double uy = grad[(c * nv + 1) * 2 + 1], vx = grad[(c * nv + 2) * 2];
            double omega = Math.Abs(vx - uy);
            double chi = nut / nu, c3 = chi * chi * chi;
            double fv1 = c3 / (c3 + Cv1 * Cv1 * Cv1), fv2 = 1 - chi / (1 + chi * fv1);
            double kd2 = Kappa * Kappa * d * d;
            double S = Math.Max(omega + nut / kd2 * fv2, 0.3 * omega);
            double r = S > 0 ? Math.Min(nut / (S * kd2), 10) : 10;
            double g = r + Cw2 * (Math.Pow(r, 6) - r);
            double fw = g * Math.Pow((1 + Math.Pow(Cw3, 6)) / (Math.Pow(g, 6) + Math.Pow(Cw3, 6)), 1.0 / 6);
            double prod = Cb1 * S * nut;
            double dest = Cw1 * fw * (nut / d) * (nut / d);
            double gx = grad[(c * nv + k) * 2], gy = grad[(c * nv + k) * 2 + 1];
            double cross = Cb2 / Sigma * (gx * gx + gy * gy);
            double src = rho * (prod - dest + cross);
            res[c * nv + k] -= src * mesh.CellArea[c];
            // Неявная часть: производная уничтожения
            srcJac[c] = 2 * Cw1 * fw * nut / (d * d);
        }
    }

    /// <summary>ν̃ меняется не более чем в 1.5 раза за итерацию.</summary>
    public double ClampIncrement(int eq, double cur, double d, double wScale)
    {
        double lim = 0.5 * Math.Max(cur, wScale * 0.01);
        return Math.Clamp(d, -lim * 1.5, lim);
    }

    public bool IsPositive(int eq) => true;
}

