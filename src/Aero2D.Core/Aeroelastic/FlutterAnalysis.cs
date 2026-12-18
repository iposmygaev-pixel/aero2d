using System.Numerics;

namespace Aero2D.Core.Aeroelastic;

/// <summary>Точка кривой V–g–f k-метода: приведённая скорость, требуемое демпфирование g, ω/ω_α, k = ωb/U.</summary>
public readonly record struct VgPoint(double VStar, double G, double FrequencyRatio, double K);

/// <summary>Мода p-k-метода при данной скорости: доля критического демпфирования ζ, ω/ω_α, k.</summary>
public readonly record struct PkMode(double Damping, double FrequencyRatio, double K, bool Converged);

/// <summary>Граница устойчивости: приведённая скорость V*, приведённая частота k, ω/ω_α; дивергенция — апериодическая неустойчивость.</summary>
public sealed record FlutterPoint(double VStar, double K, double FrequencyRatio, bool IsDivergence);

/// <summary>
/// Флаттер профиля с двумя степенями свободы в несжимаемом потоке по теории Теодорсена. Безразмерное время
/// τ = Ut/b, ξ = h/b; уравнения (h вверх):
/// <code>
/// ξ'' − x_α α'' + σ²/(V*²μ)·ξ = L·b/(mU²),   −x_α ξ'' + r²α'' + r²/(V*²μ)·α = M/(mU²),   σ = ω_h/ω_α
/// </code>
/// Методы: k-метод (V–g), p-k-метод, точные собственные значения с аэродинамикой Вагнера в приближении Джонса.
/// </summary>
public static class FlutterAnalysis
{
    /// <summary>
    /// Матрица аэродинамических сил гармонического движения [L̃; M̃] = A(k)·[ξ; α], L̃ = L·b/(mU²), M̃ = M/(mU²).
    /// <paramref name="c"/> — функция Теодорсена C(k) (или её приближение).
    /// </summary>
    public static Complex[,] AeroMatrix(AeroelasticSettings s, double k, Complex c)
    {
        double mu = s.MassRatio, a = s.ElasticAxis, k2 = k * k;
        var ik = new Complex(0, k);
        var w0 = -ik; var w1 = 1 + (0.5 - a) * ik; // скос в 3/4 хорды: w = −ξ' + α + (½ − a)α'
        var cc = 2 * c / mu;
        return new Complex[,]
        {
            { k2 / mu + cc * w0, (ik + a * k2) / mu + cc * w1 },
            { a * k2 / mu + (a + 0.5) * cc * w0, (-(0.5 - a) * ik + (0.125 + a * a) * k2) / mu + (a + 0.5) * cc * w1 },
        };
    }

    /// <summary>Безразмерные матрицы конструкции: масс, демпфирования и жёсткости при приведённой скорости V*.</summary>
    public static (double[,] M, double[,] C, double[,] K) Structure(AeroelasticSettings s, double vStar)
    {
        double mu = s.MassRatio, r2 = s.GyrationRadiusSq, x = s.StaticImbalance, sg = s.FrequencyRatio;
        double v2 = vStar * vStar * mu, sv = vStar * Math.Sqrt(mu);
        return (new[,] { { 1, -x }, { -x, r2 } },
                new[,] { { 2 * s.DampingPlunge * sg / sv, 0 }, { 0, 2 * s.DampingPitch * r2 / sv } },
                new[,] { { sg * sg / v2, 0 }, { 0, r2 / v2 } });
    }

    /// <summary>Собственные частоты конструкции в пустоте, в долях ω_α (по возрастанию).</summary>
    public static (double W1, double W2) VacuumFrequencies(AeroelasticSettings s)
    {
        double r2 = s.GyrationRadiusSq, x = s.StaticImbalance, sg = s.FrequencyRatio;
        double a = r2 - x * x, b = -(sg * sg * r2 + r2), c = sg * sg * r2;
        double d = Math.Sqrt(Math.Max(b * b - 4 * a * c, 0));
        double l1 = (-b - d) / (2 * a), l2 = (-b + d) / (2 * a);
        return (Math.Sqrt(l1), Math.Sqrt(l2));
    }

    /// <summary>Приведённая скорость статической дивергенции (квазистационарная теория, dCl/dα = 2π): V*_D = √(r²/(2(a + ½))); ∞ при a ≤ −½.</summary>
    public static double DivergenceSpeedIndex(AeroelasticSettings s) =>
        s.ElasticAxis > -0.5 ? Math.Sqrt(s.GyrationRadiusSq / (2 * (s.ElasticAxis + 0.5))) : double.PositiveInfinity;

    // ================= k-метод =================

    /// <summary>Корни Z = (1 + ig)/V*² уравнения (−k²M − A(k) + Z·K̂)x = 0 при приведённой частоте k.</summary>
    private static (Complex, Complex) KRoots(AeroelasticSettings s, double k)
    {
        var A = AeroMatrix(s, k, Theodorsen.C(k));
        var (M, _, _) = Structure(s, 1);
        double mu = s.MassRatio, k1 = s.FrequencyRatio * s.FrequencyRatio / mu, k2 = s.GyrationRadiusSq / mu;
        Complex b11 = -k * k * M[0, 0] - A[0, 0], b12 = -k * k * M[0, 1] - A[0, 1];
        Complex b21 = -k * k * M[1, 0] - A[1, 0], b22 = -k * k * M[1, 1] - A[1, 1];
        var r = new Polynomial(b11 * b22 - b12 * b21, b11 * k2 + b22 * k1, k1 * k2).Roots();
        return (r[0], r[1]);
    }

    private static VgPoint Point(AeroelasticSettings s, Complex z, double k)
    {
        if (!(z.Real > 0)) return new VgPoint(double.NaN, double.NaN, double.NaN, k);
        double v = 1 / Math.Sqrt(z.Real);
        return new VgPoint(v, z.Imaginary / z.Real, k * v * Math.Sqrt(s.MassRatio), k);
    }

    /// <summary>
    /// k-метод: две ветви V–g–f при k от <paramref name="kMax"/> до <paramref name="kMin"/> (по убыванию, т. е. по росту
    /// скорости) и граница флаттера — наименьшая скорость, при которой требуемое демпфирование g переходит через ноль.
    /// </summary>
    public static (List<VgPoint>[] Branches, FlutterPoint? Flutter) KMethod(AeroelasticSettings s, double kMin = 0.005, double kMax = 4, int n = 600)
    {
        var br = new[] { new List<VgPoint>(), new List<VgPoint>() };
        const double gs = 0; // k-метод — по g = 0 (конструкционное демпфирование учитывает p-k-метод)
        Complex z0 = 0, z1 = 0; double kPrev = 0;
        FlutterPoint? best = null;
        for (int i = 0; i < n; i++)
        {
            double k = kMax * Math.Pow(kMin / kMax, i / (double)(n - 1));
            var (r0, r1) = KRoots(s, k);
            if (i > 0 && Complex.Abs(r0 - z0) + Complex.Abs(r1 - z1) > Complex.Abs(r1 - z0) + Complex.Abs(r0 - z1)) (r0, r1) = (r1, r0);
            if (i > 0)
            {
                for (int b = 0; b < 2; b++)
                {
                    var (za, zb) = b == 0 ? (z0, r0) : (z1, r1);
                    var pa = Point(s, za, kPrev); var pb = Point(s, zb, k);
                    if (double.IsNaN(pa.G) || double.IsNaN(pb.G) || !(pa.G < gs && pb.G >= gs)) continue;
                    var f = Refine(s, kPrev, k, za, zb, gs);
                    if (f != null && (best == null || f.VStar < best.VStar)) best = f;
                }
            }
            br[0].Add(Point(s, r0, k)); br[1].Add(Point(s, r1, k));
            z0 = r0; z1 = r1; kPrev = k;
        }
        return (br, best);
    }

    private static FlutterPoint? Refine(AeroelasticSettings s, double ka, double kb, Complex za, Complex zb, double gs)
    {
        // бисекция по k: на каждом шаге — корень, ближайший к линейной интерполяции ветви
        Complex z = zb;
        for (int it = 0; it < 80; it++)
        {
            double km = 0.5 * (ka + kb);
            var guess = 0.5 * (za + zb);
            var (r0, r1) = KRoots(s, km);
            z = Complex.Abs(r0 - guess) < Complex.Abs(r1 - guess) ? r0 : r1;
            var p = Point(s, z, km);
            if (double.IsNaN(p.G)) return null;
            if (p.G < gs) { ka = km; za = z; } else { kb = km; zb = z; }
            if (Math.Abs(kb - ka) < 1e-13 * kb) break;
        }
        var q = Point(s, z, 0.5 * (ka + kb));
        return new FlutterPoint(q.VStar, q.K, q.FrequencyRatio, false);
    }

    // ================= p-k-метод =================

    /// <summary>
    /// p-k-метод при приведённой скорости V*: для каждой из двух мод решается det(p²M + pC + K − A(k)) = 0
    /// с аэродинамикой Теодорсена при k = Im p (итерации до совпадения). Моды ведутся непрерывно от малой скорости
    /// (там аэродинамика мала и моды — колебания конструкции в пустоте), чтобы не перепутать ветви.
    /// </summary>
    public static PkMode[] PK(AeroelasticSettings s, double vStar, int steps = 40)
    {
        var sweep = PkSweep(s, Enumerable.Range(0, steps + 1).Select(i => vStar * Math.Pow(0.02, 1 - i / (double)steps)).ToArray());
        return sweep[^1];
    }

    /// <summary>p-k-метод на ряде возрастающих скоростей (моды ведутся от точки к точке).</summary>
    public static List<PkMode[]> PkSweep(AeroelasticSettings s, IReadOnlyList<double> vStars)
    {
        var (w1, w2) = VacuumFrequencies(s);
        var res = new List<PkMode[]>();
        Complex[]? prev = null; double vPrev = 0;
        foreach (double v in vStars)
        {
            double sv = v * Math.Sqrt(s.MassRatio);
            // приближение: при первой скорости — частоты в пустоте; далее — та же размерная частота (k ∝ 1/V)
            var guess = prev == null
                ? new[] { new Complex(0, w1 / sv), new Complex(0, w2 / sv) }
                : prev.Select(p => p * (vPrev / v)).ToArray();
            var modes = new PkMode[2]; var cur = new Complex[2];
            for (int m = 0; m < 2; m++)
            {
                var p = guess[m]; double k = Math.Max(Math.Abs(p.Imaginary), 1e-9); bool ok = false;
                for (int it = 0; it < 200; it++)
                {
                    var roots = PkRoots(s, v, k);
                    var best = roots.Where(r => r.Imaginary >= -1e-12).DefaultIfEmpty(roots[0]).OrderBy(r => Complex.Abs(r - p)).First();
                    double kn = Math.Max(Math.Abs(best.Imaginary), 1e-9);
                    p = best;
                    if (Math.Abs(kn - k) < 1e-12 * Math.Max(1, k)) { k = kn; ok = true; break; }
                    k = it < 50 ? kn : 0.5 * (k + kn);
                }
                double mag = Complex.Abs(p);
                cur[m] = p;
                modes[m] = new PkMode(mag > 0 ? -p.Real / mag : 0, p.Imaginary * sv, k, ok);
            }
            res.Add(modes); prev = cur; vPrev = v;
        }
        return res;
    }

    private static Complex[] PkRoots(AeroelasticSettings s, double vStar, double k)
    {
        var A = AeroMatrix(s, k, Theodorsen.C(k));
        var (M, C, K) = Structure(s, vStar);
        Polynomial E(int i, int j) => new(K[i, j] - A[i, j], C[i, j], M[i, j]);
        return (E(0, 0) * E(1, 1) - E(0, 1) * E(1, 0)).Roots();
    }

    /// <summary>Граница флаттера по p-k-методу: наименьшая V*, при которой демпфирование одной из мод становится отрицательным.</summary>
    public static FlutterPoint? PkFlutter(AeroelasticSettings s, double vMax = 10, int n = 400)
    {
        var vs = Enumerable.Range(1, n).Select(i => vMax * i / n).ToArray();
        var sweep = PkSweep(s, vs);
        for (int i = 1; i < n; i++)
            for (int m = 0; m < 2; m++)
            {
                if (!(sweep[i - 1][m].Damping > 0 && sweep[i][m].Damping <= 0)) continue;
                // уточнение: секущая по демпфированию моды m между соседними скоростями (мода ведётся от предыдущей точки)
                double va = vs[i - 1], vb = vs[i];
                double da = sweep[i - 1][m].Damping, db = sweep[i][m].Damping;
                PkMode md = sweep[i][m];
                for (int it = 0; it < 40 && Math.Abs(vb - va) > 1e-12 * vb; it++)
                {
                    double vm = da != db ? va - da * (vb - va) / (db - da) : 0.5 * (va + vb);
                    vm = Math.Clamp(vm, Math.Min(va, vb) + 1e-3 * Math.Abs(vb - va), Math.Max(va, vb) - 1e-3 * Math.Abs(vb - va));
                    var mm = PkSweep(s, new[] { vs[i - 1], vm })[1][m];
                    if (mm.Damping > 0) { va = vm; da = mm.Damping; } else { vb = vm; db = mm.Damping; md = mm; }
                    if (Math.Abs(mm.Damping) < 1e-12) { vb = vm; md = mm; break; }
                }
                return new FlutterPoint(vb, md.K, md.FrequencyRatio, md.FrequencyRatio < 1e-6);
            }
        return null;
    }

    // ================= модель Вагнера–Джонса (точные собственные значения) =================

    /// <summary>
    /// Корни характеристического многочлена системы с аэродинамикой Вагнера в приближении Джонса (степень 6):
    /// 4 корня конструкции и 2 аэродинамических запаздывания. p — безразмерное (по τ = Ut/b).
    /// </summary>
    public static Complex[] JonesRoots(AeroelasticSettings s, double vStar)
    {
        double mu = s.MassRatio, a = s.ElasticAxis;
        var (M, C, K) = Structure(s, vStar);
        // присоединённые массы и некруговые скоростные члены (в левой части)
        double[,] Ma = { { 1 / mu, a / mu }, { a / mu, (0.125 + a * a) / mu } };
        double[,] Dn = { { 0, -1 / mu }, { 0, (0.5 - a) / mu } };
        Polynomial E(int i, int j) => Polynomial.Real(K[i, j], C[i, j] + Dn[i, j], M[i, j] + Ma[i, j]);
        var e11 = E(0, 0); var e12 = E(0, 1); var e21 = E(1, 0); var e22 = E(1, 1);
        var det = e11 * e22 - e12 * e21;
        // круговая часть: −(2/μ)·C(p)·b·wᵀ, b = (1, a + ½), w(p) = (−p, 1 + (½ − a)p); C = N/D
        var D = Polynomial.Real(Theodorsen.B1, 1) * Polynomial.Real(Theodorsen.B2, 1);
        var N = D * 0.5 + Polynomial.Real(Theodorsen.B2, 1) * (Theodorsen.A1 * Theodorsen.B1) + Polynomial.Real(Theodorsen.B1, 1) * (Theodorsen.A2 * Theodorsen.B2);
        var w0 = Polynomial.Real(0, -1); var w1 = Polynomial.Real(1, 0.5 - a);
        double b0 = 1, b1 = a + 0.5;
        // wᵀ·adj(E)·b, adj(E) = [[e22, −e12], [−e21, e11]]
        var q = w0 * (e22 * b0 - e12 * b1) + w1 * (e11 * b1 - e21 * b0);
        var P = D * det - N * q * (2 / mu);
        return P.Roots();
    }

    /// <summary>Граница устойчивости модели Джонса: наименьшая V*, при которой вещественная часть одного из корней становится положительной.</summary>
    public static FlutterPoint? JonesFlutter(AeroelasticSettings s, double vMax = 10, int n = 400)
    {
        double Growth(double v, out Complex root)
        {
            var r = JonesRoots(s, v);
            root = r.OrderByDescending(z => z.Real).First();
            return root.Real;
        }
        double va = vMax / n, ga = Growth(va, out _);
        for (int i = 2; i <= n; i++)
        {
            double vb = vMax * i / n, gb = Growth(vb, out _);
            if (ga < 0 && gb >= 0)
            {
                for (int it = 0; it < 60; it++)
                {
                    double vm = 0.5 * (va + vb);
                    if (Growth(vm, out _) < 0) va = vm; else vb = vm;
                }
                Growth(vb, out var root);
                double sv = vb * Math.Sqrt(s.MassRatio);
                bool div = Math.Abs(root.Imaginary) < 1e-7;
                return new FlutterPoint(vb, Math.Abs(root.Imaginary), Math.Abs(root.Imaginary) * sv, div);
            }
            va = vb; ga = gb;
        }
        return null;
    }
}
