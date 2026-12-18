using System.Numerics;
using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

/// <summary>Результат панельного метода для решётки (несжимаемое потенциальное течение).</summary>
public sealed class CascadePanelResult
{
    /// <summary>Углы потока на входе и выходе, угол среднего (векторно) потока, к оси x, градусы.</summary>
    public double InletAngleDeg, OutletAngleDeg, MeanAngleDeg;
    /// <summary>Поворот потока β₁ − β₂, градусы.</summary>
    public double DeflectionDeg => InletAngleDeg - OutletAngleDeg;
    /// <summary>Циркуляция вокруг лопатки (по часовой стрелке), в долях W₁·хорда.</summary>
    public double Circulation;
    /// <summary>Коэффициент подъёмной силы лопатки по среднему потоку: 2Γ/(W_m·c).</summary>
    public double Cl;
    /// <summary>Отношение скоростей W₂/W₁ и коэффициент повышения статического давления (p₂ − p₁)/(½ρW₁²) = 1 − (W₂/W₁)².</summary>
    public double VelocityRatio, PressureRise;
    /// <summary>Точки поверхности: X, Y — центры панелей; Cp = (p − p₁)/(½ρW₁²); Ue — скорость в долях W₁.</summary>
    public List<SurfacePoint> Surface { get; } = new();
}

/// <summary>
/// Панельный метод Хесса–Смита для плоской решётки профилей: источники постоянной интенсивности на панелях и общий
/// вихрь, ядро — бесконечный ряд особенностей с шагом s вдоль оси y (сумма даёт (π/s)·cth(π(z − ζ)/s)). Собственная
/// панель, лопатки над и под расчётной — точными формулами для отрезка; остальной ряд — гладкой поправкой квадратурой
/// Гаусса. Условия: непротекание в центрах панелей, условие Кутты на задней кромке. Вдали перед решёткой и за ней
/// поток однородный; поперечные скорости отличаются на Γ/s (условие циркуляции), средний поток W_m = (W₁ + W₂)/2.
/// Задан угол входа β₁ — находятся угол выхода, поворот потока, распределение давления. Скорость входа W₁ = 1.
/// </summary>
public sealed class CascadePanelMethod
{
    private readonly Vec2[] _n; // узлы (по ч.с.: TE → низ → LE → верх → TE), в координатах области
    private readonly int _N;
    private readonly double _s;
    private readonly double[] _theta, _len;
    private readonly Vec2[] _cp;
    private readonly double _chord;
    private double[] _q = Array.Empty<double>();
    private double _gamma;
    private Vec2 _wm;

    private static readonly double[] GaussX = { -0.9324695142031521, -0.6612093864662645, -0.2386191860831969, 0.2386191860831969, 0.6612093864662645, 0.9324695142031521 };
    private static readonly double[] GaussW = { 0.1713244923791704, 0.3607615730481386, 0.4679139345726910, 0.4679139345726910, 0.3607615730481386, 0.1713244923791704 };

    /// <param name="blade">Контур лопатки в координатах области (решётка — вдоль оси y, поток — вдоль x).</param>
    /// <param name="pitch">Шаг решётки s.</param>
    /// <param name="panels">Число панелей (не меньше 20).</param>
    public CascadePanelMethod(Polyline blade, double pitch, int panels)
    {
        if (pitch <= 0) throw new ArgumentException("Шаг решётки должен быть положительным");
        _s = pitch;
        var res = Mesh.StructuredGenerator.ResampleAirfoil(blade, Math.Max(panels, 20), 1.0).Points; // против ч.с. от TE по верху
        var te = res[0];
        int le = 0; for (int i = 1; i < res.Count; i++) if (Vec2.Dist(res[i], te) > Vec2.Dist(res[le], te)) le = i;
        _chord = Vec2.Dist(te, res[le]);
        var cw = new List<Vec2> { te };
        for (int i = res.Count - 1; i >= 1; i--) cw.Add(res[i]);
        cw.Add(te);
        _n = cw.ToArray();
        _N = _n.Length - 1;
        _theta = new double[_N]; _len = new double[_N]; _cp = new Vec2[_N];
        for (int j = 0; j < _N; j++)
        {
            var d = _n[j + 1] - _n[j];
            _theta[j] = Math.Atan2(d.Y, d.X); _len[j] = d.Length; _cp[j] = (_n[j] + _n[j + 1]) * 0.5;
        }
    }

    public double Chord => _chord;

    /// <summary>
    /// Скорость, наводимая рядом источников единичной интенсивности на панели j (во всех лопатках решётки) в точке p.
    /// Вихревой слой той же интенсивности (по часовой стрелке) даёт ту же скорость, повёрнутую на −90°.
    /// </summary>
    private Vec2 SourceRow(Vec2 p, int j, bool self)
    {
        var t = new Vec2(0, _s);
        var v = Panel(p, j, Vec2.Zero, self) + Panel(p, j, t, false) + Panel(p, j, -1 * t, false);
        // остаток ряда (|n| ≥ 2): гладкое ядро, квадратура Гаусса
        Complex sum = Complex.Zero;
        var a = _n[j]; var b = _n[j + 1];
        for (int g = 0; g < GaussX.Length; g++)
        {
            var x = (a + b) * 0.5 + (b - a) * (0.5 * GaussX[g]);
            sum += GaussW[g] * Remainder(new Complex(p.X - x.X, p.Y - x.Y));
        }
        sum *= 0.5 * _len[j] / (2 * Math.PI); // u − iv
        return v + new Vec2(sum.Real, -sum.Imaginary);
    }

    /// <summary>Источник единичной интенсивности на панели j, сдвинутой на <paramref name="shift"/> (формулы Хесса–Смита).</summary>
    private Vec2 Panel(Vec2 p, int j, Vec2 shift, bool self)
    {
        var r1 = _n[j] + shift - p; var r2 = _n[j + 1] + shift - p;
        double lnr = Math.Log(Math.Max(r2.Length, 1e-300) / Math.Max(r1.Length, 1e-300));
        double beta = self ? Math.PI : Math.Atan2(Vec2.Cross(r1, r2), Vec2.Dot(r1, r2));
        double us = -lnr / (2 * Math.PI), vs = beta / (2 * Math.PI);
        double c = Math.Cos(_theta[j]), sn = Math.Sin(_theta[j]);
        return new Vec2(us * c - vs * sn, us * sn + vs * c);
    }

    /// <summary>(π/s)·cth(πζ/s) − Σ_{|n|≤1} 1/(ζ − i·n·s): ряд без трёх ближайших членов (полюса — при |n| ≥ 2).</summary>
    private Complex Remainder(Complex z)
    {
        double k = Math.PI / _s;
        var w = k * z;
        return k * CothMinusInverse(w) - 1 / (z - new Complex(0, _s)) - 1 / (z + new Complex(0, _s));
    }

    /// <summary>cth(w) − 1/w без потери точности при малых |w|.</summary>
    public static Complex CothMinusInverse(Complex w)
    {
        if (Complex.Abs(w) < 0.25)
        {
            var w2 = w * w;
            return w * (1.0 / 3 + w2 * (-1.0 / 45 + w2 * (2.0 / 945 + w2 * (-1.0 / 4725))));
        }
        Complex coth;
        if (w.Real >= 0) { var e = Complex.Exp(-2 * w); coth = (1 + e) / (1 - e); }
        else { var e = Complex.Exp(2 * w); coth = -(1 + e) / (1 - e); }
        return coth - 1 / w;
    }

    private double[,]? _an, _at;
    private Vec2[] _nrm = Array.Empty<Vec2>(), _tan = Array.Empty<Vec2>();
    private double[] _x1 = Array.Empty<double>(), _x2 = Array.Empty<double>();

    /// <summary>Матрица влияния и два базисных решения (средний поток (1, 0) и (0, 1)) — один раз.</summary>
    private void Prepare()
    {
        if (_an != null) return;
        int N = _N, M = N + 1;
        var An = new double[N, N]; var At = new double[N, N];
        _nrm = new Vec2[N]; _tan = new Vec2[N];
        for (int i = 0; i < N; i++) { _tan[i] = new Vec2(Math.Cos(_theta[i]), Math.Sin(_theta[i])); _nrm[i] = new Vec2(-_tan[i].Y, _tan[i].X); }
        Par.For(N, 0, (i0, i1) =>
        {
            for (int i = i0; i < i1; i++)
                for (int j = 0; j < N; j++)
                {
                    var v = SourceRow(_cp[i], j, i == j);
                    An[i, j] = Vec2.Dot(v, _nrm[i]); At[i, j] = Vec2.Dot(v, _tan[i]);
                }
        }, 8);
        // вихрь (по ч.с.) — скорость источника, повёрнутая на −90°: нормальная = −At, касательная = An
        var A = new double[M, M];
        for (int i = 0; i < N; i++)
        {
            double bn = 0;
            for (int j = 0; j < N; j++) { A[i, j] = An[i, j]; bn -= At[i, j]; }
            A[i, N] = bn;
        }
        double bt = 0;
        for (int j = 0; j < N; j++) { A[N, j] = At[0, j] + At[N - 1, j]; bt += An[0, j] + An[N - 1, j]; }
        A[N, N] = bt;
        double[] Rhs(Vec2 w)
        {
            var b = new double[M];
            for (int i = 0; i < N; i++) b[i] = -Vec2.Dot(w, _nrm[i]);
            b[N] = -(Vec2.Dot(w, _tan[0]) + Vec2.Dot(w, _tan[N - 1]));
            return b;
        }
        var lu = Lu(A);
        _x1 = SolveLu(lu, Rhs(new Vec2(1, 0)));
        _x2 = SolveLu(lu, Rhs(new Vec2(0, 1)));
        _an = An; _at = At;
    }

    /// <summary>Решение при угле входа <paramref name="inletAngleDeg"/> (к оси x).</summary>
    public CascadePanelResult Solve(double inletAngleDeg)
    {
        Prepare();
        int N = _N;
        double perim = _len.Sum();
        // W_m = (1, V): поперечная скорость вдали v₁ = V + Γ/(2s), v₂ = V − Γ/(2s), Γ = γ·P (по ч.с.); tg β₁ = v₁
        double tb = Math.Tan(inletAngleDeg * Math.PI / 180);
        double g1 = _x1[N] * perim, g2 = _x2[N] * perim;
        return Result((tb - g1 / (2 * _s)) / (1 + g2 / (2 * _s)));
    }

    /// <summary>Решение при угле среднего (векторно) потока <paramref name="meanAngleDeg"/> (к оси x).</summary>
    public CascadePanelResult SolveMean(double meanAngleDeg)
    {
        Prepare();
        return Result(Math.Tan(meanAngleDeg * Math.PI / 180));
    }

    private CascadePanelResult Result(double V)
    {
        int N = _N;
        double perim = _len.Sum();
        _q = new double[N];
        for (int j = 0; j < N; j++) _q[j] = _x1[j] + V * _x2[j];
        _gamma = _x1[N] + V * _x2[N];
        _wm = new Vec2(1, V);
        double gam = _gamma * perim;
        double v1 = V + gam / (2 * _s), v2 = V - gam / (2 * _s);
        double w1 = Math.Sqrt(1 + v1 * v1), w2 = Math.Sqrt(1 + v2 * v2);
        var res = new CascadePanelResult
        {
            InletAngleDeg = Math.Atan(v1) * 180 / Math.PI,
            OutletAngleDeg = Math.Atan(v2) * 180 / Math.PI,
            MeanAngleDeg = Math.Atan(V) * 180 / Math.PI,
            Circulation = gam / (w1 * _chord),
            Cl = 2 * gam / (Math.Sqrt(1 + V * V) * _chord),
            VelocityRatio = w2 / w1,
            PressureRise = 1 - (w2 / w1) * (w2 / w1),
        };
        var An = _an!; var At = _at!;
        for (int i = 0; i < N; i++)
        {
            double vt = Vec2.Dot(_wm, _tan[i]);
            for (int j = 0; j < N; j++) vt += _q[j] * At[i, j] + _gamma * An[i, j];
            double ue = vt / w1;
            res.Surface.Add(new SurfacePoint { X = _cp[i].X, Y = _cp[i].Y, Cp = 1 - ue * ue, Ue = Math.Abs(ue) });
        }
        return res;
    }

    /// <summary>Скорость потенциального течения в точке области (после <see cref="Solve"/>), в долях W₁.</summary>
    public Vec2 Velocity(Vec2 p)
    {
        var v = _wm;
        for (int j = 0; j < _N; j++)
        {
            var s = SourceRow(p, j, false);
            v += s * _q[j] + new Vec2(s.Y, -s.X) * _gamma;
        }
        double w1 = Math.Sqrt(1 + Math.Pow(_wm.Y + _gamma * _len.Sum() / (2 * _s), 2));
        return v / w1;
    }

    private static (double[,] A, int[] P) Lu(double[,] a0)
    {
        int n = a0.GetLength(0);
        var a = (double[,])a0.Clone(); var p = new int[n];
        for (int k = 0; k < n; k++)
        {
            int piv = k;
            for (int i = k + 1; i < n; i++) if (Math.Abs(a[i, k]) > Math.Abs(a[piv, k])) piv = i;
            p[k] = piv;
            if (piv != k) for (int j = 0; j < n; j++) (a[k, j], a[piv, j]) = (a[piv, j], a[k, j]);
            for (int i = k + 1; i < n; i++)
            {
                a[i, k] /= a[k, k];
                double f = a[i, k];
                if (f != 0) for (int j = k + 1; j < n; j++) a[i, j] -= f * a[k, j];
            }
        }
        return (a, p);
    }

    private static double[] SolveLu((double[,] A, int[] P) lu, double[] b0)
    {
        var (a, p) = lu; int n = b0.Length;
        var b = (double[])b0.Clone();
        // перестановки строк — все сразу (в разложении переставлялись целые строки, вместе с множителями L)
        for (int k = 0; k < n; k++) (b[k], b[p[k]]) = (b[p[k]], b[k]);
        for (int k = 0; k < n; k++) for (int i = k + 1; i < n; i++) b[i] -= a[i, k] * b[k];
        for (int i = n - 1; i >= 0; i--) { double s = b[i]; for (int j = i + 1; j < n; j++) s -= a[i, j] * b[j]; b[i] = s / a[i, i]; }
        return b;
    }
}
