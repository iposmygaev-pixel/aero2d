using System.Globalization;
using System.Numerics;
using System.Text.RegularExpressions;

namespace Aero2D.Core.Geometry;

/// <summary>
/// Профили NACA 6-й серии (63…67) и серии 6A (63A…65A). Распределение толщины — конформное отображение окружности
/// функциями ε(φ), ψ(φ) базового профиля семейства, масштабированными под заданную толщину (Ladson и Brooks,
/// NASA TM X-3069; программа NACA456, R. L. Carmichael, PDAS). Средняя линия — серии «a» (Abbott и von Doenhoff,
/// ур. 4-26, 4-27), для серии 6A — изменённая a = 0.8 (NACA Report 903).
/// Обозначения: «65-410» (семейство 65, Cl расч. = 0.4, 10 %), «64(2)-415», «64₂-415», «64-212 a=0.5», «64A010».
/// </summary>
public static partial class Naca6
{
    private static readonly double[,] ScaleCoeff =
    {
        { 0.0, 8.1827699, 1.3776209, -0.092851684, 7.5942563 },  // 63
        { 0.0, 4.6535511, 1.038063, -1.5041794, 4.7882784 },     // 64
        { 0.0, 6.5718716, 0.49376292, 0.7319794, 1.9491474 },    // 65
        { 0.0, 6.7581414, 0.19253769, 0.81282621, 0.85202897 },  // 66
        { 0.0, 6.627289, 0.098965859, 0.96759774, 0.90537584 },  // 67
        { 0.0, 8.1845925, 1.0492569, 1.31150930, 4.4515579 },    // 63A
        { 0.0, 8.2125018, 0.76855961, 1.4922345, 3.6130133 },    // 64A
        { 0.0, 8.2514822, 0.46569361, 1.50113018, 2.0908904 },   // 65A
    };

    /// <summary>Разобранное обозначение профиля 6-й серии.</summary>
    /// <param name="Family">Индекс семейства: 0…4 — 63…67, 5…7 — 63A…65A.</param>
    public sealed record Spec(int Family, double DesignCl, double Thickness, double A, bool ASeries)
    {
        public string FamilyName => ASeries ? $"6{Family - 2}A" : $"6{Family + 3}";
    }

    [GeneratedRegex(@"^6([3-7])(?:\(\d\)|_?\d|[₀-₉])?-(\d)(\d\d)(?:\s*A\s*=\s*([0-9.]+))?$", RegexOptions.CultureInvariant)]
    private static partial Regex SixSeries();

    [GeneratedRegex(@"^6([3-5])A(\d)(\d\d)$", RegexOptions.CultureInvariant)]
    private static partial Regex SixA();

    /// <summary>Похоже ли обозначение на профиль 6-й серии (есть дефис или буква A после семейства).</summary>
    public static bool IsSixSeries(string code)
    {
        code = Normalize(code);
        return code.Length >= 5 && code[0] == '6' && (code.Contains('-') || (code.Length > 2 && code[2] == 'A'));
    }

    private static string Normalize(string code) =>
        (code ?? "").Trim().ToUpperInvariant().Replace("NACA", "", StringComparison.Ordinal).Replace(" ", "", StringComparison.Ordinal);

    /// <summary>Разбор обозначения; ArgumentException с причиной, если оно неверно.</summary>
    public static Spec Parse(string code)
    {
        var c = Normalize(code);
        var m = SixSeries().Match(c);
        if (m.Success)
        {
            int fam = m.Groups[1].Value[0] - '3';
            double cl = (m.Groups[2].Value[0] - '0') / 10.0, t = int.Parse(m.Groups[3].Value, CultureInfo.InvariantCulture) / 100.0;
            double a = m.Groups[4].Success ? double.Parse(m.Groups[4].Value, CultureInfo.InvariantCulture) : 1.0;
            if (a is < 0 or > 1) throw new ArgumentException($"NACA {c}: параметр средней линии a должен быть от 0 до 1");
            return Check(new Spec(fam, cl, t, a, false), c);
        }
        m = SixA().Match(c);
        if (m.Success)
        {
            int fam = 5 + (m.Groups[1].Value[0] - '3');
            double cl = (m.Groups[2].Value[0] - '0') / 10.0, t = int.Parse(m.Groups[3].Value, CultureInfo.InvariantCulture) / 100.0;
            return Check(new Spec(fam, cl, t, 0.8, true), c);
        }
        throw new ArgumentException($"Неизвестное обозначение профиля 6-й серии: «{c}» (примеры: 65-410, 64(2)-415, 64-212 a=0.5, 64A010)");
    }

    private static Spec Check(Spec s, string c)
    {
        if (s.Thickness <= 0) throw new ArgumentException($"NACA {c}: толщина должна быть больше нуля");
        if (s.Thickness > 0.25) throw new ArgumentException($"NACA {c}: толщина больше 25 % вне области данных серии");
        return s;
    }

    /// <summary>
    /// Верхняя половина базового профиля толщины (x от носка 0 до задней кромки 1, y ≥ 0), 201 точка,
    /// сгущённая к кромкам. Наибольшая полутолщина равна t/2.
    /// </summary>
    public static (double[] X, double[] Y) Thickness(int family, double thickness)
    {
        const int np = 201;
        double sf = 0; // масштаб функций ε, ψ: многочлен по t/c (подобран в NACA456 под точную толщину)
        for (int j = 4; j >= 0; j--) sf = sf * thickness + ScaleCoeff[family, j];
        var eps = Naca6Data.Epsilon[family]; var psi = Naca6Data.Psi[family];
        var zeta = new Complex[np];
        for (int i = 0; i < np; i++)
        {
            double phi = Math.PI * i / (np - 1);
            var z = Complex.Exp(new Complex(sf * psi[0], phi));
            var zp = z * Complex.Exp(new Complex(sf * (psi[i] - psi[0]), -sf * eps[i]));
            zeta[i] = zp + 1 / zp;
        }
        double scale = Complex.Abs(zeta[np - 1] - zeta[0]);
        var x = new double[np]; var y = new double[np];
        for (int i = 0; i < np; i++)
        {
            var zf = (zeta[0] - zeta[i]) / scale;
            x[i] = zf.Real; y[i] = -zf.Imaginary;
        }
        // φ = 0 — носок (x = 0), φ = π — задняя кромка
        double len = x[np - 1];
        var xs = new double[np]; var ys = new double[np];
        for (int i = 0; i < np; i++) { xs[i] = x[i] / len; ys[i] = Math.Abs(y[i]) / len; }
        return (xs, ys);
    }

    /// <summary>Полутолщина в точке x по таблице <see cref="Thickness"/> (сплайн по √x — у носка y ~ √x).</summary>
    private static Func<double, double> ThicknessFunction(int family, double thickness)
    {
        var (xs, ys) = Thickness(family, thickness);
        var u = xs.Select(Math.Sqrt).ToArray();
        // монотонная по u таблица: точки с совпадающим u (численный шум у носка) убираются
        var uu = new List<double> { u[0] }; var yy = new List<double> { ys[0] };
        for (int i = 1; i < u.Length; i++) if (u[i] > uu[^1] + 1e-9) { uu.Add(u[i]); yy.Add(ys[i]); }
        var sp = Pchip(uu.ToArray(), yy.ToArray());
        return x => sp(Math.Sqrt(Math.Clamp(x, 0, 1)));
    }

    /// <summary>Средняя линия серии «a»: (y, dy/dx) при расчётном Cl.</summary>
    public static (double Y, double Slope) MeanLine(double a, double cl, double x)
    {
        const double tiny = 1e-9;
        double omx = 1 - x;
        if (cl == 0 || x < tiny || omx < tiny) return (0, 0);
        double oma = 1 - a;
        if (Math.Abs(oma) < tiny)
        {
            double y1 = -(omx * Math.Log(omx) + x * Math.Log(x)) * cl / (4 * Math.PI);
            return (y1, (Math.Log(omx) - Math.Log(x)) * cl / (4 * Math.PI));
        }
        double g = a < tiny ? -0.25 : -(a * a * (0.5 * Math.Log(a) - 0.25) + 0.25) / oma;
        double h = a < tiny ? -0.5 : g + (0.5 * oma * oma * Math.Log(oma) - 0.25 * oma * oma) / oma;
        double amx = a - x, t1 = 0, t1p = 0;
        if (Math.Abs(amx) > tiny) { t1 = amx * amx * (2 * Math.Log(Math.Abs(amx)) - 1); t1p = -amx * Math.Log(Math.Abs(amx)); }
        double t2 = omx * omx * (1 - 2 * Math.Log(omx)), t2p = omx * Math.Log(omx);
        double y = 0.25 * (t1 + t2) / oma - x * Math.Log(x) + g - h * x;
        double yp = (t1p + t2p) / oma - 1 - Math.Log(x) - h;
        double k = cl / (2 * Math.PI * (a + 1));
        return (k * y, k * yp);
    }

    /// <summary>Изменённая средняя линия серии 6A (a = 0.8, прямая за x = 0.86).</summary>
    public static (double Y, double Slope) MeanLine6A(double cl, double x)
    {
        double te = -0.24521 * cl;
        if (x > 0.86) return (te * (x - 1), te);
        var (y, yp) = MeanLine(0.8, cl, x);
        return (y * 0.97948, yp * 0.97948);
    }

    /// <summary>Контур профиля (порядок Selig, хорда 1, носок в начале координат).</summary>
    public static Polyline Build(string code, int pointsPerSide)
    {
        var s = Parse(code);
        var yt = ThicknessFunction(s.Family, s.Thickness);
        var upper = new List<Vec2>(); var lower = new List<Vec2>();
        for (int i = 0; i <= pointsPerSide; i++)
        {
            double x = 0.5 * (1 - Math.Cos(Math.PI * i / pointsPerSide));
            double t = i == pointsPerSide ? 0 : yt(x); // задняя кромка у 6-й серии острая
            var (yc, dyc) = s.ASeries ? MeanLine6A(s.DesignCl, x) : MeanLine(s.A, s.DesignCl, x);
            double th = Math.Atan(dyc);
            upper.Add(new Vec2(x - t * Math.Sin(th), yc + t * Math.Cos(th)));
            lower.Add(new Vec2(x + t * Math.Sin(th), yc - t * Math.Cos(th)));
        }
        var pts = new List<Vec2>();
        for (int i = pointsPerSide; i >= 0; i--) pts.Add(upper[i]);
        for (int i = 1; i < pointsPerSide; i++) pts.Add(lower[i]);
        return new Polyline(pts, true, "NACA " + Normalize(code));
    }

    /// <summary>Монотонный кубический эрмитов сплайн (Фрич–Карлсон): без выбросов у кромок.</summary>
    private static Func<double, double> Pchip(double[] x, double[] y)
    {
        int n = x.Length;
        var d = new double[n]; var h = new double[n - 1]; var del = new double[n - 1];
        for (int i = 0; i < n - 1; i++) { h[i] = x[i + 1] - x[i]; del[i] = (y[i + 1] - y[i]) / h[i]; }
        d[0] = del[0]; d[n - 1] = del[n - 2];
        for (int i = 1; i < n - 1; i++)
        {
            if (del[i - 1] * del[i] <= 0) { d[i] = 0; continue; }
            double w1 = 2 * h[i] + h[i - 1], w2 = h[i] + 2 * h[i - 1];
            d[i] = (w1 + w2) / (w1 / del[i - 1] + w2 / del[i]);
        }
        return t =>
        {
            int i = Array.BinarySearch(x, t);
            if (i >= 0) return y[i];
            i = Math.Clamp(~i - 1, 0, n - 2);
            double s = (t - x[i]) / h[i], s2 = s * s, s3 = s2 * s;
            return (2 * s3 - 3 * s2 + 1) * y[i] + (s3 - 2 * s2 + s) * h[i] * d[i] + (-2 * s3 + 3 * s2) * y[i + 1] + (s3 - s2) * h[i] * d[i + 1];
        };
    }
}
