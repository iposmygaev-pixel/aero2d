namespace Aero2D.Core.Geometry;

/// <summary>Генераторы аэродинамических профилей.</summary>
public static class Airfoils
{
    /// <summary>
    /// Профиль NACA (4 или 5 цифр, 6-я серия и 6A — см. <see cref="Naca6"/>). Точки в порядке Selig: задняя кромка → верх → носок → низ → задняя кромка (обход против ч.с.),
    /// хорда = 1, носок в (0,0). При sharpTrailingEdge замыкающая точка не дублируется.
    /// </summary>
    public static Polyline Naca(string code, int pointsPerSide = 100, bool sharpTrailingEdge = true)
    {
        if (pointsPerSide < 4) throw new ArgumentException($"Точек на сторону профиля — не меньше 4 (задано {pointsPerSide})");
        if (Naca6.IsSixSeries(code)) return Naca6.Build(code, pointsPerSide);
        code = (code ?? "").Trim().ToUpperInvariant().Replace("NACA", "").Trim();
        Func<double, (double yc, double dyc)> camber;
        double t;
        if (code.Length == 4 && code.All(char.IsDigit))
        {
            double m = (code[0] - '0') / 100.0, p = (code[1] - '0') / 10.0;
            t = int.Parse(code[2..], System.Globalization.CultureInfo.InvariantCulture) / 100.0;
            camber = x => Camber4(m, p, x);
        }
        else if (code.Length == 5 && code.All(char.IsDigit))
        {
            int l = code[0] - '0', pp = code[1] - '0', q = code[2] - '0';
            t = int.Parse(code[3..], System.Globalization.CultureInfo.InvariantCulture) / 100.0;
            camber = Camber5(l, pp, q);
        }
        else throw new ArgumentException($"Неизвестный код NACA: «{code}» (4 или 5 цифр, 6-я серия — например 65-410 или 64A010)");
        if (t <= 0) throw new ArgumentException($"Профиль NACA {code}: толщина должна быть больше нуля");

        double a4 = sharpTrailingEdge ? -0.1036 : -0.1015;
        var upper = new List<Vec2>(); var lower = new List<Vec2>();
        for (int i = 0; i <= pointsPerSide; i++)
        {
            double beta = Math.PI * i / pointsPerSide;
            double x = 0.5 * (1 - Math.Cos(beta));
            double yt = 5 * t * (0.2969 * Math.Sqrt(x) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x * x * x + a4 * x * x * x * x);
            var (yc, dyc) = camber(x);
            double th = Math.Atan(dyc);
            upper.Add(new Vec2(x - yt * Math.Sin(th), yc + yt * Math.Cos(th)));
            lower.Add(new Vec2(x + yt * Math.Sin(th), yc - yt * Math.Cos(th)));
        }
        var pts = new List<Vec2>();
        for (int i = pointsPerSide; i >= 0; i--) pts.Add(upper[i]);
        for (int i = 1; i <= pointsPerSide; i++) pts.Add(lower[i]);
        if (Vec2.Dist(pts[0], pts[^1]) < 1e-9) { var te = (pts[0] + pts[^1]) * 0.5; pts[0] = te; pts.RemoveAt(pts.Count - 1); }
        return new Polyline(pts, true, "NACA " + code);
    }

    private static (double, double) Camber4(double m, double p, double x)
    {
        if (m == 0 || p == 0) return (0, 0);
        if (x < p) return (m / (p * p) * (2 * p * x - x * x), 2 * m / (p * p) * (p - x));
        return (m / ((1 - p) * (1 - p)) * (1 - 2 * p + 2 * p * x - x * x), 2 * m / ((1 - p) * (1 - p)) * (p - x));
    }

    private static Func<double, (double, double)> Camber5(int l, int p, int q)
    {
        // Стандартные коэффициенты для серии 230xx и др. (без отражённой кривизны и с ней)
        double cl = 0.15 * l;
        int key = p;
        double[] rArr = { 0.0580, 0.1260, 0.2025, 0.2900, 0.3910 };
        double[] kArr = { 361.400, 51.640, 15.957, 6.643, 3.230 };
        double[] rRef = { 0, 0.1300, 0.2170, 0.3180, 0.4410 };
        double[] kRef = { 0, 51.990, 15.793, 6.520, 3.191 };
        double[] k21Ref = { 0, 0.000764, 0.00677, 0.0303, 0.1355 };
        if (key < 1 || key > 5) throw new ArgumentException("Вторая цифра 5-значного NACA должна быть 1..5");
        double scale = cl / 0.3;
        if (q == 0)
        {
            double r = rArr[key - 1], k1 = kArr[key - 1];
            return x => x < r
                ? (scale * k1 / 6 * (x * x * x - 3 * r * x * x + r * r * (3 - r) * x), scale * k1 / 6 * (3 * x * x - 6 * r * x + r * r * (3 - r)))
                : (scale * k1 * r * r * r / 6 * (1 - x), -scale * k1 * r * r * r / 6);
        }
        else
        {
            if (key == 1) throw new ArgumentException("Профиль NACA x11xx не определён");
            double r = rRef[key - 1], k1 = kRef[key - 1];
            double k2k1 = k21Ref[key - 1]; // табличное отношение k2/k1
            return x => x < r
                ? (scale * k1 / 6 * (Math.Pow(x - r, 3) - k2k1 * Math.Pow(1 - r, 3) * x - r * r * r * x + r * r * r),
                   scale * k1 / 6 * (3 * Math.Pow(x - r, 2) - k2k1 * Math.Pow(1 - r, 3) - r * r * r))
                : (scale * k1 / 6 * (k2k1 * Math.Pow(x - r, 3) - k2k1 * Math.Pow(1 - r, 3) * x - r * r * r * x + r * r * r),
                   scale * k1 / 6 * (3 * k2k1 * Math.Pow(x - r, 2) - k2k1 * Math.Pow(1 - r, 3) - r * r * r));
        }
    }

    /// <summary>Сообщение об ошибке кода NACA или null, если код допустим.</summary>
    public static string? CheckNaca(string code)
    {
        try { Naca(code, 4); return null; }
        catch (ArgumentException e) { return e.Message; }
    }

    /// <summary>Распределение «косинус» для плотного шага у концов отрезка.</summary>
    public static double CosineSpacing(double t) => 0.5 * (1 - Math.Cos(Math.PI * t));
}
