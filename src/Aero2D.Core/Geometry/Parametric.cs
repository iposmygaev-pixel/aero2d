namespace Aero2D.Core.Geometry;

/// <summary>
/// Профиль CST (Кульфан): y(x) = C(x)·S(x) + x·Δy_TE/2, C = √x·(1 − x), S — многочлен Бернштейна с весами стороны.
/// Хорда 1, передняя кромка в (0, 0). Веса нижней стороны для обычного профиля отрицательны.
/// </summary>
public sealed class CstParams
{
    /// <summary>Веса верхней стороны (степень многочлена — число весов минус 1). По умолчанию — подгонка NACA 0012.</summary>
    public List<double> Upper { get; set; } = new() { 0.1717, 0.1536, 0.1617, 0.1354, 0.1461, 0.1435 };
    /// <summary>Веса нижней стороны.</summary>
    public List<double> Lower { get; set; } = new() { -0.1717, -0.1536, -0.1617, -0.1354, -0.1461, -0.1435 };
    /// <summary>Толщина задней кромки, доля хорды (0 — острая).</summary>
    public double TrailingEdgeThickness { get; set; }

    public CstParams Clone() => new() { Upper = new(Upper), Lower = new(Lower), TrailingEdgeThickness = TrailingEdgeThickness };

    /// <summary>Веса верхней стороны строкой чисел через пробел (для редактирования).</summary>
    [System.Text.Json.Serialization.JsonIgnore]
    public string UpperText { get => Format(Upper); set => Upper = Parse(value); }
    /// <summary>Веса нижней стороны строкой чисел через пробел.</summary>
    [System.Text.Json.Serialization.JsonIgnore]
    public string LowerText { get => Format(Lower); set => Lower = Parse(value); }

    private static string Format(List<double> w) => string.Join(" ", w.Select(v => v.ToString("G6", System.Globalization.CultureInfo.InvariantCulture)));

    /// <summary>Числа через пробел, точку с запятой или запятую с пробелом; ошибка — <see cref="FormatException"/>.</summary>
    public static List<double> Parse(string? text)
    {
        var parts = (text ?? "").Replace(';', ' ').Replace(", ", " ").Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
        var list = new List<double>();
        foreach (var t in parts)
        {
            if (!double.TryParse(t.Replace(',', '.'), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double v) || !double.IsFinite(v))
                throw new FormatException($"Не число: «{t}»");
            list.Add(v);
        }
        if (list.Count is < 1 or > 16) throw new FormatException("Весов на сторону — от 1 до 16");
        return list;
    }
}

/// <summary>
/// Профиль PARSEC (Собечки): каждая сторона — Σ aₙ·x^(n−½), n = 1…6; коэффициенты из радиуса носка, положения
/// и кривизны точек наибольшей толщины сторон, положения и толщины задней кромки, её направления и угла клина.
/// </summary>
public sealed class ParsecParams
{
    /// <summary>Радиус носка, доля хорды.</summary>
    public double LeadingEdgeRadius { get; set; } = 0.0155;
    /// <summary>Абсцисса и ордината верхней точки, кривизна y'' в ней.</summary>
    public double XUpper { get; set; } = 0.3;
    public double YUpper { get; set; } = 0.06;
    public double YxxUpper { get; set; } = -0.45;
    /// <summary>Абсцисса и ордината нижней точки, кривизна y'' в ней.</summary>
    public double XLower { get; set; } = 0.3;
    public double YLower { get; set; } = -0.06;
    public double YxxLower { get; set; } = 0.45;
    /// <summary>Ордината и толщина задней кромки.</summary>
    public double YTrailingEdge { get; set; }
    public double TrailingEdgeThickness { get; set; }
    /// <summary>Направление задней кромки (+ вверх), °.</summary>
    public double TrailingEdgeDirectionDeg { get; set; }
    /// <summary>Угол клина задней кромки, °.</summary>
    public double TrailingEdgeWedgeDeg { get; set; } = 15;

    public ParsecParams Clone() => (ParsecParams)MemberwiseClone();
}

/// <summary>Построение профилей CST и PARSEC, подгонка CST по контуру.</summary>
public static class Parametric
{
    public const double N1 = 0.5, N2 = 1.0;

    /// <summary>Абсциссы со сгущением к кромкам (косинусное распределение), 0…1, n + 1 точек.</summary>
    private static double X(int i, int n) => 0.5 * (1 - Math.Cos(Math.PI * i / n));

    private static double Binom(int n, int k)
    {
        double r = 1;
        for (int i = 1; i <= k; i++) r = r * (n - k + i) / i;
        return r;
    }

    /// <summary>Базисная функция CST: C(x)·Kᵢ·xⁱ·(1 − x)^(n−i).</summary>
    public static double CstBasis(int i, int n, double x) =>
        Math.Pow(x, N1) * Math.Pow(1 - x, N2) * Binom(n, i) * Math.Pow(x, i) * Math.Pow(1 - x, n - i);

    /// <summary>Ордината стороны CST в точке x.</summary>
    public static double CstY(IReadOnlyList<double> w, double x, double teHalf)
    {
        int n = w.Count - 1;
        double y = x * teHalf;
        for (int i = 0; i <= n; i++) y += w[i] * CstBasis(i, n, x);
        return y;
    }

    public static string? CheckCst(CstParams p)
    {
        if (p.Upper.Count < 1 || p.Lower.Count < 1) return "Нужен хотя бы один вес на каждую сторону";
        if (p.Upper.Count > 16 || p.Lower.Count > 16) return "Весов на сторону — не больше 16";
        if (p.Upper.Concat(p.Lower).Any(v => !double.IsFinite(v))) return "Веса должны быть числами";
        if (!(p.TrailingEdgeThickness >= 0 && p.TrailingEdgeThickness < 0.1)) return "Толщина задней кромки — от 0 до 0.1 хорды";
        return null;
    }

    /// <summary>Профиль CST в порядке Selig: задняя кромка → верх → носок → низ → задняя кромка.</summary>
    public static Polyline Cst(CstParams p, int pointsPerSide = 100)
    {
        if (CheckCst(p) is { } e) throw new ArgumentException("Профиль CST: " + e);
        double h = 0.5 * p.TrailingEdgeThickness;
        return Assemble(pointsPerSide, x => CstY(p.Upper, x, h), x => CstY(p.Lower, x, -h), "CST");
    }

    /// <summary>
    /// Подгонка весов CST методом наименьших квадратов по замкнутому контуру (любой хорды и угла: контур
    /// приводится к хорде 1 с передней кромкой в начале координат).
    /// </summary>
    public static CstParams FitCst(Polyline shape, int order = 8)
    {
        if (order is < 1 or > 15) throw new ArgumentException("Степень CST — от 1 до 15");
        var (upper, lower, te) = SplitNormalized(shape);
        double h = 0.5 * te;
        return new CstParams
        {
            Upper = FitSide(upper, order, h).ToList(),
            Lower = FitSide(lower, order, -h).ToList(),
            TrailingEdgeThickness = te,
        };
    }

    private static double[] FitSide(List<Vec2> pts, int n, double teHalf)
    {
        int m = n + 1;
        var a = new double[m, m]; var b = new double[m];
        var row = new double[m];
        foreach (var q in pts)
        {
            if (q.X <= 1e-9 || q.X >= 1 - 1e-9) continue;
            for (int i = 0; i < m; i++) row[i] = CstBasis(i, n, q.X);
            double r = q.Y - q.X * teHalf;
            for (int i = 0; i < m; i++)
            {
                b[i] += row[i] * r;
                for (int j = 0; j < m; j++) a[i, j] += row[i] * row[j];
            }
        }
        // слабая регуляризация: при малом числе точек система остаётся разрешимой
        double tr = 0; for (int i = 0; i < m; i++) tr += a[i, i];
        for (int i = 0; i < m; i++) a[i, i] += 1e-12 * Math.Max(tr, 1e-30);
        return Solve(a, b);
    }

    /// <summary>
    /// Контур → верхняя и нижняя стороны (по возрастанию x) в системе «хорда 1, носок в 0, хорда по оси x»,
    /// и толщина задней кромки.
    /// </summary>
    public static (List<Vec2> Upper, List<Vec2> Lower, double TeThickness) SplitNormalized(Polyline shape)
    {
        var (pts, iLe, teUp, teLo) = Analyze(shape);
        var teMid = (teUp + teLo) * 0.5;
        var le = pts[iLe];
        double c = Vec2.Dist(le, teMid);
        double ang = Math.Atan2(teMid.Y - le.Y, teMid.X - le.X);
        Vec2 N(Vec2 p) => (p - le).Rotate(-ang) * (1 / c);
        double teThick = Vec2.Dist(teUp, teLo) / c;
        // обход против часовой стрелки от задней кромки: сначала верхняя сторона до носка, затем нижняя
        var upper = pts.Take(iLe + 1).Select(N).Reverse().ToList();
        var lower = pts.Skip(iLe).Select(N).ToList();
        if (upper.Average(p => p.Y) < lower.Average(p => p.Y)) (upper, lower) = (lower, upper);
        return (upper, lower, teThick);
    }

    /// <summary>Хорда профиля: носок и середина задней кромки (как при подгонке CST).</summary>
    public static (Vec2 LeadingEdge, Vec2 TrailingEdge) ChordLine(Polyline shape)
    {
        var (pts, iLe, teUp, teLo) = Analyze(shape);
        return (pts[iLe], (teUp + teLo) * 0.5);
    }

    /// <summary>Точки обхода от задней кромки (против часовой стрелки), номер носка, углы задней кромки.</summary>
    private static (List<Vec2> Pts, int Le, Vec2 TeUp, Vec2 TeLo) Analyze(Polyline shape)
    {
        var pts = shape.Points.ToList();
        if (pts.Count < 5) throw new ArgumentException("Для подгонки нужен контур профиля (не меньше 5 точек)");
        if (shape.SignedArea < 0) pts.Reverse();
        // задняя кромка — самая правая точка (у тупой кромки — середина двух крайних), носок — самая далёкая от неё
        int iTe = 0;
        for (int i = 1; i < pts.Count; i++) if (pts[i].X > pts[iTe].X) iTe = i;
        pts = pts.Skip(iTe).Concat(pts.Take(iTe)).ToList();
        double span = Math.Max(1e-12, pts.Max(p => p.X) - pts.Min(p => p.X));
        // тупая кромка, самая правая точка — нижний угол: начать обход с верхнего угла
        if (Math.Abs(pts[1].X - pts[0].X) < 1e-6 * span && pts[1].Y > pts[0].Y) pts = pts.Skip(1).Append(pts[0]).ToList();
        var teUp = pts[0]; var teLo = pts[0];
        // тупая кромка: последняя точка обхода близка к первой по x — это нижний угол кромки
        if (Math.Abs(pts[^1].X - pts[0].X) < 1e-6 * span && Vec2.Dist(pts[^1], pts[0]) > 0)
        {
            teLo = pts[^1];
            if (teLo.Y > teUp.Y) (teUp, teLo) = (teLo, teUp);
        }
        var teMid = (teUp + teLo) * 0.5;
        int iLe = 0;
        for (int i = 1; i < pts.Count; i++) if (Vec2.Dist(pts[i], teMid) > Vec2.Dist(pts[iLe], teMid)) iLe = i;
        // носок уточняется: самая передняя точка вдоль хорды «кромка — носок» (касательная там перпендикулярна хорде,
        // обе стороны однозначны по x — как требует CST)
        for (int pass = 0; pass < 3; pass++)
        {
            var dir = (teMid - pts[iLe]) * (1 / Vec2.Dist(teMid, pts[iLe]));
            int best = iLe;
            for (int i = 0; i < pts.Count; i++) if (Vec2.Dot(pts[i] - teMid, dir) < Vec2.Dot(pts[best] - teMid, dir)) best = i;
            if (best == iLe) break;
            iLe = best;
        }
        return (pts, iLe, teUp, teLo);
    }

    // ---------- PARSEC ----------

    public static string? CheckParsec(ParsecParams p)
    {
        if (!(p.LeadingEdgeRadius > 0 && p.LeadingEdgeRadius < 0.2)) return "Радиус носка — от 0 до 0.2 хорды";
        if (!(p.XUpper > 0.01 && p.XUpper < 0.99) || !(p.XLower > 0.01 && p.XLower < 0.99)) return "Абсциссы верхней и нижней точек — от 0.01 до 0.99";
        if (!(p.YUpper > p.YLower)) return "Ордината верхней точки должна быть больше нижней";
        if (!(p.TrailingEdgeThickness >= 0 && p.TrailingEdgeThickness < 0.1)) return "Толщина задней кромки — от 0 до 0.1 хорды";
        if (!(Math.Abs(p.TrailingEdgeDirectionDeg) < 45) || !(p.TrailingEdgeWedgeDeg >= 0 && p.TrailingEdgeWedgeDeg < 60)) return "Направление кромки — меньше 45° по модулю, угол клина — от 0 до 60°";
        var t = new[] { p.LeadingEdgeRadius, p.XUpper, p.YUpper, p.YxxUpper, p.XLower, p.YLower, p.YxxLower, p.YTrailingEdge, p.TrailingEdgeThickness, p.TrailingEdgeDirectionDeg, p.TrailingEdgeWedgeDeg };
        if (t.Any(v => !double.IsFinite(v))) return "Параметры должны быть числами";
        return null;
    }

    /// <summary>Коэффициенты стороны PARSEC: y = Σ aₙ·x^(n−½).</summary>
    public static double[] ParsecCoefficients(ParsecParams p, bool upper)
    {
        double s = upper ? 1 : -1;
        double xm = upper ? p.XUpper : p.XLower, ym = upper ? p.YUpper : p.YLower, yxx = upper ? p.YxxUpper : p.YxxLower;
        double te = p.YTrailingEdge + s * 0.5 * p.TrailingEdgeThickness;
        double slope = Math.Tan((p.TrailingEdgeDirectionDeg - s * 0.5 * p.TrailingEdgeWedgeDeg) * Math.PI / 180);
        double a1 = s * Math.Sqrt(2 * p.LeadingEdgeRadius);
        // неизвестные a2…a6; уравнения: y(1), y'(1), y(xm), y'(xm) = 0, y''(xm)
        var a = new double[5, 5]; var b = new double[5];
        for (int k = 0; k < 5; k++)
        {
            double e = k + 1.5; // показатель степени для a_{k+2}
            a[0, k] = 1;
            a[1, k] = e;
            a[2, k] = Math.Pow(xm, e);
            a[3, k] = e * Math.Pow(xm, e - 1);
            a[4, k] = e * (e - 1) * Math.Pow(xm, e - 2);
        }
        b[0] = te - a1;
        b[1] = slope - 0.5 * a1;
        b[2] = ym - a1 * Math.Sqrt(xm);
        b[3] = -0.5 * a1 / Math.Sqrt(xm);
        b[4] = yxx + 0.25 * a1 * Math.Pow(xm, -1.5);
        var c = Solve(a, b);
        return new[] { a1, c[0], c[1], c[2], c[3], c[4] };
    }

    public static double ParsecY(double[] a, double x)
    {
        double y = 0;
        for (int n = 0; n < a.Length; n++) y += a[n] * Math.Pow(x, n + 0.5);
        return y;
    }

    public static Polyline Parsec(ParsecParams p, int pointsPerSide = 100)
    {
        if (CheckParsec(p) is { } e) throw new ArgumentException("Профиль PARSEC: " + e);
        var au = ParsecCoefficients(p, true); var al = ParsecCoefficients(p, false);
        var shape = Assemble(pointsPerSide, x => ParsecY(au, x), x => ParsecY(al, x), "PARSEC");
        // стороны не должны пересекаться (иначе — «перекрученный» профиль)
        for (int i = 1; i < pointsPerSide; i++)
        {
            double x = X(i, pointsPerSide);
            if (ParsecY(au, x) <= ParsecY(al, x))
                throw new ArgumentException($"Профиль PARSEC: верхняя и нижняя стороны пересекаются у x = {x:F3} — проверьте ординаты и кривизну");
        }
        return shape;
    }

    // ---------- общее ----------

    /// <summary>Контур Selig из функций сторон; острая кромка не дублируется.</summary>
    private static Polyline Assemble(int n, Func<double, double> yu, Func<double, double> yl, string name)
    {
        if (n < 4) throw new ArgumentException($"Точек на сторону профиля — не меньше 4 (задано {n})");
        var pts = new List<Vec2>(2 * n + 1);
        for (int i = n; i >= 0; i--) { double x = X(i, n); pts.Add(new Vec2(x, yu(x))); }
        for (int i = 1; i <= n; i++) { double x = X(i, n); pts.Add(new Vec2(x, yl(x))); }
        if (Vec2.Dist(pts[0], pts[^1]) < 1e-9) pts.RemoveAt(pts.Count - 1);
        return new Polyline(pts, true, name);
    }

    /// <summary>Решение плотной системы (Гаусс с выбором ведущего элемента).</summary>
    private static double[] Solve(double[,] a, double[] b)
    {
        int n = b.Length;
        a = (double[,])a.Clone(); b = (double[])b.Clone();
        for (int k = 0; k < n; k++)
        {
            int p = k;
            for (int i = k + 1; i < n; i++) if (Math.Abs(a[i, k]) > Math.Abs(a[p, k])) p = i;
            if (Math.Abs(a[p, k]) < 1e-300) throw new ArgumentException("Вырожденная система: параметры профиля несовместны");
            if (p != k) { for (int j = 0; j < n; j++) (a[k, j], a[p, j]) = (a[p, j], a[k, j]); (b[k], b[p]) = (b[p], b[k]); }
            for (int i = k + 1; i < n; i++)
            {
                double f = a[i, k] / a[k, k];
                for (int j = k; j < n; j++) a[i, j] -= f * a[k, j];
                b[i] -= f * b[k];
            }
        }
        var x = new double[n];
        for (int i = n - 1; i >= 0; i--)
        {
            double s = b[i];
            for (int j = i + 1; j < n; j++) s -= a[i, j] * x[j];
            x[i] = s / a[i, i];
        }
        return x;
    }
}
