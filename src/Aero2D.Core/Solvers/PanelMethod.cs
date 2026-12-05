using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

public sealed class PanelSettings
{
    public double AlphaDeg { get; set; } = 4;
    /// <summary>Число Рейнольдса по хорде (0 — без пограничного слоя).</summary>
    public double Reynolds { get; set; } = 3e6;
    /// <summary>Число Маха набегающего потока (поправка Кармана–Цяня для Cp).</summary>
    public double Mach { get; set; } = 0;
    public int Panels { get; set; } = 160;
    /// <summary>Принудительный переход (доля хорды) на верхней/нижней стороне; NaN — свободный (Мишель).</summary>
    public double ForcedTransitionUpper { get; set; } = double.NaN;
    public double ForcedTransitionLower { get; set; } = double.NaN;
}

public sealed class SurfacePoint
{
    public double X, Y, S, Cp, Ue, Theta, DeltaStar, H, Cf;
    public bool Upper, Turbulent, Separated;
}

public sealed class PanelResult
{
    public double Cl, Cm, Cd, CdFriction, CdPressure;
    public double XTransitionUpper = double.NaN, XTransitionLower = double.NaN;
    public double XSeparationUpper = double.NaN, XSeparationLower = double.NaN;
    public List<SurfacePoint> Surface { get; } = new();
    public string Notes = "";
}

/// <summary>
/// Панельный метод Хесса–Смита (источники постоянной интенсивности + общий вихрь, условие Кутты)
/// и интегральный пограничный слой: Твейтс → переход по Мишелю → Хед, сопротивление по Сквайру–Янгу.
/// Хорда нормируется к 1, V∞ = 1.
/// </summary>
public sealed class PanelMethod
{
    private readonly Vec2[] _n; // узлы панелей (по ч.с.: TE → низ → LE → верх → TE)
    private readonly int _N;
    private readonly double[] _theta, _len;
    private readonly Vec2[] _cp;
    private double[] _q = Array.Empty<double>();
    private double _gamma;
    private double _alpha;
    private readonly double _chord;
    private readonly Vec2 _le;

    public PanelMethod(Polyline airfoil, int panels)
    {
        var res = Mesh.StructuredGenerator.ResampleAirfoil(airfoil, panels, 1.0).Points; // против ч.с. от TE по верху
        // нормировка на хорду
        int le = 0; for (int i = 1; i < res.Count; i++) if (res[i].X < res[le].X) le = i;
        _le = res[le];
        var te = res[0];
        _chord = Vec2.Dist(te, _le);
        // по ч.с.: TE, низ, LE, верх, TE
        var cw = new List<Vec2> { te };
        for (int i = res.Count - 1; i >= 1; i--) cw.Add(res[i]);
        cw.Add(te);
        _n = cw.Select(p => (p - _le) / _chord).ToArray();
        _N = _n.Length - 1;
        _theta = new double[_N]; _len = new double[_N]; _cp = new Vec2[_N];
        for (int j = 0; j < _N; j++)
        {
            var d = _n[j + 1] - _n[j];
            _theta[j] = Math.Atan2(d.Y, d.X); _len[j] = d.Length; _cp[j] = (_n[j] + _n[j + 1]) * 0.5;
        }
    }

    private void Influence(Vec2 p, int j, bool self, out double lnr, out double beta)
    {
        var r1 = _n[j] - p; var r2 = _n[j + 1] - p;
        lnr = Math.Log(Math.Max(r2.Length, 1e-300) / Math.Max(r1.Length, 1e-300)); // ln(r_{j+1}/r_j)
        beta = self ? Math.PI : Math.Atan2(Vec2.Cross(r1, r2), Vec2.Dot(r1, r2));
    }

    public PanelResult Solve(PanelSettings s)
    {
        _alpha = s.AlphaDeg * Math.PI / 180;
        int N = _N, M = N + 1;
        var A = new double[M, M]; var b = new double[M];
        var At = new double[N, N]; var An = new double[N, N];
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++)
            {
                Influence(_cp[i], j, i == j, out var lnr, out var beta);
                double sd = Math.Sin(_theta[i] - _theta[j]), cd = Math.Cos(_theta[i] - _theta[j]);
                An[i, j] = (sd * lnr + cd * beta) / (2 * Math.PI);
                At[i, j] = (sd * beta - cd * lnr) / (2 * Math.PI);
            }
        for (int i = 0; i < N; i++)
        {
            double bn = 0;
            for (int j = 0; j < N; j++) { A[i, j] = An[i, j]; bn += -At[i, j]; }
            A[i, N] = bn;
            b[i] = -Math.Sin(_alpha - _theta[i]);
        }
        // Кутта: Vt_1 + Vt_N = 0
        double bt = 0;
        for (int j = 0; j < N; j++)
        {
            A[N, j] = At[0, j] + At[N - 1, j];
            bt += An[0, j] + An[N - 1, j];
        }
        A[N, N] = bt;
        b[N] = -(Math.Cos(_alpha - _theta[0]) + Math.Cos(_alpha - _theta[N - 1]));
        var x = Gauss(A, b);
        _q = x[..N]; _gamma = x[N];

        var res = new PanelResult();
        var vt = new double[N];
        for (int i = 0; i < N; i++)
        {
            double v = Math.Cos(_alpha - _theta[i]);
            for (int j = 0; j < N; j++) v += _q[j] * At[i, j] + _gamma * An[i, j];
            vt[i] = v;
        }
        // Коэффициенты давления (поправка Кармана–Цяня) и силы
        double beta2 = Math.Sqrt(Math.Max(1 - s.Mach * s.Mach, 0.05));
        double cx = 0, cy = 0, cm = 0;
        var cpArr = new double[N];
        for (int i = 0; i < N; i++)
        {
            double cp0 = 1 - vt[i] * vt[i];
            double cp = s.Mach > 0 ? cp0 / (beta2 + s.Mach * s.Mach / (1 + beta2) * cp0 / 2) : cp0;
            cpArr[i] = cp;
            var nrm = new Vec2(-Math.Sin(_theta[i]), Math.Cos(_theta[i])); // наружу
            double fx = -cp * nrm.X * _len[i], fy = -cp * nrm.Y * _len[i];
            cx += fx; cy += fy;
            var r = _cp[i] - new Vec2(0.25, 0);
            cm += r.X * fy - r.Y * fx;
        }
        double ca = Math.Cos(_alpha), sa = Math.Sin(_alpha);
        res.Cl = cy * ca - cx * sa;
        res.CdPressure = cx * ca + cy * sa; // для невязкого течения ≈ 0 (ошибка дискретизации)
        res.Cm = -cm; // положительный — на кабрирование

        // Точка торможения: смена знака Vt
        int st = 0;
        for (int i = 0; i < N - 1; i++) if (vt[i] < 0 && vt[i + 1] >= 0) { st = i; break; }
        var pts = new SurfacePoint[N];
        for (int i = 0; i < N; i++)
            pts[i] = new SurfacePoint { X = _cp[i].X, Y = _cp[i].Y, Cp = cpArr[i], Ue = Math.Abs(vt[i]), Upper = i > st };
        if (s.Reynolds > 0)
        {
            var upper = Enumerable.Range(st + 1, N - st - 1).Select(i => pts[i]).ToList();
            var lower = Enumerable.Range(0, st + 1).Reverse().Select(i => pts[i]).ToList();
            var ru = BoundaryLayer(upper, s.Reynolds, s.ForcedTransitionUpper);
            var rl = BoundaryLayer(lower, s.Reynolds, s.ForcedTransitionLower);
            res.XTransitionUpper = ru.xtr; res.XTransitionLower = rl.xtr;
            res.XSeparationUpper = ru.xsep; res.XSeparationLower = rl.xsep;
            res.Cd = ru.cd + rl.cd;
            res.CdFriction = ru.cf + rl.cf;
            if (ru.xsep < 0.95 || rl.xsep < 0.95)
                res.Notes = "Обнаружен отрыв пограничного слоя — оценка сопротивления неточна, используйте решатель НС/RANS.";
        }
        res.Surface.AddRange(pts);
        return res;
    }

    private static (double cd, double cf, double xtr, double xsep) BoundaryLayer(List<SurfacePoint> pts, double Re, double forcedTr)
    {
        if (pts.Count < 3) return (0, 0, double.NaN, double.NaN);
        double nu = 1 / Re;
        // длина дуги от точки торможения
        double s = 0; var prev = pts[0];
        pts[0].S = 0.5 * Vec2.Dist(new Vec2(pts[0].X, pts[0].Y), new Vec2(pts[0].X, pts[0].Y)) + 1e-6;
        for (int i = 1; i < pts.Count; i++) { s += Vec2.Dist(new Vec2(prev.X, prev.Y), new Vec2(pts[i].X, pts[i].Y)); pts[i].S = s + pts[0].S; prev = pts[i]; }
        double integ = 0; double theta = 0, H = 2.6;
        bool turb = false; double xtr = double.NaN, xsep = double.NaN;
        double cfInt = 0;
        double H1 = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            var p = pts[i];
            double ue = Math.Max(p.Ue, 1e-6);
            double ds = i == 0 ? p.S : p.S - pts[i - 1].S;
            double dueds = i == 0 ? ue / p.S : (ue - pts[i - 1].Ue) / Math.Max(ds, 1e-12);
            double cf;
            if (!turb)
            {
                // Твейтс
                double ueAvg5 = i == 0 ? Math.Pow(ue, 5) : 0.5 * (Math.Pow(ue, 5) + Math.Pow(Math.Max(pts[i - 1].Ue, 1e-6), 5));
                integ += ueAvg5 * ds;
                theta = Math.Sqrt(0.45 * nu * integ / Math.Pow(ue, 6));
                double lam = Math.Clamp(theta * theta / nu * dueds, -0.09, 0.1);
                double l;
                if (lam >= 0) { l = 0.22 + 1.57 * lam - 1.8 * lam * lam; H = 2.61 - 3.75 * lam + 5.24 * lam * lam; }
                else { l = 0.22 + 1.402 * lam + 0.018 * lam / (lam + 0.107); H = 2.088 + 0.0731 / (lam + 0.14); }
                double reth = ue * theta / nu;
                cf = 2 * l / Math.Max(reth, 1e-6);
                double rex = ue * p.S / nu;
                bool michel = reth > 1.174 * (1 + 22400 / rex) * Math.Pow(rex, 0.46);
                bool forced = !double.IsNaN(forcedTr) && p.X >= forcedTr;
                bool lamSep = theta * theta / nu * dueds <= -0.09;
                if ((michel || forced || lamSep) && i > 2)
                {
                    turb = true; xtr = p.X; H = 1.4;
                    H1 = HeadH1(H);
                }
            }
            else
            {
                // Хед
                double reth = Math.Max(ue * theta / nu, 10);
                double cfT = 0.246 * Math.Pow(10, -0.678 * H) * Math.Pow(reth, -0.268);
                double pu = pts[i - 1].Ue;
                double dth = cfT / 2 - (H + 2) * theta / Math.Max(pu, 1e-6) * dueds;
                double newTheta = Math.Max(theta + dth * ds, 1e-12);
                double flux = pu * theta * H1 + ds * pu * 0.0306 * Math.Pow(Math.Max(H1 - 3, 1e-3), -0.6169);
                theta = newTheta;
                H1 = flux / (ue * theta);
                H = HeadH(H1);
                cf = 0.246 * Math.Pow(10, -0.678 * H) * Math.Pow(Math.Max(ue * theta / nu, 10), -0.268);
                if (H > 2.4 && double.IsNaN(xsep)) xsep = p.X;
                H = Math.Min(H, 3.0);
            }
            p.Theta = theta; p.H = H; p.DeltaStar = H * theta; p.Cf = cf; p.Turbulent = turb; p.Separated = !double.IsNaN(xsep);
            cfInt += cf * ue * ue * ds;
        }
        var last = pts[^1];
        double cd = 2 * last.Theta * Math.Pow(Math.Max(last.Ue, 1e-6), (Math.Min(last.H, 2.5) + 5) / 2);
        return (cd, cfInt, xtr, xsep);
    }

    private static double HeadH1(double H) => H <= 1.6 ? 3.3 + 0.8234 * Math.Pow(H - 1.1, -1.287) : 3.3 + 1.5501 * Math.Pow(H - 0.6778, -3.064);
    private static double HeadH(double H1) => H1 >= 5.3 ? 0.6778 + 1.1538 * Math.Pow(Math.Max(H1 - 3.3, 1e-6), -0.326) : 1.1 + 0.86 * Math.Pow(Math.Max(H1 - 3.3, 1e-6), -0.777);

    /// <summary>Скорость потенциального течения в точке (в координатах исходного профиля, V∞ = 1).</summary>
    public Vec2 Velocity(Vec2 pGlobal)
    {
        var p = (pGlobal - _le) / _chord;
        double u = Math.Cos(_alpha), v = Math.Sin(_alpha);
        for (int j = 0; j < _N; j++)
        {
            Influence(p, j, false, out var lnr, out var beta);
            double c = Math.Cos(_theta[j]), sn = Math.Sin(_theta[j]);
            // источник: u' = -ln(r2/r1)/2π, v' = β/2π; вихрь: u' = β/2π, v' = ln(r2/r1)/2π
            double us = -lnr / (2 * Math.PI) * _q[j] + beta / (2 * Math.PI) * _gamma;
            double vs = beta / (2 * Math.PI) * _q[j] + lnr / (2 * Math.PI) * _gamma;
            u += us * c - vs * sn; v += us * sn + vs * c;
        }
        return new Vec2(u, v);
    }

    private static double[] Gauss(double[,] A, double[] b)
    {
        int n = b.Length;
        var a = (double[,])A.Clone(); var x = (double[])b.Clone();
        for (int k = 0; k < n; k++)
        {
            int p = k; for (int i = k + 1; i < n; i++) if (Math.Abs(a[i, k]) > Math.Abs(a[p, k])) p = i;
            if (p != k) { for (int j = 0; j < n; j++) (a[k, j], a[p, j]) = (a[p, j], a[k, j]); (x[k], x[p]) = (x[p], x[k]); }
            for (int i = k + 1; i < n; i++)
            {
                double f = a[i, k] / a[k, k];
                if (f == 0) continue;
                for (int j = k; j < n; j++) a[i, j] -= f * a[k, j];
                x[i] -= f * x[k];
            }
        }
        for (int i = n - 1; i >= 0; i--)
        {
            double s = x[i];
            for (int j = i + 1; j < n; j++) s -= a[i, j] * x[j];
            x[i] = s / a[i, i];
        }
        return x;
    }
}
