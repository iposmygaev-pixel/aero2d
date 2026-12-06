using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

// Конечно-объёмный решатель: градиенты, ограничитель, реконструкция.
public sealed partial class FvSolver
{
    // ================= градиенты, ограничитель, реконструкция =================

    private void ComputeGradients(bool limit, bool freezeLimiter = false)
    {
        int nv = NVar;
        var limiter = Setup.Methods.Limiter;
        double venK = Setup.Methods.VenkatK;
        freezeLimiter |= _limiterFrozen;
        bool needMinMax = !freezeLimiter && limit && limiter != LimiterKind.None;
        Par.For(_nc, Threads, (c0, c1) =>
        {
            Span<double> bx = stackalloc double[nv]; Span<double> by = stackalloc double[nv];
            Span<double> qmin = stackalloc double[nv]; Span<double> qmax = stackalloc double[nv];
            for (int c = c0; c < c1; c++)
            {
            bx.Clear(); by.Clear();
            int o = c * nv;
            for (int k = 0; k < nv; k++) { qmin[k] = qmax[k] = Q[o + k]; }
            var xc = Mesh.CellCenter[c];
            for (int i = _lsStart[c], ie = _lsStart[c + 1]; i < ie; i++)
            {
                int nb = _lsNb[i];
                int src = nb >= 0 ? nb * nv : (-1 - nb) * nv;
                var arr = nb >= 0 ? Q : _qb;
                double wx = _lsWx[i], wy = _lsWy[i];
                for (int k = 0; k < nv; k++)
                {
                    double qn = arr[src + k];
                    double dq = qn - Q[o + k];
                    bx[k] += wx * dq; by[k] += wy * dq;
                    if (needMinMax) { if (qn < qmin[k]) qmin[k] = qn; if (qn > qmax[k]) qmax[k] = qn; }
                }
            }
            for (int k = 0; k < nv; k++)
            {
                double gx = bx[k];
                double gy = by[k];
                Gradients[(c * nv + k) * 2] = gx; Gradients[(c * nv + k) * 2 + 1] = gy;
                if (freezeLimiter) continue;
                if (!limit || limiter == LimiterKind.None) { _lim[c * nv + k] = 1; continue; }
                double phi = 1;
                double q0 = Q[c * nv + k];
                double h = Math.Sqrt(Math.Abs(Mesh.CellArea[c]));
                double eps2 = Math.Pow(venK * h, 3);
                // нормировка eps2 на характерный масштаб переменной (по набегающему потоку)
                eps2 *= _qScale[k] * _qScale[k];
                if (limiter == LimiterKind.Smooth)
                {
                    _lim[c * nv + k] = SmoothLimiter(c, k, gx, gy, q0, qmin[k], qmax[k], eps2, xc);
                    continue;
                }
                foreach (int f in Mesh.CellFaces[c])
                {
                    var df = Mesh.FaceCenter[f] - xc;
                    double d2 = gx * df.X + gy * df.Y;
                    if (Math.Abs(d2) < 1e-300) continue;
                    double dmax = (d2 > 0 ? qmax[k] : qmin[k]) - q0;
                    double p;
                    if (limiter == LimiterKind.Barth) p = Math.Min(1, dmax / d2);
                    else p = Math.Min(1, (dmax * dmax + eps2 + 2 * d2 * dmax) / (dmax * dmax + 2 * d2 * d2 + d2 * dmax + eps2));
                    phi = Math.Min(phi, Math.Max(0, p));
                }
                _lim[c * nv + k] = phi;
            }
            }
        }, 256);
    }

    /// <summary>Порог гладкого многочлена ограничителя: при y ≥ YT значение равно 1.</summary>
    private const double SmoothYt = 1.5;

    /// <summary>
    /// Ограничитель Михалака–Оливье-Гуча: φ = σ + (1 − σ)·min_f P(y_f), y_f = Δmax/Δ_f; P — кубический многочлен
    /// (P(0) = 0, P(YT) = 1, P′(YT) = 0) вместо min(1, y); σ — гладкое выключение по разбросу Δ = q_max − q_min:
    /// σ = 1 при Δ² ≤ ε², 0 при Δ² ≥ 2ε², между ними — кубический сплайн.
    /// </summary>
    private double SmoothLimiter(int c, int k, double gx, double gy, double q0, double qmin, double qmax, double eps2, Vec2 xc)
    {
        double range2 = (qmax - qmin) * (qmax - qmin);
        double sigma;
        if (range2 <= eps2) return 1;
        if (range2 >= 2 * eps2) sigma = 0;
        else { double t = (range2 - eps2) / eps2; sigma = 2 * t * t * t - 3 * t * t + 1; }
        double phi = 1;
        foreach (int f in Mesh.CellFaces[c])
        {
            var df = Mesh.FaceCenter[f] - xc;
            double d2 = gx * df.X + gy * df.Y;
            if (Math.Abs(d2) < 1e-300) continue;
            double y = ((d2 > 0 ? qmax : qmin) - q0) / d2;
            double p = y >= SmoothYt ? 1
                : y + (3 - 2 * SmoothYt) / (SmoothYt * SmoothYt) * y * y + (SmoothYt - 2) / (SmoothYt * SmoothYt * SmoothYt) * y * y * y;
            phi = Math.Min(phi, Math.Max(0, p));
        }
        return sigma + (1 - sigma) * phi;
    }

    private void Reconstruct(int c, Vec2 at, bool second, Span<double> q)
    {
        int nv = NVar;
        var d = at - Mesh.CellCenter[c];
        bool turbSecond = Setup.Methods.TurbulenceOrder == SpatialOrder.Second;
        for (int k = 0; k < nv; k++)
        {
            q[k] = Q[c * nv + k];
            bool so = second && (k < _nFlow || turbSecond);
            if (so)
            {
                int gi = (c * nv + k) * 2;
                q[k] += _lim[c * nv + k] * (Gradients[gi] * d.X + Gradients[gi + 1] * d.Y);
            }
        }
        // защита от недопустимых состояний (отрицательные плотность/давление) и отрицательных скаляров
        if (!Flow.IsAdmissible(q)) for (int k = 0; k < nv; k++) q[k] = Q[c * nv + k];
        for (int k = _nFlow; k < nv; k++) if (Turbulence!.IsPositive(k - _nFlow) && q[k] < 0) q[k] = 0;
    }
}
