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
        freezeLimiter |= PseudoTime.LimiterFrozen;
        bool needMinMax = !freezeLimiter && limit && limiter != LimiterKind.None;
        // у стенок при пристенных функциях — состояния со скольжением (градиент скорости по закону стенки)
        var qbGrad = _qbG ?? _qb;
        // плавучесть: градиент давления — отклонения от местного гидростатического равновесия (см. HydrostaticDifference)
        var hydro = _buoyancy;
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
            // ε² Венкатакришнана: (K·h)³ — один раз на ячейку, нормировка на масштаб переменной — ниже
            double h = Math.Sqrt(Math.Abs(Mesh.CellArea[c])), kh = venK * h, eps2Cell = kh * kh * kh;
            for (int i = _lsStart[c], ie = _lsStart[c + 1]; i < ie; i++)
            {
                int nb = _lsNb[i];
                int src = nb >= 0 ? nb * nv : (-1 - nb) * nv;
                var arr = nb >= 0 ? Q : qbGrad;
                double wx = _lsWx[i], wy = _lsWy[i];
                for (int k = 0; k < nv; k++)
                {
                    double qn = arr[src + k];
                    double dq = qn - Q[o + k];
                    if (k == 0 && hydro != null)
                    {
                        // у непроницаемой стенки отклонение не меняется по нормали: давление там гидростатическое
                        dq = nb < 0 && _zone[Mesh.FaceZoneId[Mesh.InternalFaceCount - 1 - nb]].Impermeable
                            ? 0 : dq - HydrostaticDifference(hydro, Q[o + 3], arr[src + 3], StencilPoint(nb) - xc);
                        qn = Q[o] + dq;
                    }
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
                // нормировка eps2 на характерный масштаб переменной (по набегающему потоку)
                double eps2 = eps2Cell * _qScale[k] * _qScale[k];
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

    /// <summary>
    /// МНК-градиент произвольного поля в центрах ячеек по шаблону решателя (на граничных гранях — значение ячейки,
    /// то есть нулевая производная по нормали). Для вспомогательных величин моделей (например, тензора деформаций в SA-RC).
    /// </summary>
    public (double[] Gx, double[] Gy) CellGradient(double[] phi)
    {
        var gx = new double[_nc]; var gy = new double[_nc];
        Par.For(_nc, Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                double bx = 0, by = 0;
                for (int i = _lsStart[c], ie = _lsStart[c + 1]; i < ie; i++)
                {
                    int nb = _lsNb[i];
                    if (nb < 0) continue;
                    double dq = phi[nb] - phi[c];
                    bx += _lsWx[i] * dq; by += _lsWy[i] * dq;
                }
                gx[c] = bx; gy[c] = by;
            }
        }, 1024);
        return (gx, gy);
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
        // плавучесть: к давлению — гидростатический перепад от центра ячейки до точки (и в первом порядке)
        if (_buoyancy != null) q[0] += HydrostaticToPoint(_buoyancy, c, d);
    }

    /// <summary>
    /// Гидростатический перепад от центра ячейки c до точки x_c + d; температура в точке — по неограниченному
    /// градиенту (линейное поле температуры передаётся точно, перепад одинаков в восстановлении давления и в источнике).
    /// </summary>
    private double HydrostaticToPoint(IncompressibleFlowModel inc, int c, Vec2 d)
    {
        int nv = NVar, gi = (c * nv + 3) * 2;
        double tc = Q[c * nv + 3];
        return HydrostaticDifference(inc, tc, tc + Gradients[gi] * d.X + Gradients[gi + 1] * d.Y, d);
    }

    /// <summary>
    /// Гидростатический перепад давления (кинематического) на отрезке d: ∫ −β·(T − T₀)·g·dx по формуле трапеций
    /// с температурами концов <paramref name="t0"/> и <paramref name="t1"/>. Градиент давления при плавучести
    /// считается по отклонениям от этого перепада, а давление на грани восстанавливается с ним: состояние
    /// гидростатического равновесия (сила плавучести — градиент) передаётся схемой точно на любой сетке, включая
    /// сгущённые и ячейки у стенок, и не порождает паразитных течений при устойчивой стратификации.
    /// </summary>
    private static double HydrostaticDifference(IncompressibleFlowModel inc, double t0, double t1, Vec2 d)
    {
        var gb = inc.GravityExpansion;
        return -(gb.X * d.X + gb.Y * d.Y) * (0.5 * (t0 + t1) - inc.BuoyancyReferenceTemperature);
    }
}
