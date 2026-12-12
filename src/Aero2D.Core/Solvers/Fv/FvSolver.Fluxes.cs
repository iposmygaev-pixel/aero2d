using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

// Конечно-объёмный решатель: невязка и потоки через грани.
public sealed partial class FvSolver
{
    // ================= невязка =================

    /// <summary>Невязка по текущему полю (с градиентами, ГУ и источниками).</summary>
    /// <param name="freezeLimiter">Не пересчитывать ограничитель (для дифференцирования невязки).</param>
    public void ComputeResidual(bool second, bool freezeLimiter = false)
    {
        int nv = NVar;
        Array.Clear(Residual);
        ComputeBoundaryStates();
        ComputeGradients(second, freezeLimiter);
        // 1) потоки по граням — параллельно (каждая грань пишет только своё)
        Par.For(_nf, Threads, (f0, f1) =>
        {
            Span<double> qL = stackalloc double[nv]; Span<double> qR = stackalloc double[nv]; Span<double> F = stackalloc double[nv];
            Span<double> Fv = stackalloc double[nv];
            for (int f = f0; f < f1; f++) FaceResidualFlux(f, second, qL, qR, F, Fv);
        }, 256);
        // 2) сборка по ячейкам — параллельно, грани ячейки в порядке возрастания номера
        Par.For(_nc, Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                int o = c * nv;
                foreach (int f in _cellFacesSorted[c])
                {
                    int fo = f * nv;
                    if (Mesh.Owner[f] == c) for (int k = 0; k < nv; k++) Residual[o + k] += _faceFlux[fo + k];
                    else for (int k = 0; k < nv; k++) Residual[o + k] -= _faceFlux[fo + k];
                }
            }
        }, 512);
        Turbulence?.AddSources(this, Residual, SourceJacobian);
        if (_frameOn) AddFrameSource();
        if (_wn != null) AddPhysicalTimeTerm();
    }

    private void FaceResidualFlux(int f, bool second, Span<double> qL, Span<double> qR, Span<double> F, Span<double> Fv)
    {
        int nv = NVar;
        int cL = Mesh.Owner[f], cR = Mesh.Neighbour[f];
        var nrm = Mesh.FaceNormal[f]; double len = Mesh.FaceLength[f];
        double nx = nrm.X / len, ny = nrm.Y / len;
        Reconstruct(cL, Mesh.FaceCenter[f], second, qL);
        IBoundaryHandler? bh = null;
        if (cR >= 0) Reconstruct(cR, Mesh.FaceCenter[f], second, qR);
        else
        {
            bh = _zone[Mesh.FaceZoneId[f]];
            BoundaryState(f, qL, qR);
        }
        double lamC = ConvectiveFlux(f, bh, qL, qR, nx, ny, F, true);

        if (_viscous && (bh == null || bh.HasViscousFlux))
        {
            ViscousFlux(f, cL, cR, nx, ny, bh, Fv);
            for (int k = 0; k < nv; k++) F[k] -= Fv[k];
        }
        FaceSpectralRadius[f] = 0.5 * lamC + (_viscous ? ViscousLambda(f, cL, cR) : 0);
        for (int k = 0; k < nv; k++)
        {
            double fk = F[k] * len;
            _faceFlux[f * nv + k] = fk;
        }
    }

    private bool _perturbing;
    private double[]? _shW, _shQ, _shMu, _shMuT, _shLam, _shSrc, _shGrad;

    /// <summary>
    /// Невязка в точке W + ε·v при замороженном ограничителе (для безматричного умножения на якобиан), в <paramref name="result"/>.
    /// Состояние решателя не меняется: возмущённое поле, вязкость, градиенты и невязка считаются в теневых массивах
    /// (ссылки на рабочие массивы на время вызова подменяются), поэтому ничего не нужно сохранять и восстанавливать.
    /// </summary>
    public void PerturbedResidual(double[] v, double eps, bool second, double[] result)
    {
        int n = W.Length, nv = NVar;
        if (ReferenceEquals(result, Residual)) throw new ArgumentException("Результат не может совпадать с невязкой решателя");
        _shW ??= new double[n]; _shQ ??= new double[n];
        _shMu ??= new double[_nc]; _shMuT ??= new double[_nc];
        _shLam ??= new double[_nf]; _shSrc ??= new double[SourceJacobian.Length]; _shGrad ??= new double[Gradients.Length];
        var (w0, q0, mu0, mut0, r0, lam0, src0, g0) = (W, Q, Mu, MuT, Residual, FaceSpectralRadius, SourceJacobian, Gradients);
        var sw = _shW; var sq = _shQ;
        // вязкость без турбулентности и якобиан источников не всегда перезаписываются целиком — берутся текущие
        Par.Copy(Threads, (mu0, _shMu), (mut0, _shMuT), (src0, _shSrc));
        Par.For(_nc, Threads, (c0, c1) =>
        {
            for (int i = c0 * nv; i < c1 * nv; i++) sw[i] = w0[i] + eps * v[i];
            for (int c = c0; c < c1; c++) ConsToPrim(sw.AsSpan(c * nv, nv), sq.AsSpan(c * nv, nv));
        }, 1024);
        W = sw; Q = sq; Mu = _shMu; MuT = _shMuT; Residual = result;
        FaceSpectralRadius = _shLam; SourceJacobian = _shSrc; Gradients = _shGrad;
        _perturbing = true;
        try
        {
            UpdateViscosity();
            ComputeResidual(second, freezeLimiter: true);
        }
        finally
        {
            _perturbing = false;
            (W, Q, Mu, MuT, Residual, FaceSpectralRadius, SourceJacobian, Gradients) = (w0, q0, mu0, mut0, r0, lam0, src0, g0);
        }
    }

    /// <summary>Поток через непроницаемую грань: только давление (у движущейся стенки — и работа давления p·(v_g·n)).</summary>
    private void ImpermeableFlux(ReadOnlySpan<double> q, double nx, double ny, Span<double> F, Vec2 vg = default)
    {
        F.Clear();
        double p = Flow.MomentumPressure(q);
        F[1] = p * nx; F[2] = p * ny;
        if (_frameOn) F[3] = p * (vg.X * nx + vg.Y * ny);
    }

    /// <summary>
    /// Невязкий поток через грань. В подвижной системе: состояния переводятся в систему грани (u − v_g),
    /// поток считается обычной схемой и возвращается к абсолютным переменным (преобразование Галилея):
    /// импульс + ṁ·v_g, энергия + F_имп·v_g + ½|v_g|²·ṁ. Возвращает спектральный радиус (по относительной скорости),
    /// если <paramref name="lambda"/>.
    /// </summary>
    private double ConvectiveFlux(int f, IBoundaryHandler? bh, Span<double> qL, Span<double> qR, double nx, double ny, Span<double> F, bool lambda)
    {
        if (!_frameOn)
        {
            if (bh is { Impermeable: true }) ImpermeableFlux(qL, nx, ny, F);
            else NumericalFlux(qL, qR, nx, ny, F);
            return lambda ? Math.Max(Flow.SpectralRadius(qL, nx, ny), Flow.SpectralRadius(qR, nx, ny)) : 0;
        }
        var vg = _frame.GridVelocity(Mesh.FaceCenter[f]);
        qL[1] -= vg.X; qL[2] -= vg.Y; qR[1] -= vg.X; qR[2] -= vg.Y;
        if (bh is { Impermeable: true }) ImpermeableFlux(qL, nx, ny, F, vg);
        else
        {
            NumericalFlux(qL, qR, nx, ny, F);
            double m = F[0], fu = F[1], fv = F[2];
            F[1] += m * vg.X; F[2] += m * vg.Y;
            F[3] += fu * vg.X + fv * vg.Y + 0.5 * (vg.X * vg.X + vg.Y * vg.Y) * m;
        }
        double lam = lambda ? Math.Max(Flow.SpectralRadius(qL, nx, ny), Flow.SpectralRadius(qR, nx, ny)) : 0;
        qL[1] += vg.X; qL[2] += vg.Y; qR[1] += vg.X; qR[2] += vg.Y;
        return lam;
    }

    private double ViscousLambda(int f, int cL, int cR)
    {
        var d = (cR >= 0 ? Mesh.CellCenter[cR] : Mesh.FaceCenter[f]) - Mesh.CellCenter[cL];
        double dist = Math.Abs(Vec2.Dot(d, Mesh.FaceNormal[f])) / Mesh.FaceLength[f];
        dist = Math.Max(dist, 1e-12);
        double mu = Mu[cL] + MuT[cL], rho = Flow.Density(Q.AsSpan(cL * NVar, NVar));
        if (cR >= 0) { mu = 0.5 * (mu + Mu[cR] + MuT[cR]); rho = 0.5 * (rho + Flow.Density(Q.AsSpan(cR * NVar, NVar))); }
        return Flow.ViscousLambdaFactor * mu / (rho * dist);
    }

    /// <summary>Вязкий поток: градиенты на грани (среднее + поправка вдоль линии центров), затем модели.</summary>
    private void ViscousFlux(int f, int cL, int cR, double nx, double ny, IBoundaryHandler? bh, Span<double> Fv)
    {
        int nv = NVar;
        var xL = Mesh.CellCenter[cL];
        var xR = cR >= 0 ? Mesh.CellCenter[cR] : Mesh.FaceCenter[f];
        var dv = xR - xL; double dl = dv.Length; var e = dv / dl;
        Span<double> gx = stackalloc double[nv], gy = stackalloc double[nv], qf = stackalloc double[nv];
        int bOff = (f - Mesh.InternalFaceCount) * nv;
        for (int k = 0; k < nv; k++)
        {
            double val = cR >= 0 ? Q[cR * nv + k] : _qb[bOff + k];
            double ax = Gradients[(cL * nv + k) * 2], ay = Gradients[(cL * nv + k) * 2 + 1];
            if (cR >= 0) { ax = 0.5 * (ax + Gradients[(cR * nv + k) * 2]); ay = 0.5 * (ay + Gradients[(cR * nv + k) * 2 + 1]); }
            double dphi = (val - Q[cL * nv + k]) / dl;
            double corr = dphi - (ax * e.X + ay * e.Y);
            gx[k] = ax + corr * e.X; gy[k] = ay + corr * e.Y;
            qf[k] = 0.5 * (Q[cL * nv + k] + val);
        }
        double mu = cR >= 0 ? 0.5 * (Mu[cL] + Mu[cR]) : Mu[cL];
        double mut = cR >= 0 ? 0.5 * (MuT[cL] + MuT[cR]) : 0;
        var heat = bh?.Heat ?? WallHeat.Computed;
        double dn = heat.Mode == WallHeatMode.Robin ? Math.Max(Math.Abs(dv.X * nx + dv.Y * ny), 1e-14) : 0;
        Flow.ViscousFlux(new ViscousFace(qf, gx, gy, nx, ny, mu, mut, heat, Q.AsSpan(cL * nv, nv), dn), Fv);
        if (Turbulence != null)
            Turbulence.DiffusionFlux(Flow, cL, cR, Flow.Density(qf), mu, mut, qf[_nFlow..], gx[_nFlow..], gy[_nFlow..], nx, ny, Fv[_nFlow..]);
    }

    // ================= поток первого порядка (для якобиана) =================

    /// <summary>Поток первого порядка через грань по консервативным переменным (невязкий + двухточечный вязкий, с учётом ГУ).</summary>
    public void FaceFluxFirstOrder(int f, ReadOnlySpan<double> wL, ReadOnlySpan<double> wR, Span<double> F,
        Span<double> qL, Span<double> qR)
    {
        var nrm = Mesh.FaceNormal[f]; double len = Mesh.FaceLength[f];
        double nx = nrm.X / len, ny = nrm.Y / len;
        ConsToPrim(wL, qL);
        int cR = Mesh.Neighbour[f];
        IBoundaryHandler? bh = null;
        if (cR >= 0) ConsToPrim(wR, qR);
        else
        {
            bh = _zone[Mesh.FaceZoneId[f]];
            if (!bh.Impermeable) BoundaryState(f, qL, qR); else qL.CopyTo(qR);
        }
        ConvectiveFlux(f, bh, qL, qR, nx, ny, F, false);
        if (!_viscous) return;
        if (bh != null)
        {
            if (!bh.HasViscousFlux) return;
            BoundaryState(f, qL, qR); // состояние на грани для вязкого потока
        }
        Span<double> fv = stackalloc double[NVar];
        CompactViscousFlux(f, qL, qR, bh, fv);
        for (int k = 0; k < NVar; k++) F[k] -= fv[k];
    }

    private void CompactViscousFlux(int f, ReadOnlySpan<double> qL, ReadOnlySpan<double> qR, IBoundaryHandler? bh, Span<double> Fv)
    {
        int cL = Mesh.Owner[f], cR = Mesh.Neighbour[f];
        var nrm = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
        var dv = (cR >= 0 ? Mesh.CellCenter[cR] : Mesh.FaceCenter[f]) - Mesh.CellCenter[cL];
        double dn = Math.Max(Math.Abs(Vec2.Dot(dv, nrm)), 1e-14);
        double mu = cR >= 0 ? 0.5 * (Mu[cL] + Mu[cR]) : Mu[cL];
        double mut = cR >= 0 ? 0.5 * (MuT[cL] + MuT[cR]) : 0;
        Flow.CompactViscousFlux(qL, qR, nrm.X, nrm.Y, dn, mu, mut, bh?.Heat ?? WallHeat.Computed, Fv);
        if (Turbulence != null)
        {
            double rf = 0.5 * (Flow.Density(qL) + Flow.Density(qR));
            Turbulence.CompactDiffusionFlux(Flow, cL, cR, rf, mu, mut, qL[_nFlow..], qR[_nFlow..], dn, Fv[_nFlow..]);
        }
    }
}
