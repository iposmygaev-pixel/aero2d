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
        if (_wf) ApplyWallFunctionRows();
        if (Axisymmetric) AddAxisymmetricSource();
        if (_buoyancy != null) AddBuoyancySource(_buoyancy);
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
        if (cR >= 0) Reconstruct(cR, Mesh.FaceCenterFrom(f, cR), second, qR);
        else
        {
            bh = _zone[Mesh.FaceZoneId[f]];
            if (_buoyancy != null && bh.Impermeable) HydrostaticWallPressure(f, cL, second, nx, ny, qL);
            BoundaryState(f, qL, qR);
        }
        // спектральный радиус нужен только для шага по псевдовремени — в возмущённой невязке (безматричное
        // умножение) он не считается
        bool lambda = !_perturbing;
        double lamC = ConvectiveFlux(f, bh, qL, qR, nx, ny, F, lambda);

        if (_viscous && (bh == null || bh.HasViscousFlux))
        {
            ViscousFlux(f, cL, cR, nx, ny, bh, Fv);
            for (int k = 0; k < nv; k++) F[k] -= Fv[k];
        }
        if (lambda) FaceSpectralRadius[f] = 0.5 * lamC + (_viscous ? ViscousLambda(f, cL, cR) : 0);
        double area = FaceArea[f];
        for (int k = 0; k < nv; k++) _faceFlux[f * nv + k] = F[k] * area;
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
        if (_frameOn && Flow.IsCompressible) F[3] = p * (vg.X * nx + vg.Y * ny);
    }

    /// <summary>
    /// Невязкий поток через грань. В подвижной системе: состояния переводятся в систему грани (u − v_g),
    /// поток считается обычной схемой и возвращается к абсолютным переменным (преобразование Галилея):
    /// импульс + ṁ·v_g, энергия + F_имп·v_g + ½|v_g|²·ṁ (у несжимаемой модели ṁ — объёмный поток, энергии нет). Возвращает спектральный радиус (по относительной скорости),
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
            // несжимаемая модель: «массовый» поток — объёмный (F₀/β), переменные кинематические, температура
            // переносится относительной скоростью и поправки не требует
            double m = Flow.MassFlux(F), fu = F[1], fv = F[2];
            F[1] += m * vg.X; F[2] += m * vg.Y;
            if (Flow.IsCompressible) F[3] += fu * vg.X + fv * vg.Y + 0.5 * (vg.X * vg.X + vg.Y * vg.Y) * m;
        }
        double lam = lambda ? Math.Max(Flow.SpectralRadius(qL, nx, ny), Flow.SpectralRadius(qR, nx, ny)) : 0;
        qL[1] += vg.X; qL[2] += vg.Y; qR[1] += vg.X; qR[2] += vg.Y;
        return lam;
    }

    private double ViscousLambda(int f, int cL, int cR)
    {
        var d = cR >= 0 ? Mesh.CenterDelta(f) : Mesh.FaceCenter[f] - Mesh.CellCenter[cL];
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
        var dv = cR >= 0 ? Mesh.CenterDelta(f) : Mesh.FaceCenter[f] - Mesh.CellCenter[cL];
        double dl = dv.Length; var e = dv / dl;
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
        double mut = cR >= 0 ? 0.5 * (MuT[cL] + MuT[cR]) : BoundaryEddyViscosity(f);
        var heat = bh?.Heat ?? WallHeat.Computed;
        double dn = heat.Mode == WallHeatMode.Robin ? Math.Max(Math.Abs(dv.X * nx + dv.Y * ny), 1e-14) : 0;
        double radius = Axisymmetric ? Mesh.FaceCenter[f].Y : 0;
        Flow.ViscousFlux(new ViscousFace(qf, gx, gy, nx, ny, mu, mut, heat, Q.AsSpan(cL * nv, nv), dn, radius), Fv);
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
        var dv = cR >= 0 ? Mesh.CenterDelta(f) : Mesh.FaceCenter[f] - Mesh.CellCenter[cL];
        double dn = Math.Max(Math.Abs(Vec2.Dot(dv, nrm)), 1e-14);
        double mu = cR >= 0 ? 0.5 * (Mu[cL] + Mu[cR]) : Mu[cL];
        double mut = cR >= 0 ? 0.5 * (MuT[cL] + MuT[cR]) : BoundaryEddyViscosity(f);
        Flow.CompactViscousFlux(qL, qR, nrm.X, nrm.Y, dn, mu, mut, bh?.Heat ?? WallHeat.Computed, Fv);
        if (Turbulence != null)
        {
            double rf = 0.5 * (Flow.Density(qL) + Flow.Density(qR));
            Turbulence.CompactDiffusionFlux(Flow, cL, cR, rf, mu, mut, qL[_nFlow..], qR[_nFlow..], dn, Fv[_nFlow..]);
        }
    }

    // ================= осесимметричная постановка =================

    /// <summary>
    /// Источник в уравнении радиального (y) импульса: в форме с весом r — (p − τ_θθ)·A, A — площадь ячейки,
    /// τ_θθ = (μ + μt)·(2v/r − ⅔·∇·u), ∇·u = u_x + v_y + v/r.
    /// </summary>
    private void AddAxisymmetricSource()
    {
        int nv = NVar;
        Par.For(_nc, Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                var q = Q.AsSpan(c * nv, nv);
                double r = Mesh.CellCenter[c].Y;
                double src = Flow.MomentumPressure(q);
                if (_viscous)
                {
                    double v = q[2];
                    double div = Gradients[(c * nv + 1) * 2] + Gradients[(c * nv + 2) * 2 + 1] + v / r;
                    src -= (Mu[c] + MuT[c]) * (2 * v / r - 2.0 / 3.0 * div);
                }
                Residual[c * nv + 2] -= src * Mesh.CellArea[c];
            }
        }, 1024);
    }

    /// <summary>
    /// Давление на непроницаемой стенке при плавучести: гидростатический перепад от центра ячейки до грани
    /// (∂p/∂n = −β·(T − T₀)·(g·n) у стенки) плюс касательная часть градиента отклонения от гидростатики.
    /// Нормальная часть градиента отклонения у стенки не берётся: односторонний градиент не учитывает силу
    /// и давал паразитные течения у стенок при устойчивой стратификации.
    /// </summary>
    private void HydrostaticWallPressure(int f, int c, bool second, double nx, double ny, Span<double> qL)
    {
        int nv = NVar;
        var r = Mesh.FaceCenter[f] - Mesh.CellCenter[c];
        double rn = r.X * nx + r.Y * ny;
        double p = Q[c * nv] + HydrostaticToPoint(_buoyancy!, c, r);
        if (second)
        {
            int gi = c * nv * 2;
            p += _lim[c * nv] * (Gradients[gi] * (r.X - rn * nx) + Gradients[gi + 1] * (r.Y - rn * ny));
        }
        qL[0] = p;
    }

    /// <summary>
    /// Плавучесть (Буссинеск): источник −β·(T − T₀)·g в уравнениях импульса (кинематическая форма). На плоскости — в форме
    /// граней: ∫S dV = Σ p_h(x_f)·n_f·A_f, где p_h — гидростатический перепад от центра ячейки до центра грани (тот же,
    /// что при восстановлении давления на грани). Тогда давление гидростатического равновесия уравновешивает источник
    /// в каждой ячейке точно, а не с ошибкой квадратуры давления на наклонных гранях (треугольные сетки). В осесимметричной
    /// задаче — объёмный: −β·(T − T₀)·g·V.
    /// </summary>
    private void AddBuoyancySource(IncompressibleFlowModel inc)
    {
        int nv = NVar;
        var gb = inc.GravityExpansion;
        double t0 = inc.BuoyancyReferenceTemperature;
        bool faces = !Axisymmetric;
        Par.For(_nc, Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
            {
                if (faces)
                {
                    double sx = 0, sy = 0;
                    foreach (int f in Mesh.CellFaces[c])
                    {
                        double ph = HydrostaticToPoint(inc, c, Mesh.FaceCenterFrom(f, c) - Mesh.CellCenter[c]) * FaceArea[f];
                        var n = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
                        if (Mesh.Owner[f] != c) ph = -ph;
                        sx += ph * n.X; sy += ph * n.Y;
                    }
                    Residual[c * nv + 1] -= sx;
                    Residual[c * nv + 2] -= sy;
                }
                else
                {
                    double dt = (Q[c * nv + 3] - t0) * CellVolume[c];
                    Residual[c * nv + 1] += gb.X * dt;
                    Residual[c * nv + 2] += gb.Y * dt;
                }
            }
        }, 2048);
    }

    /// <summary>
    /// Блок якобиана источника осесимметричной задачи в ячейке: строка радиального импульса −A·∂p/∂W
    /// (производные давления по консервативным переменным — конечными разностями модели течения).
    /// </summary>
    public void AxisymmetricSourceJacobian(int c, double[] blk)
    {
        int nv = NVar;
        Array.Clear(blk);
        Span<double> w = stackalloc double[nv], q = stackalloc double[nv];
        for (int k = 0; k < nv; k++) w[k] = W[c * nv + k];
        double p0 = Flow.MomentumPressure(Q.AsSpan(c * nv, nv)), a = Mesh.CellArea[c];
        for (int j = 0; j < _nFlow; j++)
        {
            double eps = 1e-7 * Math.Max(Math.Abs(w[j]), Math.Abs(ConservativeScales[j]));
            w[j] += eps;
            Flow.ConsToPrim(w, q);
            w[j] -= eps;
            blk[2 * nv + j] = -a * (Flow.MomentumPressure(q) - p0) / eps;
        }
    }

    /// <summary>Сетка осесимметричной задачи должна лежать в полуплоскости y ≥ 0 (ось — y = 0).</summary>
    private static void CheckAxisymmetricMesh(Mesh2D mesh)
    {
        var (mn, mx) = mesh.Bounds();
        double tol = 1e-9 * Math.Max(mx.Y - mn.Y, 1e-30);
        if (mn.Y < -tol)
            throw new InvalidOperationException(
                "Осесимметричная постановка: сетка должна лежать в полуплоскости y ≥ 0 (ось симметрии — ось x). " +
                "Постройте сетку заново: генератор обрежет её по оси.");
    }
}
