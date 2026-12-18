using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

// Конечно-объёмный решатель: расход, силы, поля для постобработки.
public sealed partial class FvSolver
{
    // ================= расход =================

    /// <summary>
    /// Массовый расход через граничную зону на 1 м размаха, кг/с (положительный — из области наружу),
    /// по состоянию на граничных гранях.
    /// </summary>
    public double ZoneMassFlow(string zone)
    {
        var z = Mesh.Zones.FirstOrDefault(x => x.Name == zone);
        if (z == null) return double.NaN;
        double m = 0;
        for (int f = Mesh.InternalFaceCount; f < _nf; f++)
            if (Mesh.FaceZoneId[f] == z.Id) m += FaceMassFlow(f);
        return m;
    }

    /// <summary>
    /// Массовый расход через граничную грань из области, кг/с (на 1 м размаха; в осесимметричной задаче — на полный
    /// оборот): численный поток уравнения неразрывности той же схемой, что и в невязке (восстановленное состояние
    /// ячейки и граничное состояние, относительно подвижной системы координат). Поэтому расходы границ сходятся
    /// в баланс точно, а не с ошибкой по граничному состоянию (на входе по скорости — до процентов). У непроницаемых
    /// граней — 0.
    /// </summary>
    public double FaceMassFlow(int f)
    {
        if (f < Mesh.InternalFaceCount) throw new ArgumentOutOfRangeException(nameof(f), "Грань не граничная");
        var h = _zone[Mesh.FaceZoneId[f]];
        if (h.Impermeable) return 0;
        int nv = NVar, c = Mesh.Owner[f];
        Span<double> qL = stackalloc double[nv], qR = stackalloc double[nv], F = stackalloc double[nv];
        double len = Mesh.FaceLength[f];
        double nx = Mesh.FaceNormal[f].X / len, ny = Mesh.FaceNormal[f].Y / len;
        bool second = Setup.Methods.Order == SpatialOrder.Second && Iteration > Setup.Controls.FirstOrderIterations;
        Reconstruct(c, Mesh.FaceCenter[f], second, qL);
        BoundaryState(f, qL, qR);
        ConvectiveFlux(f, h, qL, qR, nx, ny, F, lambda: false);
        double m = F[0];
        if (Flow is IncompressibleFlowModel inc) m *= inc.Density(qL) / inc.Beta;
        return m * len * RevolutionWeight(f);
    }

    // ================= силы =================

    /// <summary>
    /// Множитель интеграла по грани: 1 в плоской задаче (величины на 1 м размаха), 2π·r в осесимметричной
    /// (на полный оборот вокруг оси).
    /// </summary>
    public double RevolutionWeight(int f) => Axisymmetric ? 2 * Math.PI * Math.Max(Mesh.FaceCenter[f].Y, 0) : 1;

    /// <summary>Зоны, по которым интегрируются силы.</summary>
    public HashSet<string> ForceZoneNames() => Setup.ForceZones.Count > 0
        ? Setup.ForceZones.ToHashSet()
        : Mesh.Zones.Where(z => _zone[z.Id].IsWall).Select(z => z.Name).ToHashSet();

    /// <summary>Граничные грани, по которым интегрируются силы.</summary>
    public List<int> ForceFaces()
    {
        var zones = ForceZoneNames();
        var list = new List<int>();
        for (int f = Mesh.InternalFaceCount; f < _nf; f++)
            if (zones.Contains(Mesh.Zones[Mesh.FaceZoneId[f]].Name)) list.Add(f);
        return list;
    }

    /// <summary>
    /// Вклад граничной грани в силы: давление (px, py), трение (vx, vy) и момент mz по примитивным переменным q
    /// пристенной ячейки и вязкости mu. Зависит только от состояния ячейки-владельца.
    /// </summary>
    public (double Px, double Py, double Vx, double Vy, double Mz) FaceForce(int f, ReadOnlySpan<double> q, double mu)
    {
        var rf = Setup.Reference;
        var n = Mesh.FaceNormal[f]; // наружу из жидкости — в тело
        double dp = Flow.Pressure(q) - rf.Pressure;
        double fx = dp * n.X, fy = dp * n.Y;
        double tx = 0, ty = 0;
        if (_viscous && !_zone[Mesh.FaceZoneId[f]].Condition.SlipWall)
        {
            // τ_w ≈ μ (u_wall − u_c)/d по касательной; сила трения на тело направлена по потоку
            int c = Mesh.Owner[f];
            double len = Mesh.FaceLength[f];
            var nn = n / len;
            double d = Math.Abs(Vec2.Dot(Mesh.CellCenter[c] - Mesh.FaceCenter[f], nn));
            var uw = _frameOn ? _frame.GridVelocity(Mesh.FaceCenter[f]) : _zone[Mesh.FaceZoneId[f]].Condition.WallVelocity;
            double u = q[1] - uw.X, v = q[2] - uw.Y;
            double vn = u * nn.X + v * nn.Y;
            double ut = u - vn * nn.X, vt = v - vn * nn.Y;
            double muw = WallViscosity(f, q, mu, Math.Sqrt(ut * ut + vt * vt), d); // пристенные функции: μ_w по закону стенки
            tx = muw * ut / d * len; ty = muw * vt / d * len;
        }
        double rw = RevolutionWeight(f);
        fx *= rw; fy *= rw; tx *= rw; ty *= rw;
        var r = Mesh.FaceCenter[f] - rf.MomentCenter;
        return (fx, fy, tx, ty, r.X * (fy + ty) - r.Y * (fx + tx));
    }

    public ForceCoefficients Forces()
    {
        double px = 0, py = 0, vx = 0, vy = 0, mz = 0;
        int nv = NVar;
        foreach (int f in ForceFaces())
        {
            int c = Mesh.Owner[f];
            var (a, b, cx, cy, m) = FaceForce(f, Q.AsSpan(c * nv, nv), Mu[c]);
            px += a; py += b; vx += cx; vy += cy; mz += m;
        }
        return Coefficients(px, py, vx, vy, mz);
    }

    /// <summary>Коэффициенты по суммарным силам давления и трения и моменту.</summary>
    public ForceCoefficients Coefficients(double px, double py, double vx, double vy, double mz)
    {
        var rf = Setup.Reference;
        double q = rf.DynamicPressure * rf.Area;
        // в подвижной системе набегающий поток повёрнут на угол качания
        double a = rf.FlowAngleDeg * Math.PI / 180 + (_frameOn ? _frame.Angle : 0);
        double ca = Math.Cos(a), sa = Math.Sin(a);
        // тело вращения: радиальные силы по окружности взаимно уравновешиваются, остаётся осевая
        if (Axisymmetric) { py = 0; vy = 0; mz = 0; }
        double Fx = px + vx, Fy = py + vy;
        double drag = Fx * ca + Fy * sa, lift = -Fx * sa + Fy * ca;
        double dragP = px * ca + py * sa, dragV = vx * ca + vy * sa;
        return new ForceCoefficients(lift / q, drag / q, -mz / (q * rf.Length), dragP / q, dragV / q, Fx, Fy);
    }

    // ================= поля для постобработки =================

    private ReadOnlySpan<double> Cell(int c) => Q.AsSpan(c * NVar, NVar);
    public double Pressure(int c) => Flow.Pressure(Cell(c));
    public double Density(int c) => Flow.Density(Cell(c));
    public Vec2 Velocity(int c) => new(Q[c * NVar + 1], Q[c * NVar + 2]);
    public double TemperatureAt(int c) => Flow.Temperature(Cell(c));
    public double Mach(int c) => Flow.Mach(Cell(c));
    public double Vorticity(int c) => Gradients[(c * NVar + 2) * 2] - Gradients[(c * NVar + 1) * 2 + 1];
    /// <summary>Первая переменная турбулентности (ν̃ для модели SA), 0 — без турбулентности.</summary>
    public double NuTilde(int c) => _nTurb > 0 ? Q[c * NVar + _nFlow] : 0;
    public bool IsCompressible => Flow.IsCompressible;
    /// <summary>Решается уравнение энергии: сжимаемый решатель или несжимаемый с переносом температуры.</summary>
    public bool SolvesEnergy => Flow.IsCompressible || Flow is IncompressibleFlowModel { HasEnergy: true };
    /// <summary>Удельная теплоёмкость cp, Дж/(кг·К): γR/(γ − 1) для газа, заданная — для несжимаемой жидкости.</summary>
    public double HeatCapacity => Flow.IsCompressible ? Setup.Material.Cp : Setup.Material.SpecificHeat;
    /// <summary>Теплопроводность при опорной температуре λ = cp·μ/Pr, Вт/(м·К).</summary>
    public double ReferenceConductivity => HeatCapacity *
        (Flow.IsCompressible ? Setup.Material.Mu(Setup.Reference.Temperature) : Setup.Material.Viscosity) / Setup.Material.Prandtl;

    /// <summary>Допустимое состояние ячейки: конечные значения, ρ &gt; 0, p &gt; 0 (сжимаемый), турбулентные переменные ≥ 0.</summary>
    public bool IsAdmissible(ReadOnlySpan<double> w)
    {
        Span<double> q = stackalloc double[NVar];
        foreach (var v in w) if (!double.IsFinite(v)) return false;
        ConsToPrim(w, q);
        foreach (var v in q) if (!double.IsFinite(v)) return false;
        if (Flow.Density(q) <= 0) return false;
        if (Flow.IsCompressible && Flow.Pressure(q) <= 0) return false;
        for (int k = _nFlow; k < NVar; k++) if (q[k] < 0 && Turbulence!.IsPositive(k - _nFlow)) return false;
        return true;
    }
    public bool HasTurbulence => _nTurb > 0;

    /// <summary>Переменная модели турбулентности по имени уравнения (0, если её нет).</summary>
    public double TurbulenceVariable(int c, string name)
    {
        if (Turbulence == null) return 0;
        int e = Array.IndexOf(Turbulence.EquationNames, name);
        return e < 0 ? 0 : Q[c * NVar + _nFlow + e];
    }

    /// <summary>Касательное напряжение на стенке и y+ для граничной грани.</summary>
    public (double TauW, double YPlus) WallShear(int f)
    {
        int c = Mesh.Owner[f]; var nn = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
        double d = Math.Abs(Vec2.Dot(Mesh.CellCenter[c] - Mesh.FaceCenter[f], nn));
        var V = Velocity(c) - _zone[Mesh.FaceZoneId[f]].Condition.WallVelocity; double vn = Vec2.Dot(V, nn);
        double ut = (V - nn * vn).Length;
        double tau = WallViscosity(f, Cell(c), Mu[c], ut, Math.Max(d, 1e-300)) * ut / Math.Max(d, 1e-300);
        double rho = Density(c);
        double utau = Math.Sqrt(tau / rho);
        double nu = Math.Max(Mu[c], 1e-300) / rho;
        return (tau, utau * d / nu);
    }

    // ================= теплообмен =================

    /// <summary>
    /// Тепловой поток из стенки в газ q, Вт/м², и температура поверхности T_w на граничной грани стенки
    /// (вязкий расчёт с уравнением энергии; иначе — 0 и NaN). Поток по двухточечной формуле между центром пристенной
    /// ячейки и стенкой; у стенок с заданным потоком и с теплоотдачей наружу T_w восстанавливается из потока.
    /// </summary>
    public (double Q, double Tw) WallHeatFlux(int f)
    {
        var h = _zone[Mesh.FaceZoneId[f]];
        if (!SolvesEnergy || !_viscous || !h.IsNoSlipWall) return (0, double.NaN);
        int c = Mesh.Owner[f];
        double kd = WallConductance(f);
        double ti = TemperatureAt(c);
        var heat = FaceHeat(f, h);
        if (heat.Mode == WallHeatMode.Computed)
        {
            double tw = h.Condition.Thermal == WallThermal.Temperature ? h.Condition.WallTemperature : ti;
            return (kd * (tw - ti), tw);
        }
        double q = heat.Flux(ti, kd);
        return (q, ti + q / kd);
    }

    /// <summary>
    /// Теплопроводность между центром пристенной ячейки и стенкой k/d, Вт/(м²·К) (у стенки μt = 0; с пристенными
    /// функциями — по аналогии Рейнольдса). Та же, что в потоке тепла через грань.
    /// </summary>
    public double WallConductance(int f)
    {
        var h = _zone[Mesh.FaceZoneId[f]];
        int c = Mesh.Owner[f];
        var nn = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
        double d = Math.Max(Math.Abs(Vec2.Dot(Mesh.CellCenter[c] - Mesh.FaceCenter[f], nn)), 1e-14);
        var mat = Setup.Material;
        double k = HeatCapacity * Mu[c] / mat.Prandtl; // у стенки μt = 0
        if (_wf && SolvesEnergy)
        {
            // пристенные функции: теплопроводность по аналогии Рейнольдса с μt = μ_w − μ
            var V = Velocity(c) - h.Condition.WallVelocity;
            double ut = (V - nn * Vec2.Dot(V, nn)).Length;
            k += HeatCapacity * (WallViscosity(f, Cell(c), Mu[c], ut, d) - Mu[c]) / mat.TurbulentPrandtl;
        }
        return k / d;
    }

    /// <summary>Тепловой поток из стенок зоны в газ на 1 м размаха, Вт.</summary>
    public double ZoneHeatFlow(string zone)
    {
        var z = Mesh.Zones.FirstOrDefault(x => x.Name == zone);
        if (z == null) return double.NaN;
        double sum = 0;
        for (int f = Mesh.InternalFaceCount; f < _nf; f++)
            if (Mesh.FaceZoneId[f] == z.Id) sum += WallHeatFlux(f).Q * Mesh.FaceLength[f] * RevolutionWeight(f);
        return sum;
    }

    /// <summary>
    /// Средний тепловой поток зоны стенок q̄ = Q/длина, Вт/м², средняя температура поверхности и среднее число
    /// Нуссельта Nu = q̄·L/(λ_ref·(T̄_w − T_ref)) (NaN, если T̄_w ≈ T_ref или зоны нет).
    /// </summary>
    public (double Q, double Tw, double Nu) ZoneHeatTransfer(string zone)
    {
        var z = Mesh.Zones.FirstOrDefault(x => x.Name == zone);
        if (z == null || !SolvesEnergy || !_viscous) return (double.NaN, double.NaN, double.NaN);
        double q = 0, tw = 0, len = 0;
        for (int f = Mesh.InternalFaceCount; f < _nf; f++)
        {
            if (Mesh.FaceZoneId[f] != z.Id) continue;
            var (qf, tf) = WallHeatFlux(f);
            if (!double.IsFinite(tf)) return (double.NaN, double.NaN, double.NaN);
            double l = Mesh.FaceLength[f] * RevolutionWeight(f);
            q += qf * l; tw += tf * l; len += l;
        }
        if (!(len > 0)) return (double.NaN, double.NaN, double.NaN);
        q /= len; tw /= len;
        return (q, tw, HeatTransferNumbers(q, tw).Nu);
    }

    /// <summary>
    /// Число Стантона St = q/(ρ·U·cp·(T_w − T_ref)) и Нуссельта Nu = q·L/(λ_ref·(T_w − T_ref)) по опорным
    /// величинам (λ_ref = cp·μ(T_ref)/Pr). При T_w ≈ T_ref — NaN.
    /// </summary>
    public (double St, double Nu) HeatTransferNumbers(double q, double tw)
    {
        var rf = Setup.Reference;
        double dt = tw - rf.Temperature;
        if (!double.IsFinite(dt) || Math.Abs(dt) < 1e-9 * rf.Temperature) return (double.NaN, double.NaN);
        double st = q / (rf.Density * rf.Velocity * HeatCapacity * dt);
        return (st, q * rf.Length / (ReferenceConductivity * dt));
    }

    /// <summary>Сохранение/восстановление полей (данные решения).</summary>
    public double[] ExportState() => (double[])W.Clone();

    /// <summary>
    /// Задать поле консервативных переменных. <paramref name="iteration"/> — номер итерации сохранённого решения:
    /// продолжение расчёта второго порядка не возвращается к итерациям первого порядка.
    /// </summary>
    public void ImportState(double[] w, int iteration = 0)
    {
        if (w.Length != W.Length) throw new ArgumentException("Размер данных не совпадает с сеткой");
        if (iteration < 0) throw new ArgumentOutOfRangeException(nameof(iteration));
        Iteration = iteration;
        Array.Copy(w, W, w.Length);
        Span<double> q = stackalloc double[NVar];
        for (int c = 0; c < _nc; c++) { ConsToPrim(W.AsSpan(c * NVar, NVar), q); for (int k = 0; k < NVar; k++) Q[c * NVar + k] = q[k]; }
        ForgetLastStep();
        UpdateViscosity();
    }
}
