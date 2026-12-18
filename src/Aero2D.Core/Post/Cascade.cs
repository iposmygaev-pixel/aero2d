using System.Globalization;
using System.Text;
using Aero2D.Core.Geometry;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>Осреднённые величины в сечении решётки (вход или выход): средние по расходу, давление — по площади.</summary>
public sealed record CascadePlane(double MassFlow, double AngleDeg, double StaticPressure, double TotalPressure, Vec2 Velocity, double Density, double Mach);

/// <summary>
/// Характеристики решётки по решению МКО: углы потока на входе и выходе (по расходу), поворот потока, коэффициент
/// потерь полного давления ω = (p₀₁ − p₀₂)/(p₀₁ − p₁), повышение статического давления (p₂ − p₁)/(p₀₁ − p₁),
/// силы на лопатке и коэффициенты подъёмной силы и сопротивления по среднему (векторно) потоку W_m = (W₁ + W₂)/2.
/// </summary>
public sealed class CascadeReport
{
    public required CascadePlane Inlet { get; init; }
    public required CascadePlane Outlet { get; init; }
    public double Pitch { get; init; }
    public double Chord { get; init; }
    public double Solidity => Chord / Pitch;
    public double DeflectionDeg => Inlet.AngleDeg - Outlet.AngleDeg;
    public double LossCoefficient => (Inlet.TotalPressure - Outlet.TotalPressure) / (Inlet.TotalPressure - Inlet.StaticPressure);
    public double PressureRise => (Outlet.StaticPressure - Inlet.StaticPressure) / (Inlet.TotalPressure - Inlet.StaticPressure);
    /// <summary>Отношение скоростей W₂/W₁.</summary>
    public double VelocityRatio => Outlet.Velocity.Length / Inlet.Velocity.Length;
    /// <summary>Небаланс расхода (вход − выход) / вход.</summary>
    public double MassImbalance => (Inlet.MassFlow - Outlet.MassFlow) / Inlet.MassFlow;
    /// <summary>Сила на лопатку (на 1 м размаха), Н/м.</summary>
    public Vec2 Force { get; init; }
    /// <summary>Средний (векторно) поток W_m.</summary>
    public Vec2 MeanVelocity => (Inlet.Velocity + Outlet.Velocity) * 0.5;
    public double MeanAngleDeg => Math.Atan2(MeanVelocity.Y, MeanVelocity.X) * 180 / Math.PI;
    /// <summary>Коэффициент подъёмной силы по W_m (составляющая силы поперёк W_m, отнесённая к ½ρ₁W_m²·c).</summary>
    public double Cl => Lift(out _);
    /// <summary>Коэффициент сопротивления по W_m (составляющая вдоль W_m).</summary>
    public double Cd { get { Lift(out double cd); return cd; } }

    private double Lift(out double cd)
    {
        var w = MeanVelocity; double wm = w.Length;
        double q = 0.5 * Inlet.Density * wm * wm * Chord;
        var e = w / wm;
        cd = Vec2.Dot(Force, e) / q;
        // подъёмная сила — влево от направления потока (как у профиля: поток вдоль x, сила вверх), тогда при повороте
        // потока к оси (β₂ < β₁) она положительна и совпадает по знаку с Cl панельного метода решётки
        return (-Force.X * e.Y + Force.Y * e.X) / q;
    }

    public static CascadeReport Compute(FvSolver s, double pitch, double chord, string inlet = "inlet", string outlet = "outlet")
    {
        var fin = Plane(s, inlet, true);
        var fout = Plane(s, outlet, false);
        var f = s.Forces();
        return new CascadeReport { Inlet = fin, Outlet = fout, Pitch = pitch, Chord = chord, Force = new Vec2(f.Fx, f.Fy) };
    }

    /// <summary>Сечение по граничной зоне: расход — численный поток решателя, скорости и полное давление — по ячейкам у границы.</summary>
    public static CascadePlane Plane(FvSolver s, string zone, bool inflow)
    {
        var m = s.Mesh;
        var z = m.FindZone(zone) ?? throw new ArgumentException($"Зоны «{zone}» нет: " + string.Join(", ", m.Zones.Select(x => x.Name)));
        double g = s.Setup.Material.Gamma;
        double mdot = 0, mu = 0, mv = 0, p0 = 0, rho = 0, mach = 0, pa = 0, len = 0;
        foreach (int f in m.ZoneFaces(z.Id))
        {
            int c = m.Owner[f];
            double md = s.FaceMassFlow(f) * (inflow ? -1 : 1);
            var v = s.Velocity(c);
            double p = s.Pressure(c), r = s.Density(c);
            double pt = s.IsCompressible ? p * Math.Pow(1 + 0.5 * (g - 1) * s.Mach(c) * s.Mach(c), g / (g - 1)) : p + 0.5 * r * v.LengthSq;
            mdot += md; mu += md * v.X; mv += md * v.Y; p0 += md * pt; rho += md * r; mach += md * (s.IsCompressible ? s.Mach(c) : 0);
            pa += p * m.FaceLength[f]; len += m.FaceLength[f];
        }
        if (Math.Abs(mdot) < 1e-300) throw new InvalidOperationException($"Через зону «{zone}» нет расхода");
        var vel = new Vec2(mu / mdot, mv / mdot);
        return new CascadePlane(mdot, Math.Atan2(vel.Y, vel.X) * 180 / Math.PI, pa / len, p0 / mdot, vel, rho / mdot, mach / mdot);
    }

    public string ToText()
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.Append(ci, $"Решётка: шаг s = {Pitch:G4} м, хорда c = {Chord:G4} м, густота c/s = {Solidity:G4}\n");
        sb.Append(ci, $"Угол потока на входе β₁ = {Inlet.AngleDeg:F2}°, на выходе β₂ = {Outlet.AngleDeg:F2}°, поворот Δβ = {DeflectionDeg:F2}°\n");
        sb.Append(ci, $"Скорость на входе W₁ = {Inlet.Velocity.Length:G5} м/с, на выходе W₂ = {Outlet.Velocity.Length:G5} м/с, W₂/W₁ = {VelocityRatio:F4}\n");
        if (Inlet.Mach > 0) sb.Append(ci, $"Число Маха на входе M₁ = {Inlet.Mach:F3}, на выходе M₂ = {Outlet.Mach:F3}\n");
        sb.Append(ci, $"Коэффициент потерь ω = (p₀₁ − p₀₂)/(p₀₁ − p₁) = {LossCoefficient:F4}\n");
        sb.Append(ci, $"Повышение давления (p₂ − p₁)/(p₀₁ − p₁) = {PressureRise:F4}\n");
        sb.Append(ci, $"Расход на шаг {Inlet.MassFlow:G5} кг/(с·м), небаланс {MassImbalance * 100:F3} %\n");
        sb.Append(ci, $"Сила на лопатку Fx = {Force.X:G5} Н/м, Fy = {Force.Y:G5} Н/м\n");
        sb.Append(ci, $"По среднему потоку (β_m = {MeanAngleDeg:F2}°): Cl = {Cl:F4}, Cd = {Cd:F5}");
        return sb.ToString();
    }
}
