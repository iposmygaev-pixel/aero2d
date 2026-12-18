using Aero2D.Core.Geometry;

namespace Aero2D.Core.Aeroelastic;

/// <summary>
/// Профиль с двумя степенями свободы (типовое сечение): изгиб h (вертикальное смещение упругой оси, вверх —
/// положительно) и кручение α (нос вверх — положительно) на пружинах. Безразмерные параметры — как в литературе
/// по флаттеру (Теодорсен, Изоги): b — полухорда, ρ — плотность набегающего потока, U — его скорость.
/// <code>
/// m·ḧ − S·α̈ + c_h·ḣ + K_h·h = L,   −S·ḧ + I·α̈ + c_α·α̇ + K_α·α = M
/// </code>
/// L — подъёмная сила (вверх), M — момент относительно упругой оси (нос вверх), на единицу размаха.
/// </summary>
public sealed class AeroelasticSettings
{
    /// <summary>Аэроупругий расчёт: профиль движется под действием аэродинамических сил.</summary>
    public bool Enabled { get; set; }
    /// <summary>Относительная масса μ = m/(πρb²).</summary>
    public double MassRatio { get; set; } = 20;
    /// <summary>Положение упругой оси a — в полухордах от середины хорды, назад — положительно (−0.5 — четверть хорды).</summary>
    public double ElasticAxis { get; set; } = -0.2;
    /// <summary>Статический дисбаланс x_α = S/(mb) — расстояние от упругой оси до центра масс в полухордах (назад — положительно).</summary>
    public double StaticImbalance { get; set; } = 0.1;
    /// <summary>Квадрат радиуса инерции относительно упругой оси r_α² = I/(mb²).</summary>
    public double GyrationRadiusSq { get; set; } = 0.24;
    /// <summary>Отношение частот ω_h/ω_α (несвязанные изгибная и крутильная).</summary>
    public double FrequencyRatio { get; set; } = 0.4;
    /// <summary>Приведённая скорость (индекс скорости флаттера) V* = U/(b·ω_α·√μ): задаёт жёсткость пружин при данной скорости потока.</summary>
    public double SpeedIndex { get; set; } = 0.4;
    /// <summary>Конструкционное демпфирование изгиба ζ_h (доля критического).</summary>
    public double DampingPlunge { get; set; }
    /// <summary>Конструкционное демпфирование кручения ζ_α (доля критического).</summary>
    public double DampingPitch { get; set; }
    /// <summary>Начальное возмущение кручения, градусы: скорость α̇₀ = θ₀·ω_α (амплитуда несвязанного отклика θ₀).</summary>
    public double InitialPitchDeg { get; set; } = 1;
    /// <summary>Начальное возмущение изгиба в полухордах: скорость ḣ₀ = h₀·b·ω_h.</summary>
    public double InitialPlunge { get; set; }
    /// <summary>Нагрузки отсчитываются от начального (стационарного) состояния: оно — положение равновесия пружин.</summary>
    public bool SubtractInitialLoads { get; set; } = true;
    /// <summary>Предельный угол кручения, градусы: при его превышении (флаттер) расчёт останавливается; 0 — без ограничения.</summary>
    public double MaxPitchDeg { get; set; } = 30;

    public AeroelasticSettings Clone() => (AeroelasticSettings)MemberwiseClone();

    /// <summary>Проверка параметров; пустой список — всё допустимо.</summary>
    public List<string> Validate()
    {
        var e = new List<string>();
        static bool Pos(double x) => x > 0 && double.IsFinite(x);
        if (!Pos(MassRatio)) e.Add("Относительная масса μ должна быть положительной");
        if (!Pos(GyrationRadiusSq)) e.Add("Квадрат радиуса инерции r_α² должен быть положительным");
        else if (StaticImbalance * StaticImbalance >= GyrationRadiusSq)
            e.Add("Нужно x_α² < r_α²: момент инерции относительно центра масс должен быть положительным");
        if (!Pos(FrequencyRatio)) e.Add("Отношение частот ω_h/ω_α должно быть положительным");
        if (!Pos(SpeedIndex)) e.Add("Приведённая скорость V* должна быть положительной");
        if (!double.IsFinite(ElasticAxis) || !double.IsFinite(StaticImbalance)) e.Add("Положение упругой оси и дисбаланс должны быть числами");
        if (!(DampingPlunge >= 0 && DampingPlunge < 1 && DampingPitch >= 0 && DampingPitch < 1)) e.Add("Демпфирование — от 0 до 1");
        if (!double.IsFinite(InitialPitchDeg) || !double.IsFinite(InitialPlunge)) e.Add("Начальное возмущение должно быть числом");
        if (!(MaxPitchDeg >= 0)) e.Add("Предельный угол кручения не может быть отрицательным");
        return e;
    }

    /// <summary>Размерные параметры при плотности ρ, скорости U и хорде c (на единицу размаха).</summary>
    public SectionStructure Dimensional(double rho, double speed, double chord)
    {
        double b = chord / 2, m = MassRatio * Math.PI * rho * b * b;
        double wa = speed / (b * SpeedIndex * Math.Sqrt(MassRatio)), wh = FrequencyRatio * wa;
        double I = m * GyrationRadiusSq * b * b;
        return new SectionStructure(b, m, m * StaticImbalance * b, I, m * wh * wh, I * wa * wa,
            2 * DampingPlunge * m * wh, 2 * DampingPitch * I * wa, wh, wa);
    }

    /// <summary>Упругая ось в координатах сетки: по опорной хорде от точки момента (1/4 хорды).</summary>
    public Vec2 AxisPoint(Vec2 quarterChord, double chord) => quarterChord + new Vec2(((1 + ElasticAxis) / 2 - 0.25) * chord, 0);

    /// <summary>Положение упругой оси в долях хорды от носка.</summary>
    public double AxisChordFraction => (1 + ElasticAxis) / 2;
}

/// <summary>Размерные параметры сечения: полухорда, масса, статический момент, момент инерции, жёсткости, демпфирование, частоты (рад/с).</summary>
public sealed record SectionStructure(double B, double Mass, double S, double Inertia, double Kh, double Ka, double Ch, double Ca,
    double OmegaH, double OmegaA);
