using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

/// <summary>
/// Гармоническое движение тела в нестационарном расчёте: качание (тангаж) вокруг оси и вертикальные колебания.
/// Расчёт ведётся в системе координат, связанной с телом: сетка не деформируется и не перестраивается,
/// потоки считаются по скорости относительно движущейся системы, в уравнении импульса — источник −Ω×ρu
/// (абсолютная скорость в подвижном базисе), направление набегающего потока поворачивается на угол качания.
/// </summary>
public sealed class MotionSettings
{
    public bool Enabled { get; set; }
    /// <summary>Амплитуда качания θ₀, градусы (положительный угол — нос вверх, рост угла атаки).</summary>
    public double PitchAmplitudeDeg { get; set; } = 2;
    /// <summary>Постоянная добавка к углу атаки, градусы.</summary>
    public double PitchMeanDeg { get; set; }
    /// <summary>Частота колебаний, Гц.</summary>
    public double Frequency { get; set; } = 10;
    /// <summary>Ось качания (в координатах сетки), м.</summary>
    public Vec2 Pivot { get; set; } = new(0.25, 0);
    /// <summary>Амплитуда вертикальных колебаний h₀, м (вверх — положительно).</summary>
    public double PlungeAmplitude { get; set; }
    /// <summary>Сдвиг фазы вертикальных колебаний относительно качания, градусы.</summary>
    public double PlungePhaseDeg { get; set; } = 90;

    public double Omega => 2 * Math.PI * Frequency;

    /// <summary>Добавка к углу атаки Δα(t), рад: α₀ + θ₀·sin ωt.</summary>
    public double Angle(double t) => (PitchMeanDeg + PitchAmplitudeDeg * Math.Sin(Omega * t)) * Math.PI / 180;
    /// <summary>dΔα/dt, рад/с.</summary>
    public double AngleRate(double t) => PitchAmplitudeDeg * Math.PI / 180 * Omega * Math.Cos(Omega * t);
    /// <summary>Вертикальное смещение h(t), м.</summary>
    public double Plunge(double t) => PlungeAmplitude * Math.Sin(Omega * t + PlungePhaseDeg * Math.PI / 180);
    public double PlungeRate(double t) => PlungeAmplitude * Omega * Math.Cos(Omega * t + PlungePhaseDeg * Math.PI / 180);

    /// <summary>Приведённая частота k = ωc/(2U∞).</summary>
    public double ReducedFrequency(double chord, double speed) => speed > 0 ? Omega * chord / (2 * speed) : 0;
    /// <summary>Частота по приведённой частоте k.</summary>
    public static double FrequencyFor(double k, double chord, double speed) => k * 2 * speed / (chord * 2 * Math.PI);

    public MotionSettings Clone() => (MotionSettings)MemberwiseClone();
}

/// <summary>Состояние подвижной системы координат тела в момент времени.</summary>
public readonly struct MovingFrame
{
    /// <summary>Поворот тела относительно исходного положения, рад (в направлении роста угла атаки).</summary>
    public readonly double Angle;
    /// <summary>Угловая скорость системы Ωz, рад/с (против часовой стрелки — положительно).</summary>
    public readonly double OmegaZ;
    /// <summary>Скорость поступательного движения оси, выраженная в базисе тела, м/с.</summary>
    public readonly Vec2 Velocity;
    public readonly Vec2 Pivot;
    public readonly double Cos, Sin;

    public MovingFrame(double angle, double omegaZ, Vec2 velocity, Vec2 pivot)
    {
        Angle = angle; OmegaZ = omegaZ; Velocity = velocity; Pivot = pivot;
        Cos = Math.Cos(angle); Sin = Math.Sin(angle);
    }

    /// <summary>
    /// Состояние для гармонического движения. Рост угла атаки на Δα — поворот тела носом вверх, то есть
    /// по часовой стрелке (Ωz = −dΔα/dt); набегающий поток в базисе тела повёрнут на +Δα.
    /// </summary>
    public static MovingFrame At(MotionSettings m, double t)
    {
        double a = m.Angle(t);
        // скорость оси (0, ḣ) в инерциальной системе → в базис тела: поворот на +a (как и набегающий поток)
        double hd = m.PlungeRate(t);
        var v = new Vec2(-Math.Sin(a) * hd, Math.Cos(a) * hd);
        return new MovingFrame(a, -m.AngleRate(t), v, m.Pivot);
    }

    /// <summary>Скорость точки, жёстко связанной с телом (скорость сетки), в базисе тела.</summary>
    public Vec2 GridVelocity(Vec2 x) => new(Velocity.X - OmegaZ * (x.Y - Pivot.Y), Velocity.Y + OmegaZ * (x.X - Pivot.X));

    /// <summary>Вектор, заданный в инерциальной системе, — в базисе тела.</summary>
    public Vec2 ToBody(Vec2 v) => new(Cos * v.X - Sin * v.Y, Sin * v.X + Cos * v.Y);
}
