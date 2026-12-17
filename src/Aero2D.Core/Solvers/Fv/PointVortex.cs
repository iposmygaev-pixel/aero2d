using Aero2D.Core.Geometry;

namespace Aero2D.Core.Solvers;

/// <summary>
/// Поправка дальнего поля на циркуляцию (точечный вихрь с поправкой на сжимаемость, Thomas &amp; Salas, 1986).
/// Несущий профиль индуцирует на расстоянии r возмущение скорости ~Γ/(2πr): при внешней границе в 20 хордах
/// оно составляет ~1 % скорости потока, и без поправки Cl занижен на несколько процентов. С поправкой состояние
/// набегающего потока на внешней границе берётся из поля вихря, циркуляция которого Γ = L′/(ρ∞V∞) обновляется
/// по текущей подъёмной силе; энтальпия торможения и энтропия — как у набегающего потока. В несжимаемом решателе
/// (q = P, u, v) — тот же вихрь при M = 0 и давление по уравнению Бернулли.
/// </summary>
public sealed class PointVortex
{
    private readonly double _gamma, _mach, _speed, _rho, _p, _c2;
    private readonly bool _incompressible;
    private readonly Vec2 _dir;

    /// <summary>Центр вихря (обычно четверть хорды — опорная точка момента).</summary>
    public Vec2 Center { get; set; }
    /// <summary>Циркуляция, м²/с; положительна для положительной подъёмной силы (вихрь по часовой стрелке).</summary>
    public double Circulation { get; set; }

    /// <param name="qf">Примитивные переменные набегающего потока (ρ, u, v, p).</param>
    /// <param name="gamma">Показатель адиабаты.</param>
    public PointVortex(ReadOnlySpan<double> qf, double gamma, Vec2 center)
    {
        _gamma = gamma; _rho = qf[0]; _p = qf[3];
        _speed = Math.Sqrt(qf[1] * qf[1] + qf[2] * qf[2]);
        _dir = _speed > 0 ? new Vec2(qf[1] / _speed, qf[2] / _speed) : new Vec2(1, 0);
        _c2 = gamma * _p / _rho;
        _mach = _speed / Math.Sqrt(_c2);
        Center = center;
    }

    private PointVortex(ReadOnlySpan<double> qf, Vec2 center)
    {
        _incompressible = true;
        _p = qf[0];
        _speed = Math.Sqrt(qf[1] * qf[1] + qf[2] * qf[2]);
        _dir = _speed > 0 ? new Vec2(qf[1] / _speed, qf[2] / _speed) : new Vec2(1, 0);
        Center = center;
    }

    /// <summary>Вихрь для несжимаемого решателя: <paramref name="qf"/> — (P = p/ρ, u, v, …) набегающего потока.</summary>
    public static PointVortex Incompressible(ReadOnlySpan<double> qf, Vec2 center) => new(qf, center);

    /// <summary>Вихрь для несжимаемой жидкости (M = 0, давление по Бернулли).</summary>
    public bool IsIncompressible => _incompressible;

    /// <summary>Скорость в точке <paramref name="x"/> (набегающий поток + вихрь).</summary>
    public Vec2 Velocity(Vec2 x)
    {
        var d = x - Center;
        // координаты вдоль потока и поперёк
        double xs = d.X * _dir.X + d.Y * _dir.Y, ys = -d.X * _dir.Y + d.Y * _dir.X;
        double r = Math.Sqrt(xs * xs + ys * ys);
        if (r < 1e-12 || Circulation == 0 || _mach >= 1) return _dir * _speed;
        double sin = ys / r, cos = xs / r, m2 = _mach * _mach;
        double beta = Math.Sqrt(1 - m2);
        double a = Circulation * beta / (2 * Math.PI * r * (1 - m2 * sin * sin));
        double us = _speed + a * sin, vs = -a * cos;
        return new Vec2(us * _dir.X - vs * _dir.Y, us * _dir.Y + vs * _dir.X);
    }

    /// <summary>
    /// Состояние набегающего потока в точке <paramref name="x"/>: скорость вихря, температура — из постоянной
    /// энтальпии торможения, плотность и давление — по изэнтропе набегающего потока. Скаляры не меняются.
    /// </summary>
    public void State(Vec2 x, ReadOnlySpan<double> qf, Span<double> q)
    {
        qf.CopyTo(q);
        if (Circulation == 0) return;
        var u = Velocity(x);
        if (_incompressible)
        {
            q[0] = _p + 0.5 * (_speed * _speed - (u.X * u.X + u.Y * u.Y));
            q[1] = u.X; q[2] = u.Y;
            return;
        }
        double g1 = _gamma - 1;
        double c2 = _c2 + 0.5 * g1 * (_speed * _speed - (u.X * u.X + u.Y * u.Y));
        if (c2 <= 0.05 * _c2) return; // вихрь слишком близко к границе — поправка неприменима
        double rho = _rho * Math.Pow(c2 / _c2, 1 / g1);
        q[0] = rho; q[1] = u.X; q[2] = u.Y; q[3] = _p * Math.Pow(rho / _rho, _gamma);
    }
}
