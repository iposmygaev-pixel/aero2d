namespace Aero2D.Core.Mesh;

/// <summary>Оценка высоты пристеночной ячейки по целевому y+ (корреляция турбулентного пограничного слоя на пластине).</summary>
public static class YPlus
{
    /// <summary>Коэффициент трения пластины при числе Рейнольдса по длине (Шлихтинг): Cf = (2 lg Re − 0.65)^−2.3.</summary>
    public static double SkinFriction(double re) => Math.Pow(2 * Math.Log10(Math.Max(re, 1e3)) - 0.65, -2.3);

    /// <summary>Расстояние от стенки, на котором достигается y+.</summary>
    public static double WallDistance(double yPlus, double velocity, double density, double mu, double length)
    {
        double re = density * velocity * length / mu;
        double tau = 0.5 * SkinFriction(re) * density * velocity * velocity;
        double uTau = Math.Sqrt(tau / density);
        return yPlus * mu / (density * uTau);
    }

    /// <summary>Высота первой ячейки: центр ячейки на расстоянии y+ (высота = 2 · расстояние).</summary>
    public static double FirstLayerHeight(double yPlus, double velocity, double density, double mu, double length) =>
        2 * WallDistance(yPlus, velocity, density, mu, length);
}
