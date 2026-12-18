using Aero2D.Core.Geometry;

namespace Aero2D.Core.Conjugate;

/// <summary>Условие на стенке внутренней полости твёрдого тела.</summary>
public enum CavityCondition
{
    /// <summary>Заданная температура стенки полости.</summary>
    Temperature,
    /// <summary>Заданный тепловой поток из полости в тело, Вт/м² (0 — теплоизолированная полость).</summary>
    HeatFlux,
}

/// <summary>Материал твёрдого тела: теплопроводность λ, Вт/(м·К).</summary>
public enum SolidMaterial
{
    Custom,
    Steel,
    StainlessSteel,
    Aluminium,
    Copper,
    Titanium,
    Glass,
    Ceramic,
}

/// <summary>
/// Твёрдое тело внутри стенки обтекаемого тела (сопряжённый теплообмен): в теле решается уравнение
/// теплопроводности, на границе с газом — равенство температур и тепловых потоков.
/// </summary>
public sealed class SolidZone
{
    /// <summary>Зона стенки (тело), внутри которой твёрдое тело.</summary>
    public string Zone { get; set; } = "";
    public bool Enabled { get; set; } = true;
    /// <summary>Материал; при выборе из списка теплопроводность берётся из него.</summary>
    public SolidMaterial Material { get; set; } = SolidMaterial.Steel;
    /// <summary>Теплопроводность λ, Вт/(м·К).</summary>
    public double Conductivity { get; set; } = 45;
    /// <summary>Мощность внутреннего источника тепла на 1 м размаха, Вт/м (равномерно по сечению).</summary>
    public double HeatSource { get; set; }
    /// <summary>Внутренняя полость — окружность.</summary>
    public bool Cavity { get; set; }
    /// <summary>Радиус полости, м.</summary>
    public double CavityRadius { get; set; } = 0.25;
    /// <summary>Центр полости, м; NaN — центр тяжести сечения тела.</summary>
    public Vec2 CavityCenter { get; set; } = new(double.NaN, double.NaN);
    public CavityCondition CavityCondition { get; set; } = CavityCondition.Temperature;
    /// <summary>Температура стенки полости, К.</summary>
    public double CavityTemperature { get; set; } = 350;
    /// <summary>Тепловой поток из полости в тело, Вт/м².</summary>
    public double CavityHeatFlux { get; set; }
    /// <summary>Наибольший размер ячейки сетки тела, м (0 — по шагу поверхности, с ростом вглубь).</summary>
    public double CellSize { get; set; }

    public SolidZone Clone() => (SolidZone)MemberwiseClone();

    /// <summary>Теплопроводность материала из списка (Вт/(м·К)); NaN — задаётся вручную.</summary>
    public static double MaterialConductivity(SolidMaterial m) => m switch
    {
        SolidMaterial.Steel => 45,
        SolidMaterial.StainlessSteel => 16,
        SolidMaterial.Aluminium => 205,
        SolidMaterial.Copper => 390,
        SolidMaterial.Titanium => 22,
        SolidMaterial.Glass => 1.0,
        SolidMaterial.Ceramic => 2.5,
        _ => double.NaN,
    };

    /// <summary>Действующая теплопроводность: материала из списка или заданная.</summary>
    public double EffectiveConductivity => Material == SolidMaterial.Custom ? Conductivity : MaterialConductivity(Material);

    /// <summary>Ошибки параметров (пусто — всё верно).</summary>
    public List<string> Validate()
    {
        var e = new List<string>();
        string z = $"Твёрдое тело «{Zone}»: ";
        if (!(EffectiveConductivity > 0) || !double.IsFinite(EffectiveConductivity)) e.Add(z + "теплопроводность должна быть положительной");
        if (!double.IsFinite(HeatSource)) e.Add(z + "мощность источника должна быть числом");
        if (Cavity)
        {
            if (!(CavityRadius > 0) || !double.IsFinite(CavityRadius)) e.Add(z + "радиус полости должен быть положительным");
            if (CavityCondition == CavityCondition.Temperature && !(CavityTemperature > 0)) e.Add(z + "температура полости должна быть положительной");
            if (CavityCondition == CavityCondition.HeatFlux && !double.IsFinite(CavityHeatFlux)) e.Add(z + "тепловой поток полости должен быть числом");
        }
        if (!(CellSize >= 0) || !double.IsFinite(CellSize)) e.Add(z + "размер ячейки не может быть отрицательным");
        return e;
    }
}
