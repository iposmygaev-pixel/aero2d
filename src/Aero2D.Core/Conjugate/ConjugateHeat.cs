using Aero2D.Core.Solvers;

namespace Aero2D.Core.Conjugate;

/// <summary>
/// Сопряжённый теплообмен: твёрдые тела внутри стенок и связь с газом. Перед каждой итерацией газа задача
/// теплопроводности в теле решается при текущей температуре пристенных ячеек газа (двухточечная формула потока
/// через стенку, проводимость газа k/d — как в самом решателе), затем стенкам газа задаётся условие Робена по
/// температуре тела (см. <see cref="SolidConduction"/>): газ и тело обмениваются потоками без потерь.
/// <para>
/// Связь — блочная итерация Гаусса–Зейделя по грани стенки. Медленная её мода — общий уровень температуры тела:
/// он сходится с множителем около 1 − h·d/k за итерацию (h — коэффициент теплоотдачи, d — расстояние от центра
/// пристенной ячейки газа до стенки), поэтому тепловой баланс устанавливается позже поля скорости. Попытки
/// ускорить её (условие Робена–Робена с коэффициентом по отклику газа) мешали псевдовременному методу газа.
/// </para>
/// </summary>
public sealed class ConjugateHeat
{
    private readonly FvSolver _s;
    public IReadOnlyList<SolidConduction> Solids { get; }

    public ConjugateHeat(FvSolver solver, IEnumerable<SolidZone> zones, double initialTemperature)
    {
        _s = solver;
        var list = new List<SolidConduction>();
        foreach (var z in zones)
        {
            var mesh = SolidMesher.Build(solver.Mesh, z);
            var sc = new SolidConduction(mesh, z, initialTemperature);
            sc.SetFluidLengths(sc.FluidFaces.Select(f => solver.Mesh.FaceLength[f]).ToArray());
            list.Add(sc);
        }
        Solids = list;
    }

    /// <summary>Решить задачи в телах по текущему полю газа и обновить условия на стенках газа.</summary>
    public void Update()
    {
        foreach (var sc in Solids)
        {
            int n = sc.FluidFaces.Length;
            var tg = new double[n]; var kd = new double[n];
            for (int i = 0; i < n; i++)
            {
                int f = sc.FluidFaces[i];
                tg[i] = _s.TemperatureAt(_s.Mesh.Owner[f]);
                kd[i] = _s.WallConductance(f);
            }
            sc.Solve(tg, kd);
            for (int i = 0; i < n; i++)
            {
                var (h, t) = sc.Robin(i);
                _s.SetFaceHeat(sc.FluidFaces[i], new WallHeat(WallHeatMode.Robin, 0, h, t));
            }
        }
    }

    /// <summary>Небаланс потоков на границе тела, Вт/м: отдано телом (последнее решение) минус принято газом сейчас.</summary>
    public double Imbalance(SolidConduction sc) =>
        sc.InterfaceHeat() - sc.FluidFaces.Sum(f => _s.WallHeatFlux(f).Q * _s.Mesh.FaceLength[f]);

    /// <summary>Тело по имени зоны стенки (null — нет).</summary>
    public SolidConduction? Find(string zone) => Solids.FirstOrDefault(s => s.Settings.Zone == zone);
}
