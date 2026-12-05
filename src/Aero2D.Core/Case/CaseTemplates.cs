using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>Шаблон типовой задачи: готовые геометрия, сетка, модель и граничные условия.</summary>
public sealed record CaseTemplate(string Id, string Title, string Description, Func<Project> Create);

/// <summary>
/// Шаблоны задач. Каждый создаёт проект без сетки: пользователь может поправить параметры,
/// затем построить сетку и запустить расчёт. Новые шаблоны добавляются через <see cref="Register"/>.
/// </summary>
public static class CaseTemplates
{
    private static readonly List<CaseTemplate> _all = new();

    public static IReadOnlyList<CaseTemplate> All => _all;

    public static void Register(CaseTemplate t)
    {
        _all.RemoveAll(x => x.Id == t.Id);
        _all.Add(t);
    }

    public static CaseTemplate? Find(string id) =>
        _all.FirstOrDefault(t => string.Equals(t.Id, id, StringComparison.OrdinalIgnoreCase));

    static CaseTemplates()
    {
        Register(new("subsonic", "Профиль, дозвуковое невязкое течение",
            "NACA 0012, M = 0.5, α = 2°, уравнения Эйлера, C-сетка. Быстрая проверка: сходится за ~150 итераций.",
            () =>
            {
                var p = new Project { Name = "NACA 0012, M = 0.5, α = 2° (Эйлер)", MeshKind = MeshKind.CGrid };
                p.Structured.SurfacePoints = 160; p.Structured.NormalLayers = 48; p.Structured.FirstCellHeight = 2e-3;
                p.IterationsToRun = 300;
                return p;
            }));

        Register(new("transonic", "Профиль, трансзвуковое невязкое течение",
            "NACA 0012, M = 0.8, α = 1.25° (AGARD-AR-211), уравнения Эйлера, C-сетка. Скачок на верхней стороне x/c ≈ 0.62.",
            () =>
            {
                var p = new Project { Name = "NACA 0012, M = 0.8, α = 1.25° (трансзвук)", MeshKind = MeshKind.CGrid };
                Flow(p, 0.8, 1.25);
                p.Setup.ConvergenceCriterion = 1e-6;
                p.IterationsToRun = 400;
                return p;
            }));

        Register(new("rans-sa", "Профиль, турбулентное течение (RANS SA)",
            "NACA 0012, M = 0.15, Re = 6·10⁶, α = 0°, модель Спаларта–Аллмараса (NASA TMR). Сетка со сгущением к стенке, y⁺ ≈ 1. Расчёт длительный.",
            () =>
            {
                var p = new Project { Name = "NACA 0012, M = 0.15, Re = 6e6 (SA)", MeshKind = MeshKind.CGrid };
                p.Structured.FirstCellHeight = 4e-6;
                var s = p.Setup;
                s.Viscous = ViscousModel.SpalartAllmaras;
                double T = 300, M = 0.15, V = M * Math.Sqrt(s.Material.Gamma * s.Material.R * T);
                double rho = 6e6 * s.Material.Mu(T) / V;
                foreach (var b in s.Boundaries)
                {
                    b.Mach = M; b.FlowAngleDeg = 0; b.Temperature = T; b.Pressure = rho * s.Material.R * T; b.SlipWall = false;
                }
                s.ForceTolerance = 1e-3;
                p.IterationsToRun = 900;
                return p;
            }));

        Register(new("cylinder", "Цилиндр, ламинарное несжимаемое течение",
            "Круговой цилиндр, Re = 40, несжимаемый решатель, гибридная сетка. Эталон: Cd ≈ 1.5–1.6, длина зоны возврата L/D ≈ 2.2.",
            () =>
            {
                var p = new Project { Name = "Цилиндр, Re = 40", MeshKind = MeshKind.Hybrid };
                var b0 = p.Bodies[0];
                b0.Name = "cylinder"; b0.Source = BodySource.Circle; b0.PointsPerSide = 60; b0.Chord = 1;
                var u = p.Unstructured;
                u.SurfacePoints = 120; u.FarfieldRadius = 30; u.MaxCellSize = 2;
                u.LayerCount = 10; u.FirstLayerHeight = 0.005; u.LayerGrowth = 1.15;
                var s = p.Setup;
                s.Solver = SolverKind.PressureBasedIncompressible; s.Viscous = ViscousModel.Laminar;
                s.Material.Density = 1; s.Material.Viscosity = 1.0 / 40;
                foreach (var b in s.Boundaries) { b.Velocity = 1; b.FlowAngleDeg = 0; b.SlipWall = false; b.Pressure = 0; }
                s.ConvergenceCriterion = 1e-6;
                p.IterationsToRun = 400;
                return p;
            }));

        Register(new("multi", "Два тела, неструктурированная сетка",
            "Профиль NACA 4412 и закрылок NACA 0012 за ним, M = 0.3, α = 4°, уравнения Эйлера, треугольная сетка.",
            () =>
            {
                var p = new Project { Name = "Профиль с закрылком", MeshKind = MeshKind.Triangular };
                p.Bodies[0].NacaCode = "4412"; p.Bodies[0].Name = "main"; p.Bodies[0].Zone = "wall";
                p.Bodies.Add(new BodySpec
                {
                    Name = "flap", Zone = "wall2", NacaCode = "0012", Chord = 0.3, AngleDeg = 15, OffsetX = 1.02, OffsetY = -0.06,
                });
                Flow(p, 0.3, 4);
                p.Setup.ForceTolerance = 1e-3;
                p.IterationsToRun = 800;
                return p;
            }));
    }

    private static void Flow(Project p, double mach, double alpha)
    {
        foreach (var b in p.Setup.Boundaries.Where(b => b.Type == BcType.PressureFarfield)) { b.Mach = mach; b.FlowAngleDeg = alpha; }
    }
}
