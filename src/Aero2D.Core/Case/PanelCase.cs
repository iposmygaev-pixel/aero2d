using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

/// <summary>Панельный метод в составе проекта: параметры из постановки МКО, расчёт по первому телу, потенциальное начальное поле.</summary>
public static class PanelCase
{
    /// <summary>
    /// Угол атаки (с учётом угла установки тела), M∞ и Re по хорде — из постановки МКО.
    /// false — нет тела или зоны дальнего поля / входа скорости.
    /// </summary>
    public static bool FromSetup(Project p, bool updateReference = true)
    {
        var ff = p.Setup.Boundaries.FirstOrDefault(b => b.Type == BcType.PressureFarfield)
              ?? p.Setup.Boundaries.FirstOrDefault(b => b.Type == BcType.VelocityInlet);
        if (ff == null || p.Bodies.Count == 0) return false;
        if (updateReference) p.UpdateReference();
        var rf = p.Setup.Reference; var mat = p.Setup.Material;
        p.Panel.AlphaDeg = ff.FlowAngleDeg + p.Bodies[0].AngleDeg;
        bool comp = p.Setup.Solver == SolverKind.DensityBased;
        p.Panel.Mach = comp ? ff.Mach : 0;
        double mu = comp ? mat.Mu(ff.Temperature) : mat.Viscosity;
        if (p.Setup.Viscous != ViscousModel.Inviscid) p.Panel.Reynolds = rf.Density * rf.Velocity * p.Bodies[0].Chord / mu;
        return true;
    }

    /// <summary>Расчёт панельным методом для первого тела проекта (не менее 100 точек на сторону); результат — в <see cref="Project.PanelResult"/>.</summary>
    public static PanelResult Run(Project p)
    {
        if (p.Bodies.Count == 0) throw new InvalidOperationException("В проекте нет тел.");
        var b0 = p.Bodies[0];
        var spec = new BodySpec { Source = b0.Source, NacaCode = b0.NacaCode, Points = b0.Points, PointsPerSide = Math.Max(b0.PointsPerSide, 100), AspectRatio = b0.AspectRatio, Name = b0.Name };
        var res = new PanelMethod(spec.Build(), p.Panel.Panels).Solve(p.Panel);
        p.PanelResult = res;
        return res;
    }

    /// <summary>Начальное поле решателя — потенциальное обтекание первого тела (панельный метод без пограничного слоя).</summary>
    public static void InitializePotential(Project p, FvSolver s)
    {
        var ff = p.Setup.Boundaries.FirstOrDefault(b => b.Type is BcType.PressureFarfield or BcType.VelocityInlet)
            ?? throw new InvalidOperationException("Нет зоны дальнего поля или входа.");
        if (p.Bodies.Count == 0) throw new InvalidOperationException("В проекте нет тел.");
        var body = p.Bodies[0].Build();
        var pm = new PanelMethod(body, Math.Min(240, Math.Max(80, body.Points.Count)));
        pm.Solve(new PanelSettings { AlphaDeg = ff.FlowAngleDeg, Reynolds = 0 });
        double u = p.Setup.Reference.Velocity;
        s.InitializeVelocity(x => pm.Velocity(x) * u);
    }
}
