using Aero2D.Core.Mesh;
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
        if (p.IsCascade) return RunCascade(p);
        var b0 = p.Bodies[0];
        var spec = new BodySpec { Source = b0.Source, NacaCode = b0.NacaCode, Points = b0.Points, PointsPerSide = Math.Max(b0.PointsPerSide, 100), AspectRatio = b0.AspectRatio, Name = b0.Name };
        var res = new PanelMethod(spec.Build(), p.Panel.Panels).Solve(p.Panel);
        p.PanelResult = res;
        return res;
    }

    /// <summary>Угол потока на входе решётки — из условия на входе (скорость или полное давление), к оси x, градусы.</summary>
    public static double CascadeInletAngle(Project p) =>
        (p.Setup.Bc(CascadeSpec.InletZone)
         ?? p.Setup.Boundaries.FirstOrDefault(b => b.Type is BcType.VelocityInlet or BcType.PressureInlet or BcType.MassFlowInlet or BcType.PressureFarfield)
         ?? throw new InvalidOperationException("Нет зоны входа.")).FlowAngleDeg;

    /// <summary>
    /// Панельный метод решётки (несжимаемый потенциальный поток, первое тело — лопатка, угол входа — из условия на входе).
    /// Полный результат — в <see cref="Project.CascadePanelResult"/>, Cl и распределение давления — в обычном результате.
    /// </summary>
    public static PanelResult RunCascade(Project p)
    {
        var cm = new CascadePanelMethod(p.Bodies[0].Build(), p.Cascade.Pitch, p.Panel.Panels);
        var r = cm.Solve(CascadeInletAngle(p));
        p.CascadePanelResult = r;
        var ci = System.Globalization.CultureInfo.InvariantCulture;
        var res = new PanelResult
        {
            Cl = r.Cl,
            Notes = string.Format(ci, "Решётка: β₁ = {0:F2}°, β₂ = {1:F2}°, поворот {2:F2}°, W₂/W₁ = {3:F4}, (p₂ − p₁)/q₁ = {4:F4}",
                r.InletAngleDeg, r.OutletAngleDeg, r.DeflectionDeg, r.VelocityRatio, r.PressureRise),
        };
        res.Surface.AddRange(r.Surface);
        p.PanelResult = res;
        return res;
    }

    /// <summary>Начальное поле решателя — потенциальное обтекание первого тела (панельный метод без пограничного слоя).</summary>
    public static void InitializePotential(Project p, FvSolver s)
    {
        if (p.IsCascade && p.Bodies.Count > 0)
        {
            var cm = new CascadePanelMethod(p.Bodies[0].Build(), p.Cascade.Pitch, Math.Min(240, Math.Max(80, p.Bodies[0].Build().Points.Count)));
            cm.Solve(CascadeInletAngle(p));
            double w1 = p.Setup.Reference.Velocity;
            s.InitializeVelocity(x => cm.Velocity(x) * w1);
            return;
        }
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
