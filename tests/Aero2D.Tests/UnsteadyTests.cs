using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Нестационарный расчёт (двойной шаг по времени).</summary>
public class UnsteadyTests(ITestOutputHelper output)
{
    /// <summary>
    /// Стационарная задача, решаемая по времени, приходит к тому же решению, что и стационарный расчёт:
    /// дозвуковое обтекание NACA 0012 (производная по времени не искажает установившееся решение).
    /// </summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void DualTime_ConvergesToSteadyState()
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Structured.SurfacePoints = 100; p.Structured.NormalLayers = 32; p.Structured.WakePoints = 24;
        p.PrepareMesh();
        p.Setup.Methods.FarfieldVortex = false; // в нестационарном расчёте поправки нет — сравнивать без неё
        var steady = new FvSolver(p.Mesh!, p.Setup);
        steady.Run(400);
        double clRef = steady.Forces().Cl;

        p.Setup.Unsteady.Enabled = true;
        p.Setup.Unsteady.TimeStep = 0.02; // L/U ≈ 0.006 с — крупный шаг
        p.Setup.Unsteady.InnerIterations = 15;
        var f = new FvSolver(p.Mesh!, p.Setup);
        f.RunUnsteady(40);
        double cl = f.Forces().Cl;
        output.WriteLine($"стационарный Cl = {clRef:F5}; по времени Cl = {cl:F5}, t = {f.PhysicalTime:G4}, итераций {f.Iteration}");
        Assert.InRange(cl / clRef, 0.995, 1.005);
        Assert.Equal(40, f.TimeHistory.Count);
    }

    [Fact]
    public void Frequency_OfSineIsExact()
    {
        var t = Enumerable.Range(0, 2000).Select(i => i * 0.01).ToList();
        var y = t.Select(x => 0.3 + 0.7 * Math.Sin(2 * Math.PI * 0.37 * x + 0.4)).ToList();
        Assert.InRange(TimeSeries.Frequency(t, y), 0.3695, 0.3705);
        var (m, a) = TimeSeries.MeanAmplitude(y);
        Assert.InRange(m, 0.25, 0.35); Assert.InRange(a, 0.69, 0.701);
    }

    /// <summary>
    /// Ламинарное обтекание цилиндра, Re = 100: вихревая дорожка Кармана.
    /// Эталон: St = 0.164–0.166, Cd = 1.32–1.35 (среднее), амплитуда Cl ≈ 0.32–0.33
    /// (Williamson 1996; Park, Kwon &amp; Choi 1998; Qu et al. 2013).
    /// </summary>
    [SlowFact]
    public void Cylinder_Re100_Strouhal()
    {
        var p = CaseTemplates.Find("cylinder-re100")!.Create();
        p.PrepareMesh();
        var f = new FvSolver(p.Mesh!, p.Setup);
        // возмущение для быстрого возникновения срыва вихрей
        f.InitializeVelocity(x => new Vec2(1, 0.3 * Math.Exp(-((x.X - 1.5) * (x.X - 1.5) + x.Y * x.Y))));
        var u = p.Setup.Unsteady;
        f.RunUnsteady(u.Steps);
        var t = f.TimeHistory.Select(h => h.Time).ToList();
        var cl = f.TimeHistory.Select(h => h.Forces.Cl).ToList();
        var cd = f.TimeHistory.Select(h => h.Forces.Cd).ToList();
        double st = TimeSeries.Frequency(t, cl, 0.6);
        var (cdm, _) = TimeSeries.MeanAmplitude(cd, 0.6);
        var (_, cla) = TimeSeries.MeanAmplitude(cl, 0.6);
        output.WriteLine($"St = {st:F4}, Cd = {cdm:F4}, Cl' = {cla:F4}, шагов {f.TimeStepIndex}, итераций {f.Iteration}");
        Assert.InRange(st, 0.155, 0.175);
        Assert.InRange(cdm, 1.25, 1.45);
        Assert.InRange(cla, 0.25, 0.40);
    }
}
