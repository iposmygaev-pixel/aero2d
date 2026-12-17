using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Solvers;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Этап 21: поправка дальнего поля на циркуляцию и сходимость.</summary>
public class AccuracyStage21Tests(ITestOutputHelper output)
{
    private static double[] Free(double mach, double angleDeg = 0)
    {
        double rho = 1.2, p = 1e5, c = Math.Sqrt(1.4 * p / rho), a = angleDeg * Math.PI / 180;
        return [rho, mach * c * Math.Cos(a), mach * c * Math.Sin(a), p];
    }

    [Fact]
    public void PointVortex_Incompressible_CirculationAroundCircle()
    {
        var qf = Free(0.01);
        var v = new PointVortex(qf, 1.4, new Vec2(0.25, 0)) { Circulation = 3 };
        // ∮u·dl по окружности против часовой стрелки = −Γ (вихрь по часовой стрелке)
        int n = 720; double r = 7, sum = 0;
        for (int i = 0; i < n; i++)
        {
            double t = 2 * Math.PI * (i + 0.5) / n;
            var x = new Vec2(0.25 + r * Math.Cos(t), r * Math.Sin(t));
            var u = v.Velocity(x);
            sum += (-u.X * Math.Sin(t) + u.Y * Math.Cos(t)) * r * 2 * Math.PI / n;
        }
        Assert.Equal(-3, sum, 3);
        // над вихрем поток ускоряется, под ним — замедляется
        Assert.True(v.Velocity(new Vec2(0.25, 5)).X > qf[1]);
        Assert.True(v.Velocity(new Vec2(0.25, -5)).X < qf[1]);
    }

    [Fact]
    public void PointVortex_Compressible_IsentropicAndRotatedWithFlow()
    {
        var qf = Free(0.6, 10);
        var v = new PointVortex(qf, 1.4, default) { Circulation = 20 };
        Span<double> q = stackalloc double[4];
        v.State(new Vec2(3, 8), qf, q);
        // энтальпия торможения и энтропия — как у набегающего потока
        double H(ReadOnlySpan<double> s) => 3.5 * s[3] / s[0] + 0.5 * (s[1] * s[1] + s[2] * s[2]);
        Assert.Equal(H(qf), H(q), 6);
        Assert.Equal(qf[3] / Math.Pow(qf[0], 1.4), q[3] / Math.Pow(q[0], 1.4), 6);
        // вдали от вихря возмущение убывает как 1/r
        var u1 = v.Velocity(new Vec2(0, 100)) - new Vec2(qf[1], qf[2]);
        var u2 = v.Velocity(new Vec2(0, 200)) - new Vec2(qf[1], qf[2]);
        Assert.Equal(2, u1.Length / u2.Length, 1);
        // без циркуляции — набегающий поток
        v.Circulation = 0;
        v.State(new Vec2(3, 8), qf, q);
        for (int k = 0; k < 4; k++) Assert.Equal(qf[k], q[k]);
    }

    /// <summary>Cl на сетке с близкой внешней границей: с поправкой ближе к результату на далёкой границе.</summary>
    [Fact]
    public void FarfieldVortex_NearBoundary_ClCloserToFarBoundary()
    {
        double Cl(double distance, bool vortex)
        {
            var p = CaseTemplates.Find("subsonic")!.Create();
            p.Structured.SurfacePoints = 80; p.Structured.NormalLayers = 24; p.Structured.WakePoints = 12;
            p.Structured.FarfieldDistance = distance;
            p.Setup.Methods.FarfieldVortex = vortex;
            p.PrepareMesh();
            var f = new FvSolver(p.Mesh!, p.Setup);
            f.Run(250);
            Assert.Equal(vortex, f.FarfieldVortexActive);
            if (vortex) Assert.True(f.FarfieldCirculation > 0);
            return f.Forces().Cl;
        }
        double far = Cl(60, true), nearOff = Cl(4, false), nearOn = Cl(4, true);
        output.WriteLine($"граница 60c: {far:F4}; 4c без поправки {nearOff:F4}, с поправкой {nearOn:F4}");
        Assert.True(Math.Abs(nearOn - far) < 0.5 * Math.Abs(nearOff - far));
    }

    [Fact]
    public void FarfieldVortex_InactiveForBuoyancyAndMotion()
    {
        // этап 31: несжимаемый решатель тоже с поправкой, кроме расчёта с плавучестью
        var p = CaseTemplates.Find("cylinder")!.Create();
        p.PrepareMesh();
        Assert.True(new FvSolver(p.Mesh!, p.Setup).FarfieldVortexActive);
        p.Setup.EnergyEquation = true; p.Setup.Buoyancy = true; p.Setup.Material.ThermalExpansion = 3e-3;
        Assert.False(new FvSolver(p.Mesh!, p.Setup).FarfieldVortexActive);
        var q = Cases.Structured("pitching", 60, 20, 10);
        Assert.False(new FvSolver(q.Mesh!, q.Setup).FarfieldVortexActive);
    }

    [Fact]
    public void Templates_SstKrylovLimitAndViscousFlap()
    {
        Assert.Equal(15, CaseTemplates.Find("rans-sst")!.Create().Setup.Controls.GmresMaxIterations);
        Assert.Equal(30, CaseTemplates.Find("rans-sa")!.Create().Setup.Controls.GmresMaxIterations);
        var p = CaseTemplates.Find("flap1-sa")!.Create();
        Assert.Equal(MeshKind.Hybrid, p.MeshKind);
        Assert.Equal(ViscousModel.SpalartAllmaras, p.Setup.Viscous);
        Assert.Equal(2, p.Bodies.Count);
        Assert.Empty(p.Setup.Validate(p.Setup.Boundaries.Select(b => b.Zone)));
    }

    /// <summary>Вязкий щелевой закрылок сходится по силам; Cl ниже невязкого (3.25).</summary>
    [SlowFact]
    public void Flap1Sa_ConvergesByForces()
    {
        var p = CaseTemplates.Find("flap1-sa")!.Create();
        p.PrepareMesh();
        var f = new FvSolver(p.Mesh!, p.Setup);
        bool ok = f.Run(p.IterationsToRun);
        var fc = f.Forces();
        output.WriteLine($"Cl = {fc.Cl:F4}, Cd = {fc.Cd:F5}, итераций {f.Iteration}, останов {f.StopReason}");
        Assert.True(ok);
        Assert.InRange(fc.Cl, 2.4, 3.0);
    }
}
