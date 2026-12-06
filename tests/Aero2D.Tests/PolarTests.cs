using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

public class PolarTests(ITestOutputHelper output)
{
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void Polar_SymmetricAirfoil_IsAntisymmetricAndLinear()
    {
        var p = new Project { MeshKind = MeshKind.OGrid };
        p.Structured.SurfacePoints = 120; p.Structured.NormalLayers = 40; p.Structured.FarfieldDistance = 15;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var ps = new PolarSettings { AlphaStart = -2, AlphaEnd = 4, AlphaStep = 2, IterationsPerPoint = 300, ForceTolerance = 1e-3 };
        var pts = PolarSweep.Run(p, ps);
        output.WriteLine(PolarSweep.Report(pts));
        Assert.Equal(4, pts.Count);
        Assert.All(pts, pt => Assert.True(pt.Converged, $"α={pt.Alpha} не сошлась"));
        Assert.InRange(pts[1].Cl, -0.005, 0.005);                       // α = 0
        Assert.InRange(pts[0].Cl / -pts[2].Cl, 0.98, 1.02);              // Cl(−2) = −Cl(2)
        Assert.InRange(pts[3].Cl / pts[2].Cl, 1.9, 2.1);                 // линейность до 4°
        // продолжение по углу: следующие точки сходятся быстрее первой
        Assert.True(pts.Skip(1).Max(pt => pt.Iterations) < pts[0].Iterations);
        // поляра сохраняется в проекте
        string f = Path.Combine(Path.GetTempPath(), "aero2d_polar_test.a2d");
        CaseIO.Save(f, p);
        var q = CaseIO.Load(f);
        File.Delete(f);
        Assert.Equal(pts.Select(x => x.Cl), q.Polar.Select(x => x.Cl));
    }
}
