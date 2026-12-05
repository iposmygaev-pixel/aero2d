using Aero2D.Core.Geometry;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

public class PanelTests
{
    [Fact]
    public void Symmetric_ZeroLift_StagnationCp1()
    {
        var r = new PanelMethod(Airfoils.Naca("0012", 150), 160).Solve(new PanelSettings { AlphaDeg = 0 });
        Assert.InRange(r.Cl, -1e-6, 1e-6);
        Assert.InRange(r.Surface.Max(p => p.Cp), 0.99, 1.001);
    }

    [Theory]
    [InlineData("0012", 4, 0.48, 0.49)]   // невязкий эталон ≈ 0.483
    [InlineData("2412", 0, 0.25, 0.27)]   // ≈ 0.26
    public void Lift_MatchesInviscidReference(string code, double a, double lo, double hi)
    {
        var r = new PanelMethod(Airfoils.Naca(code, 150), 160).Solve(new PanelSettings { AlphaDeg = a });
        Assert.InRange(r.Cl, lo, hi);
    }

    [Fact]
    public void Cambered_HasNoseDownMoment()
    {
        var r = new PanelMethod(Airfoils.Naca("2412", 150), 160).Solve(new PanelSettings { AlphaDeg = 2 });
        Assert.InRange(r.Cm, -0.07, -0.04);
    }

    [Fact]
    public void ViscousDrag_Naca0012_Re3e6()
    {
        var r = new PanelMethod(Airfoils.Naca("0012", 150), 160).Solve(new PanelSettings { AlphaDeg = 0, Reynolds = 3e6 });
        Assert.InRange(r.Cd, 0.0050, 0.0070); // эксперимент Abbott & von Doenhoff ≈ 0.0058
        Assert.InRange(r.XTransitionUpper, 0.2, 0.6);
    }

    [Fact]
    public void FieldVelocity_TendsToFreestream()
    {
        var pm = new PanelMethod(Airfoils.Naca("0012", 150), 160);
        pm.Solve(new PanelSettings { AlphaDeg = 0 });
        var v = pm.Velocity(new Vec2(-20, 0.3));
        Assert.InRange(v.X, 0.99, 1.01);
    }
}
