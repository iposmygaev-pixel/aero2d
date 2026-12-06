using System.Numerics;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Движение тела (качание и вертикальные колебания) в подвижной системе координат.</summary>
public class MotionTests(ITestOutputHelper output)
{
    /// <summary>
    /// Область без тела, вся граница — дальнее поле, система координат качается и колеблется.
    /// Точное решение: однородный поток, неподвижный в инерциальной системе, то есть в базисе тела повёрнутый
    /// на угол качания. Проверяет преобразование потоков, источник −Ω×ρu и дальнее поле в подвижной системе.
    /// </summary>
    [Fact]
    public void UniformFlow_IsPreservedInMovingFrame()
    {
        var mesh = StructuredGenerator.Rectangle(new Vec2(-3, -3), new Vec2(3, 3), 24, 24, 1, "farfield", "farfield", "farfield", "farfield", null);
        var s = new FlowSetup();
        s.Boundaries.Add(new BoundaryCondition { Zone = "farfield", Type = BcType.PressureFarfield, Mach = 0.5, FlowAngleDeg = 0 });
        s.Unsteady.Enabled = true; s.Unsteady.TimeStep = 0.0005; s.Unsteady.InnerIterations = 30; s.Unsteady.InnerTolerance = 1e-6;
        s.Motion.Enabled = true; s.Motion.PitchAmplitudeDeg = 6; s.Motion.Frequency = 25; s.Motion.Pivot = new Vec2(0.4, -0.2);
        s.Motion.PlungeAmplitude = 0.05;
        var f = new FvSolver(mesh, s);
        double uInf = 0.5 * Math.Sqrt(1.4 * 287.058 * 288.15);
        double worst = 0;
        for (int n = 0; n < 20; n++)
        {
            f.AdvanceTime();
            var u = f.Frame.ToBody(new Vec2(uInf, 0));
            for (int c = 0; c < mesh.CellCount; c++)
                worst = Math.Max(worst, (f.Velocity(c) - u).Length / uInf);
        }
        output.WriteLine($"угол {f.MotionHistory[^1].AlphaDeg:F3}°, наибольшее отклонение скорости {worst:E2} от U∞");
        Assert.True(f.FrameActive);
        Assert.InRange(Math.Abs(f.MotionHistory[^1].AlphaDeg), 1, 6);
        Assert.True(worst < 2e-3, $"Однородный поток не сохраняется: {worst:E2}");
    }

    /// <summary>
    /// Качание NACA 0012 (M = 0.5, θ₀ = 2°, k = 0.1): Cl растёт с углом, отстаёт по фазе (петля гистерезиса),
    /// средний Cl близок к стационарному.
    /// </summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void PitchingAirfoil_LiftFollowsAngleWithLag()
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Structured.SurfacePoints = 80; p.Structured.NormalLayers = 24; p.Structured.WakePoints = 16;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var f = new FvSolver(p.Mesh, p.Setup);
        f.Run(250);
        double cl0 = f.Forces().Cl;
        var m = p.Setup.Motion;
        m.Enabled = true; m.PitchAmplitudeDeg = 2;
        m.Frequency = MotionSettings.FrequencyFor(0.1, 1, p.Setup.Reference.Velocity);
        int perPeriod = 24;
        p.Setup.Unsteady.Enabled = true; p.Setup.Unsteady.TimeStep = 1 / (m.Frequency * perPeriod);
        p.Setup.Unsteady.InnerIterations = 15;
        f.RunUnsteady(2 * perPeriod);
        var h = f.TimeHistory.Skip(perPeriod).ToList();
        var a = f.MotionHistory.Skip(perPeriod).Select(x => x.AlphaDeg).ToList();
        var cl = h.Select(x => x.Forces.Cl).ToList();
        output.WriteLine($"Cl стационарный {cl0:F4}; за второй период Cl от {cl.Min():F4} до {cl.Max():F4}");
        Assert.True(cl.Max() > cl0 + 0.1 && cl.Min() < cl0 - 0.1, "Cl должен колебаться с углом");
        // гармоники: фаза Cl относительно α
        var (ampA, phA) = Harmonic(a, perPeriod);
        var (ampC, phC) = Harmonic(cl, perPeriod);
        double lag = (phA - phC) * 180 / Math.PI;
        output.WriteLine($"амплитуда α {ampA:F3}°, Cl {ampC:F4}; dCl/dα = {ampC / (ampA * Math.PI / 180):F2} 1/рад; запаздывание {lag:F1}°");
        Assert.InRange(ampA, 1.95, 2.05);
        Assert.InRange(Math.Abs(cl.Average() - cl0), 0, 0.02);
        Assert.InRange(lag, 0.5, 25);
    }

    /// <summary>Первая гармоника ряда на целом числе периодов: амплитуда и фаза (sin).</summary>
    internal static (double Amp, double Phase) Harmonic(IReadOnlyList<double> y, int perPeriod)
    {
        double a = 0, b = 0; int n = y.Count;
        for (int i = 0; i < n; i++)
        {
            double t = 2 * Math.PI * (i + 1) / perPeriod; // значения записаны в конце шага
            a += y[i] * Math.Sin(t); b += y[i] * Math.Cos(t);
        }
        a *= 2.0 / n; b *= 2.0 / n;
        return (Math.Sqrt(a * a + b * b), Math.Atan2(b, a));
    }

    /// <summary>
    /// Качание NACA 0012 вокруг четверти хорды, M = 0.3, k = 0.1 и 0.2: амплитуда и фаза Cl по сравнению
    /// с теорией Теодорсена (с поправкой Прандтля–Глауэрта и наклоном dCl/dα, полученным самим решателем).
    /// </summary>
    [SlowFact]
    public void PitchingAirfoil_MatchesTheodorsen()
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Structured.SurfacePoints = 120; p.Structured.NormalLayers = 40; p.Structured.WakePoints = 24;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        foreach (var bc in p.Setup.Boundaries.Where(b => b.Type == BcType.PressureFarfield)) { bc.Mach = 0.3; bc.FlowAngleDeg = 0; }
        p.UpdateReference();
        var s0 = new FvSolver(p.Mesh, p.Setup); s0.Run(300);
        // наклон кривой подъёмной силы решателя
        foreach (var bc in p.Setup.Boundaries.Where(b => b.Type == BcType.PressureFarfield)) bc.FlowAngleDeg = 1;
        p.UpdateReference();
        var s1 = new FvSolver(p.Mesh, p.Setup); s1.Run(300);
        double clAlpha = s1.Forces().Cl / (Math.PI / 180);
        foreach (var bc in p.Setup.Boundaries.Where(b => b.Type == BcType.PressureFarfield)) bc.FlowAngleDeg = 0;
        p.UpdateReference();
        output.WriteLine($"dCl/dα = {clAlpha:F3} 1/рад (2π/β = {2 * Math.PI / Math.Sqrt(1 - 0.09):F3})");
        foreach (double k in new[] { 0.1, 0.2 })
        {
            var m = p.Setup.Motion;
            m.Enabled = true; m.PitchAmplitudeDeg = 1; m.Pivot = new Vec2(0.25, 0);
            m.Frequency = MotionSettings.FrequencyFor(k, 1, p.Setup.Reference.Velocity);
            int perPeriod = 48;
            p.Setup.Unsteady.Enabled = true; p.Setup.Unsteady.TimeStep = 1 / (m.Frequency * perPeriod);
            p.Setup.Unsteady.InnerIterations = 25; p.Setup.Unsteady.InnerTolerance = 1e-4;
            var f = new FvSolver(p.Mesh, p.Setup);
            f.ImportState(s0.ExportState());
            f.RunUnsteady(3 * perPeriod);
            var cl = f.TimeHistory.Skip(2 * perPeriod).Select(x => x.Forces.Cl).ToList();
            var (amp, ph) = Harmonic(cl, perPeriod);
            var th = Theodorsen(k);
            // Cl/α₀: некруговая часть π(ik − k²/2) и круговая 2π·C(k)(1 + ik); круговая масштабируется наклоном решателя
            var ratio = th.Circ * (clAlpha / (2 * Math.PI)) + th.NonCirc;
            double ampTh = ratio.Magnitude * Math.PI / 180, phTh = ratio.Phase;
            output.WriteLine($"k = {k}: амплитуда Cl {amp:F4} (теория {ampTh:F4}), фаза {ph * 180 / Math.PI:F1}° (теория {phTh * 180 / Math.PI:F1}°)");
            Assert.InRange(amp / ampTh, 0.88, 1.12);
            Assert.InRange((ph - phTh) * 180 / Math.PI, -6, 6);
        }
    }

    /// <summary>Передаточная функция Теодорсена для качания вокруг четверти хорды: Cl/α₀ = круговая + некруговая части.</summary>
    internal static (Complex Circ, Complex NonCirc) Theodorsen(double k)
    {
        Complex H(int n) => new(BesselJ(n, k), -BesselY(n, k)); // H⁽²⁾ₙ = Jₙ − iYₙ
        var C = H(1) / (H(1) + Complex.ImaginaryOne * H(0));
        var circ = 2 * Math.PI * C * (1 + Complex.ImaginaryOne * k);
        var non = Math.PI * (Complex.ImaginaryOne * k - k * k / 2);
        return (circ, non);
    }

    /// <summary>Jₙ(x) = (1/π)∫₀^π cos(nτ − x sin τ) dτ.</summary>
    internal static double BesselJ(int n, double x)
    {
        int m = 2000; double s = 0;
        for (int i = 0; i <= m; i++)
        {
            double t = Math.PI * i / m, w = i == 0 || i == m ? 0.5 : 1;
            s += w * Math.Cos(n * t - x * Math.Sin(t));
        }
        return s / m;
    }

    /// <summary>Yₙ(x) = (1/π)∫₀^π sin(x sin τ − nτ) dτ − (1/π)∫₀^∞ (e^{nt} + (−1)ⁿe^{−nt}) e^{−x sh t} dt.</summary>
    internal static double BesselY(int n, double x)
    {
        int m = 2000; double s1 = 0;
        for (int i = 0; i <= m; i++)
        {
            double t = Math.PI * i / m, w = i == 0 || i == m ? 0.5 : 1;
            s1 += w * Math.Sin(x * Math.Sin(t) - n * t);
        }
        s1 /= m;
        double tMax = Math.Asinh(60 / x) + 1, s2 = 0; int m2 = 200000;
        double dt = tMax / m2;
        for (int i = 0; i <= m2; i++)
        {
            double t = i * dt, w = i == 0 || i == m2 ? 0.5 : 1;
            s2 += w * (Math.Exp(n * t) + (n % 2 == 0 ? 1 : -1) * Math.Exp(-n * t)) * Math.Exp(-x * Math.Sinh(t));
        }
        return s1 - s2 * dt / Math.PI;
    }

    [Fact]
    public void Harmonic_RecoversAmplitudeAndPhase()
    {
        double w = 2 * Math.PI * 3;
        var t = Enumerable.Range(0, 200).Select(i => 0.013 + i * 0.0021).ToList();
        var y = t.Select(x => 0.4 + 0.25 * Math.Sin(w * x - 0.3)).ToList();
        var (mean, amp, ph) = Aero2D.Core.Post.TimeSeries.Harmonic(t, y, w);
        Assert.Equal(0.4, mean, 3); Assert.Equal(0.25, amp, 3); Assert.Equal(-0.3, ph, 2);
    }

    [Fact]
    public void MotionSettings_RoundTripInProjectFile()
    {
        var p = new Project();
        p.Setup.Motion.Enabled = true; p.Setup.Motion.Pivot = new Vec2(0.3, 0.05); p.Setup.Motion.PlungeAmplitude = 0.02;
        var path = Path.Combine(Path.GetTempPath(), $"a2d-motion-{Guid.NewGuid():N}.a2d");
        try
        {
            CaseIO.Save(path, p);
            var q = CaseIO.Load(path);
            Assert.True(q.Setup.Motion.Enabled);
            Assert.Equal(new Vec2(0.3, 0.05), q.Setup.Motion.Pivot);
            Assert.Equal(0.02, q.Setup.Motion.PlungeAmplitude);
        }
        finally { File.Delete(path); }
    }

    [Fact]
    public void Bessel_KnownValues()
    {
        Assert.Equal(0.7651976866, BesselJ(0, 1), 8);
        Assert.Equal(0.4400505857, BesselJ(1, 1), 8);
        Assert.Equal(0.0882569642, BesselY(0, 1), 6);
        Assert.Equal(-0.7812128213, BesselY(1, 1), 6);
        // C(k) при k = 0.1: F ≈ 0.832, G ≈ −0.172
        var c = Theodorsen(0.1).Circ / (2 * Math.PI * (1 + Complex.ImaginaryOne * 0.1));
        Assert.InRange(c.Real, 0.825, 0.840);
        Assert.InRange(c.Imaginary, -0.180, -0.165);
    }
}
