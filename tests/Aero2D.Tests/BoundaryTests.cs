using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Граничные условия: подвижная стенка, вход по полному давлению, сверхзвуковой вход.</summary>
public class BoundaryTests(ITestOutputHelper output)
{
    /// <summary>
    /// Каверна с подвижной крышкой, Re = 100: профиль u на вертикальной оси и v на горизонтальной
    /// сравниваются с Ghia, Ghia &amp; Shin (1982), J. Comput. Phys. 48, 387–411 (сетка 129×129).
    /// </summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void LidDrivenCavity_Re100_MatchesGhia()
    {
        var p = CaseTemplates.Cavity(100, 64);
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        var f = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(f.Run(800), "Расчёт не сошёлся");
        var m = p.Mesh;
        int Near(double x, double y) => Enumerable.Range(0, m.CellCount).MinBy(c => (m.CellCenter[c] - new Vec2(x, y)).LengthSq);
        // линейная интерполяция по двум соседним ячейкам вдоль линии
        double U(double y) { double h = 1.0 / 64; int a = Near(0.5 - h / 2, y), b = Near(0.5 + h / 2, y); return 0.5 * (f.Velocity(a).X + f.Velocity(b).X); }
        double V(double x) { double h = 1.0 / 64; int a = Near(x, 0.5 - h / 2), b = Near(x, 0.5 + h / 2); return 0.5 * (f.Velocity(a).Y + f.Velocity(b).Y); }
        (double, double)[] ghiaU = { (0.9531, 0.68717), (0.8516, 0.23151), (0.7344, 0.00332), (0.6172, -0.13641), (0.5, -0.20581), (0.4531, -0.21090), (0.2813, -0.15662), (0.1719, -0.10150), (0.1016, -0.06434), (0.0625, -0.04192) };
        (double, double)[] ghiaV = { (0.0625, 0.09233), (0.1563, 0.16077), (0.2344, 0.17527), (0.5, 0.05454), (0.8047, -0.24533), (0.8594, -0.22445), (0.9063, -0.16914), (0.9453, -0.10313) };
        double eu = 0, ev = 0;
        foreach (var (y, g) in ghiaU) { double u = InterpLine(U, y); eu = Math.Max(eu, Math.Abs(u - g)); output.WriteLine($"y = {y:F4}: u = {u:F4} (Ghia {g:F4})"); }
        foreach (var (x, g) in ghiaV) { double v = InterpLine(V, x); ev = Math.Max(ev, Math.Abs(v - g)); output.WriteLine($"x = {x:F4}: v = {v:F4} (Ghia {g:F4})"); }
        output.WriteLine($"макс. отклонение: u {eu:F4}, v {ev:F4}; итераций {f.Iteration}");
        Assert.InRange(eu, 0, 0.025);
        Assert.InRange(ev, 0, 0.025);
    }

    /// <summary>Значение в точке s по центрам ячеек (шаг 1/64): линейная интерполяция между соседними центрами.</summary>
    private static double InterpLine(Func<double, double> at, double s)
    {
        double h = 1.0 / 64;
        double i = Math.Clamp((s - h / 2) / h, 0, 62.999);
        int k = (int)i; double t = i - k;
        double s0 = h / 2 + k * h;
        return (1 - t) * at(s0) + t * at(s0 + h);
    }

    private static Project Channel(SolverKind solver)
    {
        var p = new Project { MeshKind = MeshKind.Channel };
        p.Channel.BumpHeight = 0; p.Channel.Nx = 45; p.Channel.Ny = 15;
        p.Setup.Solver = solver;
        p.Setup.Boundaries.Clear();
        p.Mesh = p.BuildMesh(); p.SyncBoundaries();
        return p;
    }

    /// <summary>Сжимаемый канал без бугорка: p0, T0 на входе и p на выходе дают изэнтропическое число Маха.</summary>
    [Fact]
    public void PressureInlet_Compressible_IsentropicMach()
    {
        var p = Channel(SolverKind.DensityBased);
        var inlet = p.Setup.Bc("inlet")!;
        inlet.Type = BcType.PressureInlet; inlet.TotalPressure = 101325; inlet.TotalTemperature = 300; inlet.Pressure = 0.9 * 101325;
        var outlet = p.Setup.Bc("outlet")!;
        outlet.Pressure = 0.9 * 101325; outlet.Temperature = 290;
        p.UpdateReference();
        p.Setup.ConvergenceCriterion = 1e-7;
        var f = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(f.Run(600), "Расчёт не сошёлся");
        double g = 1.4, pr = 0.9;
        double mExact = Math.Sqrt(2 / (g - 1) * (Math.Pow(pr, -(g - 1) / g) - 1));
        double tExact = 300 / (1 + 0.2 * mExact * mExact);
        int c = p.Mesh!.CellCount / 2;
        output.WriteLine($"M = {f.Mach(c):F4} (точно {mExact:F4}), T = {f.TemperatureAt(c):F2} (точно {tExact:F2}), итераций {f.Iteration}");
        Assert.InRange(f.Mach(c), mExact * 0.99, mExact * 1.01);
        Assert.InRange(f.TemperatureAt(c), tExact - 0.5, tExact + 0.5);
    }

    /// <summary>Несжимаемый канал: P0 − P = V²/2 (Бернулли).</summary>
    [Fact]
    public void PressureInlet_Incompressible_Bernoulli()
    {
        var p = Channel(SolverKind.PressureBasedIncompressible);
        p.Setup.Material.Density = 1;
        var inlet = p.Setup.Bc("inlet")!;
        inlet.Type = BcType.PressureInlet; inlet.TotalPressure = 0.5; inlet.Pressure = 0; inlet.Velocity = 1;
        p.Setup.Bc("outlet")!.Pressure = 0;
        p.Setup.ConvergenceCriterion = 1e-7;
        var f = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(f.Run(600), "Расчёт не сошёлся");
        int c = p.Mesh!.CellCount / 2;
        output.WriteLine($"u = {f.Velocity(c).X:F4}, итераций {f.Iteration}");
        Assert.InRange(f.Velocity(c).X, 0.99, 1.01);
    }

    /// <summary>
    /// Сжимаемый канал с входом по расходу: расход через выход равен заданному G·H, полная температура сохраняется,
    /// скорость совпадает с корнем уравнения G = pV/(R(T0 − V²/2cp)).
    /// </summary>
    [Fact]
    public void MassFlowInlet_Compressible_ConservesMassFlow()
    {
        var p = Channel(SolverKind.DensityBased);
        var inlet = p.Setup.Bc("inlet")!;
        inlet.Type = BcType.MassFlowInlet; inlet.MassFlux = 60; inlet.TotalTemperature = 300; inlet.Pressure = 101325;
        p.Setup.Bc("outlet")!.Pressure = 101325;
        p.UpdateReference();
        p.Setup.ConvergenceCriterion = 1e-7;
        var f = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(f.Run(600), "Расчёт не сошёлся");
        double hIn = p.Mesh!.Zones.Where(z => z.Name == "inlet").Sum(z => p.Mesh.ZoneFaces(z.Id).Sum(fc => p.Mesh.FaceLength[fc]));
        double mIn = -f.ZoneMassFlow("inlet"), mOut = f.ZoneMassFlow("outlet");
        double vx = MassFlowVelocity.Compressible(60, 101325, 300, 287.058, 1.4);
        int c = p.Mesh.CellCount / 2;
        output.WriteLine($"расход: вход {mIn:F4}, выход {mOut:F4}, задано {60 * hIn:F4} кг/(с·м); u = {f.Velocity(c).X:F3} (оценка {vx:F3}), T = {f.TemperatureAt(c):F2}");
        Assert.InRange(mIn / (60 * hIn), 0.999, 1.001);
        Assert.InRange(mOut / mIn, 0.999, 1.001);
        Assert.InRange(f.Velocity(c).X / vx, 0.98, 1.02);
    }

    /// <summary>Несжимаемый канал с входом по расходу: u = G/ρ.</summary>
    [Fact]
    public void MassFlowInlet_Incompressible_Velocity()
    {
        var p = Channel(SolverKind.PressureBasedIncompressible);
        p.Setup.Material.Density = 2;
        var inlet = p.Setup.Bc("inlet")!;
        inlet.Type = BcType.MassFlowInlet; inlet.MassFlux = 3; inlet.Pressure = 0;
        p.Setup.Bc("outlet")!.Pressure = 0;
        p.UpdateReference();
        p.Setup.ConvergenceCriterion = 1e-7;
        var f = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(f.Run(600), "Расчёт не сошёлся");
        int c = p.Mesh!.CellCount / 2;
        output.WriteLine($"u = {f.Velocity(c).X:F4}, расход выхода {f.ZoneMassFlow("outlet"):F4}, итераций {f.Iteration}");
        Assert.InRange(f.Velocity(c).X, 1.49, 1.51);
        Assert.InRange(f.ZoneMassFlow("outlet") / -f.ZoneMassFlow("inlet"), 0.999, 1.001);
    }

    [Fact]
    public void MassFlowVelocity_SatisfiesEnergyAndContinuity()
    {
        double G = 200, p = 80000, T0 = 320, R = 287.058, g = 1.4;
        double V = MassFlowVelocity.Compressible(G, p, T0, R, g);
        double T = T0 - V * V * (g - 1) / (2 * g * R);
        Assert.Equal(G, p / (R * T) * V, 8);
        Assert.Equal(0, MassFlowVelocity.Compressible(0, p, T0, R, g));
    }

    /// <summary>Сверхзвуковой вход M = 2 и выход: однородный поток сохраняется.</summary>
    [Fact]
    public void SupersonicInlet_UniformFlowPreserved()
    {
        var p = Channel(SolverKind.DensityBased);
        var inlet = p.Setup.Bc("inlet")!;
        inlet.Type = BcType.SupersonicInlet; inlet.Mach = 2; inlet.Pressure = 50000; inlet.Temperature = 250;
        p.Setup.Bc("outlet")!.Pressure = 30000; // не влияет на сверхзвуковой выход
        p.UpdateReference();
        p.Setup.ConvergenceCriterion = 1e-7;
        var f = new FvSolver(p.Mesh!, p.Setup);
        Assert.True(f.Run(300), "Расчёт не сошёлся");
        double mMin = double.MaxValue, mMax = 0;
        for (int c = 0; c < p.Mesh!.CellCount; c++) { mMin = Math.Min(mMin, f.Mach(c)); mMax = Math.Max(mMax, f.Mach(c)); }
        output.WriteLine($"M: {mMin:F5} … {mMax:F5}, итераций {f.Iteration}");
        Assert.InRange(mMin, 1.999, 2.001);
        Assert.InRange(mMax, 1.999, 2.001);
    }
}
