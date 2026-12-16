using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

public class SolverTests
{
    internal static Mesh2D FlatPlateMesh(int nx, int ny, double H, double g, out int nx0)
    {
        var xs = new List<double>(); nx0 = 12;
        for (int i = 0; i <= nx0; i++) xs.Add(-0.3 * Math.Pow(1 - (double)i / nx0, 1.5));
        for (int i = 1; i <= nx; i++) xs.Add(Math.Pow((double)i / nx, 1.7));
        var ys = new List<double> { 0 }; double h = H * (g - 1) / (Math.Pow(g, ny) - 1);
        for (int j = 0; j < ny; j++) { ys.Add(ys[^1] + h); h *= g; }
        int NX = xs.Count, NY = ys.Count, n0 = nx0;
        var nodes = new List<Vec2>(); foreach (var y in ys) foreach (var x in xs) nodes.Add(new Vec2(x, y));
        var cells = new List<int[]>();
        for (int j = 0; j < NY - 1; j++) for (int i = 0; i < NX - 1; i++) cells.Add(new[] { j * NX + i, j * NX + i + 1, (j + 1) * NX + i + 1, (j + 1) * NX + i });
        return new Mesh2D(nodes, cells, (a, b) =>
        {
            int ia = a % NX, ja = a / NX, ib = b % NX, jb = b / NX;
            if (ia == 0 && ib == 0) return "inlet"; if (ia == NX - 1 && ib == NX - 1) return "outlet";
            if (ja == 0 && jb == 0) return Math.Min(ia, ib) >= n0 ? "plate" : "sym"; return "top";
        });
    }

    [Fact]
    public void UniformFlow_IsPreservedExactly()
    {
        var m = UnstructuredGenerator.Generate(Array.Empty<BodyDef>(), new UnstructuredMeshSettings { FarfieldRadius = 5, FarfieldPoints = 40, MaxCellSize = 1 });
        var s = new FlowSetup();
        s.Boundaries.Add(new BoundaryCondition { Zone = "farfield", Type = BcType.PressureFarfield, Mach = 0.7, FlowAngleDeg = 10 });
        var solver = new FvSolver(m, s);
        for (int i = 0; i < 3; i++) solver.Iterate();
        var v0 = solver.Velocity(0);
        for (int c = 0; c < m.CellCount; c++) Assert.True((solver.Velocity(c) - v0).Length < 1e-9);
    }

    [Fact]
    public void Poiseuille_Incompressible()
    {
        var m = StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(10, 1), 60, 20);
        var s = new FlowSetup { Solver = SolverKind.PressureBasedIncompressible, Viscous = ViscousModel.Laminar };
        s.Material.Density = 1; s.Material.Viscosity = 0.05; s.Material.ViscosityLaw = ViscosityLaw.Constant;
        s.Boundaries.Add(new BoundaryCondition { Zone = "inlet", Type = BcType.VelocityInlet, Velocity = 1 });
        s.Boundaries.Add(new BoundaryCondition { Zone = "outlet", Type = BcType.PressureOutlet, Pressure = 0 });
        s.Boundaries.Add(new BoundaryCondition { Zone = "top", Type = BcType.Wall });
        s.Boundaries.Add(new BoundaryCondition { Zone = "bottom", Type = BcType.Wall });
        s.Controls.CflMax = 1e4; s.Controls.CflRamp = 1.3; s.Controls.FirstOrderIterations = 10;
        var solver = new FvSolver(m, s);
        Assert.True(solver.Run(200));
        double umax = Enumerable.Range(0, m.CellCount).Where(c => Math.Abs(m.CellCenter[c].X - 8.0) < 0.09).Max(c => solver.Velocity(c).X);
        Assert.InRange(umax, 1.47, 1.51); // точный максимум 1.5 (на сетке — центр ячейки чуть ниже)
    }

    [Theory]
    [InlineData(SolverKind.PressureBasedIncompressible)]
    [InlineData(SolverKind.DensityBased)]
    public void Blasius_LaminarFlatPlate(SolverKind kind)
    {
        var m = FlatPlateMesh(80, 50, 0.5, 1.14, out _);
        bool comp = kind == SolverKind.DensityBased;
        double Re = 1e5, U = comp ? 0.2 * Math.Sqrt(1.4 * 287.05 * 288.15) : 1;
        var s = new FlowSetup { Solver = kind, Viscous = ViscousModel.Laminar };
        s.Material.ViscosityLaw = ViscosityLaw.Constant;
        if (comp) s.Material.Viscosity = 1.225 * U / Re; else { s.Material.Density = 1; s.Material.Viscosity = U / Re; }
        var inl = new BoundaryCondition { Zone = "inlet", Type = BcType.VelocityInlet, Velocity = U };
        s.Boundaries.Add(inl);
        double pOut = comp ? 101325 : 0;
        s.Boundaries.Add(new BoundaryCondition { Zone = "outlet", Type = BcType.PressureOutlet, Pressure = pOut });
        s.Boundaries.Add(new BoundaryCondition { Zone = "top", Type = BcType.PressureOutlet, Pressure = pOut });
        s.Boundaries.Add(new BoundaryCondition { Zone = "sym", Type = BcType.Symmetry });
        s.Boundaries.Add(new BoundaryCondition { Zone = "plate", Type = BcType.Wall });
        s.ComputeReferenceFrom(inl);
        s.Controls.CflMax = 1e4; s.Controls.CflRamp = 1.25; s.Controls.FirstOrderIterations = 20;
        s.Methods.VenkatK = 20;
        var solver = new FvSolver(m, s);
        solver.Run(150);
        double q = 0.5 * solver.Density(0) * U * U;
        foreach (var f in m.ZoneFaces(m.FindZone("plate")!.Id))
        {
            double x = m.FaceCenter[f].X;
            if (x < 0.2 || x > 0.9) continue;
            double cf = solver.WallShear(f).TauW / q;
            Assert.InRange(cf / (0.664 / Math.Sqrt(Re * x)), 0.97, 1.03);
        }
    }

    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void Euler_Naca0012_SubsonicLift()
    {
        var foil = Airfoils.Naca("0012", 120);
        var m = UnstructuredGenerator.Generate(new[] { new BodyDef { Shape = foil } },
            new UnstructuredMeshSettings { FarfieldRadius = 20, SurfacePoints = 140, FarfieldPoints = 50, MaxCellSize = 2.5 });
        var s = new FlowSetup { Solver = SolverKind.DensityBased, Viscous = ViscousModel.Inviscid };
        var ff = new BoundaryCondition { Zone = "farfield", Type = BcType.PressureFarfield, Mach = 0.5, FlowAngleDeg = 2 };
        s.Boundaries.Add(ff); s.Boundaries.Add(new BoundaryCondition { Zone = "wall", Type = BcType.Wall });
        s.ComputeReferenceFrom(ff);
        s.Controls.CflMax = 200; s.Controls.CflRamp = 1.2; s.Controls.FirstOrderIterations = 20; s.Methods.VenkatK = 20;
        var solver = new FvSolver(m, s);
        solver.Run(120);
        var f = solver.ForceHistory[^1];
        // Прандтль–Глауэрт: Cl ≈ 2π·α·1.1/√(1−M²) ≈ 0.28; невязкое сопротивление ≈ 0
        Assert.InRange(f.Cl, 0.25, 0.30);
        Assert.InRange(f.Cd, -0.003, 0.004);
    }
}
