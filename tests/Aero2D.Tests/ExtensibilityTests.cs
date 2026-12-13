using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

[CollectionDefinition("Registries", DisableParallelization = true)]
public class RegistriesCollection { }

/// <summary>Проверка, что компоненты решателя подключаются через реестры без изменения ядра.</summary>
[Collection("Registries")]
public class ExtensibilityTests
{
    private sealed class CountingIntegrator : ITimeIntegrator
    {
        public static int Steps;
        private readonly RungeKuttaIntegrator _inner = new();
        public void Step(FvSolver s, bool secondOrder) { Steps++; _inner.Step(s, secondOrder); }
    }

    private sealed class CountingWall(IBoundaryHandler inner) : IBoundaryHandler
    {
        public static int Calls;
        public BoundaryCondition Condition => inner.Condition;
        public bool Impermeable => inner.Impermeable;
        public bool HasViscousFlux => inner.HasViscousFlux;
        public bool Adiabatic => inner.Adiabatic;
        public bool IsWall => inner.IsWall;
        public bool IsNoSlipWall => inner.IsNoSlipWall;
        public void State(Vec2 n, ReadOnlySpan<double> qi, Span<double> qb) { Calls++; inner.State(n, qi, qb); }
    }

    [Fact]
    public void CustomIntegratorAndBoundaryArePluggedIn()
    {
        var p = new Project { MeshKind = MeshKind.Triangular };
        p.Unstructured.SurfacePoints = 60; p.Unstructured.FarfieldRadius = 6;
        p.Mesh = p.BuildMesh();
        p.SyncBoundaries(); p.UpdateReference();
        p.Setup.Controls.TimeScheme = TimeScheme.ExplicitRungeKutta;
        p.Setup.Controls.Cfl = 1;
        TimeIntegrators.Register(TimeScheme.ExplicitRungeKutta, () => new CountingIntegrator());
        BoundaryHandlers.Register(BcType.Wall, (bc, ctx) => new CountingWall(new WallBoundary(bc, ctx)));
        try
        {
            CountingIntegrator.Steps = 0; CountingWall.Calls = 0;
            var s = new FvSolver(p.Mesh!, p.Setup);
            Assert.IsType<CountingIntegrator>(s.Integrator);
            for (int i = 0; i < 3; i++) s.Iterate();
            Assert.Equal(3, CountingIntegrator.Steps);
            Assert.True(CountingWall.Calls > 0);
            Assert.All(s.W, w => Assert.False(double.IsNaN(w)));
        }
        finally
        {
            TimeIntegrators.Register(TimeScheme.ExplicitRungeKutta, () => new RungeKuttaIntegrator());
            BoundaryHandlers.Register(BcType.Wall, (bc, ctx) => new WallBoundary(bc, ctx));
        }
    }
}
