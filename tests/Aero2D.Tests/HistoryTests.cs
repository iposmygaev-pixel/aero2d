using Aero2D.Core.Case;
using Xunit;

namespace Aero2D.Tests;

public class HistoryTests
{
    [Fact]
    public void UndoRedo_RestoresParametersAndKeepsMesh()
    {
        var p = new Project();
        p.MeshKind = MeshKind.OGrid; p.Structured.SurfacePoints = 40; p.Structured.NormalLayers = 10;
        p.Mesh = p.BuildMesh();
        var h = new ProjectHistory();
        h.Reset(p);
        Assert.False(h.IsDirty(p));

        p.Setup.Boundaries[0].Mach = 0.7; h.Commit(p);
        p.Bodies[0].NacaCode = "2412";          // правка без явной фиксации тоже отменяется
        Assert.True(h.IsDirty(p));

        p.Optimization = new Aero2D.Core.Design.OptimizationResult();
        p.HighLiftOptimization = new Aero2D.Core.Design.HighLiftOptimizationResult();
        var u1 = h.Undo(p)!;
        Assert.Equal("0012", u1.Bodies[0].NacaCode);
        // результаты сеанса переходят в восстановленный проект
        Assert.Same(p.Optimization, u1.Optimization);
        Assert.Same(p.HighLiftOptimization, u1.HighLiftOptimization);
        Assert.Equal(0.7, u1.Setup.Boundaries[0].Mach);
        Assert.Same(p.Mesh, u1.Mesh);

        var u2 = h.Undo(u1)!;
        Assert.Equal(0.5, u2.Setup.Boundaries[0].Mach);
        Assert.False(h.IsDirty(u2));
        Assert.Null(h.Undo(u2));

        var r = h.Redo(u2)!;
        r = h.Redo(r)!;
        Assert.Equal("2412", r.Bodies[0].NacaCode);
        Assert.Null(h.Redo(r));

        // новая правка после отмены сбрасывает повтор
        var b = h.Undo(r)!;
        b.IterationsToRun = 7; h.Commit(b);
        Assert.False(h.CanRedo);
    }

    [Fact]
    public void MarkSaved_ClearsDirtyFlag()
    {
        var p = new Project();
        var h = new ProjectHistory();
        h.Reset(p);
        p.Name = "x";
        Assert.True(h.IsDirty(p));
        h.MarkSaved(p);
        Assert.False(h.IsDirty(p));
        Assert.True(h.CanUndo);
    }
}
