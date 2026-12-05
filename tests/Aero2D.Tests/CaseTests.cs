using Aero2D.Core.Case;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

public class CaseTests
{
    [Fact]
    public void SaveLoadRoundTrip()
    {
        var p = new Project { MeshKind = MeshKind.Triangular };
        p.Unstructured.SurfacePoints = 80; p.Unstructured.FarfieldRadius = 8;
        p.Bodies[0].AngleDeg = 3; p.Bodies[0].Chord = 2;
        p.Mesh = p.BuildMesh();
        p.SyncBoundaries(); p.UpdateReference();
        p.Setup.Bc("farfield")!.Mach = 0.3;
        var s = new FvSolver(p.Mesh, p.Setup); s.Initialize();
        for (int i = 0; i < 5; i++) s.Iterate();
        p.Solver = s;
        string f = Path.Combine(Path.GetTempPath(), "aero2d_case_test.a2d");
        CaseIO.Save(f, p);
        var q = CaseIO.Load(f);
        Assert.Equal(p.Mesh.CellCount, q.Mesh!.CellCount);
        Assert.Equal(p.Mesh.FaceCount, q.Mesh.FaceCount);
        Assert.Equal(p.Mesh.Zones.Count, q.Mesh.Zones.Count);
        Assert.Equal(0.3, q.Setup.Bc("farfield")!.Mach);
        Assert.Equal(p.Setup.Boundaries.Count, q.Setup.Boundaries.Count);
        Assert.Equal(3, q.Bodies[0].AngleDeg);
        Assert.NotNull(q.Solver);
        Assert.Equal(s.W, q.Solver!.W);
        var vtk = Path.ChangeExtension(f, ".vtk");
        Fields.ExportVtk(vtk, q.Mesh, q.Solver);
        Assert.True(new FileInfo(vtk).Length > 1000);
        var bounds = q.Mesh.Bounds();
        File.Delete(f); File.Delete(vtk);
    }

    [Fact]
    public void BodyTransformKeepsLeadingEdgeAtOffset()
    {
        var b = new BodySpec { Chord = 2, OffsetX = 1, OffsetY = 0.5 };
        var pl = b.Build();
        var (mn, mx) = pl.Bounds();
        Assert.InRange(mn.X, 0.99, 1.01);
        Assert.InRange(mx.X, 2.99, 3.01);
        Assert.True(pl.SignedArea > 0);
    }

    [Fact]
    public void ChannelMeshBuilds()
    {
        var p = new Project { MeshKind = MeshKind.Channel };
        p.Channel.Nx = 40; p.Channel.Ny = 15;
        p.Mesh = p.BuildMesh();
        Assert.Equal(600, p.Mesh.CellCount);
        p.SyncBoundaries();
        Assert.Contains(p.Setup.Boundaries, bc => bc.Zone == "inlet");
    }
}
