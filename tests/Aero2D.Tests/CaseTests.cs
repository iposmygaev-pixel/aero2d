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

    /// <summary>
    /// Ошибка этапа 11: номер итерации сохранённого решения не восстанавливался при загрузке, и продолжение
    /// сошедшегося расчёта второго порядка заново проходило итерации первого порядка (решение портилось).
    /// </summary>
    [Fact]
    public void LoadedSolution_ContinuesAtSavedIteration()
    {
        var p = CaseTemplates.Find("subsonic")!.Create();
        p.Structured.SurfacePoints = 40; p.Structured.NormalLayers = 16; p.Structured.WakePoints = 8;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        p.Setup.Controls.FirstOrderIterations = 10;
        var s = new FvSolver(p.Mesh, p.Setup); s.Initialize();
        s.Run(40);
        double cl = s.Forces().Cl;
        p.Solver = s;
        string f = Path.Combine(Path.GetTempPath(), $"aero2d_iter_{Guid.NewGuid():N}.a2d");
        try
        {
            CaseIO.Save(f, p);
            var q = CaseIO.Load(f);
            Assert.Equal(s.Iteration, q.Solver!.Iteration);
            q.Solver.Iterate();
            // второй порядок сохранён: подъёмная сила почти не меняется (в первом порядке она заметно ниже)
            Assert.Equal(cl, q.Solver.Forces().Cl, 0.02 * Math.Abs(cl));
        }
        finally { File.Delete(f); }
        Assert.Throws<ArgumentOutOfRangeException>(() => s.ImportState(s.ExportState(), -1));
    }

    /// <summary>Новые параметры методов и управления сохраняются в файле проекта.</summary>
    [Fact]
    public void SolverOptions_RoundTrip()
    {
        var p = CaseTemplates.Find("rans-sst")!.Create();
        p.Setup.Methods.SstSustainingTerms = false;
        p.Setup.Methods.FreezeLimiter = false;
        p.Setup.Controls.PreconditionerReuse = 3;
        string f = Path.Combine(Path.GetTempPath(), $"aero2d_opt_{Guid.NewGuid():N}.a2d");
        try
        {
            CaseIO.Save(f, p);
            var q = CaseIO.Load(f);
            Assert.False(q.Setup.Methods.SstSustainingTerms);
            Assert.False(q.Setup.Methods.FreezeLimiter);
            Assert.Equal(3, q.Setup.Controls.PreconditionerReuse);
            Assert.Equal(ViscousModel.KOmegaSst, q.Setup.Viscous);
            Assert.All(q.Setup.Boundaries, b => Assert.Equal(0.05, b.TurbIntensity));
        }
        finally { File.Delete(f); }
    }
}
