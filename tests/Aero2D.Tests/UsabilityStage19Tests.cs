using Aero2D.Core.Case;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

/// <summary>Этап 19: мастер новой задачи, автосохранение, очередь заданий.</summary>
public class UsabilityStage19Tests
{
    private static string TempDir()
    {
        var d = Path.Combine(Path.GetTempPath(), "a2d-s19-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(d);
        return d;
    }

    // ---------------- мастер ----------------

    [Fact]
    public void Wizard_Validates()
    {
        Assert.Empty(new WizardSettings().Validate());
        var w = new WizardSettings { NacaCode = "12", Chord = 0, Mach = 7, AlphaDeg = 45, Model = ViscousModel.SpalartAllmaras, Reynolds = 1, TargetYPlus = 0 };
        Assert.Equal(6, w.Validate().Count);
        Assert.Throws<ArgumentException>(() => TaskWizard.Create(w));
        Assert.Empty(new WizardSettings { Reynolds = 0 }.Validate()); // Re не нужен для Эйлера
    }

    [Fact]
    public void Wizard_Inviscid_BuildsMeshAndRuns()
    {
        var p = TaskWizard.Create(new WizardSettings { NacaCode = "2412", Mach = 0.4, AlphaDeg = 3, Density = MeshDensity.Coarse });
        Assert.Equal("NACA 2412, M = 0.4, α = 3° (Эйлер)", p.Name);
        Assert.Equal(MeshKind.CGrid, p.MeshKind);
        Assert.Equal(120, p.Structured.SurfacePoints);
        Assert.All(p.Setup.Boundaries, b => { Assert.Equal(0.4, b.Mach); Assert.Equal(3, b.FlowAngleDeg); });
        Assert.True(p.Setup.Boundaries.First(b => b.Type == BcType.Wall).SlipWall);
        p.Structured.SurfacePoints = 40; p.Structured.NormalLayers = 10; p.Structured.WakePoints = 6;
        var m = p.PrepareMesh();
        var s = new FvSolver(m, p.Setup); s.Initialize(); s.Run(40);
        Assert.True(s.Forces().Cl > 0); // изогнутый профиль под углом
    }

    [Fact]
    public void Wizard_Viscous_SetsReynoldsAndWallSpacing()
    {
        var w = new WizardSettings { Model = ViscousModel.SpalartAllmaras, Reynolds = 3e6, Mach = 0.2, Density = MeshDensity.Fine };
        var p = TaskWizard.Create(w);
        Assert.Equal(3e6, ParameterSeries.Reynolds(p), 3e6 * 1e-6);
        Assert.False(p.Setup.Boundaries.First(b => b.Type == BcType.Wall).SlipWall);
        Assert.Equal(320, p.Structured.SurfacePoints);
        Assert.Equal(900, p.IterationsToRun);
        // y⁺ = 1 при Re = 3·10⁶ — первая ячейка порядка 10⁻⁶ хорды
        Assert.InRange(p.Structured.FirstCellHeight, 2e-6, 2e-5);
        Assert.Contains("Re = 3e+6", p.Name);

        var lam = TaskWizard.Create(new WizardSettings { Model = ViscousModel.Laminar, Reynolds = 1e4, Chord = 2 });
        Assert.Equal(5.0 / 100 / 20, lam.Structured.FirstCellHeight, 1e-12);
        Assert.Equal(2, lam.Setup.Reference.Length);
        var sst = TaskWizard.Create(new WizardSettings { Model = ViscousModel.KOmegaSst, Density = MeshDensity.Medium });
        Assert.All(sst.Setup.Boundaries, b => Assert.Equal(0.01, b.TurbViscosityRatio));
        Assert.Contains("SST", sst.Name);
        Assert.Contains("γ–Reθ", TaskWizard.Name(new WizardSettings { Model = ViscousModel.TransitionSst }));
        Assert.Equal(400, TaskWizard.Create(new WizardSettings { Mach = 0.8 }).IterationsToRun);
    }

    [Fact]
    public void Batch_WizardAndMeshAuto()
    {
        var log = new List<string>();
        var r = new BatchRunner(log.Add);
        r.RunScript("wizard naca=0009 mach=0.3 alpha=1 re=1e6 model=sa mesh=coarse yplus=2 chord=1\nset structured.surfacepoints 40\nset structured.normallayers 10\nset structured.wakepoints 6\nmesh auto\nmesh auto");
        Assert.Equal(ViscousModel.SpalartAllmaras, r.Project.Setup.Viscous);
        Assert.Equal("0009", r.Project.Bodies[0].NacaCode);
        Assert.NotNull(r.Project.Mesh);
        Assert.Contains(log, l => l.Contains("Сетка уже есть"));
        Assert.Throws<BatchException>(() => r.Execute("wizard foo"));
        Assert.Throws<BatchException>(() => r.Execute("wizard bar=1"));
        Assert.Throws<BatchException>(() => r.Execute("wizard mach=x"));
        Assert.Throws<BatchException>(() => r.Execute("wizard mesh=huge"));
        Assert.Throws<BatchException>(() => r.Execute("wizard model=foo"));
        Assert.Throws<BatchException>(() => r.Execute("wizard naca=12"));
        r.Execute("viscous transition");
        Assert.Equal(ViscousModel.TransitionSst, r.Project.Setup.Viscous);
    }

    // ---------------- автосохранение ----------------

    [Fact]
    public void Autosave_WriteListRestoreClear()
    {
        var dir = TempDir();
        try
        {
            var a = new Autosave(dir, "a");
            var p = Cases.Structured("subsonic", 30, 8, 4);
            p.Name = "Проект А";
            a.Write(p, "/x/y.a2d");
            a.Write(p, "/x/y.a2d"); // перезапись
            Assert.True(File.Exists(a.ProjectFile));
            Assert.Empty(a.Orphans()); // свой файл — не сирота
            var b = new Autosave(dir, "b");
            var o = Assert.Single(b.Orphans());
            Assert.Equal("Проект А", o.ProjectName);
            Assert.Equal("/x/y.a2d", o.OriginalPath);
            var back = CaseIO.Load(o.File);
            Assert.Equal(p.Mesh!.CellCount, back.Mesh!.CellCount);
            // без метаданных и с испорченными метаданными
            File.Copy(a.ProjectFile, Path.Combine(dir, "c.a2d"));
            File.WriteAllText(Path.Combine(dir, "d.json"), "{bad");
            File.Copy(a.ProjectFile, Path.Combine(dir, "d.a2d"));
            Assert.Equal(3, b.Orphans().Count);
            Assert.Contains(b.List(), e => e.ProjectName == "c");
            a.Clear();
            Assert.False(File.Exists(a.ProjectFile));
            Autosave.Delete(Path.Combine(dir, "c.a2d"));
            Autosave.Delete(Path.Combine(dir, "d.a2d"));
            Assert.Empty(b.List());
            Assert.Empty(new Autosave(Path.Combine(dir, "нет")).List());
        }
        finally { Directory.Delete(dir, true); }
    }

    [Fact]
    public void Autosave_DefaultDirectory()
    {
        var old = Environment.GetEnvironmentVariable("AERO2D_AUTOSAVE");
        try
        {
            Environment.SetEnvironmentVariable("AERO2D_AUTOSAVE", null);
            Assert.EndsWith(Path.Combine("Aero2D", "autosave"), Autosave.DefaultDirectory());
            Environment.SetEnvironmentVariable("AERO2D_AUTOSAVE", "/tmp/a2d-x");
            Assert.Equal("/tmp/a2d-x", new Autosave().Directory);
            Assert.StartsWith("session-", new Autosave().SessionId);
        }
        finally { Environment.SetEnvironmentVariable("AERO2D_AUTOSAVE", old); }
    }

    // ---------------- очередь заданий ----------------

    [Fact]
    public async Task Queue_RunsJobsInOrder()
    {
        var dir = TempDir();
        try
        {
            var p = Cases.Structured("subsonic", 30, 8, 4);
            p.IterationsToRun = 5;
            var file = Path.Combine(dir, "p.a2d");
            CaseIO.Save(file, p);
            var script = Path.Combine(dir, "s.txt");
            File.WriteAllText(script, "echo привет\ntemplate subsonic\nset structured.surfacepoints 30\nset structured.normallayers 8\nset structured.wakepoints 4\nmesh\nrun 3\nsave out.a2d");

            var q = new JobQueue();
            var changes = new List<string>();
            q.Changed += j => { lock (changes) changes.Add(j.Title + ":" + j.State); };
            var j1 = q.Add(Job.FromProject(file));
            var j2 = q.Add(Job.FromScript(script));
            var j3 = q.Add(new Job { Title = "плохо", Script = "nosuchcommand" });
            var j4 = q.Add(Job.FromProject(file, "run 2; forces"));
            await q.WhenIdle();
            Assert.False(q.IsRunning);
            Assert.Equal(JobState.Done, j1.State);
            Assert.Equal(5, CaseIO.Load(file).Solver!.Iteration);
            Assert.Equal(JobState.Done, j2.State);
            Assert.Contains("привет", j2.Log);
            Assert.True(File.Exists(Path.Combine(dir, "out.a2d")));
            Assert.Equal(JobState.Failed, j3.State);
            Assert.Contains("неизвестная команда", j3.Error);
            Assert.Equal(JobState.Done, j4.State);
            Assert.Contains("Cl", j4.Log);
            Assert.NotNull(j4.Duration);
            Assert.True(j1.Finished <= j2.Started);
            Assert.Contains("p.a2d:Running", changes);
            Assert.Contains(" — Done", j1.ToString());
            q.ClearFinished();
            Assert.Empty(q.Jobs);
        }
        finally { Directory.Delete(dir, true); }
    }

    [Fact]
    public async Task Queue_CancelWaitingAndRunning()
    {
        var p = Cases.Structured("subsonic", 30, 8, 4);
        var dir = TempDir();
        try
        {
            var file = Path.Combine(dir, "p.a2d");
            CaseIO.Save(file, p);
            var q = new JobQueue();
            var started = new TaskCompletionSource();
            q.Changed += j => { if (j.State == JobState.Running && j.Title == "долгое") started.TrySetResult(); };
            var job = q.Add(new Job { Title = "долгое", Script = $"open \"{file}\"\nset setup.convergencecriterion 0\nset setup.forcetolerance 0\nrun 100000\necho не дойдёт", BaseDirectory = dir });
            var waiting = q.Add(new Job { Title = "ждёт", Script = "echo x" });
            q.Cancel(waiting);
            await started.Task.WaitAsync(TimeSpan.FromSeconds(60));
            await Task.Delay(300);
            q.CancelAll();
            await q.WhenIdle().WaitAsync(TimeSpan.FromSeconds(120));
            Assert.Equal(JobState.Cancelled, job.State);
            Assert.DoesNotContain("не дойдёт", job.Log);
            Assert.Equal(JobState.Cancelled, waiting.State);
            Assert.Contains("Отменено до запуска", waiting.Log);
            Assert.Null(waiting.Duration);
            // после окончания очередь снова запускается при добавлении
            var again = q.Add(new Job { Title = "снова", Script = "echo ok" });
            await q.WhenIdle();
            Assert.Equal(JobState.Done, again.State);
        }
        finally { Directory.Delete(dir, true); }
    }
}
