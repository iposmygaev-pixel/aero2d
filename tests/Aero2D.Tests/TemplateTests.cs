using Aero2D.Core.Case;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

public class TemplateTests(ITestOutputHelper output)
{
    public static IEnumerable<object[]> Ids => CaseTemplates.All.Select(t => new object[] { t.Id });

    /// <summary>Каждый шаблон строит сетку и устойчиво считает первые итерации.</summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Theory, MemberData(nameof(Ids))]
    public void Template_BuildsMeshAndRuns(string id)
    {
        var p = CaseTemplates.Find(id)!.Create();
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var f = new FvSolver(p.Mesh, p.Setup);
        f.Run(60);
        var fc = f.Forces();
        output.WriteLine($"{id}: ячеек {p.Mesh.CellCount}, Cl = {fc.Cl:F4}, Cd = {fc.Cd:F5}, невязка {f.ResidualHistory[^1].Max():E2}");
        Assert.True(double.IsFinite(fc.Cl) && double.IsFinite(fc.Cd));
    }

    /// <summary>Шаблон с двумя телами сходится, закрылок увеличивает подъёмную силу.</summary>
    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void Template_Multi_Converges()
    {
        var p = CaseTemplates.Find("multi")!.Create();
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var f = new FvSolver(p.Mesh, p.Setup);
        bool ok = f.Run(p.IterationsToRun);
        var fc = f.Forces();
        output.WriteLine($"Cl = {fc.Cl:F4}, Cd = {fc.Cd:F5}, итераций {f.Iteration}, останов: {f.StopReason}, невязка {f.ResidualHistory[^1].Max():E2}");
        Assert.True(ok, "Расчёт не сошёлся");
        Assert.InRange(fc.Cl, 1.0, 3.0);
    }
}
