using Aero2D.Core.Case;
using Avalonia.Headless.XUnit;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Каждый шаблон задачи: все страницы дерева открываются до и после построения сетки и инициализации.</summary>
public class TemplateTests
{
    public static IEnumerable<object[]> Templates() => CaseTemplates.All.Select(t => new object[] { t.Id });

    [AvaloniaTheory]
    [MemberData(nameof(Templates))]
    public async Task Template_AllPages_BeforeAndAfterMesh(string id)
    {
        var w = WindowTests.Create();
        await w.NewFromTemplateAsync(id);
        OpenAllPages(w);
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init");
        Assert.NotNull(w.CurrentProject.Solver);
        OpenAllPages(w);
        await Run(w, "contour mach", "contour v");
        WindowTests.AssertNoErrors(w);
    }
}
