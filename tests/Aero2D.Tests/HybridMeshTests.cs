using Aero2D.Core.Case;
using Aero2D.Core.Mesh;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Гибридная сетка: высота слоя по y+, автоматическое число слоёв, ограничение слоёв в зазорах.</summary>
public class HybridMeshTests(ITestOutputHelper output)
{
    /// <summary>Пластина, Re = 6e6: Cf ≈ 0.0028, расстояние до y+ = 1 ≈ 4.5e-6 L.</summary>
    [Fact]
    public void YPlus_FlatPlateEstimate()
    {
        double y = YPlus.WallDistance(1, 1, 1, 1.0 / 6e6, 1);
        output.WriteLine($"y(y+=1) = {y:E3}");
        Assert.InRange(y, 3.5e-6, 5.5e-6);
        Assert.Equal(2 * y, YPlus.FirstLayerHeight(1, 1, 1, 1.0 / 6e6, 1), 15);
    }

    [Fact]
    public void AutoLayerCount_MatchesTransition()
    {
        var s = new UnstructuredMeshSettings { FirstLayerHeight = 1e-4, LayerGrowth = 1.2, TransitionRatio = 0.6, AutoLayerCount = true };
        var surf = StructuredGenerator.ResampleAirfoil(Aero2D.Core.Geometry.Airfoils.Naca("0012"), 160, 1);
        int n = UnstructuredGenerator.AutoLayers(surf, s);
        output.WriteLine($"слоёв: {n}");
        Assert.InRange(n, 10, 30);
    }

    /// <summary>Гибридная сетка шаблона «профиль с закрылком»: без ограничения слои тел пересекались бы.</summary>
    [Fact]
    public void TwoBodies_DefaultTemplate_HybridBuilds()
    {
        var p = CaseTemplates.Find("multi")!.Create();
        p.MeshKind = MeshKind.Hybrid;
        p.Unstructured.SurfacePoints = 120; p.Unstructured.LayerCount = 20; p.Unstructured.FirstLayerHeight = 1e-3;
        var q = MeshQuality.Analyze(p.BuildMesh());
        Assert.Equal(0, q.NegativeCells);
        Assert.True(q.MinOrthogonalQuality > 0.01);
    }

    /// <summary>Профиль с закрылком в узком зазоре: слои ограничиваются, сетка без вывернутых ячеек.</summary>
    [Fact]
    public void TwoBodies_NarrowGap_LayersDoNotCollide()
    {
        var p = CaseTemplates.Find("multi")!.Create();
        p.MeshKind = MeshKind.Hybrid;
        p.Bodies[1].OffsetX = 0.99; p.Bodies[1].OffsetY = -0.04; // зазор ~ 0.02 хорды
        var u = p.Unstructured;
        u.SurfacePoints = 120; u.LayerCount = 20; u.FirstLayerHeight = 1e-3; u.LayerGrowth = 1.2; // толщина слоёв ≈ 0.19
        var scale = UnstructuredGenerator.ProximityScale(
            StructuredGenerator.ResampleAirfoil(p.Bodies[1].Build(), 120, 1).Points,
            new[] { StructuredGenerator.ResampleAirfoil(p.Bodies[0].Build(), 120, 1).Points }, 0.19);
        Assert.NotNull(scale);
        output.WriteLine($"мин. множитель толщины: {scale!.Min():F3}");
        Assert.True(scale.Min() < 0.5);
        var m = p.BuildMesh();
        var q = MeshQuality.Analyze(m);
        output.WriteLine(q.ToString());
        Assert.Equal(0, q.NegativeCells);
        Assert.True(q.MinOrthogonalQuality > 0.01); // клиновидные ячейки у острой задней кромки
    }
}
