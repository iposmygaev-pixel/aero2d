using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Solvers;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>Профиль со щелевым закрылком: построение элементов по зазору, перекрытию и углам; шаблоны flap1 и flap2.</summary>
public class HighLiftTests(ITestOutputHelper output)
{
    private static HighLiftSpec Spec(FlapKind kind = FlapKind.SingleSlotted, double angle = 0) =>
        new() { Kind = kind, AngleDeg = angle, PointsPerSide = 60 };

    private static BodySpec Body(List<BodySpec> list, string name) => list.Single(b => b.Name == name);

    [Theory]
    [InlineData(0.01, 0.0, 10)]
    [InlineData(0.02, 0.01, 20)]
    [InlineData(0.03, 0.02, 30)]
    [InlineData(0.05, -0.02, 40)]
    public void SingleSlotted_GapIsExact(double gap, double overlap, double deflection)
    {
        var h = Spec(); h.Gap = gap; h.Overlap = overlap; h.FlapDeflectionDeg = deflection;
        var list = h.BuildBodies();
        Assert.Equal(new[] { "main", "flap" }, list.Select(b => b.Name));
        Assert.Equal(new[] { "wall", "flap" }, list.Select(b => b.Zone));
        var main = Body(list, "main"); var flap = Body(list, "flap");
        var te = HighLiftSpec.TrailingEdge(main);
        double d = HighLiftSpec.Distance(flap.Build(), te);
        output.WriteLine($"зазор {gap}: получено {d:F6}, перекрытие {overlap}, угол закрылка {flap.AngleDeg}");
        // при отрицательном перекрытии (щель позади кромки) зазор может оказаться больше заданного
        if (overlap >= 0) Assert.Equal(gap, d, 1e-6);
        else Assert.True(d >= gap - 1e-6);
        Assert.Equal(deflection, flap.AngleDeg, 1e-12);
        Assert.Equal(te.X - overlap, HighLiftSpec.LeadingEdge(flap).X, 1e-9);
        Assert.True(HighLiftSpec.Clearance(main.Build(), flap.Build()) > 0.5 * gap);
    }

    /// <summary>Положительное отклонение — задней кромкой вниз: кромка закрылка ниже кромки основного профиля.</summary>
    [Fact]
    public void Deflection_IsTrailingEdgeDown()
    {
        var h = Spec(); h.FlapDeflectionDeg = 30;
        var list = h.BuildBodies();
        var mainTe = HighLiftSpec.TrailingEdge(Body(list, "main"));
        var flap = Body(list, "flap");
        var flapLe = HighLiftSpec.LeadingEdge(flap); var flapTe = HighLiftSpec.TrailingEdge(flap);
        Assert.True(flapTe.Y < mainTe.Y - 0.1);
        Assert.True(flapLe.Y < mainTe.Y);
        double slope = Math.Atan2(flapLe.Y - flapTe.Y, flapTe.X - flapLe.X) * 180 / Math.PI;
        Assert.InRange(slope, 25, 35); // хорда NACA 4415 наклонена на угол отклонения
    }

    /// <summary>Двухщелевой: три элемента, оба зазора точные, закрылок отклонён сильнее дефлектора.</summary>
    [Fact]
    public void DoubleSlotted_BothGapsExact()
    {
        var h = Spec(FlapKind.DoubleSlotted);
        h.VaneGap = 0.012; h.Gap = 0.025; h.FlapChord = 0.3; h.FlapDeflectionDeg = 35;
        var list = h.BuildBodies();
        Assert.Equal(new[] { "main", "vane", "flap" }, list.Select(b => b.Name));
        var main = Body(list, "main"); var vane = Body(list, "vane"); var flap = Body(list, "flap");
        Assert.Equal(0.012, HighLiftSpec.Distance(vane.Build(), HighLiftSpec.TrailingEdge(main)), 1e-6);
        Assert.Equal(0.025, HighLiftSpec.Distance(flap.Build(), HighLiftSpec.TrailingEdge(vane)), 1e-6);
        Assert.Equal(0.15, vane.Chord, 1e-12);
        Assert.Equal(0.3, flap.Chord, 1e-12);
        Assert.True(HighLiftSpec.Clearance(main.Build(), flap.Build()) > 0);
    }

    /// <summary>Угол установки поворачивает всю систему вокруг 1/4 хорды основного профиля: зазоры не меняются.</summary>
    [Theory]
    [InlineData(FlapKind.SingleSlotted)]
    [InlineData(FlapKind.DoubleSlotted)]
    public void SettingAngle_RotatesWholeSystem(FlapKind kind)
    {
        var flat = Spec(kind).BuildBodies();
        var turned = Spec(kind, angle: 8).BuildBodies();
        var pivot = new Vec2(0.25, 0);
        double a = -8 * Math.PI / 180;
        for (int i = 0; i < flat.Count; i++)
        {
            Assert.Equal(flat[i].AngleDeg + 8, turned[i].AngleDeg, 1e-9);
            var expected = pivot + (HighLiftSpec.LeadingEdge(flat[i]) - pivot).Rotate(a);
            var le = HighLiftSpec.LeadingEdge(turned[i]);
            Assert.Equal(expected.X, le.X, 1e-9); Assert.Equal(expected.Y, le.Y, 1e-9);
            // контур повёрнут целиком
            var p0 = flat[i].Build().Points; var p1 = turned[i].Build().Points;
            for (int k = 0; k < p0.Count; k += 17)
            {
                var q = pivot + (p0[k] - pivot).Rotate(a);
                Assert.Equal(q.X, p1[k].X, 1e-9); Assert.Equal(q.Y, p1[k].Y, 1e-9);
            }
        }
        // нос основного профиля поднят
        Assert.True(HighLiftSpec.LeadingEdge(turned[0]).Y > 0.015);
        // зазор не зависит от угла установки
        Assert.Equal(0.02, HighLiftSpec.Distance(turned[^1].Build(), HighLiftSpec.TrailingEdge(turned[^2])), 1e-6);
    }

    /// <summary>Хорда основного профиля масштабирует всю систему (зазор — в долях хорды).</summary>
    [Fact]
    public void Chord_ScalesSystem()
    {
        var h = Spec(); h.Chord = 2.5;
        var list = h.BuildBodies();
        Assert.Equal(2.5, list[0].Chord); Assert.Equal(1.0, list[1].Chord, 1e-12);
        Assert.Equal(0.05, HighLiftSpec.Distance(list[1].Build(), HighLiftSpec.TrailingEdge(list[0])), 1e-6);
    }

    [Theory]
    [InlineData("Gap", 0.0)]
    [InlineData("Gap", 0.3)]
    [InlineData("FlapChord", 0.0)]
    [InlineData("FlapChord", 1.5)]
    [InlineData("FlapDeflectionDeg", 80.0)]
    [InlineData("Chord", -1.0)]
    [InlineData("VaneGap", 0.0)]
    [InlineData("VaneChord", 0.01)]
    [InlineData("VaneDeflectionDeg", -75.0)]
    public void Validate_RejectsBadParameters(string property, double value)
    {
        var h = Spec(FlapKind.DoubleSlotted);
        typeof(HighLiftSpec).GetProperty(property)!.SetValue(h, value);
        var ex = Assert.Throws<InvalidOperationException>(() => h.BuildBodies());
        output.WriteLine(ex.Message);
    }

    /// <summary>Параметры дефлектора не проверяются у однощелевого закрылка.</summary>
    [Fact]
    public void Validate_IgnoresVaneForSingleSlotted()
    {
        var h = Spec(); h.VaneGap = 0; h.VaneChord = 0;
        Assert.Equal(2, h.BuildBodies().Count);
    }

    /// <summary>Большое перекрытие при малом зазоре заводит закрылок внутрь профиля — понятная ошибка, а не пересекающиеся тела.</summary>
    [Fact]
    public void LargeOverlap_Throws()
    {
        var h = Spec(); h.Overlap = 0.3; h.Gap = 0.005; h.FlapDeflectionDeg = 0;
        var ex = Assert.Throws<InvalidOperationException>(() => h.BuildBodies());
        output.WriteLine(ex.Message);
        Assert.Contains("flap", ex.Message);
    }

    [Fact]
    public void None_DoesNotTouchBodies()
    {
        var p = new Project();
        p.Bodies[0].NacaCode = "2412";
        p.HighLift.Apply(p);
        Assert.Single(p.Bodies);
        Assert.Equal("2412", p.Bodies[0].NacaCode);
        Assert.Throws<InvalidOperationException>(() => p.HighLift.BuildBodies());
    }

    [Fact]
    public void Apply_ReplacesBodies()
    {
        var p = new Project();
        p.HighLift.Kind = FlapKind.DoubleSlotted;
        p.HighLift.Apply(p);
        Assert.Equal(3, p.Bodies.Count);
        p.HighLift.Kind = FlapKind.SingleSlotted; p.HighLift.Gap = 0.03;
        p.HighLift.Apply(p);
        Assert.Equal(2, p.Bodies.Count);
        Assert.Equal(0.03, HighLiftSpec.Distance(p.Bodies[1].Build(), HighLiftSpec.TrailingEdge(p.Bodies[0])), 1e-6);
    }

    /// <summary>Ошибка параметров не портит тела проекта.</summary>
    [Fact]
    public void Apply_InvalidKeepsBodies()
    {
        var p = CaseTemplates.Find("flap1")!.Create();
        var before = p.Bodies.Select(b => (b.OffsetX, b.OffsetY, b.AngleDeg)).ToList();
        p.HighLift.Gap = -1;
        Assert.Throws<InvalidOperationException>(() => p.HighLift.Apply(p));
        Assert.Equal(before, p.Bodies.Select(b => (b.OffsetX, b.OffsetY, b.AngleDeg)));
    }

    [Fact]
    public void SaveLoad_KeepsParameters()
    {
        var p = CaseTemplates.Find("flap2")!.Create();
        p.HighLift.Gap = 0.031; p.HighLift.VaneDeflectionDeg = 12; p.HighLift.AngleDeg = -3;
        p.HighLift.Apply(p);
        var path = Path.Combine(Path.GetTempPath(), $"a2d-flap-{Guid.NewGuid():N}.a2d");
        try
        {
            CaseIO.Save(path, p);
            var q = CaseIO.Load(path);
            Assert.Equal(FlapKind.DoubleSlotted, q.HighLift.Kind);
            Assert.Equal(0.031, q.HighLift.Gap);
            Assert.Equal(12, q.HighLift.VaneDeflectionDeg);
            Assert.Equal(-3, q.HighLift.AngleDeg);
            Assert.Equal(0.05, q.Setup.Methods.FreezeLimiterBelow);
            Assert.Equal(p.Bodies.Select(b => (b.Name, b.OffsetX, b.OffsetY, b.AngleDeg)), q.Bodies.Select(b => (b.Name, b.OffsetX, b.OffsetY, b.AngleDeg)));
        }
        finally { File.Delete(path); }
    }

    /// <summary>Шаблоны: тела и зоны, сетка строится, у каждого элемента своя зона стенки.</summary>
    [Theory]
    [InlineData("flap1", 2)]
    [InlineData("flap2", 3)]
    public void Templates_BuildMesh(string id, int bodies)
    {
        var p = CaseTemplates.Find(id)!.Create();
        Assert.Equal(bodies, p.Bodies.Count);
        Assert.Equal(4, p.HighLift.AngleDeg);
        p.PrepareMesh();
        var zones = p.Mesh.Zones.Select(z => z.Name).ToHashSet();
        foreach (var b in p.Bodies)
        {
            Assert.Contains(b.Zone, zones);
            Assert.Equal(BcType.Wall, p.Setup.Boundaries.Single(bc => bc.Zone == b.Zone).Type);
        }
        Assert.Equal(1.0, p.Setup.Reference.Length);
        output.WriteLine($"{id}: ячеек {p.Mesh.CellCount}");
        Assert.InRange(p.Mesh.CellCount, 5_000, 60_000);
    }

    /// <summary>
    /// Однощелевой закрылок сходится по невязкам (ограничитель замораживается на плато ≈ 3·10⁻²), закрылок
    /// заметно увеличивает подъёмную силу по сравнению с одиночным профилем (уравнения Эйлера, M = 0.2).
    /// </summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void Flap1_ConvergesWithHighLift()
    {
        var p = CaseTemplates.Find("flap1")!.Create();
        p.PrepareMesh();
        var s = new FvSolver(p.Mesh, p.Setup);
        bool ok = s.Run(p.IterationsToRun);
        var f = s.Forces();
        output.WriteLine($"Cl = {f.Cl:F4}, Cd = {f.Cd:F5}, итераций {s.Iteration}, останов: {s.StopReason}, заморозка на {s.LimiterFrozenAt}");
        Assert.True(ok);
        Assert.True(s.LimiterFrozenAt > 0);
        Assert.InRange(f.Cl, 2.5, 4.0);
    }

    /// <summary>
    /// Двухщелевой закрылок: у кромки основного профиля течение почти звуковое, невязка падает до ~3·10⁻⁴, затем
    /// ограничитель входит в цикл (плато ≈ 6·10⁻² — выше порога заморозки). Заморозка после спада невязки
    /// (<see cref="PseudoTimeController.FreezeAfterDrop"/>) доводит расчёт до сходимости по невязкам.
    /// </summary>
    [Trait("Category", "Heavy")]
    [Fact]
    public void Flap2_ConvergesByResiduals()
    {
        var p = CaseTemplates.Find("flap2")!.Create();
        p.PrepareMesh();
        var s = new FvSolver(p.Mesh, p.Setup);
        bool ok = s.Run(p.IterationsToRun);
        var f = s.Forces();
        output.WriteLine($"Cl = {f.Cl:F4}, Cd = {f.Cd:F5}, итераций {s.Iteration}, останов: {s.StopReason}, заморозка на {s.LimiterFrozenAt}");
        Assert.True(ok);
        Assert.Equal("невязки", s.StopReason);
        Assert.True(s.LimiterFrozenAt > 0);
        Assert.InRange(f.Cl, 4.0, 5.0);
    }
}
