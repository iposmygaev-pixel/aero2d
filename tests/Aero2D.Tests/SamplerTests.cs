using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

public class SamplerTests
{
    [Theory]
    [InlineData(MeshKind.CGrid)]
    [InlineData(MeshKind.Hybrid)]
    public void LinearField_IsInterpolatedExactly(MeshKind kind)
    {
        var p = new Project { MeshKind = kind };
        var m = p.BuildMesh();
        var s = new FieldSampler(m);
        var f = m.Nodes.Select(n => 2 * n.X - 3 * n.Y + 1).ToArray();
        var rnd = new Random(1);
        int found = 0, hint = -1;
        for (int i = 0; i < 2000; i++)
        {
            var q = new Vec2(-2 + 5 * rnd.NextDouble(), -2 + 4 * rnd.NextDouble());
            double v = s.Interpolate(f, q, ref hint);
            if (double.IsNaN(v)) continue; // внутри профиля
            found++;
            Assert.Equal(2 * q.X - 3 * q.Y + 1, v, 9);
        }
        Assert.True(found > 1900, $"найдено {found}");
        // внутри профиля точек нет
        Assert.Equal(-1, s.Locate(new Vec2(0.3, 0)));
    }

    [Trait("Category", "Heavy")] // длительный: не входит в замер покрытия
    [Fact]
    public void Streamlines_FollowFlowAroundAirfoil()
    {
        var p = new Project { MeshKind = MeshKind.CGrid };
        p.Structured.SurfacePoints = 100; p.Structured.NormalLayers = 32;
        p.Mesh = p.BuildMesh(); p.SyncBoundaries(); p.UpdateReference();
        var f = new FvSolver(p.Mesh, p.Setup);
        f.Run(150);
        var m = p.Mesh;
        var u = Fields.ToNodes(m, Enumerable.Range(0, m.CellCount).Select(c => f.Velocity(c).X).ToArray());
        var v = Fields.ToNodes(m, Enumerable.Range(0, m.CellCount).Select(c => f.Velocity(c).Y).ToArray());
        var s = new FieldSampler(m);
        // линия тока над профилем проходит от входа к выходу и не пересекает тело
        var line = s.Streamline(u, v, new Vec2(-1, 0.2));
        Assert.True(line.Length > 50);
        Assert.True(line[0].X < -5 && line[^1].X > 5, $"{line[0]} … {line[^1]}");
        Assert.All(line.Where(q => q.X is > 0 and < 1), q => Assert.True(q.Y > 0));
        // профиль вдоль отрезка: n точек, расстояние от начала
        var cp = Fields.ToNodes(m, Fields.CellValues(m, f, FieldKind.PressureCoefficient));
        var prof = s.SampleLine(cp, new Vec2(-1, 0.1), new Vec2(2, 0.1), 61);
        Assert.Equal(61, prof.Count);
        Assert.Equal(3, prof[^1].S, 9);
        Assert.Contains(prof, q => double.IsNaN(q.V) == false && q.V < -0.3); // разрежение над профилем
    }
}
