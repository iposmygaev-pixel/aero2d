using System.Globalization;
using Aero2D.Core.Geometry;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>
/// Результат интегрирования выражения: мера (длина, м, или площадь, м²; в осесимметричной задаче — площадь поверхности
/// или объём тела вращения), интеграл, среднее по мере, массовый расход (у зоны и линии) и среднее по расходу.
/// </summary>
public sealed record IntegralResult(string Where, string Expression, double Measure, double Integral, double MassFlow, double MassIntegral, bool Area,
    bool Revolved = false)
{
    /// <summary>Название меры: длина, площадь (поверхности вращения) или объём — и единица.</summary>
    public (string Name, string Unit) MeasureName => (Area, Revolved) switch
    {
        (false, false) => ("длина", "м"),
        (false, true) => ("площадь поверхности", "м²"),
        (true, false) => ("площадь", "м²"),
        _ => ("объём", "м³"),
    };

    /// <summary>Среднее по длине (площади).</summary>
    public double Average => Measure > 0 ? Integral / Measure : double.NaN;
    /// <summary>Среднее по расходу ∫ρ(u·n)φ / ∫ρ(u·n) (NaN — расхода нет).</summary>
    public double MassAverage => Math.Abs(MassFlow) > 1e-300 && double.IsFinite(MassIntegral) ? MassIntegral / MassFlow : double.NaN;

    public override string ToString()
    {
        var ci = CultureInfo.InvariantCulture;
        var (mn, mu) = MeasureName;
        string m = string.Create(ci, $"{mn} {Measure:G6} {mu}");
        string s = string.Create(ci, $"{Where}, {Expression}: {m}; ∫ = {Integral:G6}; среднее {Average:G6}");
        if (!Area && double.IsFinite(MassFlow))
            s += string.Create(ci, $"; расход {MassFlow:G6} кг/с") + (double.IsFinite(MassAverage) ? string.Create(ci, $"; среднее по расходу {MassAverage:G6}") : "");
        return s;
    }
}

/// <summary>
/// Интегралы выражений калькулятора полей: по граничной зоне (значения пристенных ячеек, как у сил), вдоль отрезка
/// (линейная реконструкция в точках, правило средней точки) и по области (сумма по ячейкам). Величины — на 1 м размаха,
/// в осесимметричной задаче — на полный оборот вокруг оси.
/// </summary>
public static class Integrals
{
    private static FieldExpression Parse(FvSolver s, string expression) =>
        FieldExpression.Parse(expression, nm => s.Setup.CustomFields.Any(c => string.Equals(c.Name, nm, StringComparison.OrdinalIgnoreCase)));

    /// <summary>Интеграл по граничной зоне: nx, ny — единичная нормаль из области (у стенки — в тело).</summary>
    public static IntegralResult Zone(FvSolver s, string zone, string expression)
    {
        var m = s.Mesh;
        var z = m.FindZone(zone) ?? throw new ArgumentException($"Нет зоны «{zone}»");
        var faces = m.ZoneFaces(z.Id).ToArray();
        if (faces.Length == 0) throw new ArgumentException($"В зоне «{zone}» нет граней");
        var e = Parse(s, expression);
        var ctx = new FieldContext(m, s, s.Setup.CustomFields, faces.Select(f => m.Owner[f]).ToArray());
        ctx.Extra["nx"] = faces.Select(f => m.FaceNormal[f].X / m.FaceLength[f]).ToArray();
        ctx.Extra["ny"] = faces.Select(f => m.FaceNormal[f].Y / m.FaceLength[f]).ToArray();
        var v = e.Evaluate(ctx);
        double meas = 0, sum = 0, mf = 0, msum = 0;
        for (int i = 0; i < faces.Length; i++)
        {
            int f = faces[i];
            double w = m.FaceLength[f] * s.RevolutionWeight(f);
            double fm = s.FaceMassFlow(f);
            meas += w; sum += w * v[i]; mf += fm; msum += fm * v[i];
        }
        return new IntegralResult($"Зона «{zone}»", expression, meas, sum, mf, msum, false, s.Axisymmetric);
    }

    /// <summary>
    /// Интеграл вдоль отрезка a–b по <paramref name="n"/> равным частям (значения — в их серединах; части вне области
    /// пропускаются). nx, ny — единичная нормаль вправо от направления a→b; расход — в сторону нормали.
    /// </summary>
    public static IntegralResult Line(FvSolver s, Vec2 a, Vec2 b, string expression, int n = 400, FieldSampler? sampler = null)
    {
        var m = s.Mesh;
        double len = Vec2.Dist(a, b);
        if (!(len > 0)) throw new ArgumentException("Отрезок нулевой длины");
        n = Math.Clamp(n, 1, 1_000_000);
        var t = (b - a) / len;
        var nrm = new Vec2(t.Y, -t.X);
        var e = Parse(s, expression);
        var ctx = new FieldContext(m, s, s.Setup.CustomFields);
        var nx = new double[m.CellCount]; Array.Fill(nx, nrm.X);
        var ny = new double[m.CellCount]; Array.Fill(ny, nrm.Y);
        ctx.Extra["nx"] = nx; ctx.Extra["ny"] = ny;
        var phi = e.Evaluate(ctx);
        var rho = new double[m.CellCount]; var un = new double[m.CellCount];
        for (int c = 0; c < m.CellCount; c++) { rho[c] = s.Density(c); un[c] = Vec2.Dot(s.Velocity(c), nrm); }
        sampler ??= new FieldSampler(m);
        double ds = len / n, meas = 0, sum = 0, mf = 0, msum = 0;
        int hint = -1;
        for (int i = 0; i < n; i++)
        {
            var p = Vec2.Lerp(a, b, (i + 0.5) / n);
            int c = sampler.Locate(p, hint);
            if (c < 0) continue;
            hint = c;
            double w = ds * (s.Axisymmetric ? 2 * Math.PI * Math.Max(p.Y, 0) : 1);
            double v = At(m, c, phi, p), r = At(m, c, rho, p), u = At(m, c, un, p);
            meas += w; sum += w * v; mf += w * r * u; msum += w * r * u * v;
        }
        var ci = CultureInfo.InvariantCulture;
        return new IntegralResult(string.Create(ci, $"Отрезок ({a.X:G4}; {a.Y:G4}) – ({b.X:G4}; {b.Y:G4})"), expression, meas, sum, mf, msum, false, s.Axisymmetric);
    }

    private static double At(Mesh.Mesh2D m, int c, double[] v, Vec2 p) => ProbeMonitor.PointValue(m, c, v, p);

    /// <summary>Интеграл по ячейкам, центры которых лежат в прямоугольнике [min, max] (null — по всей области).</summary>
    public static IntegralResult Area(FvSolver s, string expression, Vec2? min = null, Vec2? max = null)
    {
        var m = s.Mesh;
        var e = Parse(s, expression);
        var phi = e.Evaluate(new FieldContext(m, s, s.Setup.CustomFields));
        double meas = 0, sum = 0;
        for (int c = 0; c < m.CellCount; c++)
        {
            var x = m.CellCenter[c];
            if (min is { } lo && (x.X < lo.X || x.Y < lo.Y)) continue;
            if (max is { } hi && (x.X > hi.X || x.Y > hi.Y)) continue;
            double w = Math.Abs(m.CellArea[c]) * (s.Axisymmetric ? 2 * Math.PI * Math.Max(x.Y, 0) : 1);
            meas += w; sum += w * phi[c];
        }
        if (meas == 0) throw new ArgumentException("В прямоугольнике нет центров ячеек");
        var ci = CultureInfo.InvariantCulture;
        string where = min is { } a && max is { } b ? string.Create(ci, $"Прямоугольник ({a.X:G4}; {a.Y:G4}) – ({b.X:G4}; {b.Y:G4})") : "Вся область";
        return new IntegralResult(where, expression, meas, sum, double.NaN, double.NaN, true, s.Axisymmetric);
    }
}
