using System.Globalization;
using System.Text;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>
/// Сравнение двух расчётов: текущего (A) и второго проекта с решением (B, файл *.a2d).
/// Разность полей B − A на сетке A: при одинаковой сетке — по ячейкам, иначе поле B интерполируется
/// в центры ячеек A (точки вне области B получают NaN). Таблица сил и наложение распределений по стенке.
/// </summary>
public sealed class Comparison
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    public Project A { get; }
    public Project B { get; }
    public string NameA { get; }
    public string NameB { get; }
    /// <summary>Сетки совпадают (число ячеек и узлы с точностью 10⁻⁹ размера области).</summary>
    public bool SameMesh { get; }

    private FieldSampler? _sampler;

    public Comparison(Project a, Project b, string? nameA = null, string? nameB = null)
    {
        if (a.Mesh == null || a.Solver == null) throw new InvalidOperationException("Текущий проект: нет решения для сравнения");
        if (b.Mesh == null || b.Solver == null) throw new InvalidOperationException("Второй проект не содержит сетки и решения");
        A = a; B = b;
        NameA = nameA ?? a.Name; NameB = nameB ?? b.Name;
        if (NameA == NameB) { NameA += " (A)"; NameB += " (B)"; }
        SameMesh = Same(a.Mesh, b.Mesh);
    }

    /// <summary>Загрузить второй проект; без сохранённого решения — ошибка.</summary>
    public static Comparison WithFile(Project current, string path)
    {
        var b = CaseIO.Load(path);
        if (b.Solver == null) throw new InvalidOperationException($"В файле {Path.GetFileName(path)} нет решения");
        return new Comparison(current, b, current.Name, Path.GetFileNameWithoutExtension(path));
    }

    public static bool Same(Mesh2D a, Mesh2D b)
    {
        if (a.CellCount != b.CellCount || a.NodeCount != b.NodeCount) return false;
        var (mn, mx) = a.Bounds();
        double tol = 1e-9 * Math.Max((mx - mn).Length, 1e-12);
        for (int i = 0; i < a.NodeCount; i++) if ((a.Nodes[i] - b.Nodes[i]).Length > tol) return false;
        return true;
    }

    /// <summary>Поле величины B на сетке A (по ячейкам).</summary>
    public double[] FieldBOnA(FieldKind k)
    {
        var mb = B.Mesh!; var ma = A.Mesh!;
        var cb = Fields.CellValues(mb, B.Solver, k);
        if (SameMesh) return cb;
        _sampler ??= new FieldSampler(mb);
        var nb = Fields.ToNodes(mb, cb);
        var r = new double[ma.CellCount];
        int hint = -1;
        for (int c = 0; c < ma.CellCount; c++)
        {
            var p = ma.CellCenter[c];
            r[c] = _sampler.Locate(p, hint) >= 0 ? _sampler.Interpolate(nb, p, ref hint) : double.NaN;
        }
        return r;
    }

    /// <summary>Разность B − A по ячейкам сетки A; NaN вне области B.</summary>
    public double[] Difference(FieldKind k)
    {
        var a = Fields.CellValues(A.Mesh!, A.Solver, k);
        var b = FieldBOnA(k);
        return a.Select((v, i) => b[i] - v).ToArray();
    }

    /// <summary>Сводка по разности: max |B − A|, среднеквадратичная, доля ячеек вне области B.</summary>
    public static (double MaxAbs, double Rms, double Outside) Stats(double[] d)
    {
        var f = d.Where(double.IsFinite).ToArray();
        if (f.Length == 0) return (double.NaN, double.NaN, 1);
        return (f.Max(Math.Abs), Math.Sqrt(f.Sum(x => x * x) / f.Length), 1 - (double)f.Length / d.Length);
    }

    /// <summary>Таблица сил: A, B, разность и относительная разность.</summary>
    public string ForceTable()
    {
        var fa = A.Solver!.Forces(); var fb = B.Solver!.Forces();
        var sb = new StringBuilder();
        sb.AppendLine(string.Create(Ci, $"{"",-8}{Trim(NameA),14}{Trim(NameB),14}{"B − A",12}{"%",9}"));
        void Row(string n, double a, double b) =>
            sb.AppendLine(string.Create(Ci, $"{n,-8}{a,14:G6}{b,14:G6}{b - a,12:G4}{(Math.Abs(a) > 1e-12 ? 100 * (b - a) / Math.Abs(a) : double.NaN),9:F2}"));
        Row("Cl", fa.Cl, fb.Cl);
        Row("Cd", fa.Cd, fb.Cd);
        Row("Cd_p", fa.CdPressure, fb.CdPressure);
        Row("Cd_f", fa.CdViscous, fb.CdViscous);
        Row("Cm", fa.Cm, fb.Cm);
        Row("Cl/Cd", Math.Abs(fa.Cd) > 1e-12 ? fa.Cl / fa.Cd : 0, Math.Abs(fb.Cd) > 1e-12 ? fb.Cl / fb.Cd : 0);
        sb.Append(string.Create(Ci, $"Ячеек: {A.Mesh!.CellCount} и {B.Mesh!.CellCount}{(SameMesh ? " (одна сетка)" : " (поле B интерполируется на сетку A)")}; итераций: {A.Solver.Iteration} и {B.Solver.Iteration}"));
        return sb.ToString();
    }

    /// <summary>Распределения по стенке обоих расчётов с подписями A и B.</summary>
    public List<PlotLine> Wall(string zone, WallQuantity q)
    {
        var r = new List<PlotLine>();
        foreach (var (p, n) in new[] { (A, NameA), (B, NameB) })
        {
            if (p.Mesh!.Zones.All(z => z.Name != zone)) continue;
            foreach (var l in PlotData.Wall(p, zone, q).Where(l => l.Name.StartsWith("МКО", StringComparison.Ordinal)))
                r.Add(new PlotLine(n + l.Name[3..], l.Points));
        }
        return r;
    }

    private static string Trim(string s) => s.Length > 13 ? s[..12] + "…" : s;
}
