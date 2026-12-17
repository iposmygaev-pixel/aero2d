using System.Globalization;
using System.Text;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>Величины для контуров и графиков.</summary>
public enum FieldKind
{
    StaticPressure, PressureCoefficient, TotalPressure, VelocityMagnitude, VelocityX, VelocityY,
    Mach, Density, Temperature, Vorticity, TurbulentViscosityRatio, TurbulentKineticEnergy, SpecificDissipationRate, TurbulentDissipation, WallDistance,
    Intermittency, TransitionReynolds,
    CellOrthogonalQuality, CellSkewness, CellAspectRatio, CellArea,
}

public static class Fields
{
    public static string Title(FieldKind k) => k switch
    {
        FieldKind.StaticPressure => "Статическое давление, Па",
        FieldKind.PressureCoefficient => "Коэффициент давления Cp",
        FieldKind.TotalPressure => "Полное давление, Па",
        FieldKind.VelocityMagnitude => "Модуль скорости, м/с",
        FieldKind.VelocityX => "Скорость u, м/с",
        FieldKind.VelocityY => "Скорость v, м/с",
        FieldKind.Mach => "Число Маха",
        FieldKind.Density => "Плотность, кг/м³",
        FieldKind.Temperature => "Температура, К",
        FieldKind.Vorticity => "Завихренность, 1/с",
        FieldKind.TurbulentViscosityRatio => "Отношение μt/μ",
        FieldKind.TurbulentKineticEnergy => "Кинетическая энергия турбулентности k, м²/с²",
        FieldKind.SpecificDissipationRate => "Удельная скорость диссипации ω, 1/с",
        FieldKind.TurbulentDissipation => "Скорость диссипации ε, м²/с³",
        FieldKind.WallDistance => "Расстояние до стенки, м",
        FieldKind.Intermittency => "Перемежаемость γ",
        FieldKind.TransitionReynolds => "Re_θt начала перехода",
        FieldKind.CellOrthogonalQuality => "Ортогональное качество ячеек",
        FieldKind.CellSkewness => "Скошенность ячеек",
        FieldKind.CellAspectRatio => "Удлинение ячеек",
        FieldKind.CellArea => "Площадь ячеек, м²",
        _ => k.ToString(),
    };

    public static bool NeedsSolution(FieldKind k) => k < FieldKind.CellOrthogonalQuality;

    /// <summary>Величина определена для данного решения (турбулентные — только при соответствующей модели).</summary>
    public static bool Available(FvSolver? s, FieldKind k) => k switch
    {
        FieldKind.TurbulentViscosityRatio => s?.HasTurbulence ?? true,
        FieldKind.TurbulentKineticEnergy => s == null || (s.Turbulence?.EquationNames.Contains("k") ?? false),
        FieldKind.SpecificDissipationRate => s == null || (s.Turbulence?.EquationNames.Contains("omega") ?? false),
        FieldKind.TurbulentDissipation => s == null || (s.Turbulence?.EquationNames.Contains("epsilon") ?? false),
        FieldKind.Intermittency => s == null || (s.Turbulence?.EquationNames.Contains("gamma") ?? false),
        FieldKind.TransitionReynolds => s == null || (s.Turbulence?.EquationNames.Contains("ReThetaT") ?? false),
        _ => true,
    };

    /// <summary>Значения в центрах ячеек.</summary>
    public static double[] CellValues(Mesh2D m, FvSolver? s, FieldKind k, MeshQualityReport? q = null)
    {
        int n = m.CellCount;
        var v = new double[n];
        if (!NeedsSolution(k))
        {
            q ??= MeshQuality.Analyze(m);
            for (int c = 0; c < n; c++)
                v[c] = k switch
                {
                    FieldKind.CellOrthogonalQuality => q.CellOrthogonalQuality[c],
                    FieldKind.CellSkewness => q.CellSkewness[c],
                    FieldKind.CellAspectRatio => q.CellAspectRatio[c],
                    _ => m.CellArea[c],
                };
            return v;
        }
        if (s == null) return v;
        for (int c = 0; c < n; c++) v[c] = CellValue(s, k, c);
        return v;
    }

    /// <summary>Величина решения <paramref name="k"/> в ячейке c (метрики сетки — через <see cref="CellValues"/>).</summary>
    public static double CellValue(FvSolver s, FieldKind k, int c)
    {
        var rf = s.Setup.Reference;
        double g = s.Setup.Material.Gamma;
        var V = s.Velocity(c);
        double p = s.Pressure(c);
        return k switch
        {
            FieldKind.StaticPressure => p,
            FieldKind.PressureCoefficient => (p - rf.Pressure) / rf.DynamicPressure,
            FieldKind.TotalPressure => s.IsCompressible
                ? p * Math.Pow(1 + 0.5 * (g - 1) * s.Mach(c) * s.Mach(c), g / (g - 1))
                : p + 0.5 * s.Density(c) * V.LengthSq,
            FieldKind.VelocityMagnitude => V.Length,
            FieldKind.VelocityX => V.X,
            FieldKind.VelocityY => V.Y,
            FieldKind.Mach => s.IsCompressible ? s.Mach(c) : V.Length / 340.3,
            FieldKind.Density => s.Density(c),
            FieldKind.Temperature => s.TemperatureAt(c),
            FieldKind.Vorticity => s.Vorticity(c),
            FieldKind.TurbulentViscosityRatio => s.MuT[c] / Math.Max(s.Mu[c], 1e-300),
            FieldKind.WallDistance => s.WallDistance[c],
            FieldKind.TurbulentKineticEnergy => s.TurbulenceVariable(c, "k"),
            FieldKind.SpecificDissipationRate => s.TurbulenceVariable(c, "omega"),
            FieldKind.TurbulentDissipation => s.TurbulenceVariable(c, "epsilon"),
            FieldKind.Intermittency => s.TurbulenceVariable(c, "gamma"),
            FieldKind.TransitionReynolds => s.TurbulenceVariable(c, "ReThetaT"),
            FieldKind.CellArea => s.Mesh.CellArea[c],
            _ => 0,
        };
    }

    /// <summary>Перенос значений из ячеек в узлы (взвешивание по обратному расстоянию).</summary>
    public static double[] ToNodes(Mesh2D m, double[] cell)
    {
        var sum = new double[m.NodeCount]; var w = new double[m.NodeCount];
        for (int c = 0; c < m.CellCount; c++)
            foreach (int n in m.Cells[c])
            {
                double wt = 1.0 / Math.Max(Vec2.Dist(m.Nodes[n], m.CellCenter[c]), 1e-12);
                sum[n] += wt * cell[c]; w[n] += wt;
            }
        for (int n = 0; n < sum.Length; n++) sum[n] = w[n] > 0 ? sum[n] / w[n] : 0;
        return sum;
    }

    /// <summary>Распределение Cp и Cf по зоне стенки: (x, y, Cp, Cf), упорядочено вдоль поверхности.</summary>
    public static List<(double X, double Y, double Cp, double Cf)> WallDistribution(FvSolver s, string zone)
    {
        var m = s.Mesh; var z = m.FindZone(zone);
        var list = new List<(double, double, double, double)>();
        if (z == null) return list;
        var rf = s.Setup.Reference;
        foreach (int f in m.ZoneFaces(z.Id))
        {
            int c = m.Owner[f];
            double cp = (s.Pressure(c) - rf.Pressure) / rf.DynamicPressure;
            double cf = s.Setup.Viscous == ViscousModel.Inviscid ? 0 : s.WallShear(f).TauW / rf.DynamicPressure;
            list.Add((m.FaceCenter[f].X, m.FaceCenter[f].Y, cp, cf));
        }
        return list;
    }

    // ================= экспорт =================

    /// <summary>VTK (legacy ASCII) — открывается в ParaView/VisIt.</summary>
    /// <summary>
    /// Пользовательские поля решения (из постановки) для экспорта: имя и значения в ячейках. Поля, которые в этом
    /// расчёте не вычисляются (нет модели, ошибка в выражении), пропускаются.
    /// </summary>
    public static IEnumerable<(string Name, double[] Values)> CustomColumns(Mesh2D m, FvSolver? s, MeshQualityReport? q = null)
    {
        if (s == null) yield break;
        var custom = s.Setup.CustomFields.ToArray();
        foreach (var c in custom)
        {
            double[]? v;
            try { v = FieldContext.Evaluate(m, s, custom, c.Expression, q); }
            catch (Exception e) when (e is InvalidOperationException or FormatException) { v = null; }
            // имя совпадает со встроенной величиной экспорта (StaticPressure, Density…) — с суффиксом
            string name = Enum.GetNames<FieldKind>().Concat(Enum.GetValues<FieldKind>().Select(SidsName))
                .Any(n => string.Equals(n, c.Name, StringComparison.OrdinalIgnoreCase)) ? c.Name + "_user" : c.Name;
            if (v != null) yield return (name, v);
        }
    }

    public static void ExportVtk(string path, Mesh2D m, FvSolver? s)
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.AppendLine("# vtk DataFile Version 3.0");
        sb.AppendLine("Aero2D");
        sb.AppendLine("ASCII");
        sb.AppendLine("DATASET UNSTRUCTURED_GRID");
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"POINTS {m.NodeCount} double"));
        foreach (var p in m.Nodes) sb.AppendLine(string.Create(ci, $"{p.X} {p.Y} 0"));
        int size = m.Cells.Sum(c => c.Length + 1);
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"CELLS {m.CellCount} {size}"));
        foreach (var c in m.Cells) sb.AppendLine(c.Length + " " + string.Join(" ", c));
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"CELL_TYPES {m.CellCount}"));
        foreach (var c in m.Cells) sb.AppendLine(c.Length == 3 ? "5" : c.Length == 4 ? "9" : "7");
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"CELL_DATA {m.CellCount}"));
        var kinds = s == null
            ? new[] { FieldKind.CellOrthogonalQuality, FieldKind.CellSkewness, FieldKind.CellAspectRatio }
            : Enum.GetValues<FieldKind>();
        var q = MeshQuality.Analyze(m);
        foreach (var k in kinds)
        {
            if (s != null && !Available(s, k)) continue;
            var v = CellValues(m, s, k, q);
            sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"SCALARS {k} double 1"));
            sb.AppendLine("LOOKUP_TABLE default");
            foreach (var x in v) sb.AppendLine(x.ToString("G9", ci));
        }
        foreach (var (name, v) in CustomColumns(m, s, q))
        {
            sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"SCALARS {name} double 1"));
            sb.AppendLine("LOOKUP_TABLE default");
            foreach (var x in v) sb.AppendLine(x.ToString("G9", ci));
        }
        if (s != null)
        {
            sb.AppendLine("VECTORS Velocity double");
            for (int c = 0; c < m.CellCount; c++) { var V = s.Velocity(c); sb.AppendLine(string.Create(ci, $"{V.X} {V.Y} 0")); }
        }
        File.WriteAllText(path, sb.ToString());
    }

    /// <summary>
    /// CGNS/HDF5: сетка, зоны границ (тип ГУ — по настройке расчёта) и поля в центрах ячеек
    /// (имена по стандарту SIDS: Density, VelocityX, Pressure, Mach, …; без решения — показатели качества сетки).
    /// </summary>
    public static void ExportCgns(string path, Mesh2D m, FvSolver? s, FlowSetup? setup = null)
    {
        var q = MeshQuality.Analyze(m);
        var fields = new List<Cgns.CellField>();
        foreach (var k in Enum.GetValues<FieldKind>())
        {
            bool quality = k is FieldKind.CellOrthogonalQuality or FieldKind.CellSkewness or FieldKind.CellAspectRatio;
            if (s == null ? !quality : !Available(s, k)) continue;
            fields.Add(new Cgns.CellField(SidsName(k), CellValues(m, s, k, q)));
        }
        foreach (var (name, v) in CustomColumns(m, s, q)) fields.Add(new Cgns.CellField(name, v));
        Func<string, string>? bc = setup == null ? null : zone => setup.Bc(zone)?.Type switch
        {
            BcType.Wall => "BCWall",
            BcType.PressureFarfield => "BCFarfield",
            BcType.Symmetry => "BCSymmetryPlane",
            BcType.PressureOutlet => "BCOutflow",
            BcType.VelocityInlet or BcType.PressureInlet or BcType.MassFlowInlet => "BCInflow",
            BcType.SupersonicInlet => "BCInflowSupersonic",
            BcType.Interior => "BCGeneral",
            _ => Cgns.GuessBcType(zone),
        };
        Cgns.Write(path, m, fields, bc);
    }

    /// <summary>Имя поля в CGNS: по стандарту SIDS, где он его задаёт.</summary>
    public static string SidsName(FieldKind k) => k switch
    {
        FieldKind.StaticPressure => "Pressure",
        FieldKind.PressureCoefficient => "CoefPressure",
        FieldKind.TotalPressure => "PressureStagnation",
        FieldKind.VelocityMagnitude => "VelocityMagnitude",
        FieldKind.Density => "Density",
        FieldKind.Temperature => "Temperature",
        FieldKind.Mach => "Mach",
        FieldKind.VelocityX => "VelocityX",
        FieldKind.VelocityY => "VelocityY",
        FieldKind.Vorticity => "VorticityZ",
        FieldKind.TurbulentViscosityRatio => "ViscosityEddyRatio",
        FieldKind.TurbulentKineticEnergy => "TurbulentEnergyKinetic",
        FieldKind.SpecificDissipationRate => "TurbulentDissipationRate",
        FieldKind.TurbulentDissipation => "TurbulentDissipation",
        FieldKind.WallDistance => "WallDistance",
        _ => k.ToString(),
    };

    /// <summary>CSV с данными в центрах ячеек.</summary>
    public static void ExportCellCsv(string path, Mesh2D m, FvSolver s)
    {
        var ci = CultureInfo.InvariantCulture;
        var kinds = Enum.GetValues<FieldKind>().Where(NeedsSolution).ToArray();
        var custom = CustomColumns(m, s).ToList();
        var cols = kinds.Select(k => CellValues(m, s, k)).Concat(custom.Select(c => c.Values)).ToArray();
        using var w = new StreamWriter(path, false, new UTF8Encoding(true));
        w.WriteLine("x;y;" + string.Join(";", kinds.Select(k => k.ToString()).Concat(custom.Select(c => c.Name))));
        for (int c = 0; c < m.CellCount; c++)
            w.WriteLine(string.Create(ci, $"{m.CellCenter[c].X};{m.CellCenter[c].Y};") + string.Join(";", cols.Select(a => a[c].ToString("G9", ci))));
    }

    public static void ExportHistoryCsv(string path, FvSolver s)
    {
        var ci = CultureInfo.InvariantCulture;
        using var w = new StreamWriter(path, false, new UTF8Encoding(true));
        w.WriteLine("iter;" + string.Join(";", s.EquationNames) + ";Cl;Cd;Cm");
        for (int i = 0; i < s.ResidualHistory.Count; i++)
        {
            var f = s.ForceHistory[i];
            w.WriteLine((i + 1) + ";" + string.Join(";", s.ResidualHistory[i].Select(x => x.ToString("E6", ci))) +
                        string.Create(ci, $";{f.Cl:G8};{f.Cd:G8};{f.Cm:G8}"));
        }
    }
}
