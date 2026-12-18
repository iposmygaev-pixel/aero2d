using System.Globalization;
using System.Text;
using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

public enum MeshFileFormat { Auto, Gmsh, Plot3D, Su2, Cgns }

/// <summary>Как назвать граничные зоны импортированной сетки.</summary>
public enum ZoneNaming
{
    /// <summary>Gmsh — по физическим группам, Plot3D — по граням блоков (imin, imax, jmin, jmax).</summary>
    FromFile,
    /// <summary>По замкнутым контурам границы: внешний — farfield, внутренние — wall, wall-2, …</summary>
    ByLoops,
}

/// <summary>Параметры импорта внешней сетки.</summary>
public sealed class MeshImportSettings
{
    public string Path { get; set; } = "";
    public MeshFileFormat Format { get; set; } = MeshFileFormat.Auto;
    /// <summary>Масштаб координат (например, 0.001 для сетки в миллиметрах).</summary>
    public double Scale { get; set; } = 1;
    /// <summary>Для Plot3D по умолчанию зоны называются по контурам (в файле нет имён границ).</summary>
    public ZoneNaming Naming { get; set; } = ZoneNaming.FromFile;
    /// <summary>Допуск слияния совпадающих узлов (доля размера области), для многоблочных Plot3D-сеток и разрезов O/C-сеток.</summary>
    public double MergeTolerance { get; set; } = 1e-8;
    /// <summary>
    /// Периодические пары зон «A:B» через запятую (грани зоны B — грани зоны A со сдвигом): после импорта они
    /// сшиваются и становятся внутренними. Пусто — без периодических границ.
    /// </summary>
    public string Periodic { get; set; } = "";

    /// <summary>Разбор списка пар «A:B, C:D».</summary>
    public static List<(string A, string B)> ParsePeriodic(string? text)
    {
        var res = new List<(string, string)>();
        if (string.IsNullOrWhiteSpace(text)) return res;
        foreach (var part in text.Split(new[] { ',', ';' }, StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
        {
            var ab = part.Split(':', StringSplitOptions.TrimEntries);
            if (ab.Length != 2 || ab[0].Length == 0 || ab[1].Length == 0)
                throw new ArgumentException($"Периодическая пара «{part}»: ожидается «зона1:зона2»");
            res.Add((ab[0], ab[1]));
        }
        return res;
    }
}

/// <summary>
/// Импорт сеток: Gmsh (.msh, версии 2.x и 4.1, текстовый и двоичный), SU2 (.su2, ASCII, 2D), CGNS (.cgns, HDF5,
/// см. <see cref="Cgns"/>) и Plot3D (текстовый и двоичный, одно- и многоблочные, 2D и 3D с k = 1).
/// </summary>
public static partial class MeshImport
{
    public static MeshFileFormat Detect(string path)
    {
        var ext = System.IO.Path.GetExtension(path).ToLowerInvariant();
        if (ext == ".msh") return MeshFileFormat.Gmsh;
        if (ext == ".su2") return MeshFileFormat.Su2;
        if (ext is ".cgns" or ".hdf" or ".hdf5" or ".h5") return MeshFileFormat.Cgns;
        if (ext is ".x" or ".xyz" or ".p3d" or ".grd" or ".g" or ".fmt" or ".p2d") return MeshFileFormat.Plot3D;
        using (var fs = File.OpenRead(path))
        {
            var sig = new byte[8];
            if (fs.Read(sig, 0, 8) == 8 && sig.AsSpan().SequenceEqual(new byte[] { 0x89, (byte)'H', (byte)'D', (byte)'F', 0x0d, 0x0a, 0x1a, 0x0a })) return MeshFileFormat.Cgns;
        }
        using var r = new StreamReader(path);
        string? line;
        while ((line = r.ReadLine()) != null)
        {
            line = line.Trim();
            if (line.Length == 0 || line.StartsWith('%')) continue;
            if (line.StartsWith("$MeshFormat", StringComparison.Ordinal)) return MeshFileFormat.Gmsh;
            if (line.StartsWith("NDIME", StringComparison.OrdinalIgnoreCase)) return MeshFileFormat.Su2;
            break;
        }
        return MeshFileFormat.Plot3D;
    }

    public static Mesh2D Load(MeshImportSettings s)
    {
        if (string.IsNullOrWhiteSpace(s.Path)) throw new InvalidOperationException("Не указан файл сетки");
        if (!File.Exists(s.Path)) throw new FileNotFoundException($"Файл сетки не найден: {s.Path}");
        var fmt = s.Format == MeshFileFormat.Auto ? Detect(s.Path) : s.Format;
        RawMesh raw;
        if (fmt == MeshFileFormat.Cgns) raw = Cgns.Read(s.Path);
        else
        {
            var bytes = File.ReadAllBytes(s.Path);
            if (fmt == MeshFileFormat.Gmsh && IsBinaryGmsh(bytes)) raw = ReadGmshBinary(bytes);
            else if (fmt == MeshFileFormat.Plot3D && !LooksLikeText(bytes)) raw = ReadPlot3DBinary(bytes);
            else raw = ReadText(fmt, Encoding.UTF8.GetString(bytes));
        }
        if (s.Scale != 1) for (int i = 0; i < raw.Nodes.Count; i++) raw.Nodes[i] *= s.Scale;
        return Build(raw, s.Naming, s.MergeTolerance);
    }

    /// <summary>Промежуточное представление: узлы, ячейки и именованные рёбра.</summary>
    /// <summary>
    /// Треугольники многоугольной ячейки (против часовой стрелки). Висячие узлы на сторонах (после адаптации) лежат
    /// на прямой с соседями, и веер из произвольного узла может дать вырожденный треугольник: берётся веер из того
    /// узла, при котором наименьший треугольник наибольший; если такого нет (невыпуклая ячейка) — отсечение «ушей».
    /// </summary>
    public static List<int[]> Triangulate(IReadOnlyList<Vec2> nodes, int[] cell)
    {
        var poly = new List<int>(cell);
        double area = 0;
        for (int k = 0; k < poly.Count; k++) area += Vec2.Cross(nodes[poly[k]], nodes[poly[(k + 1) % poly.Count]]);
        if (area < 0) poly.Reverse();
        int n = poly.Count, bestO = -1;
        double bestMin = 0;
        for (int o = 0; o < n; o++)
        {
            double min = double.MaxValue;
            for (int k = 1; k < n - 1; k++)
            {
                Vec2 a = nodes[poly[o]], b = nodes[poly[(o + k) % n]], c = nodes[poly[(o + k + 1) % n]];
                min = Math.Min(min, Vec2.Cross(b - a, c - a) / ((b - a).Length * (c - a).Length + 1e-300));
            }
            if (min > bestMin) { bestMin = min; bestO = o; }
        }
        var res = new List<int[]>();
        if (bestMin > 1e-6)
        {
            for (int k = 1; k < n - 1; k++) res.Add(new[] { poly[bestO], poly[(bestO + k) % n], poly[(bestO + k + 1) % n] });
            return res;
        }
        while (poly.Count > 3)
        {
            n = poly.Count;
            int best = -1;
            double bestA = 0;
            for (int i = 0; i < n; i++)
            {
                Vec2 a = nodes[poly[(i + n - 1) % n]], b = nodes[poly[i]], c = nodes[poly[(i + 1) % n]];
                double t = Vec2.Cross(b - a, c - b);
                if (t <= 1e-6 * (b - a).Length * (c - b).Length) continue; // вогнутая или почти на прямой
                bool empty = true;
                for (int j = 0; j < n && empty; j++)
                {
                    if (j == i || j == (i + n - 1) % n || j == (i + 1) % n) continue;
                    var pt = nodes[poly[j]];
                    if (Vec2.Cross(b - a, pt - a) >= 0 && Vec2.Cross(c - b, pt - b) >= 0 && Vec2.Cross(a - c, pt - c) >= 0) empty = false;
                }
                if (empty && t > bestA) { bestA = t; best = i; }
            }
            if (best < 0) break;
            res.Add(new[] { poly[(best + n - 1) % n], poly[best], poly[(best + 1) % n] });
            poly.RemoveAt(best);
        }
        for (int k = 1; k < poly.Count - 1; k++) res.Add(new[] { poly[0], poly[k], poly[k + 1] });
        return res;
    }

    private static RawMesh ReadText(MeshFileFormat fmt, string text) =>
        fmt switch { MeshFileFormat.Gmsh => ReadGmsh(text), MeshFileFormat.Su2 => ReadSu2(text), _ => ReadPlot3D(text) };

    public sealed class RawMesh
    {
        public List<Vec2> Nodes = new();
        public List<int[]> Cells = new();
        /// <summary>Имена рёбер (из линейных элементов / граней блоков).</summary>
        public Dictionary<long, string> EdgeZones = EdgeKey.Map<string>();
    }

    // ===================================== Gmsh =====================================

    public static RawMesh ReadGmsh(string text)
    {
        var lines = text.Split('\n').Select(l => l.Trim()).ToArray();
        int Find(string tag) { for (int i = 0; i < lines.Length; i++) if (lines[i] == tag) return i; return -1; }
        int fmtLine = Find("$MeshFormat");
        if (fmtLine < 0) throw new InvalidDataException("Не файл Gmsh: нет раздела $MeshFormat");
        var hdr = Split(lines[fmtLine + 1]);
        double version = Num(hdr[0]);
        if (hdr.Length > 1 && hdr[1] != "0") throw new InvalidDataException("Двоичный файл Gmsh: текстовый разбор читает только ASCII, двоичный файл загружается импортом из файла.");
        if (version >= 3 && version < 4.1 - 1e-9) throw new InvalidDataException($"Версия Gmsh {version} не поддерживается: сохраните в формате 2.2 или 4.1");

        // Физические имена
        var physNames = new Dictionary<(int Dim, int Tag), string>();
        int pn = Find("$PhysicalNames");
        if (pn >= 0)
        {
            int n = (int)Num(lines[pn + 1]);
            for (int k = 0; k < n; k++)
            {
                var l = lines[pn + 2 + k];
                var t = Split(l);
                int q = l.IndexOf('"');
                string name = q >= 0 ? l.Substring(q + 1, l.LastIndexOf('"') - q - 1) : t[2];
                physNames[((int)Num(t[0]), (int)Num(t[1]))] = name;
            }
        }

        var raw = new RawMesh();
        var nodeIndex = new Dictionary<long, int>();
        var lineElems = new List<(long A, long B, string Zone)>();
        var cellElems = new List<long[]>();

        string ZoneName(int phys, int entity)
        {
            if (phys > 0) return physNames.TryGetValue((1, phys), out var nm) ? nm : $"zone-{phys}";
            return entity > 0 ? $"curve-{entity}" : "boundary";
        }

        if (version < 3)
        {
            int nb = Find("$Nodes");
            if (nb < 0) throw new InvalidDataException("Нет раздела $Nodes");
            int nn = (int)Num(lines[nb + 1]);
            for (int k = 0; k < nn; k++)
            {
                var t = Split(lines[nb + 2 + k]);
                nodeIndex[(long)Num(t[0])] = raw.Nodes.Count;
                raw.Nodes.Add(new Vec2(Num(t[1]), Num(t[2])));
            }
            int eb = Find("$Elements");
            if (eb < 0) throw new InvalidDataException("Нет раздела $Elements");
            int ne = (int)Num(lines[eb + 1]);
            for (int k = 0; k < ne; k++)
            {
                var t = Split(lines[eb + 2 + k]);
                int type = (int)Num(t[1]), ntags = (int)Num(t[2]);
                int phys = ntags > 0 ? (int)Num(t[3]) : 0, ent = ntags > 1 ? (int)Num(t[4]) : 0;
                var nodes = t.Skip(3 + ntags).Select(x => (long)Num(x)).ToArray();
                AddElement(type, nodes, () => ZoneName(phys, ent), lineElems, cellElems);
            }
        }
        else
        {
            // Сущности: физические группы кривых
            var curvePhys = new Dictionary<int, int>();
            int en = Find("$Entities");
            if (en >= 0)
            {
                var cnt = Split(lines[en + 1]).Select(x => (int)Num(x)).ToArray();
                int li = en + 2 + cnt[0]; // точки пропускаем
                for (int k = 0; k < cnt[1]; k++)
                {
                    var t = Split(lines[li + k]);
                    int tag = (int)Num(t[0]);
                    int np = (int)Num(t[7]);
                    if (np > 0) curvePhys[tag] = (int)Num(t[8]);
                }
            }
            int nb = Find("$Nodes");
            if (nb < 0) throw new InvalidDataException("Нет раздела $Nodes");
            var h = Split(lines[nb + 1]);
            int blocks = (int)Num(h[0]);
            int li2 = nb + 2;
            for (int b = 0; b < blocks; b++)
            {
                var bh = Split(lines[li2++]);
                int parametric = (int)Num(bh[2]), count = (int)Num(bh[3]);
                var tags = new long[count];
                for (int k = 0; k < count; k++) tags[k] = (long)Num(lines[li2++]);
                for (int k = 0; k < count; k++)
                {
                    var t = Split(lines[li2++]);
                    nodeIndex[tags[k]] = raw.Nodes.Count;
                    raw.Nodes.Add(new Vec2(Num(t[0]), Num(t[1])));
                }
                _ = parametric;
            }
            int eb = Find("$Elements");
            if (eb < 0) throw new InvalidDataException("Нет раздела $Elements");
            var eh = Split(lines[eb + 1]);
            int eblocks = (int)Num(eh[0]);
            int le = eb + 2;
            for (int b = 0; b < eblocks; b++)
            {
                var bh = Split(lines[le++]);
                int dim = (int)Num(bh[0]), ent = (int)Num(bh[1]), type = (int)Num(bh[2]), count = (int)Num(bh[3]);
                for (int k = 0; k < count; k++)
                {
                    var t = Split(lines[le++]);
                    var nodes = t.Skip(1).Select(x => (long)Num(x)).ToArray();
                    int phys = dim == 1 && curvePhys.TryGetValue(ent, out var p) ? p : 0;
                    AddElement(type, nodes, () => ZoneName(phys, ent), lineElems, cellElems);
                }
            }
        }

        int Idx(long tag) => nodeIndex.TryGetValue(tag, out int i) ? i : throw new InvalidDataException($"Элемент ссылается на несуществующий узел {tag}");
        foreach (var c in cellElems) raw.Cells.Add(c.Select(Idx).ToArray());
        foreach (var (a, b, z) in lineElems) raw.EdgeZones[DelaunayMesher.Key(Idx(a), Idx(b))] = z;
        if (raw.Cells.Count == 0) throw new InvalidDataException("В файле нет двумерных элементов (треугольников или четырёхугольников)");
        return raw;
    }

    private static void AddElement(int type, long[] nodes, Func<string> zone, List<(long, long, string)> lines, List<long[]> cells)
    {
        switch (type)
        {
            case 1: case 8: case 26: case 27: case 28: lines.Add((nodes[0], nodes[1], zone())); break;
            case 2: case 9: case 20: case 21: case 22: case 23: case 24: case 25: cells.Add(nodes.Take(3).ToArray()); break;
            case 3: case 10: case 16: case 36: case 37: cells.Add(nodes.Take(4).ToArray()); break;
            case 15: break; // точка
            default: throw new InvalidDataException($"Тип элемента Gmsh {type} не поддерживается (нужна двумерная сетка)");
        }
    }

    /// <summary>Запись сетки в формате Gmsh 2.2 ASCII (физические группы — зоны границы).</summary>
    public static void WriteGmsh(string path, Mesh2D m)
    {
        var sb = new StringBuilder();
        var ci = CultureInfo.InvariantCulture;
        sb.Append("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n");
        var zones = m.BoundaryZoneEdges();
        sb.Append("$PhysicalNames\n").Append(zones.Count + 1).Append('\n');
        for (int zi = 0; zi < zones.Count; zi++) sb.Append("1 ").Append(zi + 1).Append(" \"").Append(zones[zi].Zone).Append("\"\n");
        sb.Append("2 ").Append(zones.Count + 1).Append(" \"fluid\"\n$EndPhysicalNames\n");
        sb.Append("$Nodes\n").Append(m.NodeCount).Append('\n');
        for (int i = 0; i < m.NodeCount; i++)
            sb.Append(i + 1).Append(' ').Append(m.Nodes[i].X.ToString("R", ci)).Append(' ').Append(m.Nodes[i].Y.ToString("R", ci)).Append(" 0\n");
        sb.Append("$EndNodes\n");
        int nb = zones.Sum(z => z.Edges.Count);
        sb.Append("$Elements\n").Append(nb + m.CellCount).Append('\n');
        int id = 1;
        for (int zi = 0; zi < zones.Count; zi++)
            foreach (var (n0, n1) in zones[zi].Edges)
                sb.Append(id++).Append(" 1 2 ").Append(zi + 1).Append(' ').Append(zi + 1).Append(' ').Append(n0 + 1).Append(' ').Append(n1 + 1).Append('\n');
        int fluid = zones.Count + 1;
        foreach (var cell in m.Cells)
        {
            if (cell.Length is 3 or 4)
            {
                sb.Append(id++).Append(cell.Length == 3 ? " 2 2 " : " 3 2 ").Append(fluid).Append(' ').Append(fluid);
                foreach (int n in cell) sb.Append(' ').Append(n + 1);
                sb.Append('\n');
            }
            else
            {
                // Многоугольник (висячие узлы после адаптации) — треугольниками
                foreach (var t in Triangulate(m.Nodes, cell))
                    sb.Append(id++).Append(" 2 2 ").Append(fluid).Append(' ').Append(fluid).Append(' ')
                      .Append(t[0] + 1).Append(' ').Append(t[1] + 1).Append(' ').Append(t[2] + 1).Append('\n');
            }
        }
        // Число элементов могло вырасти из-за разбиения многоугольников — заменить заголовок
        var text = sb.ToString();
        int hdr = text.IndexOf("$Elements\n", StringComparison.Ordinal) + "$Elements\n".Length;
        int eol = text.IndexOf('\n', hdr);
        text = text[..hdr] + (id - 1).ToString(ci) + text[eol..];
        File.WriteAllText(path, text + "$EndElements\n");
    }

    // ===================================== SU2 =====================================

    /// <summary>
    /// SU2 ASCII (2D): NDIME= 2; NELEM= — ячейки (5 — треугольник, 9 — четырёхугольник, номера узлов с нуля);
    /// NPOIN= — координаты; NMARK= — зоны границы (MARKER_TAG=, MARKER_ELEMS=, отрезки типа 3). Комментарии — с «%».
    /// </summary>
    public static RawMesh ReadSu2(string text)
    {
        var lines = text.Split('\n').Select(l => { int c = l.IndexOf('%'); return (c >= 0 ? l[..c] : l).Trim(); }).Where(l => l.Length > 0).ToList();
        int pos = 0;
        string Value(string key)
        {
            while (pos < lines.Count && !lines[pos].StartsWith(key, StringComparison.OrdinalIgnoreCase)) pos++;
            if (pos >= lines.Count) throw new InvalidDataException($"SU2: нет раздела {key}");
            var l = lines[pos++];
            return l[(l.IndexOf('=') + 1)..].Trim();
        }
        int Int(string v, string what) =>
            int.TryParse(v, NumberStyles.Integer, CultureInfo.InvariantCulture, out int k) && k >= 0 ? k : throw new InvalidDataException($"SU2: неверное {what}: «{v}»");
        var raw = new RawMesh();
        int dim = Int(Value("NDIME="), "число измерений");
        if (dim != 2) throw new InvalidDataException($"SU2: поддерживаются только двумерные сетки (NDIME= {dim})");
        // разделы NELEM и NPOIN могут идти в любом порядке
        int save = pos;
        int ne = Int(Value("NELEM="), "число ячеек");
        int elemStart = pos;
        pos = save;
        int np = Int(Value("NPOIN="), "число узлов");
        int nodeStart = pos;
        for (int i = 0; i < np; i++)
        {
            if (nodeStart + i >= lines.Count) throw new InvalidDataException("SU2: файл обрывается в разделе узлов");
            var t = Split(lines[nodeStart + i]);
            if (t.Length < 2) throw new InvalidDataException($"SU2: неверная строка узла: «{lines[nodeStart + i]}»");
            raw.Nodes.Add(new Vec2(Num(t[0]), Num(t[1])));
        }
        for (int i = 0; i < ne; i++)
        {
            if (elemStart + i >= lines.Count) throw new InvalidDataException("SU2: файл обрывается в разделе ячеек");
            var t = Split(lines[elemStart + i]);
            int type = Int(t[0], "тип ячейки");
            int nn = type switch { 5 => 3, 9 => 4, _ => throw new InvalidDataException($"SU2: тип ячейки {type} не поддерживается (нужны 5 — треугольник, 9 — четырёхугольник)") };
            if (t.Length < nn + 1) throw new InvalidDataException($"SU2: в строке ячейки мало узлов: «{lines[elemStart + i]}»");
            var c = new int[nn];
            for (int k = 0; k < nn; k++)
            {
                c[k] = Int(t[k + 1], "номер узла");
                if (c[k] >= np) throw new InvalidDataException($"SU2: номер узла {c[k]} больше числа узлов {np}");
            }
            raw.Cells.Add(c);
        }
        pos = Math.Max(elemStart + ne, nodeStart + np);
        int nm = 0;
        int mk = lines.FindIndex(l => l.StartsWith("NMARK=", StringComparison.OrdinalIgnoreCase));
        if (mk >= 0) { pos = mk; nm = Int(Value("NMARK="), "число зон"); }
        for (int m = 0; m < nm; m++)
        {
            string tag = Value("MARKER_TAG=");
            int cnt = Int(Value("MARKER_ELEMS="), "число отрезков зоны");
            for (int i = 0; i < cnt; i++, pos++)
            {
                if (pos >= lines.Count) throw new InvalidDataException($"SU2: файл обрывается в зоне «{tag}»");
                var t = Split(lines[pos]);
                if (t.Length < 3 || t[0] != "3") throw new InvalidDataException($"SU2: в зоне «{tag}» ожидаются отрезки (тип 3): «{lines[pos]}»");
                int a = Int(t[1], "номер узла"), b = Int(t[2], "номер узла");
                if (a >= np || b >= np) throw new InvalidDataException($"SU2: номер узла вне диапазона в зоне «{tag}»");
                raw.EdgeZones[DelaunayMesher.Key(a, b)] = tag;
            }
        }
        if (raw.Cells.Count == 0) throw new InvalidDataException("В файле нет ячеек");
        return raw;
    }

    /// <summary>Запись сетки в формате SU2 ASCII (многоугольники после адаптации — треугольниками).</summary>
    public static void WriteSu2(string path, Mesh2D m)
    {
        var sb = new StringBuilder();
        var ci = CultureInfo.InvariantCulture;
        sb.Append("% Aero2D\nNDIME= 2\n");
        var elems = new List<int[]>();
        foreach (var cell in m.Cells)
        {
            if (cell.Length is 3 or 4) elems.Add(cell);
            else elems.AddRange(Triangulate(m.Nodes, cell));
        }
        sb.Append("NELEM= ").Append(elems.Count).Append('\n');
        for (int i = 0; i < elems.Count; i++)
        {
            sb.Append(elems[i].Length == 3 ? "5" : "9");
            foreach (int n in elems[i]) sb.Append(' ').Append(n);
            sb.Append(' ').Append(i).Append('\n');
        }
        sb.Append("NPOIN= ").Append(m.NodeCount).Append('\n');
        for (int i = 0; i < m.NodeCount; i++)
            sb.Append(m.Nodes[i].X.ToString("R", ci)).Append(' ').Append(m.Nodes[i].Y.ToString("R", ci)).Append(' ').Append(i).Append('\n');
        var zones = m.BoundaryZoneEdges();
        sb.Append("NMARK= ").Append(zones.Count).Append('\n');
        foreach (var (name, edges) in zones)
        {
            sb.Append("MARKER_TAG= ").Append(name).Append('\n').Append("MARKER_ELEMS= ").Append(edges.Count).Append('\n');
            foreach (var (n0, n1) in edges) sb.Append("3 ").Append(n0).Append(' ').Append(n1).Append('\n');
        }
        File.WriteAllText(path, sb.ToString());
    }

    // ===================================== Plot3D =====================================

    /// <summary>
    /// Plot3D ASCII: [nblocks] ; idim jdim [kdim] для каждого блока ; затем для каждого блока все x, все y, [все z]
    /// (индекс i меняется быстрее всех). Для 3D-файла используется плоскость k = 1.
    /// </summary>
    public static RawMesh ReadPlot3D(string text)
    {
        var tok = text.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
        var v = new double[tok.Length];
        for (int i = 0; i < tok.Length; i++)
        {
            var t = tok[i].Replace('D', 'E').Replace('d', 'e');
            if (!double.TryParse(t, NumberStyles.Float, CultureInfo.InvariantCulture, out v[i]))
                throw new InvalidDataException($"Plot3D: не число «{tok[i]}» (текстовый формат).");
        }
        foreach (bool multi in new[] { true, false })
            foreach (int dims in new[] { 2, 3 })
                if (TryPlot3D(v, multi, dims, out var raw)) return raw!;
        throw new InvalidDataException("Plot3D: не удалось распознать структуру файла (ожидается ASCII-сетка: [число блоков], размеры блоков, координаты x, y[, z])");
    }

    private static bool IsInt(double x) => x >= 1 && x == Math.Floor(x) && x < 1e8;

    private static bool TryPlot3D(double[] v, bool multi, int dims, out RawMesh? raw)
    {
        raw = null;
        int p = 0;
        int nb = 1;
        if (multi) { if (v.Length < 1 || !IsInt(v[0])) return false; nb = (int)v[0]; p = 1; if (nb > 10000) return false; }
        if (p + nb * dims > v.Length) return false;
        var size = new (int I, int J, int K)[nb];
        long total = p + (long)nb * dims;
        for (int b = 0; b < nb; b++)
        {
            for (int d = 0; d < dims; d++) if (!IsInt(v[p + b * dims + d])) return false;
            int ii = (int)v[p + b * dims], jj = (int)v[p + b * dims + 1], kk = dims == 3 ? (int)v[p + b * dims + 2] : 1;
            if (ii < 2 || jj < 2) return false;
            size[b] = (ii, jj, kk);
            total += (long)ii * jj * kk * dims;
        }
        if (total != v.Length) return false;
        raw = new RawMesh();
        int q = p + nb * dims;
        for (int b = 0; b < nb; b++)
        {
            var (ni, nj, nk) = size[b];
            int npts = ni * nj * nk;
            int baseNode = raw.Nodes.Count;
            // плоскость k = 0
            for (int j = 0; j < nj; j++)
                for (int i = 0; i < ni; i++)
                {
                    int idx = i + ni * j;
                    raw.Nodes.Add(new Vec2(v[q + idx], v[q + npts + idx]));
                }
            q += npts * dims;
            int N(int i, int j) => baseNode + i + ni * j;
            for (int j = 0; j < nj - 1; j++)
                for (int i = 0; i < ni - 1; i++)
                    raw.Cells.Add(new[] { N(i, j), N(i + 1, j), N(i + 1, j + 1), N(i, j + 1) });
            string pre = nb > 1 ? $"b{b + 1}-" : "";
            for (int i = 0; i < ni - 1; i++)
            {
                raw.EdgeZones[DelaunayMesher.Key(N(i, 0), N(i + 1, 0))] = pre + "jmin";
                raw.EdgeZones[DelaunayMesher.Key(N(i, nj - 1), N(i + 1, nj - 1))] = pre + "jmax";
            }
            for (int j = 0; j < nj - 1; j++)
            {
                raw.EdgeZones[DelaunayMesher.Key(N(0, j), N(0, j + 1))] = pre + "imin";
                raw.EdgeZones[DelaunayMesher.Key(N(ni - 1, j), N(ni - 1, j + 1))] = pre + "imax";
            }
        }
        return true;
    }

    // ===================================== сборка =====================================

    /// <summary>
    /// Слияние совпадающих узлов (разрезы O/C-сеток, стыки блоков), удаление вырожденных ячеек и неиспользуемых узлов,
    /// построение сетки и наименование зон.
    /// </summary>
    public static Mesh2D Build(RawMesh raw, ZoneNaming naming, double mergeTol = 1e-8)
    {
        int n = raw.Nodes.Count;
        double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
        foreach (var pt in raw.Nodes) { x0 = Math.Min(x0, pt.X); y0 = Math.Min(y0, pt.Y); x1 = Math.Max(x1, pt.X); y1 = Math.Max(y1, pt.Y); }
        double ext = Math.Max(Math.Max(x1 - x0, y1 - y0), 1e-300);
        double tol = mergeTol * ext;
        // Слияние по хешу ячеек размера tol
        var rep = new int[n];
        var grid = new Dictionary<(long, long), List<int>>();
        double cs = Math.Max(tol * 4, 1e-300);
        for (int i = 0; i < n; i++)
        {
            var pt = raw.Nodes[i];
            long gx = (long)Math.Floor((pt.X - x0) / cs), gy = (long)Math.Floor((pt.Y - y0) / cs);
            int found = -1;
            for (long dx = -1; dx <= 1 && found < 0; dx++)
                for (long dy = -1; dy <= 1 && found < 0; dy++)
                    if (grid.TryGetValue((gx + dx, gy + dy), out var lst))
                        foreach (int k in lst) if (Vec2.Dist(raw.Nodes[k], pt) <= tol) { found = k; break; }
            if (found >= 0) rep[i] = found;
            else
            {
                rep[i] = i;
                if (!grid.TryGetValue((gx, gy), out var l2)) grid[(gx, gy)] = l2 = new List<int>();
                l2.Add(i);
            }
        }
        // Ячейки: замена на представителей, удаление повторов
        var cells = new List<int[]>();
        foreach (var c in raw.Cells)
        {
            var lst = new List<int>(c.Length);
            foreach (int k in c) { int r = rep[k]; if (lst.Count == 0 || lst[^1] != r) lst.Add(r); }
            while (lst.Count > 1 && lst[0] == lst[^1]) lst.RemoveAt(lst.Count - 1);
            if (lst.Count < 3 || lst.Distinct().Count() != lst.Count) continue;
            double a = 0;
            for (int k = 0; k < lst.Count; k++) a += Vec2.Cross(raw.Nodes[lst[k]], raw.Nodes[lst[(k + 1) % lst.Count]]);
            if (Math.Abs(a) <= 1e-14 * ext * ext) continue;
            cells.Add(lst.ToArray());
        }
        if (cells.Count == 0) throw new InvalidDataException("После слияния узлов не осталось ячеек");
        // Перенумерация используемых узлов
        var map = new int[n]; Array.Fill(map, -1);
        var nodes = new List<Vec2>();
        foreach (var c in cells) for (int k = 0; k < c.Length; k++) { int o = c[k]; if (map[o] < 0) { map[o] = nodes.Count; nodes.Add(raw.Nodes[o]); } c[k] = map[o]; }
        var tags = EdgeKey.Map<string>();
        foreach (var (key, z) in raw.EdgeZones)
        {
            int a = map[rep[(int)(key >> 32)]], b = map[rep[(int)(key & 0xffffffff)]];
            if (a < 0 || b < 0 || a == b) continue;
            tags[DelaunayMesher.Key(a, b)] = z;
        }
        var mesh = new Mesh2D(nodes, cells, (a, b) => tags.TryGetValue(DelaunayMesher.Key(a, b), out var z) ? z : null);
        if (mesh.CellArea.Any(a => a <= 0)) throw new InvalidDataException("Сетка содержит самопересекающиеся ячейки (неположительная площадь)");
        if (naming == ZoneNaming.ByLoops) mesh = RenameByLoops(mesh);
        return mesh;
    }

    /// <summary>Переименование зон по замкнутым контурам границы: внешний — farfield, внутренние — wall, wall-2, …</summary>
    public static Mesh2D RenameByLoops(Mesh2D m)
    {
        var loops = BoundaryLoops(m);
        if (loops.Count == 0) return m;
        // внешний контур — с наибольшей площадью охвата
        var area = loops.Select(l => Math.Abs(LoopArea(m, l))).ToList();
        int outer = area.IndexOf(area.Max());
        var name = EdgeKey.Map<string>();
        int wall = 0;
        var order = Enumerable.Range(0, loops.Count).Where(i => i != outer)
            .OrderBy(i => loops[i].Min(f => m.FaceCenter[f].X)).ToList();
        foreach (int f in loops[outer]) name[DelaunayMesher.Key(m.FaceN0[f], m.FaceN1[f])] = "farfield";
        foreach (int i in order)
        {
            wall++;
            foreach (int f in loops[i]) name[DelaunayMesher.Key(m.FaceN0[f], m.FaceN1[f])] = wall == 1 ? "wall" : $"wall-{wall}";
        }
        return new Mesh2D(m.Nodes, m.Cells, (a, b) => name.TryGetValue(DelaunayMesher.Key(a, b), out var z) ? z : null) { CellLevel = m.CellLevel, History = m.History };
    }

    /// <summary>Граничные грани, сгруппированные в замкнутые контуры.</summary>
    public static List<List<int>> BoundaryLoops(Mesh2D m)
    {
        var byNode = new Dictionary<int, List<int>>();
        for (int f = m.InternalFaceCount; f < m.FaceCount; f++)
            foreach (int nd in new[] { m.FaceN0[f], m.FaceN1[f] })
            {
                if (!byNode.TryGetValue(nd, out var l)) byNode[nd] = l = new List<int>(2);
                l.Add(f);
            }
        var seen = new HashSet<int>();
        var loops = new List<List<int>>();
        for (int f0 = m.InternalFaceCount; f0 < m.FaceCount; f0++)
        {
            if (seen.Contains(f0)) continue;
            var loop = new List<int>();
            var stack = new Stack<int>(); stack.Push(f0); seen.Add(f0);
            while (stack.Count > 0)
            {
                int f = stack.Pop(); loop.Add(f);
                foreach (int nd in new[] { m.FaceN0[f], m.FaceN1[f] })
                    foreach (int g in byNode[nd]) if (seen.Add(g)) stack.Push(g);
            }
            loops.Add(loop);
        }
        return loops;
    }

    /// <summary>Площадь охватывающего прямоугольника контура (ориентация граничных граней не согласована).</summary>
    private static double LoopArea(Mesh2D m, List<int> loop)
    {
        double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
        foreach (int f in loop) { var p = m.FaceCenter[f]; x0 = Math.Min(x0, p.X); y0 = Math.Min(y0, p.Y); x1 = Math.Max(x1, p.X); y1 = Math.Max(y1, p.Y); }
        return (x1 - x0) * (y1 - y0);
    }

    private static string[] Split(string l) => l.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
    private static double Num(string s) => double.Parse(s, NumberStyles.Float, CultureInfo.InvariantCulture);
}
