using System.Text;
using Aero2D.Core.Geometry;
using PureHDF;

namespace Aero2D.Core.Mesh;

/// <summary>
/// Формат CGNS (поверх HDF5): запись двумерной неструктурированной сетки с зонами границы и полями в центрах ячеек,
/// чтение двумерных неструктурированных (TRI, QUAD, MIXED, отрезки BAR) и структурированных зон.
/// </summary>
public static class Cgns
{
    /// <summary>Поле в центрах ячеек: имя (по возможности по стандарту SIDS — Density, Pressure, …) и значения.</summary>
    public sealed record CellField(string Name, double[] Values);

    // Типы элементов CGNS
    private const int Node = 2, Bar2 = 3, Bar3 = 4, Tri3 = 5, Tri6 = 6, Quad4 = 7, Quad8 = 8, Quad9 = 9, Mixed = 20, NGon = 22, NFace = 23;

    // ===================================== запись =====================================

    /// <summary>
    /// Запись сетки (и полей в центрах ячеек) в CGNS/HDF5. Многоугольники после адаптации пишутся треугольниками,
    /// значения поля в них повторяются. <paramref name="bcType"/> — тип ГУ по стандарту (BCWall, BCFarfield, …) по имени зоны.
    /// </summary>
    public static void Write(string path, Mesh2D m, IReadOnlyList<CellField>? fields = null, Func<string, string>? bcType = null)
    {
        // треугольники, затем четырёхугольники: элементы одного раздела нумеруются подряд
        var tri = new List<(int[] n, int cell)>();
        var quad = new List<(int[] n, int cell)>();
        for (int c = 0; c < m.CellCount; c++)
        {
            var cell = m.Cells[c];
            if (cell.Length == 3) tri.Add((cell, c));
            else if (cell.Length == 4) quad.Add((cell, c));
            else foreach (var t in MeshImport.Triangulate(m.Nodes, cell)) tri.Add((t, c));
        }
        int ne = tri.Count + quad.Count;

        var f = new H5File();
        f.Attributes["name"] = "HDF5 MotherNode";
        f.Attributes["label"] = "Root Node of HDF5 File";
        f.Attributes["type"] = C1("MT\0");
        f[" format"] = C1("IEEE_LITTLE_32\0");
        f[" hdf5version"] = C1("HDF5 Version 1.10.10".PadRight(33, '\0'));
        f["CGNSLibraryVersion"] = Group("CGNSLibraryVersion", "CGNSLibraryVersion_t", "R4", new[] { 3.4f });

        var b = Group("Aero2D", "CGNSBase_t", "I4", new[] { 2, 2 });
        f["Aero2D"] = b;
        var z = Group("Zone", "Zone_t", "I4", new[] { m.NodeCount, ne, 0 }, new ulong[] { 3, 1 });
        b["Zone"] = z;
        z["ZoneType"] = Group("ZoneType", "ZoneType_t", "C1", C1("Unstructured"));

        var gc = Group("GridCoordinates", "GridCoordinates_t", "MT");
        z["GridCoordinates"] = gc;
        gc["CoordinateX"] = Group("CoordinateX", "DataArray_t", "R8", m.Nodes.Select(p => p.X).ToArray());
        gc["CoordinateY"] = Group("CoordinateY", "DataArray_t", "R8", m.Nodes.Select(p => p.Y).ToArray());

        int next = 1;
        void Section(string name, int type, IReadOnlyList<int[]> elems)
        {
            if (elems.Count == 0) return;
            var e = Group(name, "Elements_t", "I4", new[] { type, 0 });
            e["ElementRange"] = Group("ElementRange", "IndexRange_t", "I4", new[] { next, next + elems.Count - 1 });
            var conn = new int[elems.Sum(x => x.Length)];
            int k = 0;
            foreach (var el in elems) foreach (int n in el) conn[k++] = n + 1;
            e["ElementConnectivity"] = Group("ElementConnectivity", "DataArray_t", "I4", conn);
            z[name] = e;
            next += elems.Count;
        }
        Section("TriElements", Tri3, tri.Select(t => t.n).ToList());
        Section("QuadElements", Quad4, quad.Select(t => t.n).ToList());

        var zbc = Group("ZoneBC", "ZoneBC_t", "MT");
        foreach (var zone in m.Zones)
        {
            var edges = m.ZoneFaces(zone.Id).Select(fc => new[] { m.FaceN0[fc], m.FaceN1[fc] }).ToList();
            if (edges.Count == 0) continue;
            string name = UniqueName(zone.Name, z);
            int first = next;
            Section(name, Bar2, edges);
            var bc = Group(name, "BC_t", "C1", C1(bcType?.Invoke(zone.Name) ?? GuessBcType(zone.Name)));
            bc["PointRange"] = Group("PointRange", "IndexRange_t", "I4", new[] { first, next - 1 }, new ulong[] { 2, 1 });
            bc["GridLocation"] = Group("GridLocation", "GridLocation_t", "C1", C1("EdgeCenter"));
            zbc[name] = bc;
        }
        z["ZoneBC"] = zbc;

        if (fields is { Count: > 0 })
        {
            var fs = Group("FlowSolution", "FlowSolution_t", "MT");
            fs["GridLocation"] = Group("GridLocation", "GridLocation_t", "C1", C1("CellCenter"));
            var order = tri.Select(t => t.cell).Concat(quad.Select(t => t.cell)).ToArray();
            foreach (var fd in fields)
            {
                if (fd.Values.Length != m.CellCount) throw new ArgumentException($"Поле {fd.Name}: {fd.Values.Length} значений, ячеек {m.CellCount}");
                var v = new double[ne];
                for (int i = 0; i < ne; i++) v[i] = fd.Values[order[i]];
                fs[fd.Name] = Group(fd.Name, "DataArray_t", "R8", v);
            }
            z["FlowSolution"] = fs;
        }

        f.Write(path, new H5WriteOptions(DefaultStringLength: 33));
        PatchSuperblock(path);
    }

    /// <summary>Тип ГУ CGNS по имени зоны (wall → BCWall, farfield → BCFarfield, …).</summary>
    public static string GuessBcType(string zone)
    {
        var s = zone.ToLowerInvariant();
        if (s.Contains("wall") || s.Contains("airfoil") || s.Contains("flap") || s.Contains("slat")) return "BCWall";
        if (s.Contains("far")) return "BCFarfield";
        if (s.Contains("inlet") || s.Contains("inflow")) return "BCInflow";
        if (s.Contains("outlet") || s.Contains("outflow")) return "BCOutflow";
        if (s.Contains("sym")) return "BCSymmetryPlane";
        return "BCGeneral";
    }

    private static string UniqueName(string name, H5Group parent)
    {
        // имя узла CGNS — не длиннее 32 символов, без «/»
        var n = name.Replace('/', '_');
        if (n.Length > 32) n = n[..32];
        string u = n;
        for (int k = 2; parent.ContainsKey(u); k++) u = (n.Length > 28 ? n[..28] : n) + "_" + k;
        return u;
    }

    private static H5Group Group(string name, string label, string type, object? data = null, ulong[]? dims = null)
    {
        var g = new H5Group();
        g.Attributes["name"] = name;
        g.Attributes["label"] = label;
        g.Attributes["type"] = C1(type + "\0"); // 3 байта, как пишет библиотека CGNS
        g.Attributes["flags"] = new[] { 1 };
        if (data != null) g[" data"] = dims == null ? data : new H5Dataset(data, fileDims: dims);
        return g;
    }

    private static sbyte[] C1(string s) => Encoding.ASCII.GetBytes(s).Select(x => (sbyte)x).ToArray();

    /// <summary>
    /// Библиотека CGNS 3.x открывает файлы с ограничением формата HDF5 1.8 (суперблок версии 2); суперблок версии 3
    /// отличается только флагами SWMR — понизить номер версии и пересчитать контрольную сумму (lookup3).
    /// </summary>
    internal static void PatchSuperblock(string path)
    {
        using var fs = new FileStream(path, FileMode.Open, FileAccess.ReadWrite);
        var h = new byte[48];
        if (fs.Read(h, 0, 48) != 48 || h[8] != 3) return;
        h[8] = 2;
        BitConverter.TryWriteBytes(h.AsSpan(44), HashLittle(h.AsSpan(0, 44)));
        fs.Position = 0;
        fs.Write(h, 0, 48);
    }

    /// <summary>Хеш lookup3 (Дж. Дженкинс), которым HDF5 считает контрольные суммы метаданных.</summary>
    internal static uint HashLittle(ReadOnlySpan<byte> k, uint initval = 0)
    {
        static uint Rot(uint x, int r) => (x << r) | (x >> (32 - r));
        int length = k.Length;
        uint a, b, c;
        a = b = c = 0xdeadbeef + (uint)length + initval;
        int i = 0;
        while (length > 12)
        {
            a += BitConverter.ToUInt32(k.Slice(i, 4)); b += BitConverter.ToUInt32(k.Slice(i + 4, 4)); c += BitConverter.ToUInt32(k.Slice(i + 8, 4));
            a -= c; a ^= Rot(c, 4); c += b;
            b -= a; b ^= Rot(a, 6); a += c;
            c -= b; c ^= Rot(b, 8); b += a;
            a -= c; a ^= Rot(c, 16); c += b;
            b -= a; b ^= Rot(a, 19); a += c;
            c -= b; c ^= Rot(b, 4); b += a;
            i += 12; length -= 12;
        }
        if (length == 0) return c;
        Span<byte> t = stackalloc byte[12];
        t.Clear();
        k.Slice(i, length).CopyTo(t);
        a += BitConverter.ToUInt32(t[..4]); b += BitConverter.ToUInt32(t.Slice(4, 4)); c += BitConverter.ToUInt32(t.Slice(8, 4));
        c ^= b; c -= Rot(b, 14);
        a ^= c; a -= Rot(c, 11);
        b ^= a; b -= Rot(a, 25);
        c ^= b; c -= Rot(b, 16);
        a ^= c; a -= Rot(c, 4);
        b ^= a; b -= Rot(a, 14);
        c ^= b; c -= Rot(b, 24);
        return c;
    }

    // ===================================== чтение =====================================

    /// <summary>
    /// Чтение двумерной сетки из CGNS/HDF5 (первая база с CellDimension = 2, все её зоны).
    /// Неструктурированные зоны: ячейки TRI_3/6, QUAD_4/8/9, MIXED; граничные отрезки BAR_2/3 — зоны по имени раздела,
    /// а ГУ из ZoneBC (по номерам элементов или узлов) переименовывают их. Структурированные зоны: ячейки сетки i×j,
    /// ГУ — по диапазонам индексов. Совпадающие узлы зон сливаются при построении сетки.
    /// </summary>
    public static MeshImport.RawMesh Read(string path)
    {
        using var file = H5File.OpenRead(path);
        var bases = Groups(file).Where(g => Label(g) == "CGNSBase_t").ToList();
        if (bases.Count == 0) throw new InvalidDataException("CGNS: в файле нет базы (CGNSBase_t); формат ADF не поддерживается — нужен CGNS/HDF5");
        var b = bases.FirstOrDefault(g => Ints(g) is { Length: >= 1 } d && d[0] == 2)
            ?? throw new InvalidDataException("CGNS: нет двумерной базы (CellDimension = 2)");
        var raw = new MeshImport.RawMesh();
        int zones = 0;
        foreach (var z in Groups(b).Where(g => Label(g) == "Zone_t"))
        {
            string type = Groups(z).Where(g => Label(g) == "ZoneType_t").Select(Text).FirstOrDefault() ?? "Unstructured";
            if (type == "Structured") ReadStructured(z, raw); else ReadUnstructured(z, raw);
            zones++;
        }
        if (zones == 0) throw new InvalidDataException("CGNS: в базе нет зон");
        if (raw.Cells.Count == 0) throw new InvalidDataException("CGNS: в файле нет двумерных ячеек");
        return raw;
    }

    private static int[] Coordinates(IH5Group z, MeshImport.RawMesh raw, int count)
    {
        var gc = Groups(z).FirstOrDefault(g => Label(g) == "GridCoordinates_t" && Name(g) == "GridCoordinates")
            ?? Groups(z).FirstOrDefault(g => Label(g) == "GridCoordinates_t")
            ?? throw new InvalidDataException($"CGNS: в зоне «{Name(z)}» нет координат");
        double[]? x = null, y = null;
        foreach (var a in Groups(gc).Where(g => Label(g) == "DataArray_t"))
        {
            if (Name(a) == "CoordinateX") x = Doubles(a);
            else if (Name(a) == "CoordinateY") y = Doubles(a);
        }
        if (x == null || y == null) throw new InvalidDataException($"CGNS: в зоне «{Name(z)}» нет CoordinateX/CoordinateY (полярные координаты не поддерживаются)");
        if (x.Length < count || y.Length < count) throw new InvalidDataException($"CGNS: в зоне «{Name(z)}» координат меньше, чем узлов");
        var map = new int[count];
        for (int i = 0; i < count; i++) { map[i] = raw.Nodes.Count; raw.Nodes.Add(new Vec2(x[i], y[i])); }
        return map;
    }

    private static void ReadUnstructured(IH5Group z, MeshImport.RawMesh raw)
    {
        var size = Ints(z) ?? throw new InvalidDataException($"CGNS: у зоны «{Name(z)}» нет размеров");
        int nv = size[0];
        var node = Coordinates(z, raw, nv);
        int N(long k) => k >= 1 && k <= nv ? node[k - 1] : throw new InvalidDataException($"CGNS: номер узла {k} вне диапазона 1…{nv} в зоне «{Name(z)}»");

        var edgeOfElement = new Dictionary<long, long>(); // номер элемента → ключ ребра
        var edgeSection = new Dictionary<long, string>();
        foreach (var e in Groups(z).Where(g => Label(g) == "Elements_t"))
        {
            var hdr = Ints(e) ?? throw new InvalidDataException($"CGNS: раздел «{Name(e)}» без типа элементов");
            int type = hdr[0];
            var range = Groups(e).FirstOrDefault(g => Name(g) == "ElementRange") is { } rg ? Longs(rg) : null;
            var conn = Groups(e).FirstOrDefault(g => Name(g) == "ElementConnectivity") is { } cg ? Longs(cg) : null;
            if (range == null || conn == null) throw new InvalidDataException($"CGNS: раздел «{Name(e)}» без ElementRange/ElementConnectivity");
            if (type is NGon or NFace) throw new InvalidDataException("CGNS: элементы NGON_n/NFACE_n не поддерживаются — экспортируйте сетку элементами TRI/QUAD/MIXED");
            var offsets = Groups(e).FirstOrDefault(g => Name(g) == "ElementStartOffset") is { } og ? Longs(og) : null;
            long id = range[0];
            int pos = 0;
            for (long el = range[0]; el <= range[1] && pos < conn.Length; el++, id++)
            {
                int t = type, n;
                if (type == Mixed)
                {
                    if (offsets != null) { pos = (int)offsets[el - range[0]]; }
                    t = (int)conn[pos++];
                    n = NodesOf(t);
                }
                else n = NodesOf(t);
                if (n <= 0) throw new InvalidDataException($"CGNS: тип элемента {t} не поддерживается (нужна двумерная сетка)");
                if (pos + n > conn.Length) throw new InvalidDataException($"CGNS: раздел «{Name(e)}» обрывается");
                switch (t)
                {
                    case Bar2 or Bar3:
                    {
                        long key = DelaunayMesher.Key(N(conn[pos]), N(conn[pos + 1]));
                        edgeOfElement[id] = key;
                        edgeSection[key] = Name(e);
                        break;
                    }
                    case Tri3 or Tri6: raw.Cells.Add(new[] { N(conn[pos]), N(conn[pos + 1]), N(conn[pos + 2]) }); break;
                    case Quad4 or Quad8 or Quad9: raw.Cells.Add(new[] { N(conn[pos]), N(conn[pos + 1]), N(conn[pos + 2]), N(conn[pos + 3]) }); break;
                }
                pos += n;
            }
        }
        foreach (var (key, name) in edgeSection) raw.EdgeZones[key] = name;

        // ГУ: по номерам элементов (EdgeCenter/FaceCenter) или по узлам (Vertex — по умолчанию)
        HashSet<long>? boundary = null;
        foreach (var bc in BoundaryConditions(z))
        {
            var (loc, ids) = PointSet(bc);
            if (ids == null) continue;
            string name = Name(bc);
            if (loc is "EdgeCenter" or "FaceCenter" or "CellCenter")
            {
                foreach (long i in ids) if (edgeOfElement.TryGetValue(i, out var key)) raw.EdgeZones[key] = name;
            }
            else
            {
                var set = ids.Where(i => i >= 1 && i <= nv).Select(i => node[i - 1]).ToHashSet();
                boundary ??= BoundaryEdges(raw, edgeSection.Keys);
                foreach (long key in boundary)
                    if (set.Contains((int)(key >> 32)) && set.Contains((int)(key & 0xffffffff))) raw.EdgeZones[key] = name;
            }
        }
    }

    private static int NodesOf(int type) => type switch
    {
        Node => 1, Bar2 => 2, Bar3 => 3, Tri3 => 3, Tri6 => 6, Quad4 => 4, Quad8 => 8, Quad9 => 9, _ => -1,
    };

    /// <summary>Рёбра, принадлежащие одной ячейке (граница), плюс заданные отрезками.</summary>
    private static HashSet<long> BoundaryEdges(MeshImport.RawMesh raw, IEnumerable<long> bars)
    {
        var count = new Dictionary<long, int>();
        foreach (var c in raw.Cells)
            for (int k = 0; k < c.Length; k++)
            {
                long key = DelaunayMesher.Key(c[k], c[(k + 1) % c.Length]);
                count[key] = count.GetValueOrDefault(key) + 1;
            }
        var set = count.Where(kv => kv.Value == 1).Select(kv => kv.Key).ToHashSet();
        set.UnionWith(bars);
        return set;
    }

    private static void ReadStructured(IH5Group z, MeshImport.RawMesh raw)
    {
        var size = Ints(z) ?? throw new InvalidDataException($"CGNS: у зоны «{Name(z)}» нет размеров");
        if (size.Length < 6) throw new InvalidDataException($"CGNS: структурированная зона «{Name(z)}» не двумерная");
        int ni = size[0], nj = size[1];
        var node = Coordinates(z, raw, ni * nj);
        int At(int i, int j) => node[j * ni + i];
        for (int j = 0; j + 1 < nj; j++)
            for (int i = 0; i + 1 < ni; i++)
                raw.Cells.Add(new[] { At(i, j), At(i + 1, j), At(i + 1, j + 1), At(i, j + 1) });
        foreach (var bc in BoundaryConditions(z))
        {
            var (loc, ids) = PointSet(bc, range: true);
            if (ids is not { Length: 4 }) continue;
            int i0 = (int)Math.Min(ids[0], ids[2]) - 1, j0 = (int)Math.Min(ids[1], ids[3]) - 1;
            int i1 = (int)Math.Max(ids[0], ids[2]) - 1, j1 = (int)Math.Max(ids[1], ids[3]) - 1;
            // диапазон граней: IFaceCenter — грани постоянного i (рёбра вдоль j), JFaceCenter — постоянного j
            if (loc == "IFaceCenter") j1++;
            else if (loc == "JFaceCenter") i1++;
            i0 = Math.Clamp(i0, 0, ni - 1); i1 = Math.Clamp(i1, 0, ni - 1);
            j0 = Math.Clamp(j0, 0, nj - 1); j1 = Math.Clamp(j1, 0, nj - 1);
            string name = Name(bc);
            if (i0 == i1) for (int j = j0; j < j1; j++) raw.EdgeZones[DelaunayMesher.Key(At(i0, j), At(i0, j + 1))] = name;
            else if (j0 == j1) for (int i = i0; i < i1; i++) raw.EdgeZones[DelaunayMesher.Key(At(i, j0), At(i + 1, j0))] = name;
        }
    }

    private static IEnumerable<IH5Group> BoundaryConditions(IH5Group z) =>
        Groups(z).Where(g => Label(g) == "ZoneBC_t").SelectMany(g => Groups(g).Where(c => Label(c) == "BC_t"));

    /// <summary>Расположение и номера (или диапазон «от, до» — развёрнутый) из PointRange/PointList/ElementRange/ElementList.</summary>
    private static (string loc, long[]? ids) PointSet(IH5Group bc, bool range = false)
    {
        string loc = Groups(bc).Where(g => Label(g) == "GridLocation_t").Select(Text).FirstOrDefault() ?? "Vertex";
        foreach (var g in Groups(bc))
        {
            string n = Name(g);
            if (n is "PointRange" or "ElementRange")
            {
                var r = Longs(g);
                if (r == null) continue;
                if (n == "ElementRange") loc = "EdgeCenter";
                if (range) return (loc, r);
                if (r.Length != 2) return (loc, null);
                long a = Math.Min(r[0], r[1]), b = Math.Max(r[0], r[1]);
                if (b - a > 100_000_000) throw new InvalidDataException("CGNS: слишком большой диапазон ГУ");
                var ids = new long[b - a + 1];
                for (long i = a; i <= b; i++) ids[i - a] = i;
                return (loc, ids);
            }
            if (n is "PointList" or "ElementList")
            {
                if (n == "ElementList") loc = "EdgeCenter";
                return (loc, range ? null : Longs(g));
            }
        }
        return (loc, null);
    }

    // ---------- узлы HDF5 ----------

    private static IEnumerable<IH5Group> Groups(IH5Group g) => g.Children().OfType<IH5Group>();

    private static string Attr(IH5Object o, string name)
    {
        if (!o.AttributeExists(name)) return "";
        var a = o.Attribute(name);
        try
        {
            return a.Read<string>().TrimEnd('\0', ' ');
        }
        catch (Exception)
        {
            var bytes = a.Read<byte[]>();
            int n = Array.IndexOf(bytes, (byte)0);
            return Encoding.ASCII.GetString(bytes, 0, n < 0 ? bytes.Length : n).TrimEnd();
        }
    }

    private static string Name(IH5Object o) => Attr(o, "name");
    private static string Label(IH5Object o) => Attr(o, "label");

    private static IH5Dataset? Data(IH5Group g) => g.LinkExists(" data") ? g.Dataset(" data") : null;

    /// <summary>Текстовые данные узла (C1).</summary>
    private static string Text(IH5Group g)
    {
        if (Data(g) is not { } d) return "";
        var bytes = d.Read<byte[]>();
        int n = Array.IndexOf(bytes, (byte)0);
        return Encoding.ASCII.GetString(bytes, 0, n < 0 ? bytes.Length : n).Trim();
    }

    private static long[]? Longs(IH5Group g)
    {
        if (Data(g) is not { } d) return null;
        var t = d.Type;
        return (t.Class, t.Size) switch
        {
            (H5DataTypeClass.FixedPoint, 4) => d.Read<int[]>().Select(x => (long)x).ToArray(),
            (H5DataTypeClass.FixedPoint, 8) => d.Read<long[]>(),
            _ => throw new InvalidDataException($"CGNS: узел «{Name(g)}» — ожидались целые числа"),
        };
    }

    private static int[]? Ints(IH5Group g) => Longs(g) is { } l ? l.Select(x => checked((int)x)).ToArray() : null;

    private static double[] Doubles(IH5Group g)
    {
        var d = Data(g) ?? throw new InvalidDataException($"CGNS: у узла «{Name(g)}» нет данных");
        var t = d.Type;
        return (t.Class, t.Size) switch
        {
            (H5DataTypeClass.FloatingPoint, 8) => d.Read<double[]>(),
            (H5DataTypeClass.FloatingPoint, 4) => d.Read<float[]>().Select(x => (double)x).ToArray(),
            _ => throw new InvalidDataException($"CGNS: узел «{Name(g)}» — ожидались вещественные числа"),
        };
    }
}
