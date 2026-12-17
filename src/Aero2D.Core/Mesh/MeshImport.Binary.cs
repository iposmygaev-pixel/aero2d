using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

/// <summary>Чтение двоичных сеток: Gmsh 2.2 и 4.1 (Mesh.Binary = 1), Plot3D (записи Фортрана или поток C).</summary>
public static partial class MeshImport
{
    // ===================================== Gmsh (двоичный) =====================================

    /// <summary>Двоичный ли файл Gmsh: второе число в строке после $MeshFormat равно 1.</summary>
    public static bool IsBinaryGmsh(byte[] data)
    {
        var r = new ByteCursor(data);
        if (!r.SeekLine("$MeshFormat")) return false;
        var hdr = r.ReadLine().Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
        return hdr.Length > 1 && hdr[1] == "1";
    }

    /// <summary>
    /// Gmsh в двоичном формате (2.2 и 4.1). Разделы $PhysicalNames — текст, $Entities (4.1), $Nodes и $Elements —
    /// двоичные; порядок байтов — по контрольному целому 1 после заголовка, size_t — 4 или 8 байт (из заголовка).
    /// </summary>
    public static RawMesh ReadGmshBinary(byte[] data)
    {
        try { return ReadGmshBinaryCore(data); }
        catch (EndOfStreamException) { throw new InvalidDataException("Gmsh: файл обрезан (неожиданный конец двоичных данных)"); }
        catch (FormatException) { throw new InvalidDataException("Gmsh: повреждённый двоичный файл (ожидалось число в заголовке раздела)"); }
        catch (OverflowException) { throw new InvalidDataException("Gmsh: повреждённый двоичный файл (недопустимое число элементов)"); }
    }

    private static RawMesh ReadGmshBinaryCore(byte[] data)
    {
        var r = new ByteCursor(data);
        if (!r.SeekLine("$MeshFormat")) throw new InvalidDataException("Не файл Gmsh: нет раздела $MeshFormat");
        var hdr = r.ReadLine().Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
        if (hdr.Length < 3) throw new InvalidDataException("Gmsh: неполная строка формата");
        double version = double.Parse(hdr[0], CultureInfo.InvariantCulture);
        if (hdr[1] != "1") throw new InvalidDataException("Gmsh: файл не двоичный");
        int sizeT = int.Parse(hdr[2], CultureInfo.InvariantCulture);
        if (sizeT is not (4 or 8)) throw new InvalidDataException($"Gmsh: размер size_t {sizeT} не поддерживается");
        bool v4 = version >= 4.1 - 1e-9;
        if (!v4 && (version < 2 || version >= 3)) throw new InvalidDataException($"Версия Gmsh {version} не поддерживается: сохраните в формате 2.2 или 4.1");
        int one = r.PeekInt32Raw();
        if (one == 1) r.BigEndian = false;
        else if (BinaryPrimitives.ReverseEndianness(one) == 1) r.BigEndian = true;
        else throw new InvalidDataException("Gmsh: не найдено контрольное целое 1 (повреждённый двоичный файл)");
        r.Skip(4);
        r.SizeT = sizeT;

        var physNames = new Dictionary<(int Dim, int Tag), string>();
        var curvePhys = new Dictionary<int, int>();
        var raw = new RawMesh();
        var nodeIndex = new Dictionary<long, int>();
        var lineElems = new List<(long A, long B, string Zone)>();
        var cellElems = new List<long[]>();
        string ZoneName(int phys, int entity)
        {
            if (phys > 0) return physNames.TryGetValue((1, phys), out var nm) ? nm : $"zone-{phys}";
            return entity > 0 ? $"curve-{entity}" : "boundary";
        }

        bool nodes = false, elements = false;
        while (!r.End)
        {
            string line = r.ReadLine().Trim();
            switch (line)
            {
                case "$PhysicalNames":
                {
                    int n = int.Parse(r.ReadLine().Trim(), CultureInfo.InvariantCulture);
                    for (int k = 0; k < n; k++)
                    {
                        var l = r.ReadLine();
                        var t = l.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
                        int q = l.IndexOf('"');
                        string name = q >= 0 ? l.Substring(q + 1, l.LastIndexOf('"') - q - 1) : t[2];
                        physNames[(int.Parse(t[0], CultureInfo.InvariantCulture), int.Parse(t[1], CultureInfo.InvariantCulture))] = name;
                    }
                    break;
                }
                case "$Entities" when v4:
                {
                    long np = r.SizeTValue(), nc = r.SizeTValue(), ns = r.SizeTValue(), nv = r.SizeTValue();
                    for (long k = 0; k < np; k++) { r.Int32(); r.Skip(24); SkipInts(r, r.SizeTValue()); }
                    for (long k = 0; k < nc; k++)
                    {
                        int tag = r.Int32(); r.Skip(48);
                        long nph = r.SizeTValue();
                        for (long i = 0; i < nph; i++) { int ph = r.Int32(); if (i == 0) curvePhys[tag] = ph; }
                        SkipInts(r, r.SizeTValue());
                    }
                    for (long k = 0; k < ns + nv; k++) { r.Int32(); r.Skip(48); SkipInts(r, r.SizeTValue()); SkipInts(r, r.SizeTValue()); }
                    break;
                }
                case "$Nodes":
                    nodes = true;
                    if (v4)
                    {
                        long blocks = r.SizeTValue(); r.SizeTValue(); r.SizeTValue(); r.SizeTValue();
                        for (long b = 0; b < blocks; b++)
                        {
                            int dim = r.Int32(); r.Int32(); int parametric = r.Int32();
                            long count = r.SizeTValue();
                            var tags = new long[count];
                            for (long k = 0; k < count; k++) tags[k] = r.SizeTValue();
                            int extra = parametric != 0 ? Math.Min(dim, 2) : 0;
                            for (long k = 0; k < count; k++)
                            {
                                double x = r.Double(), y = r.Double(); r.Double();
                                r.Skip(8 * extra);
                                nodeIndex[tags[k]] = raw.Nodes.Count;
                                raw.Nodes.Add(new Vec2(x, y));
                            }
                        }
                    }
                    else
                    {
                        int n = int.Parse(r.ReadLine().Trim(), CultureInfo.InvariantCulture);
                        for (int k = 0; k < n; k++)
                        {
                            int tag = r.Int32();
                            double x = r.Double(), y = r.Double(); r.Double();
                            nodeIndex[tag] = raw.Nodes.Count;
                            raw.Nodes.Add(new Vec2(x, y));
                        }
                    }
                    break;
                case "$Elements":
                    elements = true;
                    if (v4)
                    {
                        long blocks = r.SizeTValue(); r.SizeTValue(); r.SizeTValue(); r.SizeTValue();
                        for (long b = 0; b < blocks; b++)
                        {
                            int dim = r.Int32(), ent = r.Int32(), type = r.Int32();
                            long count = r.SizeTValue();
                            int nn = GmshNodeCount(type);
                            int phys = dim == 1 && curvePhys.TryGetValue(ent, out var p) ? p : 0;
                            for (long k = 0; k < count; k++)
                            {
                                r.SizeTValue();
                                var nd = new long[nn];
                                for (int i = 0; i < nn; i++) nd[i] = r.SizeTValue();
                                AddElement(type, nd, () => ZoneName(phys, ent), lineElems, cellElems);
                            }
                        }
                    }
                    else
                    {
                        int total = int.Parse(r.ReadLine().Trim(), CultureInfo.InvariantCulture);
                        int read = 0;
                        while (read < total)
                        {
                            int type = r.Int32(), follow = r.Int32(), ntags = r.Int32();
                            if (follow <= 0 || ntags < 0) throw new InvalidDataException("Gmsh: повреждённый заголовок блока элементов");
                            int nn = GmshNodeCount(type);
                            for (int k = 0; k < follow; k++)
                            {
                                r.Int32();
                                int phys = 0, ent = 0;
                                for (int i = 0; i < ntags; i++) { int t = r.Int32(); if (i == 0) phys = t; else if (i == 1) ent = t; }
                                var nd = new long[nn];
                                for (int i = 0; i < nn; i++) nd[i] = r.Int32();
                                int ph = phys, en = ent;
                                AddElement(type, nd, () => ZoneName(ph, en), lineElems, cellElems);
                            }
                            read += follow;
                        }
                    }
                    break;
            }
        }
        if (!nodes) throw new InvalidDataException("Нет раздела $Nodes");
        if (!elements) throw new InvalidDataException("Нет раздела $Elements");
        int Idx(long tag) => nodeIndex.TryGetValue(tag, out int i) ? i : throw new InvalidDataException($"Элемент ссылается на несуществующий узел {tag}");
        foreach (var c in cellElems) raw.Cells.Add(c.Select(Idx).ToArray());
        foreach (var (a, b, z) in lineElems) raw.EdgeZones[DelaunayMesher.Key(Idx(a), Idx(b))] = z;
        if (raw.Cells.Count == 0) throw new InvalidDataException("В файле нет двумерных элементов (треугольников или четырёхугольников)");
        return raw;
    }

    private static void SkipInts(ByteCursor r, long n) => r.Skip(checked((int)(4 * n)));

    /// <summary>Число узлов элемента Gmsh по типу (нужно для двоичного формата).</summary>
    public static int GmshNodeCount(int type) => type switch
    {
        1 => 2, 2 => 3, 3 => 4, 8 => 3, 9 => 6, 10 => 9, 15 => 1, 16 => 8, 20 => 9, 21 => 10, 22 => 12, 23 => 15,
        24 => 15, 25 => 21, 26 => 4, 27 => 5, 28 => 6, 36 => 16, 37 => 25,
        _ => throw new InvalidDataException($"Тип элемента Gmsh {type} не поддерживается (нужна двумерная сетка)"),
    };

    // ===================================== Plot3D (двоичный) =====================================

    /// <summary>Похож ли файл на текст (Plot3D formatted): в начале только печатные символы и пробелы.</summary>
    public static bool LooksLikeText(byte[] data)
    {
        int n = Math.Min(data.Length, 4096);
        for (int i = 0; i < n; i++)
        {
            byte b = data[i];
            if (b is (byte)'\n' or (byte)'\r' or (byte)'\t') continue;
            if (b < 0x20 || b > 0x7e) return false;
        }
        return true;
    }

    /// <summary>
    /// Plot3D в двоичном виде: записи Фортрана (unformatted, маркеры длины записи 4 байта) или поток C, одно- и
    /// многоблочный, 2D или 3D (используется плоскость k = 1), одинарная или двойная точность, с массивом iblank или без,
    /// прямой или обратный порядок байтов. Вариант выбирается по точному совпадению размера файла.
    /// </summary>
    public static RawMesh ReadPlot3DBinary(byte[] data)
    {
        foreach (bool big in new[] { false, true })
            foreach (bool fortran in new[] { true, false })
                foreach (bool multi in new[] { true, false })
                    foreach (int dims in new[] { 2, 3 })
                        foreach (int real in new[] { 8, 4 })
                            foreach (bool iblank in new[] { false, true })
                                if (TryPlot3DBinary(data, big, fortran, multi, dims, real, iblank, out var raw)) return raw!;
        throw new InvalidDataException("Plot3D: не удалось распознать двоичный файл (ожидаются записи Фортрана или поток C: [число блоков], размеры блоков, координаты x, y[, z])");
    }

    private static bool TryPlot3DBinary(byte[] data, bool big, bool fortran, bool multi, int dims, int real, bool iblank, out RawMesh? raw)
    {
        raw = null;
        var r = new ByteCursor(data) { BigEndian = big };
        try
        {
            int nb = 1;
            if (multi)
            {
                if (fortran && r.Int32() != 4) return false;
                nb = r.Int32();
                if (fortran && r.Int32() != 4) return false;
                if (nb < 1 || nb > 10000) return false;
            }
            int hdrLen = 4 * dims * nb;
            if (fortran && r.Int32() != hdrLen) return false;
            var size = new (int I, int J, int K)[nb];
            long expect = r.Position;
            for (int b = 0; b < nb; b++)
            {
                int ii = r.Int32(), jj = r.Int32(), kk = dims == 3 ? r.Int32() : 1;
                if (ii < 2 || jj < 2 || kk < 1 || (long)ii * jj * kk > 50_000_000) return false;
                size[b] = (ii, jj, kk);
            }
            if (fortran && r.Int32() != hdrLen) return false;
            // проверка размера файла до чтения координат
            long total = r.Position;
            foreach (var (ii, jj, kk) in size)
            {
                long np = (long)ii * jj * kk;
                long rec = np * dims * real + (iblank ? 4 * np : 0);
                total += rec + (fortran ? 8 : 0);
            }
            if (total != data.Length) return false;
            _ = expect;
            raw = new RawMesh();
            for (int b = 0; b < nb; b++)
            {
                var (ni, nj, nk) = size[b];
                int np = ni * nj * nk;
                if (fortran) r.Int32();
                var x = new double[ni * nj];
                var y = new double[ni * nj];
                for (int d = 0; d < dims; d++)
                    for (int k = 0; k < np; k++)
                    {
                        double v = real == 8 ? r.Double() : r.Single();
                        if (!double.IsFinite(v)) { raw = null; return false; }
                        if (k >= ni * nj) continue; // плоскость k = 1
                        if (d == 0) x[k] = v; else if (d == 1) y[k] = v;
                    }
                if (iblank) r.Skip(4 * np);
                if (fortran) r.Int32();
                AddStructuredBlock(raw, ni, nj, x, y, nb > 1 ? $"b{b + 1}-" : "");
            }
            return true;
        }
        catch (EndOfStreamException) { raw = null; return false; }
    }

    /// <summary>Блок структурированной сетки ni × nj (i быстрее) с зонами imin, imax, jmin, jmax.</summary>
    private static void AddStructuredBlock(RawMesh raw, int ni, int nj, double[] x, double[] y, string pre)
    {
        int baseNode = raw.Nodes.Count;
        for (int k = 0; k < ni * nj; k++) raw.Nodes.Add(new Vec2(x[k], y[k]));
        int N(int i, int j) => baseNode + i + ni * j;
        for (int j = 0; j < nj - 1; j++)
            for (int i = 0; i < ni - 1; i++)
                raw.Cells.Add(new[] { N(i, j), N(i + 1, j), N(i + 1, j + 1), N(i, j + 1) });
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

    /// <summary>Последовательное чтение двоичных данных с выбранным порядком байтов.</summary>
    private sealed class ByteCursor(byte[] data)
    {
        private int _p;
        public bool BigEndian { get; set; }
        /// <summary>Размер size_t (Gmsh 4.1), байт.</summary>
        public int SizeT { get; set; } = 8;
        public int Position => _p;
        public bool End => _p >= data.Length;

        private ReadOnlySpan<byte> Take(int n)
        {
            if (n < 0 || _p + n > data.Length) throw new EndOfStreamException("Неожиданный конец файла");
            var s = data.AsSpan(_p, n); _p += n; return s;
        }
        public void Skip(int n) => Take(n);
        public int PeekInt32Raw() => _p + 4 <= data.Length ? BinaryPrimitives.ReadInt32LittleEndian(data.AsSpan(_p, 4)) : 0;
        public int Int32() { var s = Take(4); return BigEndian ? BinaryPrimitives.ReadInt32BigEndian(s) : BinaryPrimitives.ReadInt32LittleEndian(s); }
        public long Int64() { var s = Take(8); return BigEndian ? BinaryPrimitives.ReadInt64BigEndian(s) : BinaryPrimitives.ReadInt64LittleEndian(s); }
        public long SizeTValue() => SizeT == 8 ? Int64() : (uint)Int32();
        public double Double() { var s = Take(8); return BigEndian ? BinaryPrimitives.ReadDoubleBigEndian(s) : BinaryPrimitives.ReadDoubleLittleEndian(s); }
        public double Single() { var s = Take(4); return BigEndian ? BinaryPrimitives.ReadSingleBigEndian(s) : BinaryPrimitives.ReadSingleLittleEndian(s); }

        /// <summary>Строка ASCII до перевода строки (без него); \r в конце отбрасывается.</summary>
        public string ReadLine()
        {
            int s = _p;
            while (_p < data.Length && data[_p] != (byte)'\n') _p++;
            int e = _p;
            if (_p < data.Length) _p++;
            if (e > s && data[e - 1] == (byte)'\r') e--;
            return Encoding.ASCII.GetString(data, s, e - s);
        }

        /// <summary>Перейти за строку <paramref name="tag"/> (поиск с начала файла).</summary>
        public bool SeekLine(string tag)
        {
            _p = 0;
            while (!End) if (ReadLine().Trim() == tag) return true;
            return false;
        }
    }
}
