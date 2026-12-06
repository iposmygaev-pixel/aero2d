namespace Aero2D.Core.Post;

/// <summary>
/// Анимированный GIF из последовательности кадров BGRA (8 бит на канал). Общая палитра из 256 цветов
/// выбирается по частоте цветов (5 бит на канал) в кадрах; пиксели — ближайший цвет палитры; сжатие LZW.
/// </summary>
public static class GifWriter
{
    /// <summary>Записать кадры (каждый — BGRA, width·height·4 байт, строки без выравнивания).</summary>
    public static void Write(Stream output, IReadOnlyList<byte[]> frames, int width, int height, int delayMs = 80, bool loop = true)
    {
        if (frames.Count == 0) throw new ArgumentException("Нет кадров");
        if (width <= 0 || height <= 0 || width > 65535 || height > 65535) throw new ArgumentOutOfRangeException(nameof(width));
        foreach (var f in frames)
            if (f.Length < width * height * 4) throw new ArgumentException("Размер кадра не совпадает с шириной и высотой");
        var palette = BuildPalette(frames, width * height);
        var map = new byte[32768];
        var mapped = new bool[32768];

        using var w = new BinaryWriter(output, System.Text.Encoding.ASCII, leaveOpen: true);
        w.Write("GIF89a"u8.ToArray());
        w.Write((ushort)width); w.Write((ushort)height);
        w.Write((byte)0xF7); // глобальная палитра, 8 бит, 256 цветов
        w.Write((byte)0); w.Write((byte)0);
        for (int i = 0; i < 256; i++)
        {
            var c = i < palette.Count ? palette[i] : 0;
            w.Write((byte)(c >> 16)); w.Write((byte)(c >> 8)); w.Write((byte)c);
        }
        if (loop)
        {
            w.Write(new byte[] { 0x21, 0xFF, 0x0B });
            w.Write("NETSCAPE2.0"u8.ToArray());
            w.Write(new byte[] { 0x03, 0x01, 0x00, 0x00, 0x00 });
        }
        var idx = new byte[width * height];
        foreach (var f in frames)
        {
            for (int p = 0; p < idx.Length; p++)
            {
                int b = f[4 * p], g = f[4 * p + 1], r = f[4 * p + 2];
                int key = (r >> 3) << 10 | (g >> 3) << 5 | (b >> 3);
                if (!mapped[key]) { map[key] = Nearest(palette, r, g, b); mapped[key] = true; }
                idx[p] = map[key];
            }
            // управление показом: задержка в сотых долях секунды
            w.Write(new byte[] { 0x21, 0xF9, 0x04, 0x00 });
            w.Write((ushort)Math.Max(1, delayMs / 10));
            w.Write(new byte[] { 0x00, 0x00 });
            w.Write((byte)0x2C);
            w.Write((ushort)0); w.Write((ushort)0); w.Write((ushort)width); w.Write((ushort)height);
            w.Write((byte)0);
            w.Write((byte)8);
            WriteBlocks(w, Lzw(idx));
        }
        w.Write((byte)0x3B);
    }

    /// <summary>До 256 самых частых цветов (5 бит на канал) по выборке пикселей всех кадров.</summary>
    private static List<int> BuildPalette(IReadOnlyList<byte[]> frames, int pixels)
    {
        var hist = new int[32768];
        int step = Math.Max(1, (int)((long)pixels * frames.Count / 2_000_000));
        foreach (var f in frames)
            for (int p = 0; p < pixels; p += step)
            {
                int b = f[4 * p], g = f[4 * p + 1], r = f[4 * p + 2];
                hist[(r >> 3) << 10 | (g >> 3) << 5 | (b >> 3)]++;
            }
        return Enumerable.Range(0, 32768).Where(k => hist[k] > 0).OrderByDescending(k => hist[k]).Take(256)
            .Select(k => ((k >> 10) & 31) * 255 / 31 << 16 | ((k >> 5) & 31) * 255 / 31 << 8 | (k & 31) * 255 / 31).ToList();
    }

    private static byte Nearest(List<int> pal, int r, int g, int b)
    {
        int best = 0, bd = int.MaxValue;
        for (int i = 0; i < pal.Count; i++)
        {
            int c = pal[i], dr = (c >> 16 & 255) - r, dg = (c >> 8 & 255) - g, db = (c & 255) - b;
            int d = 3 * dr * dr + 4 * dg * dg + 2 * db * db;
            if (d < bd) { bd = d; best = i; }
        }
        return (byte)best;
    }

    /// <summary>LZW для GIF с начальным размером кода 8 бит (коды переменной длины до 12 бит).</summary>
    internal static byte[] Lzw(byte[] data)
    {
        const int clear = 256, end = 257;
        var outp = new List<byte>(data.Length / 2);
        int bitBuf = 0, bitCount = 0, codeSize = 9, next = 258;
        var dict = new Dictionary<int, int>(5003);
        void Emit(int code)
        {
            bitBuf |= code << bitCount; bitCount += codeSize;
            while (bitCount >= 8) { outp.Add((byte)bitBuf); bitBuf >>= 8; bitCount -= 8; }
        }
        Emit(clear);
        int prefix = data.Length > 0 ? data[0] : 0;
        for (int i = 1; i < data.Length; i++)
        {
            int k = data[i], key = prefix << 8 | k;
            if (dict.TryGetValue(key, out int code)) { prefix = code; continue; }
            Emit(prefix);
            if (next < 4096)
            {
                dict[key] = next++;
                if (next > (1 << codeSize) && codeSize < 12) codeSize++;
            }
            else
            {
                Emit(clear);
                dict.Clear(); next = 258; codeSize = 9;
            }
            prefix = k;
        }
        if (data.Length > 0) Emit(prefix);
        Emit(end);
        if (bitCount > 0) outp.Add((byte)bitBuf);
        return outp.ToArray();
    }

    private static void WriteBlocks(BinaryWriter w, byte[] d)
    {
        for (int i = 0; i < d.Length; i += 255)
        {
            int n = Math.Min(255, d.Length - i);
            w.Write((byte)n); w.Write(d, i, n);
        }
        w.Write((byte)0);
    }
}
