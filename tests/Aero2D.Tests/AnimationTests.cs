using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Xunit;

namespace Aero2D.Tests;

/// <summary>Запись кадров нестационарного решения и экспорт анимации в GIF.</summary>
public class AnimationTests
{
    [Fact]
    public void Recorder_ThinsFramesAndKeepsWholeRun()
    {
        var mesh = StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(1, 1), 6, 6, 1, "farfield", "farfield", "farfield", "farfield", null);
        var s = new FlowSetup();
        s.Boundaries.Add(new BoundaryCondition { Zone = "farfield", Type = BcType.PressureFarfield, Mach = 0.3 });
        s.Unsteady.Enabled = true; s.Unsteady.TimeStep = 1e-3; s.Unsteady.InnerIterations = 2;
        var f = new FvSolver(mesh, s);
        var rec = new FrameRecorder { MaxFrames = 8 };
        f.RunUnsteady(37, (_, _) => { rec.Record(f); return true; });
        Assert.InRange(rec.Count, 4, 8);
        Assert.Equal(8, rec.Every);
        Assert.All(rec.Frames, fr => Assert.Equal(0, fr.Step % rec.Every));
        Assert.Equal(32, rec.Frames[^1].Step);
        var before = f.ExportState();
        rec.Load(f, 0);
        Assert.Equal(before[0], f.W[0], 4); // однородное поле — кадры совпадают с точностью float
        Assert.Equal(8e-3, rec.Frames[0].Time, 12);
    }

    [Fact]
    public void Gif_RoundTripsThroughLzwDecoder()
    {
        int w = 37, h = 23;
        var frames = new List<byte[]>();
        for (int k = 0; k < 3; k++)
        {
            var b = new byte[w * h * 4];
            for (int y = 0; y < h; y++)
                for (int x = 0; x < w; x++)
                {
                    int p = 4 * (y * w + x);
                    b[p] = (byte)(x * 7 + k * 40); b[p + 1] = (byte)(y * 11); b[p + 2] = (byte)((x * y + k) % 251); b[p + 3] = 255;
                }
            frames.Add(b);
        }
        using var ms = new MemoryStream();
        GifWriter.Write(ms, frames, w, h, 100);
        var bytes = ms.ToArray();
        Assert.Equal("GIF89a", System.Text.Encoding.ASCII.GetString(bytes, 0, 6));
        Assert.Equal(0x3B, bytes[^1]);
        // большое изображение со случайным шумом: таблица кодов переполняется и сбрасывается
        var rnd = new Random(1);
        var data = new byte[200_000];
        for (int i = 0; i < data.Length; i++) data[i] = (byte)(rnd.Next(3) == 0 ? rnd.Next(256) : data[Math.Max(0, i - 1)]);
        Assert.Equal(data, Decode(GifWriter.Lzw(data), data.Length));
    }

    /// <summary>Эталонный декодер LZW GIF (минимальный размер кода 8).</summary>
    private static byte[] Decode(byte[] src, int count)
    {
        var outp = new List<byte>(count);
        var dict = new List<byte[]>();
        void Reset() { dict.Clear(); for (int i = 0; i < 256; i++) dict.Add(new[] { (byte)i }); dict.Add(Array.Empty<byte>()); dict.Add(Array.Empty<byte>()); }
        Reset();
        int codeSize = 9, bitPos = 0; byte[]? prev = null;
        int Read()
        {
            int v = 0;
            for (int i = 0; i < codeSize; i++, bitPos++) v |= ((src[bitPos >> 3] >> (bitPos & 7)) & 1) << i;
            return v;
        }
        while (true)
        {
            int code = Read();
            if (code == 256) { Reset(); codeSize = 9; prev = null; continue; }
            if (code == 257) break;
            byte[] entry;
            if (code < dict.Count) entry = dict[code];
            else entry = prev!.Append(prev![0]).ToArray();
            outp.AddRange(entry);
            if (prev != null && dict.Count < 4096) dict.Add(prev.Append(entry[0]).ToArray());
            prev = entry;
            if (dict.Count == (1 << codeSize) && codeSize < 12) codeSize++;
        }
        return outp.ToArray();
    }
}
