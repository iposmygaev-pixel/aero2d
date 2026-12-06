using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

/// <summary>Разбиение ячеек сетки на подобласти рекурсивной координатной бисекцией (RCB).</summary>
public static class Partition
{
    /// <summary>
    /// Ячеек на подобласть для параллельного ILU(0). Интерфейсные строки исключаются последними, что ослабляет
    /// предобуславливатель (на C-сетке 11,5 тыс. ячеек при 4 подобластях число итераций GMRES растёт на ~10 %),
    /// поэтому подобласти крупные, а их число ограничено.
    /// </summary>
    public static int CellsPerPart { get; set; } = 2500;
    public static int MaxParts { get; set; } = 16;

    /// <summary>
    /// Разбиение для параллельного предобуславливателя. Число подобластей зависит только от размера сетки
    /// (не от числа потоков), поэтому результат расчёта воспроизводим при любом числе потоков.
    /// null — сетка мала, разбиение не нужно.
    /// </summary>
    public static int[]? ForPreconditioner(Mesh2D m)
    {
        int parts = Math.Min(MaxParts, m.CellCount / CellsPerPart);
        return parts >= 2 ? Rcb(m.CellCenter, parts) : null;
    }

    /// <summary>Номер подобласти для каждой точки; подобласти равны по числу точек (±1).</summary>
    public static int[] Rcb(IReadOnlyList<Vec2> pts, int parts)
    {
        int n = pts.Count;
        var part = new int[n];
        var idx = Enumerable.Range(0, n).ToArray();
        Split(pts, idx, 0, n, 0, Math.Max(1, parts), part);
        return part;
    }

    private static void Split(IReadOnlyList<Vec2> pts, int[] idx, int from, int to, int first, int parts, int[] part)
    {
        if (parts <= 1 || to - from <= 1)
        {
            for (int k = from; k < to; k++) part[idx[k]] = first;
            return;
        }
        double x0 = double.MaxValue, x1 = double.MinValue, y0 = double.MaxValue, y1 = double.MinValue;
        for (int k = from; k < to; k++)
        {
            var p = pts[idx[k]];
            x0 = Math.Min(x0, p.X); x1 = Math.Max(x1, p.X); y0 = Math.Min(y0, p.Y); y1 = Math.Max(y1, p.Y);
        }
        bool byX = x1 - x0 >= y1 - y0;
        // устойчивая сортировка по координате (при равенстве — по номеру) — разбиение детерминировано
        var keys = new (double, int)[to - from];
        for (int k = from; k < to; k++) { var p = pts[idx[k]]; keys[k - from] = (byX ? p.X : p.Y, idx[k]); }
        var seg = idx.AsSpan(from, to - from);
        keys.AsSpan().Sort(seg);
        int left = parts / 2;
        int mid = from + (int)((long)(to - from) * left / parts);
        Split(pts, idx, from, mid, first, left, part);
        Split(pts, idx, mid, to, first + left, parts - left, part);
    }
}
