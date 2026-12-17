namespace Aero2D.Core.Mesh;

/// <summary>
/// История адаптации сетки — то, что нужно для огрубления (<see cref="MeshAdaptation.Coarsen"/>): каждая ячейка,
/// полученная дроблением, принадлежит «семье» — набору детей одной родительской ячейки. Семья хранит семью родителя
/// (для огрубления на несколько уровней), число детей и угловые узлы родителя: при слиянии детей прочие узлы
/// (середины рёбер, центр, спроецированные на стенку узлы) удаляются, если они больше никому не нужны.
/// Узлы исходной сетки (номера меньше <see cref="OriginalNodeCount"/>) не удаляются никогда и сохраняют номера.
/// </summary>
public sealed class RefinementHistory
{
    /// <summary>Семья: семья родительской ячейки (−1 — родитель из исходной сетки), число детей, угловые узлы родителя.</summary>
    public sealed record Family(int Parent, int Size, int[] Corners);

    /// <summary>Число узлов исходной (неадаптированной) сетки: эти узлы идут первыми и не удаляются.</summary>
    public int OriginalNodeCount { get; init; }
    /// <summary>Семья каждой ячейки; −1 — ячейка исходной сетки.</summary>
    public required int[] CellFamily { get; init; }
    public required IReadOnlyList<Family> Families { get; init; }

    public int FamilyOf(int c) => c < CellFamily.Length ? CellFamily[c] : -1;

    /// <summary>
    /// Сжать список семей: оставить только семьи ячеек сетки и их предков, перенумеровать узлы углов
    /// (<paramref name="nodeMap"/>: старый номер → новый, −1 — узел удалён).
    /// </summary>
    internal static RefinementHistory Compact(int originalNodes, int[] cellFamily, IReadOnlyList<Family> families, int[]? nodeMap)
    {
        var live = new bool[families.Count];
        foreach (int f0 in cellFamily)
            for (int f = f0; f >= 0 && !live[f]; f = families[f].Parent) live[f] = true;
        var map = new int[families.Count];
        var list = new List<Family>();
        int count = 0;
        for (int f = 0; f < families.Count; f++) map[f] = live[f] ? count++ : -1;
        for (int f = 0; f < families.Count; f++)
        {
            if (!live[f]) continue;
            var fm = families[f];
            var corners = nodeMap == null ? fm.Corners : fm.Corners.Select(n => n < nodeMap.Length ? nodeMap[n] : -1).Where(n => n >= 0).ToArray();
            list.Add(new Family(fm.Parent >= 0 ? map[fm.Parent] : -1, fm.Size, corners));
        }
        return new RefinementHistory
        {
            OriginalNodeCount = originalNodes,
            CellFamily = cellFamily.Select(f => f >= 0 ? map[f] : -1).ToArray(),
            Families = list,
        };
    }

    /// <summary>Плоское представление для файла проекта: [родитель, число детей, углы…] на семью.</summary>
    public int[][] FamiliesToArrays() => Families.Select(f => new[] { f.Parent, f.Size }.Concat(f.Corners).ToArray()).ToArray();

    public static RefinementHistory? FromArrays(int originalNodes, int[]? cellFamily, int[][]? families, int cellCount)
    {
        if (cellFamily == null || families == null || cellFamily.Length != cellCount) return null;
        var list = new List<Family>(families.Length);
        foreach (var a in families)
        {
            if (a.Length < 2) return null;
            list.Add(new Family(a[0], a[1], a[2..]));
        }
        if (cellFamily.Any(f => f >= list.Count) || list.Any(f => f.Parent >= list.Count)) return null;
        return new RefinementHistory { OriginalNodeCount = originalNodes, CellFamily = cellFamily, Families = list };
    }
}
