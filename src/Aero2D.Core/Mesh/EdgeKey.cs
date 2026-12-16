namespace Aero2D.Core.Mesh;

/// <summary>
/// Ключ неориентированного ребра (пары узлов) и хэш-функция для словарей рёбер.
/// <para>Стандартный хэш <see cref="long"/> в .NET — исключающее ИЛИ старшей и младшей половин, для ключа
/// (a &lt;&lt; 32) | b это a ^ b. У рёбер соседних узлов (a, a + 1) значения a ^ b повторяются (1, 3, 7, …), почти все
/// рёбра структурированной сетки попадали в несколько корзин, и словарь рёбер работал за O(n²): сетка 50 тыс.
/// ячеек собиралась 4.7 с. Здесь ключ перемешивается умножением на 2⁶⁴/φ (хэширование Фибоначчи, Кнут, т. 3, §6.4) —
/// старшие биты произведения зависят от всех битов ключа.</para>
/// </summary>
public static class EdgeKey
{
    /// <summary>Ключ ребра (a, b) — не зависит от порядка узлов.</summary>
    public static long Of(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;

    /// <summary>Узлы ребра по ключу (меньший номер первым).</summary>
    public static (int A, int B) Nodes(long key) => ((int)(key >> 32), (int)(key & 0xffffffff));

    /// <summary>Сравнение ключей рёбер с перемешивающей хэш-функцией.</summary>
    public static IEqualityComparer<long> Comparer { get; } = new MixComparer();

    /// <summary>Пустой словарь рёбер.</summary>
    public static Dictionary<long, T> Map<T>() => new(Comparer);

    /// <summary>Копия словаря рёбер (с перемешивающей хэш-функцией).</summary>
    public static Dictionary<long, T> Map<T>(IDictionary<long, T> source) => new(source, Comparer);

    /// <summary>Пустое множество рёбер.</summary>
    public static HashSet<long> Set() => new(Comparer);

    private sealed class MixComparer : IEqualityComparer<long>
    {
        public bool Equals(long x, long y) => x == y;
        public int GetHashCode(long k) => (int)(((ulong)k * 0x9E3779B97F4A7C15UL) >> 32);
    }
}
