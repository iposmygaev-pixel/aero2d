namespace Aero2D.Core.Solvers;

/// <summary>
/// Параллельные примитивы решателя. Результат не зависит от числа потоков: циклы без общих записей
/// распределяются по потокам произвольно, а суммы (скалярные произведения) считаются по фиксированным
/// блокам и складываются в фиксированном порядке.
/// </summary>
public static class Par
{
    /// <summary>Размер блока суммирования (не зависит от числа потоков — для воспроизводимости).</summary>
    public const int ReduceBlock = 4096;

    /// <summary>Действующее число потоков: 0 — все логические ядра.</summary>
    public static int Resolve(int threads) => threads > 0 ? Math.Min(threads, Environment.ProcessorCount * 4) : Environment.ProcessorCount;

    public static ParallelOptions Options(int threads) => new() { MaxDegreeOfParallelism = Resolve(threads) };

    /// <summary>Цикл по диапазонам [from, to): короткие циклы и один поток — последовательно.</summary>
    public static void For(int n, int threads, Action<int, int> body, int minChunk = 512)
    {
        int t = Resolve(threads);
        if (t <= 1 || n < 2 * minChunk) { if (n > 0) body(0, n); return; }
        int chunks = Math.Min(n / minChunk, 4 * t);
        Parallel.For(0, chunks, new ParallelOptions { MaxDegreeOfParallelism = t }, k =>
        {
            int a = (int)((long)n * k / chunks), b = (int)((long)n * (k + 1) / chunks);
            body(a, b);
        });
    }

    /// <summary>Скалярное произведение с воспроизводимым порядком суммирования.</summary>
    public static double Dot(double[] a, double[] b, int threads)
    {
        int n = a.Length, nb = (n + ReduceBlock - 1) / ReduceBlock;
        if (nb <= 1) return DotRange(a, b, 0, n);
        var part = new double[nb];
        For(nb, threads, (s, e) =>
        {
            for (int k = s; k < e; k++) part[k] = DotRange(a, b, k * ReduceBlock, Math.Min(n, (k + 1) * ReduceBlock));
        }, minChunk: 1);
        double sum = 0;
        for (int k = 0; k < nb; k++) sum += part[k];
        return sum;
    }

    /// <summary>
    /// Σ a[i]·b[i] на [s, e): четыре независимых накопителя (разрывают цепочку зависимостей сложения — в несколько раз
    /// быстрее одного накопителя); порядок суммирования фиксирован и одинаков на любой машине.
    /// </summary>
    public static double DotRange(double[] a, double[] b, int s, int e)
    {
        double r0 = 0, r1 = 0, r2 = 0, r3 = 0;
        int i = s;
        for (; i + 3 < e; i += 4)
        {
            r0 += a[i] * b[i]; r1 += a[i + 1] * b[i + 1];
            r2 += a[i + 2] * b[i + 2]; r3 += a[i + 3] * b[i + 3];
        }
        for (; i < e; i++) r0 += a[i] * b[i];
        return (r0 + r1) + (r2 + r3);
    }

    /// <summary>y += α·x.</summary>
    public static void Axpy(double alpha, double[] x, double[] y, int threads) =>
        For(x.Length, threads, (s, e) => { for (int i = s; i < e; i++) y[i] += alpha * x[i]; }, 8192);

    /// <summary>y = α·x.</summary>
    public static void Scale(double alpha, double[] x, double[] y, int threads) =>
        For(x.Length, threads, (s, e) => { for (int i = s; i < e; i++) y[i] = alpha * x[i]; }, 8192);

    /// <summary>Параллельное копирование нескольких массивов (источник, приёмник); пары не должны пересекаться.</summary>
    public static void Copy(int threads, params (double[] Src, double[] Dst)[] pairs)
    {
        const int Piece = 16384;
        var jobs = new List<(int P, int S, int L)>();
        for (int p = 0; p < pairs.Length; p++)
            for (int s = 0; s < pairs[p].Src.Length; s += Piece) jobs.Add((p, s, Math.Min(Piece, pairs[p].Src.Length - s)));
        For(jobs.Count, threads, (a, b) =>
        {
            for (int k = a; k < b; k++) { var (p, s, l) = jobs[k]; Array.Copy(pairs[p].Src, s, pairs[p].Dst, s, l); }
        }, 4);
    }
}
