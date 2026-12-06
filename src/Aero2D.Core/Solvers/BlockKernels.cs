namespace Aero2D.Core.Solvers;

/// <summary>
/// Ядра для малых плотных блоков (b×b, построчно) блочных разреженных матриц. Указатели без проверок границ и полная
/// развёртка для b = 4 (уравнения Эйлера, НС) и b = 5 (модель SA): независимые цепочки умножений вместо вложенных
/// циклов с проверками — в несколько раз быстрее. Порядок сложения фиксирован (воспроизводимость).
/// </summary>
public static unsafe class BlockKernels
{
    /// <summary>s += M·x.</summary>
    public static void MulAdd(double* m, double* x, double* s, int b)
    {
        if (b == 5)
        {
            double x0 = x[0], x1 = x[1], x2 = x[2], x3 = x[3], x4 = x[4];
            s[0] += m[0] * x0 + m[1] * x1 + m[2] * x2 + m[3] * x3 + m[4] * x4;
            s[1] += m[5] * x0 + m[6] * x1 + m[7] * x2 + m[8] * x3 + m[9] * x4;
            s[2] += m[10] * x0 + m[11] * x1 + m[12] * x2 + m[13] * x3 + m[14] * x4;
            s[3] += m[15] * x0 + m[16] * x1 + m[17] * x2 + m[18] * x3 + m[19] * x4;
            s[4] += m[20] * x0 + m[21] * x1 + m[22] * x2 + m[23] * x3 + m[24] * x4;
            return;
        }
        if (b == 4)
        {
            double x0 = x[0], x1 = x[1], x2 = x[2], x3 = x[3];
            s[0] += m[0] * x0 + m[1] * x1 + m[2] * x2 + m[3] * x3;
            s[1] += m[4] * x0 + m[5] * x1 + m[6] * x2 + m[7] * x3;
            s[2] += m[8] * x0 + m[9] * x1 + m[10] * x2 + m[11] * x3;
            s[3] += m[12] * x0 + m[13] * x1 + m[14] * x2 + m[15] * x3;
            return;
        }
        for (int r = 0; r < b; r++)
        {
            double a = 0;
            for (int c = 0; c < b; c++) a += m[r * b + c] * x[c];
            s[r] += a;
        }
    }

    /// <summary>s += M·x, M — в одинарной точности (накопление в двойной).</summary>
    public static void MulAdd(float* m, double* x, double* s, int b)
    {
        if (b == 5)
        {
            double x0 = x[0], x1 = x[1], x2 = x[2], x3 = x[3], x4 = x[4];
            s[0] += m[0] * x0 + m[1] * x1 + m[2] * x2 + m[3] * x3 + m[4] * x4;
            s[1] += m[5] * x0 + m[6] * x1 + m[7] * x2 + m[8] * x3 + m[9] * x4;
            s[2] += m[10] * x0 + m[11] * x1 + m[12] * x2 + m[13] * x3 + m[14] * x4;
            s[3] += m[15] * x0 + m[16] * x1 + m[17] * x2 + m[18] * x3 + m[19] * x4;
            s[4] += m[20] * x0 + m[21] * x1 + m[22] * x2 + m[23] * x3 + m[24] * x4;
            return;
        }
        if (b == 4)
        {
            double x0 = x[0], x1 = x[1], x2 = x[2], x3 = x[3];
            s[0] += m[0] * x0 + m[1] * x1 + m[2] * x2 + m[3] * x3;
            s[1] += m[4] * x0 + m[5] * x1 + m[6] * x2 + m[7] * x3;
            s[2] += m[8] * x0 + m[9] * x1 + m[10] * x2 + m[11] * x3;
            s[3] += m[12] * x0 + m[13] * x1 + m[14] * x2 + m[15] * x3;
            return;
        }
        for (int r = 0; r < b; r++)
        {
            double a = 0;
            for (int c = 0; c < b; c++) a += m[r * b + c] * x[c];
            s[r] += a;
        }
    }
}
