namespace Aero2D.Core.Solvers;

/// <summary>
/// Ядра для малых плотных блоков (b×b, построчно) блочных разреженных матриц. Указатели без проверок границ и полная
/// развёртка для b = 4 (уравнения Эйлера, НС), b = 5 (модель SA) и b = 6 (SST): независимые цепочки умножений вместо
/// вложенных циклов с проверками — в несколько раз быстрее. Порядок сложения фиксирован (воспроизводимость) и совпадает
/// с порядком простого цикла по k.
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

    /// <summary>C = A·B (b×b, построчно). C не должна совпадать с A или B.</summary>
    public static void MatMul(double* a, double* b, double* c, int n)
    {
        switch (n)
        {
            case 4: MatMul4(a, b, c); return;
            case 5: MatMul5(a, b, c); return;
            case 6: MatMul6(a, b, c); return;
        }
        for (int r = 0; r < n; r++)
            for (int col = 0; col < n; col++)
            {
                double s = 0;
                for (int k = 0; k < n; k++) s += a[r * n + k] * b[k * n + col];
                c[r * n + col] = s;
            }
    }

    /// <summary>C −= A·B (b×b, построчно): сначала сумма произведений, затем вычитание — как у пары MatMul и вычитания.</summary>
    public static void MulSub(double* a, double* b, double* c, int n)
    {
        switch (n)
        {
            case 4: MulSub4(a, b, c); return;
            case 5: MulSub5(a, b, c); return;
            case 6: MulSub6(a, b, c); return;
        }
        for (int r = 0; r < n; r++)
            for (int col = 0; col < n; col++)
            {
                double s = 0;
                for (int k = 0; k < n; k++) s += a[r * n + k] * b[k * n + col];
                c[r * n + col] -= s;
            }
    }

    private static void MatMul4(double* a, double* b, double* c)
    {
        for (int r = 0; r < 4; r++, a += 4, c += 4)
        {
            double a0 = a[0]; double a1 = a[1]; double a2 = a[2]; double a3 = a[3];
            c[0] = a0 * b[0] + a1 * b[4] + a2 * b[8] + a3 * b[12];
            c[1] = a0 * b[1] + a1 * b[5] + a2 * b[9] + a3 * b[13];
            c[2] = a0 * b[2] + a1 * b[6] + a2 * b[10] + a3 * b[14];
            c[3] = a0 * b[3] + a1 * b[7] + a2 * b[11] + a3 * b[15];
        }
    }

    private static void MulSub4(double* a, double* b, double* c)
    {
        for (int r = 0; r < 4; r++, a += 4, c += 4)
        {
            double a0 = a[0]; double a1 = a[1]; double a2 = a[2]; double a3 = a[3];
            c[0] -= a0 * b[0] + a1 * b[4] + a2 * b[8] + a3 * b[12];
            c[1] -= a0 * b[1] + a1 * b[5] + a2 * b[9] + a3 * b[13];
            c[2] -= a0 * b[2] + a1 * b[6] + a2 * b[10] + a3 * b[14];
            c[3] -= a0 * b[3] + a1 * b[7] + a2 * b[11] + a3 * b[15];
        }
    }

    private static void MatMul5(double* a, double* b, double* c)
    {
        for (int r = 0; r < 5; r++, a += 5, c += 5)
        {
            double a0 = a[0]; double a1 = a[1]; double a2 = a[2]; double a3 = a[3]; double a4 = a[4];
            c[0] = a0 * b[0] + a1 * b[5] + a2 * b[10] + a3 * b[15] + a4 * b[20];
            c[1] = a0 * b[1] + a1 * b[6] + a2 * b[11] + a3 * b[16] + a4 * b[21];
            c[2] = a0 * b[2] + a1 * b[7] + a2 * b[12] + a3 * b[17] + a4 * b[22];
            c[3] = a0 * b[3] + a1 * b[8] + a2 * b[13] + a3 * b[18] + a4 * b[23];
            c[4] = a0 * b[4] + a1 * b[9] + a2 * b[14] + a3 * b[19] + a4 * b[24];
        }
    }

    private static void MulSub5(double* a, double* b, double* c)
    {
        for (int r = 0; r < 5; r++, a += 5, c += 5)
        {
            double a0 = a[0]; double a1 = a[1]; double a2 = a[2]; double a3 = a[3]; double a4 = a[4];
            c[0] -= a0 * b[0] + a1 * b[5] + a2 * b[10] + a3 * b[15] + a4 * b[20];
            c[1] -= a0 * b[1] + a1 * b[6] + a2 * b[11] + a3 * b[16] + a4 * b[21];
            c[2] -= a0 * b[2] + a1 * b[7] + a2 * b[12] + a3 * b[17] + a4 * b[22];
            c[3] -= a0 * b[3] + a1 * b[8] + a2 * b[13] + a3 * b[18] + a4 * b[23];
            c[4] -= a0 * b[4] + a1 * b[9] + a2 * b[14] + a3 * b[19] + a4 * b[24];
        }
    }

    private static void MatMul6(double* a, double* b, double* c)
    {
        for (int r = 0; r < 6; r++, a += 6, c += 6)
        {
            double a0 = a[0]; double a1 = a[1]; double a2 = a[2]; double a3 = a[3]; double a4 = a[4]; double a5 = a[5];
            c[0] = a0 * b[0] + a1 * b[6] + a2 * b[12] + a3 * b[18] + a4 * b[24] + a5 * b[30];
            c[1] = a0 * b[1] + a1 * b[7] + a2 * b[13] + a3 * b[19] + a4 * b[25] + a5 * b[31];
            c[2] = a0 * b[2] + a1 * b[8] + a2 * b[14] + a3 * b[20] + a4 * b[26] + a5 * b[32];
            c[3] = a0 * b[3] + a1 * b[9] + a2 * b[15] + a3 * b[21] + a4 * b[27] + a5 * b[33];
            c[4] = a0 * b[4] + a1 * b[10] + a2 * b[16] + a3 * b[22] + a4 * b[28] + a5 * b[34];
            c[5] = a0 * b[5] + a1 * b[11] + a2 * b[17] + a3 * b[23] + a4 * b[29] + a5 * b[35];
        }
    }

    private static void MulSub6(double* a, double* b, double* c)
    {
        for (int r = 0; r < 6; r++, a += 6, c += 6)
        {
            double a0 = a[0]; double a1 = a[1]; double a2 = a[2]; double a3 = a[3]; double a4 = a[4]; double a5 = a[5];
            c[0] -= a0 * b[0] + a1 * b[6] + a2 * b[12] + a3 * b[18] + a4 * b[24] + a5 * b[30];
            c[1] -= a0 * b[1] + a1 * b[7] + a2 * b[13] + a3 * b[19] + a4 * b[25] + a5 * b[31];
            c[2] -= a0 * b[2] + a1 * b[8] + a2 * b[14] + a3 * b[20] + a4 * b[26] + a5 * b[32];
            c[3] -= a0 * b[3] + a1 * b[9] + a2 * b[15] + a3 * b[21] + a4 * b[27] + a5 * b[33];
            c[4] -= a0 * b[4] + a1 * b[10] + a2 * b[16] + a3 * b[22] + a4 * b[28] + a5 * b[34];
            c[5] -= a0 * b[5] + a1 * b[11] + a2 * b[17] + a3 * b[23] + a4 * b[29] + a5 * b[35];
        }
    }
}
