using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

/// <summary>
/// Порядок исключения ячеек для ILU-предобуславливателя: «линии» сильной связи (цепочки вытянутых ячеек
/// поперёк пограничного слоя и следа) идут подряд, линии и одиночные ячейки — в порядке обхода в ширину.
/// В вытянутых ячейках связь через длинные грани сильнее в сотни раз; если ячейки такой цепочки стоят в
/// порядке исключения рядом, ILU(0) решает систему вдоль неё почти точно (как неявный решатель по линиям),
/// и GMRES сходится за меньшее число итераций при больших числах Куранта.
/// </summary>
public static class CellOrdering
{
    /// <summary>Отношение наибольшей связи ячейки к наименьшей, начиная с которого ячейка считается вытянутой.</summary>
    public const double AnisotropyThreshold = 4;

    /// <summary>Линии сильной связи: каждая — последовательность соседних ячеек (одиночные ячейки не входят).</summary>
    public static List<int[]> Lines(Mesh2D m)
    {
        int nc = m.CellCount;
        // сила связи через грань ~ длина грани / расстояние между центрами (как у оператора диффузии)
        var w = new double[m.FaceCount];
        var wMax = new double[nc]; var wMin = new double[nc];
        Array.Fill(wMin, double.MaxValue);
        for (int f = 0; f < m.FaceCount; f++)
        {
            int a = m.Owner[f], b = m.Neighbour[f];
            if (b < 0) continue;
            double d = Math.Max((m.CellCenter[b] - m.CellCenter[a]).Length, 1e-300);
            w[f] = m.FaceLength[f] / d;
            wMax[a] = Math.Max(wMax[a], w[f]); wMax[b] = Math.Max(wMax[b], w[f]);
            wMin[a] = Math.Min(wMin[a], w[f]); wMin[b] = Math.Min(wMin[b], w[f]);
        }
        var ratio = new double[nc];
        for (int c = 0; c < nc; c++) ratio[c] = wMin[c] < double.MaxValue && wMin[c] > 0 ? wMax[c] / wMin[c] : 1;

        var inLine = new bool[nc];
        // сначала самые вытянутые ячейки (у стенки), при равенстве — по номеру
        var seeds = Enumerable.Range(0, nc).Where(c => ratio[c] >= AnisotropyThreshold)
            .OrderByDescending(c => ratio[c]).ThenBy(c => c).ToArray();
        var lines = new List<int[]>();
        var fwd = new List<int>(); var back = new List<int>();
        foreach (int s in seeds)
        {
            if (inLine[s]) continue;
            inLine[s] = true;
            fwd.Clear(); back.Clear();
            Grow(m, s, w, wMax, ratio, inLine, fwd);
            Grow(m, s, w, wMax, ratio, inLine, back);
            if (fwd.Count + back.Count == 0) { inLine[s] = false; continue; }
            var line = new int[fwd.Count + back.Count + 1];
            int k = 0;
            for (int i = back.Count - 1; i >= 0; i--) line[k++] = back[i];
            line[k++] = s;
            foreach (int c in fwd) line[k++] = c;
            lines.Add(line);
        }
        return lines;
    }

    /// <summary>Наращивание линии от ячейки start: к соседу с самой сильной связью, пока связь сильная с обеих сторон.</summary>
    private static void Grow(Mesh2D m, int start, double[] w, double[] wMax, double[] ratio, bool[] inLine, List<int> path)
    {
        int cur = start;
        while (true)
        {
            int best = -1; double bw = 0;
            foreach (int f in m.CellFaces[cur])
            {
                int nb = m.Owner[f] == cur ? m.Neighbour[f] : m.Owner[f];
                if (nb < 0 || inLine[nb]) continue;
                if (w[f] > bw || (w[f] == bw && nb < best)) { bw = w[f]; best = nb; }
            }
            // связь должна быть главной и для текущей ячейки, и для соседа, а сосед — вытянутым
            if (best < 0 || bw < 0.5 * wMax[cur] || bw < 0.5 * wMax[best] || ratio[best] < AnisotropyThreshold) return;
            inLine[best] = true;
            path.Add(best);
            cur = best;
        }
    }

    /// <summary>
    /// Последовательность ячеек: линии целиком; линии и одиночные ячейки — по координате центра вдоль
    /// <paramref name="flowDirection"/> (от входа к выходу). Для конвекции исключение «по потоку» делает ILU(0)
    /// устойчивым и почти точным; исключение против потока даёт экспоненциальный рост множителей.
    /// Без направления (нет набегающего потока) — обход в ширину от ячейки 0. Порядок зависит только от сетки.
    /// На сетке без вытянутых ячеек (линий нет) возвращает null — остаётся порядок по подобластям: на изотропных
    /// сетках выигрыша нет, а изменённый путь сходимости на трансзвуке может оказаться хуже.
    /// </summary>
    public static int[]? ForPreconditioner(Mesh2D m, Vec2? flowDirection = null)
    {
        int nc = m.CellCount;
        var lines = Lines(m);
        if (lines.Count == 0) return null;
        Vec2? dirN = flowDirection is { } fd && fd.Length > 0 ? fd.Normalized() : null;
        if (dirN is { } d0) lines = SplitAgainstFlow(m, lines, d0);
        // группа ячейки: номер линии или одиночная ячейка
        var group = new int[nc]; Array.Fill(group, -1);
        var members = new List<int[]>(lines);
        for (int l = 0; l < lines.Count; l++) foreach (int c in lines[l]) group[c] = l;
        for (int c = 0; c < nc; c++) if (group[c] < 0) { group[c] = members.Count; members.Add(new[] { c }); }

        var seq = new int[nc]; int pos = 0;
        if (dirN is { } d)
        {
            var key = new double[members.Count];
            for (int g = 0; g < members.Count; g++)
            {
                double sum = 0;
                foreach (int c in members[g]) sum += Vec2.Dot(m.CellCenter[c], d);
                key[g] = sum / members[g].Length;
            }
            var order = Enumerable.Range(0, members.Count).OrderBy(g => key[g]).ThenBy(g => members[g][0]);
            foreach (int g in order) foreach (int c in members[g]) seq[pos++] = c;
            return seq;
        }
        var seen = new bool[members.Count];
        var queue = new Queue<int>();
        for (int g0 = 0; g0 < members.Count; g0++)
        {
            if (seen[g0]) continue; // несвязные части сетки — по очереди
            seen[g0] = true; queue.Enqueue(g0);
            while (queue.Count > 0)
            {
                int g = queue.Dequeue();
                foreach (int c in members[g]) seq[pos++] = c;
                foreach (int c in members[g])
                    foreach (int f in m.CellFaces[c])
                    {
                        int nb = m.Owner[f] == c ? m.Neighbour[f] : m.Owner[f];
                        if (nb < 0 || seen[group[nb]]) continue;
                        seen[group[nb]] = true; queue.Enqueue(group[nb]);
                    }
            }
        }
        return seq;
    }

    /// <summary>
    /// Линии, идущие вдоль потока, ориентируются от входа к выходу и разрезаются там, где шаг направлен против потока
    /// (например, линия вдоль внешней дуги C-сетки): внутри куска исключение всегда идёт по потоку.
    /// Шаги поперёк потока (линии по нормали к стенке) не разрезаются.
    /// </summary>
    private static List<int[]> SplitAgainstFlow(Mesh2D m, List<int[]> lines, Vec2 d)
    {
        var result = new List<int[]>();
        foreach (var line0 in lines)
        {
            var line = line0;
            double net = Vec2.Dot(m.CellCenter[line[^1]] - m.CellCenter[line[0]], d);
            if (net < 0) { line = (int[])line.Clone(); Array.Reverse(line); }
            int start = 0;
            for (int k = 1; k <= line.Length; k++)
            {
                bool cut = k == line.Length;
                if (!cut)
                {
                    var step = m.CellCenter[line[k]] - m.CellCenter[line[k - 1]];
                    cut = Vec2.Dot(step, d) < -0.5 * step.Length;
                }
                if (!cut) continue;
                if (k - start >= 2) result.Add(line[start..k]);
                start = k;
            }
        }
        return result;
    }
}
