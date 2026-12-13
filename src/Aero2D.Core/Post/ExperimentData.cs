using System.Globalization;

namespace Aero2D.Core.Post;

/// <summary>
/// Экспериментальные (или любые сторонние) точки для наложения на графики: два столбца чисел из CSV или текста.
/// Разделители — «;», табуляция, запятая или пробелы; при «;» и табуляции допускается десятичная запятая.
/// Строки, которые не начинаются с числа (заголовки, комментарии «#», «%», «//»), пропускаются.
/// Третий и следующие столбцы — дополнительные кривые с общим X (имена — из заголовка, если он есть).
/// </summary>
public static class ExperimentData
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;

    /// <summary>Разобрать текст: одна или несколько кривых (по столбцам Y).</summary>
    public static List<PlotLine> Parse(string text, string name = "эксперимент")
    {
        var lines = text.Replace("\r", "").Split('\n');
        string[]? header = null;
        var rows = new List<double[]>();
        foreach (var raw in lines)
        {
            var line = raw.Trim();
            if (line.Length == 0 || line.StartsWith('#') || line.StartsWith('%') || line.StartsWith("//", StringComparison.Ordinal)) continue;
            var cells = Split(line);
            var nums = new double[cells.Length];
            bool ok = cells.Length >= 2;
            for (int i = 0; i < cells.Length && ok; i++) ok = TryNumber(cells[i], line, out nums[i]);
            if (!ok)
            {
                if (rows.Count == 0) header = cells; // строка заголовка (последняя перед данными)
                continue;
            }
            rows.Add(nums);
        }
        if (rows.Count == 0) throw new FormatException("Нет строк с двумя числами");
        int ny = rows.Min(r => r.Length) - 1;
        var res = new List<PlotLine>();
        for (int k = 1; k <= ny; k++)
        {
            string n = ny == 1 ? name : header != null && header.Length > k && header[k].Length > 0 ? name + ": " + header[k] : $"{name} {k}";
            res.Add(new PlotLine(n, rows.Select(r => (r[0], r[k])).ToList()));
        }
        return res;
    }

    /// <summary>Прочитать файл; имя кривой — имя файла без расширения.</summary>
    public static List<PlotLine> Load(string path) => Parse(File.ReadAllText(path), Path.GetFileNameWithoutExtension(path));

    private static string[] Split(string line)
    {
        if (line.Contains(';')) return line.Split(';').Select(c => c.Trim()).ToArray();
        if (line.Contains('\t')) return line.Split('\t').Select(c => c.Trim()).Where(c => c.Length > 0).ToArray();
        if (line.Contains(',') && !line.Contains(' ')) return line.Split(',').Select(c => c.Trim()).ToArray();
        if (line.Contains(',')) return line.Split(new[] { ',', ' ' }, StringSplitOptions.RemoveEmptyEntries);
        return line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
    }

    private static bool TryNumber(string cell, string line, out double v)
    {
        // десятичная запятая — только когда столбцы разделены не запятыми
        string c = (line.Contains(';') || line.Contains('\t')) ? cell.Replace(',', '.') : cell;
        return double.TryParse(c, NumberStyles.Float, Ci, out v) && double.IsFinite(v);
    }
}
