using System.Globalization;
using System.Net;
using System.Text;
using System.Text.RegularExpressions;

namespace Aero2D.Core.Post;

/// <summary>
/// Простой перевод Markdown в HTML для встроенной справки: заголовки, абзацы, списки, таблицы, блоки кода,
/// цитаты, рисунки, ссылки, полужирный и курсив, код в строке. Оглавление строится по заголовкам второго уровня.
/// </summary>
public static partial class MarkdownHtml
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    public static string Convert(string markdown, string title = "Aero2D", string? baseHref = null)
    {
        var lines = markdown.Replace("\r\n", "\n").Split('\n');
        var body = new StringBuilder();
        var toc = new List<(string Id, string Text)>();
        int i = 0;
        var ids = new HashSet<string>();
        while (i < lines.Length)
        {
            string l = lines[i];
            if (string.IsNullOrWhiteSpace(l)) { i++; continue; }
            if (l.StartsWith("```", StringComparison.Ordinal))
            {
                var code = new StringBuilder();
                for (i++; i < lines.Length && !lines[i].StartsWith("```", StringComparison.Ordinal); i++) code.AppendLine(lines[i]);
                i++;
                body.Append("<pre><code>").Append(WebUtility.HtmlEncode(code.ToString().TrimEnd('\n'))).Append("</code></pre>\n");
                continue;
            }
            var h = HeadingRx().Match(l);
            if (h.Success)
            {
                int lvl = h.Groups[1].Length; string text = h.Groups[2].Value.Trim();
                string id = Slug(text, ids);
                if (lvl == 2) toc.Add((id, text));
                body.Append(Inv, $"<h{lvl} id=\"{id}\">").Append(Inline(text)).Append(Inv, $"</h{lvl}>\n");
                i++; continue;
            }
            if (l.TrimStart().StartsWith('|'))
            {
                var rows = new List<string[]>();
                for (; i < lines.Length && lines[i].TrimStart().StartsWith('|'); i++) rows.Add(SplitRow(lines[i]));
                body.Append("<table>\n");
                for (int r = 0; r < rows.Count; r++)
                {
                    if (r == 1 && rows[r].All(c => Regex.IsMatch(c.Trim(), @"^:?-{2,}:?$"))) continue;
                    string tag = r == 0 ? "th" : "td";
                    body.Append("<tr>");
                    foreach (var c in rows[r]) body.Append(Inv, $"<{tag}>").Append(Inline(c.Trim())).Append(Inv, $"</{tag}>");
                    body.Append("</tr>\n");
                }
                body.Append("</table>\n");
                continue;
            }
            if (ListRx().IsMatch(l))
            {
                bool ordered = char.IsDigit(l.TrimStart()[0]);
                body.Append(ordered ? "<ol>\n" : "<ul>\n");
                while (i < lines.Length && ListRx().IsMatch(lines[i]))
                {
                    var item = new StringBuilder(ListRx().Replace(lines[i], "", 1));
                    for (i++; i < lines.Length && lines[i].StartsWith("  ", StringComparison.Ordinal) && !ListRx().IsMatch(lines[i]); i++) item.Append(' ').Append(lines[i].Trim());
                    // вложенный список (отступ ≥ 2 пробела)
                    if (i < lines.Length && lines[i].StartsWith("  ", StringComparison.Ordinal) && ListRx().IsMatch(lines[i]))
                    {
                        var sub = new StringBuilder("<ul>");
                        for (; i < lines.Length && lines[i].StartsWith("  ", StringComparison.Ordinal) && ListRx().IsMatch(lines[i]); i++)
                            sub.Append("<li>").Append(Inline(ListRx().Replace(lines[i], "", 1))).Append("</li>");
                        sub.Append("</ul>");
                        body.Append("<li>").Append(Inline(item.ToString())).Append(sub).Append("</li>\n");
                        continue;
                    }
                    body.Append("<li>").Append(Inline(item.ToString())).Append("</li>\n");
                }
                body.Append(ordered ? "</ol>\n" : "</ul>\n");
                continue;
            }
            if (l.StartsWith('>'))
            {
                var q = new StringBuilder();
                for (; i < lines.Length && lines[i].StartsWith('>'); i++) q.Append(lines[i].TrimStart('>').Trim()).Append(' ');
                body.Append("<blockquote>").Append(Inline(q.ToString().Trim())).Append("</blockquote>\n");
                continue;
            }
            var para = new StringBuilder();
            for (; i < lines.Length && !string.IsNullOrWhiteSpace(lines[i]) && !IsBlockStart(lines[i]); i++) para.Append(lines[i].Trim()).Append(' ');
            string p = para.ToString().Trim();
            body.Append(p.StartsWith("![", StringComparison.Ordinal) && p.EndsWith(')') && ImageRx().Matches(p).Count == 1 && ImageRx().Match(p).Length == p.Length
                ? "<figure>" + Inline(p) + "</figure>\n"
                : "<p>" + Inline(p) + "</p>\n");
        }
        var sb = new StringBuilder();
        sb.Append("<!DOCTYPE html>\n<html lang=\"ru\"><head><meta charset=\"utf-8\"><title>").Append(WebUtility.HtmlEncode(title)).Append("</title>\n")
          .Append(baseHref != null ? $"<base href=\"{WebUtility.HtmlEncode(baseHref)}\">\n" : "").Append("<style>")
          .Append(Css).Append("</style></head><body>\n");
        if (toc.Count > 2)
        {
            sb.Append("<nav><b>Содержание</b><ol>");
            foreach (var (id, text) in toc) sb.Append(Inv, $"<li><a href=\"#{id}\">").Append(Inline(text)).Append("</a></li>");
            sb.Append("</ol></nav>\n");
        }
        sb.Append("<main>\n").Append(body).Append("</main></body></html>\n");
        return sb.ToString();
    }

    /// <summary>Адреса рисунков в тексте (для проверки, что все файлы на месте).</summary>
    public static IEnumerable<string> Images(string markdown) =>
        ImageRx().Matches(markdown).Select(m => m.Groups[2].Value);

    private const string Css =
        "body{font-family:Segoe UI,Helvetica,Arial,sans-serif;font-size:15px;line-height:1.5;color:#222;margin:0;display:flex}" +
        "nav{position:sticky;top:0;align-self:flex-start;max-height:100vh;overflow:auto;width:250px;flex:none;padding:16px;background:#f2f4f7;border-right:1px solid #d5d9e0;font-size:14px}" +
        "nav ol{padding-left:20px}nav a{color:#1f4e79;text-decoration:none}nav a:hover{text-decoration:underline}" +
        "main{max-width:980px;padding:8px 32px 40px}h1{color:#1f4e79}h2{color:#1f4e79;border-bottom:1px solid #d5d9e0;padding-bottom:4px;margin-top:32px}" +
        "table{border-collapse:collapse;margin:8px 0}th,td{border:1px solid #c9ced6;padding:4px 8px;text-align:left;vertical-align:top}th{background:#eef0f3}" +
        "code{background:#eef0f3;padding:1px 4px;border-radius:3px;font-family:Consolas,Menlo,monospace;font-size:13px}" +
        "pre{background:#f5f6f8;border:1px solid #d5d9e0;padding:8px 12px;overflow:auto}pre code{background:none;padding:0}" +
        "figure{margin:12px 0}img{max-width:100%;border:1px solid #c9ced6}" +
        "blockquote{margin:8px 0;padding:6px 12px;border-left:4px solid #1f4e79;background:#f2f4f7}" +
        "kbd{border:1px solid #b5bac2;border-radius:3px;padding:0 4px;background:#fafafa;font-size:13px}";

    private static bool IsBlockStart(string l) =>
        l.StartsWith("```", StringComparison.Ordinal) || HeadingRx().IsMatch(l) || l.TrimStart().StartsWith('|') || ListRx().IsMatch(l) || l.StartsWith('>');

    private static string[] SplitRow(string l)
    {
        var t = l.Trim();
        if (t.StartsWith('|')) t = t[1..];
        if (t.EndsWith('|') && !t.EndsWith("\\|", StringComparison.Ordinal)) t = t[..^1];
        // «\|» — символ «|» внутри ячейки
        return Regex.Split(t, @"(?<!\\)\|").Select(c => c.Replace("\\|", "|")).ToArray();
    }

    /// <summary>Якорь заголовка в HTML (id), как его строит <see cref="Convert"/> для первого заголовка с этим текстом.</summary>
    public static string Anchor(string headingText) => Slug(headingText, new HashSet<string>());

    private static string Slug(string text, HashSet<string> used)
    {
        var s = Regex.Replace(text.ToLowerInvariant(), @"[^\p{L}\p{Nd}]+", "-").Trim('-');
        if (s.Length == 0) s = "r";
        string id = s; int k = 2;
        while (!used.Add(id)) id = s + "-" + k++;
        return id;
    }

    /// <summary>Строчная разметка: код, рисунки, ссылки, полужирный, курсив, клавиши.</summary>
    private static string Inline(string text)
    {
        var parts = new List<string>();
        // код в строке не размечается дальше
        string t = Regex.Replace(text, "`([^`]+)`", m => { parts.Add("<code>" + WebUtility.HtmlEncode(m.Groups[1].Value) + "</code>"); return $"\u0001{parts.Count - 1}\u0002"; });
        t = WebUtility.HtmlEncode(t);
        t = Regex.Replace(t, @"!\[([^\]]*)\]\(([^)\s]+)\)", m => $"<img src=\"{m.Groups[2].Value}\" alt=\"{m.Groups[1].Value}\">");
        t = Regex.Replace(t, @"\[([^\]]+)\]\(([^)\s]+)\)", m => $"<a href=\"{m.Groups[2].Value}\">{m.Groups[1].Value}</a>");
        t = Regex.Replace(t, @"\*\*(.+?)\*\*", "<b>$1</b>");
        t = Regex.Replace(t, @"(?<![\w*])\*(?!\s)(.+?)(?<!\s)\*(?![\w*])", "<i>$1</i>");
        t = Regex.Replace(t, @"&lt;kbd&gt;(.+?)&lt;/kbd&gt;", "<kbd>$1</kbd>");
        return Regex.Replace(t, "\u0001(\\d+)\u0002", m => parts[int.Parse(m.Groups[1].Value, Inv)]);
    }

    [GeneratedRegex(@"^(#{1,4})\s+(.*)$")] private static partial Regex HeadingRx();
    [GeneratedRegex(@"^\s*(?:[-*]|\d+\.)\s+")] private static partial Regex ListRx();
    [GeneratedRegex(@"!\[([^\]]*)\]\(([^)\s]+)\)")] private static partial Regex ImageRx();
}
