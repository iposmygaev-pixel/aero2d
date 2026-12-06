using Aero2D.Core.Post;
using Xunit;

namespace Aero2D.Tests;

/// <summary>Руководство пользователя: все рисунки на месте, HTML для встроенной справки собирается.</summary>
public class ManualTests
{
    private static string Docs()
    {
        for (var d = new DirectoryInfo(AppContext.BaseDirectory); d != null; d = d.Parent)
            if (File.Exists(Path.Combine(d.FullName, "docs", "manual.md"))) return Path.Combine(d.FullName, "docs");
        throw new FileNotFoundException("docs/manual.md");
    }

    [Fact]
    public void Manual_ImagesExist_AndHtmlHasSections()
    {
        var docs = Docs();
        var md = File.ReadAllText(Path.Combine(docs, "manual.md"));
        var images = MarkdownHtml.Images(md).ToList();
        Assert.True(images.Count >= 20);
        foreach (var img in images) Assert.True(File.Exists(Path.Combine(docs, img)), "Нет рисунка " + img);
        var html = MarkdownHtml.Convert(md, "Руководство", "file:///docs/");
        Assert.Contains("<base href=\"file:///docs/\">", html);
        Assert.Contains("<nav>", html);
        Assert.Contains("<h3 id=\"параллельный-счёт\">Параллельный счёт</h3>", html);
        Assert.Contains("<table>", html);
        Assert.Contains("<kbd>F1</kbd>", html);
        Assert.DoesNotContain("**", html);
    }

    [Fact]
    public void Markdown_InlineAndBlocks()
    {
        var html = MarkdownHtml.Convert("# T\n\nТекст **жирный**, *курсив*, `a*b*c` и [ссылка](x.html).\n\n- один\n- два\n  - вложенный\n\n```\nкод <x>\n```\n\n| a | b |\n|---|---|\n| 1 | 2 |\n");
        Assert.Contains("<b>жирный</b>", html);
        Assert.Contains("<i>курсив</i>", html);
        Assert.Contains("<code>a*b*c</code>", html);
        Assert.Contains("<a href=\"x.html\">ссылка</a>", html);
        Assert.Contains("<li>два<ul><li>вложенный</li></ul></li>", html);
        Assert.Contains("<pre><code>код &lt;x&gt;</code></pre>", html);
        Assert.Contains("<th>a</th><th>b</th>", html);
        Assert.Contains("<td>1</td><td>2</td>", html);
        Assert.Contains("<code>x|y</code>", MarkdownHtml.Convert("| a | b |\n|---|---|\n| `x\\|y` | 2 |\n"));
    }
}
