using System.Diagnostics;
using Xunit;
using Xunit.Abstractions;

namespace Aero2D.Tests;

/// <summary>
/// Этап 28: архив для macOS собирается на Linux. Раннеры macOS на GitHub часами стоят в очереди («job was not
/// acquired»), поэтому основной установщик macOS — .zip с Aero2D.app, собранный и проверенный на Linux; образ .dmg —
/// только для тегов и по запросу. Проверки: инструмент проверки подписей Mach-O, сборочные скрипты и workflow.
/// </summary>
public class PackagingStage28Tests(ITestOutputHelper output)
{
    private static string RepoRoot()
    {
        var d = new DirectoryInfo(AppContext.BaseDirectory);
        while (d != null && !File.Exists(Path.Combine(d.FullName, "Aero2D.sln"))) d = d.Parent;
        return d?.FullName ?? throw new DirectoryNotFoundException("Aero2D.sln");
    }

    private static string Read(params string[] path) => File.ReadAllText(Path.Combine(new[] { RepoRoot() }.Concat(path).ToArray()));

    private static (int Code, string Text)? Python(params string[] args)
    {
        var psi = new ProcessStartInfo("python3") { RedirectStandardOutput = true, RedirectStandardError = true, WorkingDirectory = RepoRoot() };
        psi.ArgumentList.Add("-I");
        foreach (var a in args) psi.ArgumentList.Add(a);
        try
        {
            using var p = Process.Start(psi)!;
            string text = p.StandardOutput.ReadToEnd() + p.StandardError.ReadToEnd();
            p.WaitForExit();
            return (p.ExitCode, text);
        }
        catch (System.ComponentModel.Win32Exception) { return null; } // python3 нет (Windows без Python)
    }

    /// <summary>
    /// Самопроверка build/macho-check.py: синтетический Mach-O с подписью ad-hoc проходит, изменённый байт кода
    /// обнаруживается по хэшу страницы, файл без LC_CODE_SIGNATURE считается неподписанным, «fat»-файл разбирается.
    /// </summary>
    [Fact]
    public void MachOCheck_SelfTest()
    {
        var r = Python(Path.Combine("build", "macho-check.py"), "--self-test");
        if (r == null) { output.WriteLine("python3 не найден — пропуск"); return; }
        output.WriteLine(r.Value.Text);
        Assert.Equal(0, r.Value.Code);
        Assert.Contains("Самопроверка пройдена", r.Value.Text);
    }

    [Fact]
    public void MachOCheck_NotMachOFilesIgnored()
    {
        // каталог без файлов Mach-O (исходники) — ничего не проверяется, код 0 и с --require-signed
        var r = Python(Path.Combine("build", "macho-check.py"), "--require-signed", Path.Combine("build", "installer"));
        if (r == null) return;
        Assert.Equal(0, r.Value.Code);
        Assert.Contains("Файлов Mach-O (срезов): 0", r.Value.Text);
    }

    [Fact]
    public void MacZipScripts_SignInstallAndDocument()
    {
        var pack = Read("build", "package-mac-zip.sh");
        Assert.Contains("publish-mac.sh", pack);
        Assert.Contains("macho-check.py", pack);
        Assert.Contains("REQUIRE_SIGNED", pack);
        Assert.Contains("mac-plist.py", pack);
        Assert.Contains("install.sh", pack);
        var install = Read("build", "installer", "mac", "install.sh");
        Assert.Contains("xattr -cr", install);                  // карантин
        Assert.Contains("codesign --force --deep --sign -", install); // подпись ad-hoc на месте
        Assert.Contains("$HOME/Applications", install);          // без прав на /Applications
        Assert.Contains("aero2d-batch", install);
        var readme = Read("build", "installer", "mac", "ПРОЧТИТЕ.txt");
        Assert.Contains("install.sh", readme);
        Assert.Contains("Всё равно открыть", readme);
        var plist = Read("build", "mac-plist.py");
        Assert.Contains("CFBundleDocumentTypes", plist);
        Assert.Contains("a2d", plist);
    }

    /// <summary>
    /// CI: архив .zip — на ubuntu-latest с SDK .NET 10 (подпись ad-hoc на Linux) и обязательной проверкой подписей;
    /// образ .dmg — только для тегов и по запросу и не обязателен для релиза; в релиз попадают только установщики.
    /// </summary>
    [Fact]
    public void Workflow_MacZipOnLinuxDmgOptional()
    {
        var ci = Read(".github", "workflows", "ci.yml").Replace("\r\n", "\n");
        int zip = ci.IndexOf("\n  mac-zip:", StringComparison.Ordinal), mac = ci.IndexOf("\n  mac:", StringComparison.Ordinal);
        Assert.True(zip > 0 && mac > zip);
        var zipJob = ci[zip..mac];
        Assert.Contains("runs-on: ubuntu-latest", zipJob);
        Assert.Contains("10.0.x", zipJob);
        Assert.Contains("REQUIRE_SIGNED: '1'", zipJob);
        Assert.Contains("--self-test", zipJob);
        Assert.Contains("package-mac-zip.sh osx-arm64", zipJob);
        Assert.Contains("package-mac-zip.sh osx-x64", zipJob);
        int win = ci.IndexOf("\n  windows:", StringComparison.Ordinal);
        var macJob = ci[mac..win];
        Assert.Contains("runs-on: macos-latest", macJob);
        Assert.Contains("if: startsWith(github.ref, 'refs/tags/v') || inputs.mac_dmg", macJob);
        Assert.Contains("continue-on-error: true", macJob);
        var release = ci[ci.IndexOf("\n  release:", StringComparison.Ordinal)..];
        Assert.Contains("needs.mac-zip.result == 'success'", release);
        Assert.DoesNotContain("needs.mac.result", release);
        Assert.Contains("pattern: Aero2D-*", release);
    }
}
