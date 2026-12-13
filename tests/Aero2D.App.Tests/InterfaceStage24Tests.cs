using Aero2D.App.Services;
using Aero2D.App.Views;
using Aero2D.Core.Post;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.LogicalTree;
using Avalonia.Media;
using Avalonia.Styling;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 24: тёмная тема, настраиваемые клавиши, контекстная справка.</summary>
public class InterfaceStage24Tests
{
    private static AppSettings Fresh()
    {
        var s = new AppSettings();
        AppSettings.Current = s;
        return s;
    }

    // ----- клавиши -----

    [Fact]
    public void Hotkeys_ParseFormatAndNormalize()
    {
        Assert.Equal("F5", Hotkeys.Format(Hotkeys.Parse("F5", out _)));
        Assert.Equal("Ctrl+Shift+S", Hotkeys.Format(Hotkeys.Parse("shift+ctrl+s", out _)));
        Assert.Equal("Ctrl+O", Hotkeys.Format(Hotkeys.Parse("Cmd+O", out _)));
        Assert.Equal("Ctrl+0", Hotkeys.Format(Hotkeys.Parse("Ctrl+0", out _)));
        Assert.Null(Hotkeys.Parse("", out var e0)); Assert.Null(e0);
        Assert.Null(Hotkeys.Parse("Ctrl+Bogus", out var e1)); Assert.NotNull(e1);
        // ⌘ на macOS равноценен Ctrl
        var g = Hotkeys.Normalize(Key.S, KeyModifiers.Meta);
        Assert.Equal(KeyModifiers.Control, g.KeyModifiers);
    }

    [Fact]
    public void Hotkeys_DefaultsMatchAndOverride()
    {
        var s = Fresh();
        try
        {
            Assert.Equal("mesh", Hotkeys.Match(s, Key.F5, KeyModifiers.None));
            Assert.Equal("save", Hotkeys.Match(s, Key.S, KeyModifiers.Meta));
            Assert.Equal("redo", Hotkeys.Match(s, Key.Z, KeyModifiers.Control | KeyModifiers.Shift));
            Assert.Equal("help", Hotkeys.Match(s, Key.F1, KeyModifiers.None));
            Assert.Null(Hotkeys.Match(s, Key.F9, KeyModifiers.None));
            Assert.Empty(Hotkeys.Conflicts(s));
            // Действия без повторов и все умолчания разбираются
            Assert.Equal(Hotkeys.All.Count, Hotkeys.All.Select(a => a.Id).Distinct().Count());
            foreach (var a in Hotkeys.All) Assert.NotNull(Hotkeys.Parse(a.Default, out _));

            Assert.Null(Hotkeys.Set(s, "mesh", "F9"));
            Assert.Equal("mesh", Hotkeys.Match(s, Key.F9, KeyModifiers.None));
            Assert.Null(Hotkeys.Match(s, Key.F5, KeyModifiers.None));
            Assert.Null(Hotkeys.Set(s, "run", "F9"));
            Assert.Single(Hotkeys.Conflicts(s));
            Assert.Null(Hotkeys.Set(s, "run", "default"));
            Assert.False(s.Hotkeys.ContainsKey("run"));
            Assert.Null(Hotkeys.Set(s, "image", ""));
            Assert.Null(Hotkeys.Effective(s)["image"]);
            Assert.NotNull(Hotkeys.Set(s, "nothing", "F2"));
            Assert.NotNull(Hotkeys.Set(s, "mesh", "Ctrl+Bogus"));
            // повторное задание значения по умолчанию не хранится
            Assert.Null(Hotkeys.Set(s, "mesh", "f5"));
            Assert.False(s.Hotkeys.ContainsKey("mesh"));
        }
        finally { Fresh(); }
    }

    [Fact]
    public void Settings_ThemeAndHotkeys_RoundTrip()
    {
        using var tmp = new TempDir();
        var path = tmp.File("settings.json");
        var s = new AppSettings { Theme = "dark" };
        s.Hotkeys["mesh"] = "F9"; s.Hotkeys["no-such-action"] = "F2";
        Assert.True(s.Save(path));
        var r = AppSettings.Load(path);
        Assert.Equal("dark", r.Theme);
        Assert.Equal("F9", r.Hotkeys["MESH"]);
        Assert.False(r.Hotkeys.ContainsKey("no-such-action"));
        File.WriteAllText(path, "{\"Theme\":\"neon\",\"Hotkeys\":null}");
        r = AppSettings.Load(path);
        Assert.Equal("light", r.Theme);
        Assert.Empty(r.Hotkeys);
    }

    [AvaloniaFact]
    public async Task CustomHotkey_RunsAction_AndConsoleCommand()
    {
        Fresh();
        try
        {
            var w = WindowTests.Create();
            Coarse(w.CurrentProject);
            await Run(w, "hotkey mesh F9");
            Assert.Equal("F9", AppSettings.Current.Hotkeys["mesh"]);
            w.KeyPressQwerty(PhysicalKey.F5, RawInputModifiers.None); await WaitIdle(w);
            Assert.Null(w.CurrentProject.Mesh);
            w.KeyPressQwerty(PhysicalKey.F9, RawInputModifiers.None); await WaitIdle(w);
            Assert.NotNull(w.CurrentProject.Mesh);
            await Run(w, "hotkey");
            Assert.Contains("F9", w.ConsoleLog);
            await Run(w, "hotkey run F9");
            Assert.Contains("⚠", w.ConsoleLog);
            await Run(w, "hotkey reset");
            Assert.Empty(AppSettings.Current.Hotkeys);
            await Run(w, "hotkey bogus F2");
            Assert.Contains("Нет действия «bogus»", w.ConsoleLog);
            WindowTests.AssertNoErrors(w);
        }
        finally { Fresh(); }
    }

    [AvaloniaFact]
    public async Task PreferencesPage_EditsHotkeysAndTheme()
    {
        Fresh();
        try
        {
            var w = WindowTests.Create();
            w.Open("preferences");
            var boxes = w.TaskPanelControl.GetLogicalDescendants().OfType<TextBox>().Where(b => b.Tag is string).ToList();
            Assert.Equal(Hotkeys.All.Count, boxes.Count);
            var meshBox = boxes.First(b => (string)b.Tag! == "mesh");
            Assert.Equal("F5", meshBox.Text);
            meshBox.Text = "Ctrl+M";
            meshBox.RaiseEvent(new RoutedEventArgs(InputElement.LostFocusEvent));
            Assert.Equal("Ctrl+M", AppSettings.Current.Hotkeys["mesh"]);
            meshBox.Text = "Ctrl+???";
            meshBox.RaiseEvent(new RoutedEventArgs(InputElement.LostFocusEvent));
            Assert.Equal("Ctrl+M", meshBox.Text);
            Assert.Contains("Клавиша не изменена", w.StatusLine);
            var themeCombo = w.TaskPanelControl.GetLogicalDescendants().OfType<ComboBox>().First(c => c.Items.Count == 3);
            themeCombo.SelectedIndex = 1;
            Assert.Equal("dark", AppSettings.Current.Theme);
            Assert.True(ViewPalette.Dark);
            await Task.CompletedTask;
        }
        finally { Fresh(); if (Application.Current is { } a) a.RequestedThemeVariant = ThemeVariant.Light; }
    }

    // ----- тема -----

    [AvaloniaFact]
    public async Task DarkTheme_ChangesResourcesAndViews_ExportStaysLight()
    {
        Fresh();
        using var tmp = new TempDir();
        try
        {
            var w = WindowTests.Create();
            Coarse(w.CurrentProject);
            await Run(w, "mesh");
            var light = ((ISolidColorBrush)w.Background!).Color;
            Assert.False(ViewPalette.Dark);
            await Run(w, "theme dark");
            Assert.Equal("dark", AppSettings.Current.Theme);
            Assert.Equal(ThemeVariant.Dark, Application.Current!.ActualThemeVariant);
            Assert.True(ViewPalette.Dark);
            var dark = ((ISolidColorBrush)w.Background!).Color;
            Assert.NotEqual(light, dark);
            Assert.True(dark.R < 0x40, "фон окна тёмный");
            Assert.NotEqual(Colors.White, ((ISolidColorBrush)ViewPalette.Paper).Color);
            // снимок графики — в светлой палитре: угол без сетки белый
            var png = tmp.File("g.png");
            w.SaveImageTo(png);
            using (var bmp = new Avalonia.Media.Imaging.Bitmap(png))
            {
                var px = new byte[4];
                var h = System.Runtime.InteropServices.GCHandle.Alloc(px, System.Runtime.InteropServices.GCHandleType.Pinned);
                try { bmp.CopyPixels(new PixelRect(2, 2, 1, 1), h.AddrOfPinnedObject(), 4, 4); }
                finally { h.Free(); }
                Assert.True(px[0] > 0xF0 && px[1] > 0xF0 && px[2] > 0xF0, $"пиксель {px[0]},{px[1]},{px[2]}");
            }
            Assert.False(ViewPalette.ForceLight);
            // Ctrl+Shift+T — переключить обратно
            w.KeyPressQwerty(PhysicalKey.T, RawInputModifiers.Control | RawInputModifiers.Shift);
            Assert.Equal("light", AppSettings.Current.Theme);
            Assert.False(ViewPalette.Dark);
            await Run(w, "theme purple");
            Assert.Contains("Тема: light, dark или system", w.ConsoleLog);
            await Run(w, "theme system");
            Assert.Equal("system", AppSettings.Current.Theme);
            WindowTests.AssertNoErrors(w);
        }
        finally { Fresh(); Application.Current!.RequestedThemeVariant = ThemeVariant.Light; }
    }

    [AvaloniaFact]
    public void AllPages_RenderInDarkTheme()
    {
        Fresh();
        try
        {
            AppSettings.Current.Theme = "dark";
            var w = WindowTests.Create();
            Assert.True(ViewPalette.Dark);
            Assert.True(OpenAllPages(w) > 30);
            WindowTests.AssertNoErrors(w);
        }
        finally { Fresh(); Application.Current!.RequestedThemeVariant = ThemeVariant.Light; }
    }

    // ----- справка -----

    [Fact]
    public void ContextHelp_SectionsExistInManual()
    {
        var md = File.ReadAllText(FindManual());
        var headings = md.Split('\n').Where(l => l.StartsWith('#')).Select(l => l.TrimStart('#').Trim()).ToHashSet();
        foreach (var s in ContextHelp.Sections()) Assert.Contains(s, headings);
        var html = MarkdownHtml.Convert(md, "t", null);
        foreach (var s in ContextHelp.Sections()) Assert.Contains($"id=\"{MarkdownHtml.Anchor(s)}\"", html);
        Assert.Equal("Граничные условия", ContextHelp.Section("bc:farfield"));
        Assert.Equal("Геометрия", ContextHelp.Section("body:0"));
        Assert.Equal("Оптимизация механизации", ContextHelp.Section("flap-optimize"));
        Assert.Equal("Интерфейс", ContextHelp.Section("no-such-page"));
    }

    [AvaloniaFact]
    public async Task F1_OpensManualAtCurrentPageSection_AndHelpButton()
    {
        Fresh();
        var w = WindowTests.Create();
        var opened = new List<string>();
        w.ExternalOpener = p => opened.Add(p);
        foreach (var tag in w.OutlineTags())
            Assert.True(ContextHelp.Section(tag) != "Интерфейс" || tag.StartsWith("body:", StringComparison.Ordinal), "нет раздела справки для " + tag);
        w.Open("polar");
        w.KeyPressQwerty(PhysicalKey.F1, RawInputModifiers.None); await WaitIdle(w);
        Assert.Equal("Поляра", w.LastHelpSection);
        Assert.Single(opened);
        var html = File.ReadAllText(opened[0]);
        Assert.Contains("location.hash = '" + MarkdownHtml.Anchor("Поляра") + "'", html);
        w.Open("mesh-quality");
        w.HelpButton!.RaiseEvent(new RoutedEventArgs(Button.ClickEvent)); await WaitIdle(w);
        Assert.Equal("Качество сетки", w.LastHelpSection);
        w.KeyPressQwerty(PhysicalKey.F1, RawInputModifiers.Shift); await WaitIdle(w);
        Assert.Null(w.LastHelpSection);
        Assert.DoesNotContain("location.hash", File.ReadAllText(opened[^1]));
        await Run(w, "manual Адаптация");
        Assert.Equal("Адаптация", w.LastHelpSection);
        WindowTests.AssertNoErrors(w);
    }

    private static string FindManual()
    {
        for (var d = new DirectoryInfo(AppContext.BaseDirectory); d != null; d = d.Parent)
        {
            var f = Path.Combine(d.FullName, "docs", "manual.md");
            if (File.Exists(f)) return f;
        }
        throw new FileNotFoundException("manual.md");
    }
}
