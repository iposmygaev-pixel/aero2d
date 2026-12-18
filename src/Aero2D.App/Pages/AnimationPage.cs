using System.Runtime.InteropServices;
using Aero2D.App.Views;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;

namespace Aero2D.App;

/// <summary>Параметры показа и записи анимации.</summary>
public sealed class AnimationOptions
{
    public bool Record { get; set; } = true;
    public int MaxFrames { get; set; } = 200;
    public int FramesPerSecond { get; set; } = 12;
    /// <summary>Единый диапазон шкалы по всем кадрам (иначе — по каждому кадру).</summary>
    public bool FixedRange { get; set; } = true;
}

// Анимация нестационарных полей: кадры записываются во время расчёта, показываются ползунком или
// воспроизведением, экспортируются в GIF или последовательность PNG.
public partial class MainWindow
{
    private readonly FrameRecorder _recorder = new();
    private readonly AnimationOptions _anim = new();
    /// <summary>Точное текущее решение, сохранённое на время показа кадров (null — показывается текущее решение).</summary>
    private double[]? _animSaved;
    private FvSolver? _animSolver;
    private int _animFrame = -1;
    private DispatcherTimer? _animTimer;
    private (double Min, double Max)? _animRange;
    private FieldKind _animRangeField;
    private string? _animRangeCustom;

    /// <summary>Записать кадр после шага по времени (поток расчёта).</summary>
    private void RecordFrame(FvSolver s)
    {
        lock (_recorder)
        {
            _recorder.Enabled = _anim.Record; _recorder.MaxFrames = Math.Max(2, _anim.MaxFrames);
            _recorder.Record(s);
        }
    }

    /// <summary>Вернуть в решатель текущее решение после показа кадров.</summary>
    private void EndAnimation(bool redraw = false)
    {
        _animTimer?.Stop();
        if (_animSaved != null && _animSolver != null && ReferenceEquals(_animSolver, _p.Solver))
            _animSolver.ImportState(_animSaved);
        bool was = _animSaved != null;
        _animSaved = null; _animSolver = null; _animFrame = -1;
        if (was && redraw && _p.Solver != null && _gfx is Gfx.Contours or Gfx.Vectors) ShowResults();
    }

    private void ShowFrame(int i)
    {
        var s = _p.Solver;
        if (s == null || _recorder.Count == 0) return;
        i = Math.Clamp(i, 0, _recorder.Count - 1);
        if (_animSaved == null) { _animSaved = s.ExportState(); _animSolver = s; }
        FrameRecorder.Frame fr;
        lock (_recorder) { _recorder.Load(s, i); fr = _recorder.Frames[i]; }
        _animFrame = i;
        if (_animSlider != null && _currentPage == "animation" && (int)_animSlider.Value != i) _animSlider.Value = i;
        if (_gfx is not (Gfx.Contours or Gfx.Vectors)) _gfx = Gfx.Contours;
        var m = _p.Mesh!;
        if (Graphics.Mesh != m) { Graphics.SetMesh(m); Graphics.Fit(); }
        ViewTabs.SelectedIndex = 0;
        if (_gfx == Gfx.Vectors)
        {
            Graphics.CellVectors = Enumerable.Range(0, m.CellCount).Select(s.Velocity).ToArray();
            Graphics.ShowVectors = true;
        }
        if (_gfx == Gfx.Contours || Graphics.ShowContours)
        {
            var cv = CurrentFieldValues(m, s) ?? Fields.CellValues(m, s, _field, _quality);
            Graphics.Banded = _banded; Graphics.Levels = _levels;
            var range = _anim.FixedRange ? FrameRange() : null;
            if (!_autoRange) range = (_rangeMin, _rangeMax);
            Graphics.SetField(cv, Fields.ToNodes(m, cv), range?.Min, range?.Max);
            Graphics.ShowContours = true;
            Graphics.Title = CurrentFieldTitle();
        }
        else Graphics.Title = "Векторы скорости";
        Graphics.ShowMesh = _contourMesh;
        Graphics.Subtitle = string.Create(Ci, $"{_p.Name} — t = {fr.Time:G5} с, шаг {fr.Step}, кадр {i + 1} из {_recorder.Count}") +
            (_p.Setup.Motion.Enabled ? string.Create(Ci, $", Δα = {fr.AngleDeg:F2}°") : "");
        Graphics.Refresh();
    }

    /// <summary>Диапазон величины по всем кадрам (вычисляется один раз для выбранной величины).</summary>
    private (double Min, double Max)? FrameRange()
    {
        if (_animRange is { } r && _animRangeField == _field && _animRangeCustom == _customField) return r;
        var s = _p.Solver!; var m = _p.Mesh!;
        double lo = double.MaxValue, hi = double.MinValue;
        lock (_recorder)
            for (int i = 0; i < _recorder.Count; i++)
            {
                _recorder.Load(s, i);
                foreach (var v in Fields.ToNodes(m, CurrentFieldValues(m, s) ?? Fields.CellValues(m, s, _field, _quality)))
                    if (double.IsFinite(v)) { lo = Math.Min(lo, v); hi = Math.Max(hi, v); }
            }
        if (_animFrame >= 0) lock (_recorder) _recorder.Load(s, _animFrame);
        if (!(hi > lo)) return null;
        _animRange = (lo, hi); _animRangeField = _field; _animRangeCustom = _customField;
        return _animRange;
    }

    private void PageAnimation(string tag)
    {
        TaskTitle.Text = "Анимация";
        var g = NewGrid();
        g.AddObject(_anim, "Record", "MaxFrames", "FramesPerSecond", "FixedRange");
        g.Changed += n => { if (n == "FixedRange") { _animRange = null; if (_animFrame >= 0) ShowFrame(_animFrame); } };
        int n;
        lock (_recorder) n = _recorder.Count;
        if (n == 0 || _p.Solver == null)
        {
            Note("Кадры записываются во время нестационарного расчёта (страница «Время»): поле решения через каждые " +
                 "несколько шагов. Когда кадров становится больше заданного числа, запись прореживается вдвое — " +
                 "кадры всегда охватывают весь расчёт с постоянным интервалом.");
            Note("Кадров пока нет.", false);
            return;
        }
        FrameRecorder.Frame first, last;
        lock (_recorder) { first = _recorder.Frames[0]; last = _recorder.Frames[^1]; }
        Note(string.Create(Ci, $"Кадров: {n}, через {_recorder.Every} шаг(а); t = {first.Time:G5} … {last.Time:G5} с; память {_recorder.Bytes / 1048576.0:F1} МБ."), false);
        Note("Показывается величина, выбранная на странице «Контуры» (или векторы скорости). При уходе со страницы и перед " +
             "расчётом восстанавливается текущее решение.");

        var label = new TextBlock { Margin = new Thickness(0, 6, 0, 0) };
        var slider = new Slider { Minimum = 0, Maximum = n - 1, IsSnapToTickEnabled = true, TickFrequency = 1, Value = _animFrame >= 0 ? Math.Min(_animFrame, n - 1) : n - 1, Width = 300, HorizontalAlignment = HorizontalAlignment.Left };
        void UpdateLabel() => label.Text = $"Кадр {(int)slider.Value + 1} из {n}";
        UpdateLabel();
        slider.PropertyChanged += (_, e) =>
        {
            if (e.Property != Avalonia.Controls.Primitives.RangeBase.ValueProperty) return;
            UpdateLabel();
            if ((int)slider.Value != _animFrame) ShowFrame((int)slider.Value);
        };
        TaskPanel.Children.Add(label);
        TaskPanel.Children.Add(slider);
        _animSlider = slider;

        var r = Row();
        var play = MakeButton("▶ Воспроизвести", () => { });
        play.Click += (_, _) =>
        {
            if (_animTimer is { IsEnabled: true }) { _animTimer.Stop(); play.Content = "▶ Воспроизвести"; return; }
            _animTimer ??= new DispatcherTimer();
            _animTimer.Interval = TimeSpan.FromMilliseconds(1000.0 / Math.Clamp(_anim.FramesPerSecond, 1, 60));
            _animTimer.Tick -= AnimTick; _animTimer.Tick += AnimTick;
            _animTimer.Start(); play.Content = "❚❚ Пауза";
        };
        r.Children.Add(play);
        r.Children.Add(MakeButton("◀", () => slider.Value = Math.Max(0, slider.Value - 1)));
        r.Children.Add(MakeButton("▶", () => slider.Value = Math.Min(n - 1, slider.Value + 1)));
        r.Children.Add(MakeButton("Текущее решение", () => { EndAnimation(true); play.Content = "▶ Воспроизвести"; }));
        var r2 = Row();
        r2.Children.Add(MakeButton("Сохранить GIF…", () => ExportAnimation("gif")));
        r2.Children.Add(MakeButton("Видео MP4…", () => ExportAnimation("mp4")));
        r2.Children.Add(MakeButton("Кадры PNG…", () => ExportAnimation("png")));
        r2.Children.Add(MakeButton("Удалить кадры", () => { EndAnimation(true); lock (_recorder) _recorder.Clear(); _animRange = null; ShowPage(tag); }));
        if (_animFrame < 0) ShowFrame(n - 1);
    }

    private Slider? _animSlider;

    private void AnimTick(object? sender, EventArgs e)
    {
        if (_animSlider == null || _currentPage != "animation") { _animTimer?.Stop(); return; }
        _animSlider.Value = _animSlider.Value >= _animSlider.Maximum ? 0 : _animSlider.Value + 1;
    }

    /// <summary>Экспорт всех кадров: анимированный GIF, видео MP4 (через ffmpeg) или PNG с номерами кадров.</summary>
    private async Task ExportAnimation(string format)
    {
        int n; lock (_recorder) n = _recorder.Count;
        if (n == 0 || _p.Solver == null) { Log("Нет записанных кадров."); return; }
        if (format == "mp4" && ExternalTools.FindFfmpeg() == null)
        {
            Log("Для MP4 нужна программа ffmpeg (https://ffmpeg.org) в PATH или в переменной AERO2D_FFMPEG. Без неё анимацию можно сохранить в GIF.");
            return;
        }
        string? path = await AskSavePath(format == "png" ? "Сохранить кадры (к имени добавится номер)" : "Сохранить анимацию", _p.Name + "_anim", format);
        if (path != null) await ExportAnimationTo(path, format);
    }

    /// <summary>Записать все кадры в анимированный GIF, MP4 или в PNG с номерами (ИМЯ_0001.png …).</summary>
    private async Task ExportAnimationTo(string path, string format)
    {
        bool gif = format is "gif" or "mp4";
        int n; lock (_recorder) n = _recorder.Count;
        if (n == 0 || _p.Solver == null) { Log("Нет записанных кадров."); return; }
        _animTimer?.Stop();
        int keep = Math.Max(_animFrame, 0);
        var frames = new List<byte[]>();
        int w = 0, h = 0;
        SetStatus("Запись анимации…");
        for (int i = 0; i < n; i++)
        {
            ShowFrame(i);
            await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Render);
            if (gif)
            {
                var (px, pw, ph) = CapturePixels(Graphics);
                if (i == 0) { w = pw; h = ph; }
                if (pw == w && ph == h) frames.Add(px);
            }
            else
            {
                var dir = Path.GetDirectoryName(path)!;
                SaveControlPng(Graphics, Path.Combine(dir, $"{Path.GetFileNameWithoutExtension(path)}_{i + 1:D4}.png"));
            }
        }
        int fps = Math.Clamp(_anim.FramesPerSecond, 1, 60);
        if (format == "mp4")
        {
            try
            {
                await Task.Run(() => ExternalTools.WriteMp4(path, frames, w, h, fps));
                Log($"Записан {path} ({frames.Count} кадров, {w}×{h}, {fps} кадр/с)");
            }
            catch (InvalidOperationException ex) { Log("MP4 не записан: " + ex.Message); }
        }
        else if (gif)
        {
            await using var fs = File.Create(path);
            GifWriter.Write(fs, frames, w, h, 1000 / fps);
            Log($"Записан {path} ({frames.Count} кадров, {w}×{h})");
        }
        else Log($"Записано {n} кадров PNG: {Path.Combine(Path.GetDirectoryName(path)!, Path.GetFileNameWithoutExtension(path))}_0001.png …");
        ShowFrame(keep);
        SetStatus("Готово");
    }

    /// <summary>Пиксели элемента в формате BGRA (масштаб 1).</summary>
    private static (byte[] Pixels, int Width, int Height) CapturePixels(Control view)
    {
        var size = new PixelSize(Math.Max(1, (int)view.Bounds.Width), Math.Max(1, (int)view.Bounds.Height));
        using var bmp = new Avalonia.Media.Imaging.RenderTargetBitmap(size);
        ViewPalette.ForceLight = true;
        try { bmp.Render(view); }
        finally { ViewPalette.ForceLight = false; if (view is GraphicsView gv) gv.Refresh(); else view.InvalidateVisual(); }
        var px = new byte[size.Width * size.Height * 4];
        var hnd = GCHandle.Alloc(px, GCHandleType.Pinned);
        try { bmp.CopyPixels(new PixelRect(size), hnd.AddrOfPinnedObject(), px.Length, size.Width * 4); }
        finally { hnd.Free(); }
        if (bmp.Format is { } f && f == Avalonia.Platform.PixelFormats.Rgba8888)
            for (int p = 0; p < px.Length; p += 4) (px[p], px[p + 2]) = (px[p + 2], px[p]);
        return (px, size.Width, size.Height);
    }
}
