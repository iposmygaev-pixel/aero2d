using System.Diagnostics;
using System.Globalization;
using System.Text;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Platform.Storage;
using Avalonia.Threading;

namespace Aero2D.App;

// Демо-задачи и снимки экранов для документации (--demo, --shots).
// Сценарий снимков — инструмент подготовки руководства (запускается вручную), в замер покрытия не входит.
public partial class MainWindow
{
    /// <summary>Снимки экранов основных видов (для документации и проверки): --demo naca0012 --shots &lt;папка&gt;.</summary>
    [System.Diagnostics.CodeAnalysis.ExcludeFromCodeCoverage]
    private async Task Screenshots(string dir)
    {
        Directory.CreateDirectory(dir);
        async Task Shot(string name)
        {
            await Task.Delay(400);
            await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Background);
            var size = new PixelSize((int)Bounds.Width, (int)Bounds.Height);
            using var bmp = new Avalonia.Media.Imaging.RenderTargetBitmap(size);
            bmp.Render(this);
            bmp.Save(Path.Combine(dir, name + ".png"));
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_FLAPS") == "1")
        {
            // щелевые закрылки: параметры механизации, поле числа Маха у щелей
            NewFromTemplate(CaseTemplates.Find("flap2")!);
            SelectPage("geometry"); ShowGeometry(); Graphics.FitBodies(); await Shot("32-flap2-geometry");
            NewFromTemplate(CaseTemplates.Find("flap1")!);
            await BuildMesh(); SelectPage("mesh"); ShowMesh();
            Graphics.FitBox(new Vec2(0.75, -0.25), new Vec2(1.25, 0.05)); await Shot("33-flap1-mesh");
            Initialize(); await RunSolver();
            _field = FieldKind.Mach; _gfx = Gfx.Contours; _banded = false; SelectPage("contours"); ShowResults();
            Graphics.FitBox(new Vec2(-0.2, -0.6), new Vec2(1.6, 0.5)); await Shot("34-flap1-mach");
            Close();
            return;
        }
        await Shot("1-forces");
        ViewTabs.SelectedIndex = 1; SelectPage("controls"); await Shot("2-residuals");
        ViewTabs.SelectedIndex = 2; SelectPage("xy"); await Shot("3-cp");
        SelectPage("mesh"); ShowMesh(); Graphics.FitBodies(); await Shot("4-mesh");
        Graphics.Fit(); await Shot("5-mesh-full");
        _field = FieldKind.PressureCoefficient; _gfx = Gfx.Contours; _banded = true; SelectPage("contours"); ShowResults(); Graphics.FitBodies(); await Shot("6-cp-contours");
        SelectPage("vectors"); _gfx = Gfx.Vectors; ShowResults(); await Shot("7-vectors");
        SelectPage("bc:farfield"); await Shot("8-bc");
        PanelFromSetup(); RunPanel(); SelectPage("panel"); await Shot("9-panel");
        SelectPage("mesh-quality"); await Shot("10-quality");
        if (Environment.GetEnvironmentVariable("A2D_SHOT_POLAR") == "1")
        {
            _p.PolarSettings.AlphaStart = -2; _p.PolarSettings.AlphaEnd = 6; _p.PolarSettings.AlphaStep = 2;
            SelectPage("polar"); await RunPolar(); SelectPage("polar"); await Shot("11-polar");
            SaveControlPng(XyPlot, Path.Combine(dir, "12-polar-plot.png"));
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_RIBBON") == "1")
        {
            int k = 0;
            foreach (var title in RibbonBar.Titles.ToList())
            {
                RibbonBar.Select(title);
                await Task.Delay(200);
                await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Background);
                SaveControlPng(RibbonBar, Path.Combine(dir, $"r{k++}-ribbon.png"), 1.5);
            }
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_LINES") == "1")
        {
            SelectPage("streamlines"); await BuildStreamlines(); Graphics.FitBodies(); await Shot("16-streamlines");
            SelectPage("line-plot"); PlotLine(); await Shot("17-line-plot");
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_STAGE3") == "1")
        {
            // каверна с подвижной крышкой: модуль скорости и линии тока
            NewFromTemplate(CaseTemplates.Find("cavity")!);
            await BuildMesh(); Initialize(); await RunSolver();
            _field = FieldKind.VelocityMagnitude; _gfx = Gfx.Contours; _banded = false; ShowResults();
            _stream.X1 = _stream.X2 = 0.5; _stream.Y1 = 0.05; _stream.Y2 = 0.95; _stream.Count = 16;
            SelectPage("streamlines"); await BuildStreamlines(); Graphics.Fit(); await Shot("18-cavity");
            // вихревая дорожка за цилиндром (укороченный расчёт)
            NewFromTemplate(CaseTemplates.Find("cylinder-re100")!);
            var u = _p.Setup.Unsteady; u.Steps = int.TryParse(Environment.GetEnvironmentVariable("A2D_SHOT_STEPS"), out var ns) ? ns : 300;
            await BuildMesh(); Initialize();
            _p.Solver!.InitializeVelocity(x => new Vec2(1, 0.3 * Math.Exp(-((x.X - 1.5) * (x.X - 1.5) + x.Y * x.Y))));
            await RunSolver();
            _field = FieldKind.Vorticity; _gfx = Gfx.Contours; ShowResults();
            ViewTabs.SelectedIndex = 0; SelectPage("unsteady");
            Graphics.FitBox(new Vec2(-1.5, -3), new Vec2(14, 3)); await Shot("19-karman");
            ViewTabs.SelectedIndex = 1; SelectPage("run"); await Shot("20-unsteady");
            SaveControlPng(ForcePlot, Path.Combine(dir, "21-unsteady-forces.png"));
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_STAGE4") == "1")
        {
            // адаптация по скачкам: трансзвуковой профиль на треугольной сетке
            NewFromTemplate(CaseTemplates.Find("transonic")!);
            _p.MeshKind = MeshKind.Triangular; _p.Unstructured.SurfacePoints = 140; _p.Unstructured.MaxCellSize = 3; _p.Setup.Methods.VenkatK = 5;
            await BuildMesh(); Initialize(); await RunSolver(400);
            _p.Adaptation.Criterion = AdaptCriterion.Shock; _p.Adaptation.RefineFraction = 0.03;
            for (int k = 0; k < 2; k++) { await AdaptMesh(); await RunSolver(300); }
            SelectPage("adapt"); ShowMesh(); Graphics.FitBox(new Vec2(-0.1, -0.35), new Vec2(1.2, 0.55)); await Shot("22-adapt-mesh");
            _field = FieldKind.Mach; _gfx = Gfx.Contours; ShowResults(); Graphics.FitBox(new Vec2(-0.1, -0.35), new Vec2(1.2, 0.55)); await Shot("23-adapt-mach");
            // импорт Plot3D: O-сетка вокруг круга
            var path = Path.Combine(dir, "ogrid.x");
            var sb = new StringBuilder(); int ni = 97, nj = 41; sb.Append(ni).Append(' ').Append(nj).Append('\n');
            var xs = new List<double>(); var ys = new List<double>();
            for (int j = 0; j < nj; j++) for (int i = 0; i < ni; i++)
            { double rr = 0.5 * Math.Pow(30, (double)j / (nj - 1)), t = 2 * Math.PI * i / (ni - 1); xs.Add(0.5 + rr * Math.Cos(t)); ys.Add(rr * Math.Sin(t)); }
            foreach (var v in xs.Concat(ys)) sb.Append(v.ToString("R", Ci)).Append('\n');
            await File.WriteAllTextAsync(path, sb.ToString());
            NewProject(); await ImportMesh(path); File.Delete(path);
            Graphics.FitBox(new Vec2(-1.5, -1.2), new Vec2(2.5, 1.2)); await Shot("24-import");
            // гибридная сетка: профиль с закрылком, слои в зазоре ограничены
            NewFromTemplate(CaseTemplates.Find("multi")!);
            _p.MeshKind = MeshKind.Hybrid; _p.Unstructured.AutoLayerCount = true; _p.Unstructured.FirstLayerHeight = 5e-4;
            SyncRibbon(); await BuildMesh(); SelectPage("mesh"); ShowMesh();
            Graphics.FitBox(new Vec2(0.85, -0.17), new Vec2(1.15, 0.05)); await Shot("25-hybrid-gap");
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_STAGE5") == "1")
        {
            // параллельный счёт: поле «Потоков» и время по этапам
            NewFromTemplate(CaseTemplates.Find("subsonic")!);
            await BuildMesh(); Initialize(); await RunSolver(60);
            ViewTabs.SelectedIndex = 1; SelectPage("controls"); await Shot("26-controls");
            SelectPage("run"); await Shot("27-run");
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_STAGE6") == "1")
        {
            // качающийся профиль: страница движения, петля гистерезиса, анимация; вход по расходу
            NewFromTemplate(CaseTemplates.Find("pitching")!);
            await BuildMesh();
            if (int.TryParse(Environment.GetEnvironmentVariable("A2D_SHOT_STEPS"), out var st6)) _p.Setup.Unsteady.Steps = st6;
            SelectPage("motion"); await Shot("28-motion");
            Initialize(); await RunSolver();
            _forceVsAngle = true; RefreshForcePlot(); ViewTabs.SelectedIndex = 3; SelectPage("motion"); await Shot("29-hysteresis");
            _field = FieldKind.StaticPressure; _gfx = Gfx.Contours;
            SelectPage("animation"); Graphics.FitBox(new Vec2(-0.6, -0.6), new Vec2(1.6, 0.6));
            if (_recorder.Count > 0) ShowFrame(_recorder.Count / 2);
            await Shot("30-animation");
            var gifDir = Path.Combine(dir, "anim");
            Directory.CreateDirectory(gifDir);
            int nf = _recorder.Count, keepF = _animFrame;
            var frames = new List<byte[]>(); int gw = 0, gh = 0;
            for (int i = 0; i < nf; i += Math.Max(1, nf / 24))
            {
                ShowFrame(i);
                await Dispatcher.UIThread.InvokeAsync(() => { }, DispatcherPriority.Render);
                var (px, pw, ph) = CapturePixels(Graphics);
                if (frames.Count == 0) { gw = pw; gh = ph; }
                if (pw == gw && ph == gh) frames.Add(px);
            }
            await using (var fs = File.Create(Path.Combine(gifDir, "pitching.gif"))) GifWriter.Write(fs, frames, gw, gh, 80);
            ShowFrame(keepF);
            // канал с входом по расходу
            NewFromTemplate(CaseTemplates.Find("subsonic")!);
            _p.MeshKind = MeshKind.Channel; _p.Channel.BumpHeight = 0.05;
            await BuildMesh();
            var inl = _p.Setup.Bc("inlet");
            if (inl != null) { inl.Type = BcType.MassFlowInlet; inl.MassFlux = 150; inl.TotalTemperature = 300; SetupChanged(); }
            Initialize(); await RunSolver(150);
            SelectPage("bc:inlet"); await Shot("31-massflow");
        }
        if (Environment.GetEnvironmentVariable("A2D_SHOT_UNDO") == "1")
        {
            NewFromTemplate(CaseTemplates.Find("multi")!);
            SelectPage("geometry"); Graphics.FitBodies(); await Shot("13-template");
            _p.Bodies[0].NacaCode = "0006"; GeometryChanged(); CommitHistory(); SelectPage("geometry"); await Shot("14-edited");
            UndoRedo(false); Graphics.FitBodies(); await Shot("15-undo");
        }
        Close();
    }

    // ======================================================================
    // Демо-задача
    // ======================================================================

    [System.Diagnostics.CodeAnalysis.ExcludeFromCodeCoverage]
    private async Task Demo(string name)
    {
        switch (name.ToLowerInvariant())
        {
            case "naca0012":
            default:
                _p = CaseTemplates.Find("subsonic")!.Create();
                _p.Name = "NACA 0012, M = 0.5, α = 2°";
                break;
        }
        _path = null;
        BuildOutline();
        Log("Демо-задача: " + _p.Name);
        await BuildMesh();
        if (_p.Mesh == null) return;
        _field = FieldKind.Mach;
        if (!Initialize()) return;
        _gfx = Gfx.Contours;
        await RunSolver();
        PlotWall();
        ViewTabs.SelectedIndex = 0;
        Graphics.FitBodies();
        SelectPage("forces");
    }
}
