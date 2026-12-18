using Aero2D.Core.Aeroelastic;
using Aero2D.Core.Case;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Aero2D.App.Views;
using Avalonia;
using Avalonia.Controls;

namespace Aero2D.App;

// Страницы «Постановка → Аэроупругость» и «Результаты → Отчёты → Аэроупругость».
public partial class MainWindow
{
    /// <summary>График «Силы» показывает отклик h, α аэроупругого расчёта (иначе — силы по времени).</summary>
    private bool _aeroResponse = true;

    private void PageAeroelastic(string tag)
    {
        TaskTitle.Text = "Аэроупругость (2 степени свободы)";
        var s = _p.Setup; var a = s.Aeroelastic;
        var g = NewGrid();
        g.AddObject(a, "Enabled");
        if (a.Enabled)
            g.AddObject(a, "MassRatio", "ElasticAxis", "StaticImbalance", "GyrationRadiusSq", "FrequencyRatio", "SpeedIndex",
                "DampingPlunge", "DampingPitch", "InitialPitchDeg", "InitialPlunge", "MaxPitchDeg", "SubtractInitialLoads");
        g.Changed += name =>
        {
            if (name == "Enabled")
            {
                bool on = a.Enabled;
                AeroelasticCommands.Enable(_p, on);
                Log(on ? string.Create(Ci, $"Аэроупругость включена: нестационарный расчёт, шаг {s.Unsteady.TimeStep:G4} с ({s.Unsteady.Steps} шагов — 6 периодов наименее демпфированной моды).")
                       : "Аэроупругость выключена.");
                BuildOutline();
            }
            SetupChanged(); ShowPage(tag);
        };
        Note("Профиль на пружинах — типовое сечение крыла: изгиб h (вертикальное смещение упругой оси) и кручение α вокруг " +
             "упругой оси. Безразмерные параметры: относительная масса μ = m/(πρb²), положение упругой оси a (в полухордах от " +
             "середины хорды, −0.5 — четверть хорды), дисбаланс x_α (центр масс за осью — положительно), квадрат радиуса инерции " +
             "r_α², отношение частот ω_h/ω_α. Приведённая скорость V* = U/(b·ω_α·√μ) задаёт жёсткость пружин при данной скорости потока: " +
             "граница флаттера — наименьшая V*, при которой колебания начинают расти.");
        if (!a.Enabled) return;
        var err = s.Validate();
        if (err.Count > 0) Note("Требуется: " + string.Join("; ", err) + ".", false).Res(TextBlock.ForegroundProperty, "A2DErrorText");
        var bad = s.Boundaries.Where(b => b.Type is not (BcType.Wall or BcType.PressureFarfield or BcType.Symmetry)).Select(b => b.Zone).ToList();
        if (bad.Count > 0)
            Note("Допустимы только стенка, дальнее поле и симметрия (зоны: " + string.Join(", ", bad) + ").", false).Res(TextBlock.ForegroundProperty, "A2DErrorText");
        if (a.Validate().Count == 0 && s.Reference.Velocity > 0)
        {
            if (_autoReference) _p.UpdateReference();
            var th = AeroelasticReports.Analyze(a);
            Note(AeroelasticReports.Theory(a, s.Reference, th), false);
            double fa = a.Dimensional(s.Reference.Density, s.Reference.Velocity, s.Reference.Length).OmegaA / (2 * Math.PI);
            var lm = th.Modes[0].Damping <= th.Modes[1].Damping ? th.Modes[0] : th.Modes[1];
            double per = 1 / (lm.FrequencyRatio * fa * s.Unsteady.TimeStep);
            if (double.IsFinite(per))
                Note(string.Create(Ci, $"Шаг по времени {s.Unsteady.TimeStep:G4} с — {per:F0} шагов на период наименее демпфированной моды") +
                     (per < 24 ? " — мало, нажмите «Шаг по частоте моды»." : "."), per >= 24).Res(TextBlock.ForegroundProperty, per < 24 ? "A2DErrorText" : "A2DDimText");
        }
        var r = Row();
        r.Children.Add(MakeButton("Шаг по частоте моды", () =>
        {
            AeroelasticCommands.SetTimeStep(_p);
            SetupChanged(); BuildOutline(); ShowPage(tag);
            Log(string.Create(Ci, $"Шаг по времени {s.Unsteady.TimeStep:G4} с (48 шагов на период), {s.Unsteady.Steps} шагов за запуск."));
        }));
        r.Children.Add(MakeButton("Диаграмма V–g", PlotVg));
        r.Children.Add(MakeButton("Отклик по времени", () => { _aeroResponse = true; RefreshForcePlot(); ViewTabs.SelectedIndex = 3; }));
        r.Children.Add(MakeButton("Отчёт", () => SelectPage("aeroelastic-report")));
        Note("Расчёт ведётся в системе координат, связанной с профилем (как при заданном движении): на каждой внутренней итерации " +
             "шага по времени положение профиля пересчитывается по текущим аэродинамическим нагрузкам (сильная связь), уравнения " +
             "конструкции интегрируются той же схемой BDF, что и течение. Начинать удобно со стационарного решения: нагрузки " +
             "отсчитываются от начального состояния, колебания возбуждаются начальной скоростью кручения α̇₀ = θ₀ω_α. " +
             "Теория Теодорсена — для тонкого профиля в несжимаемом потоке; при M > 0.3 и на трансзвуке граница флаттера по расчёту " +
             "ниже (трансзвуковой провал).");
    }

    /// <summary>Диаграмма V–g–f k-метода: требуемое демпфирование и частота ветвей по приведённой скорости.</summary>
    private void PlotVg()
    {
        var a = _p.Setup.Aeroelastic;
        var e = a.Validate();
        if (e.Count > 0) { Log("Аэроупругость: " + string.Join("; ", e)); return; }
        var (br, fl) = FlutterAnalysis.KMethod(a);
        XyPlot.Series.Clear();
        XyPlot.InvertY = false; XyPlot.LogY = false;
        XyPlot.Title = fl != null
            ? string.Create(Ci, $"Диаграмма V–g (k-метод): флаттер при V* = {fl.VStar:F4}, ω/ω_α = {fl.FrequencyRatio:F3}")
            : "Диаграмма V–g (k-метод): флаттера нет";
        XyPlot.XLabel = "Приведённая скорость V*"; XyPlot.YLabel = "g; ω/ω_α";
        double vMax = Math.Max(2 * (fl?.VStar ?? a.SpeedIndex), 1.5 * a.SpeedIndex);
        for (int b = 0; b < 2; b++)
        {
            var sg = new PlotSeries { Name = $"g, ветвь {b + 1}", Color = PlotView.Palette[b] };
            var sf = new PlotSeries { Name = $"ω/ω_α, ветвь {b + 1}", Color = PlotView.Palette[b], Dashed = true };
            foreach (var p in br[b].Where(p => double.IsFinite(p.VStar) && p.VStar <= vMax).OrderBy(p => p.VStar))
            {
                sg.Points.Add(new Point(p.VStar, Math.Clamp(p.G, -2, 2)));
                sf.Points.Add(new Point(p.VStar, p.FrequencyRatio));
            }
            XyPlot.Series.Add(sg); XyPlot.Series.Add(sf);
        }
        var cur = new PlotSeries { Name = "текущая V*", Color = PlotView.Palette[3] };
        cur.Points.Add(new Point(a.SpeedIndex, -0.5)); cur.Points.Add(new Point(a.SpeedIndex, 0.5));
        XyPlot.Series.Add(cur);
        XyPlot.Refresh();
        ViewTabs.SelectedIndex = 2;
        if (fl != null) Log(string.Create(Ci, $"k-метод: флаттер при V* = {fl.VStar:F4} (U/(bω_α) = {fl.VStar * Math.Sqrt(a.MassRatio):F4}), k = {fl.K:F4}, ω/ω_α = {fl.FrequencyRatio:F4}."));
    }

    /// <summary>Отклик h, α по времени на графике сил: расчёт и теория (Вагнер–Джонс) пунктиром. false — отклика нет.</summary>
    private bool PlotAeroResponse()
    {
        if (!_aeroResponse || !_p.Setup.Aeroelastic.Enabled || _p.Solver is not { AeroelasticHistory.Count: > 1 } s) return false;
        var h = s.AeroelasticHistory;
        var rf = _p.Setup.Reference; var a = _p.Setup.Aeroelastic;
        double b = rf.Length / 2;
        ForcePlot.Series.Clear();
        ForcePlot.Title = "Аэроупругий отклик";
        ForcePlot.XLabel = "Время, с"; ForcePlot.YLabel = "α, °; h/b, %";
        var sa = new PlotSeries { Name = "α, °", Color = PlotView.Palette[0] };
        var sh = new PlotSeries { Name = "h/b, %", Color = PlotView.Palette[1] };
        foreach (var x in h) { sa.Points.Add(new Point(x.Time, x.Alpha * 180 / Math.PI)); sh.Points.Add(new Point(x.Time, x.H / b * 100)); }
        ForcePlot.Series.Add(sa); ForcePlot.Series.Add(sh);
        if (a.Validate().Count == 0 && rf.Velocity > 0)
        {
            double tEnd = h[^1].Time, scale = rf.Velocity / b;
            var th = TheorySimulation.Run(a, a.SpeedIndex, tEnd * scale, Math.Max(tEnd * scale / 4000, 1e-3));
            var ta = new PlotSeries { Name = "α, теория", Color = PlotView.Palette[0], Dashed = true };
            var thh = new PlotSeries { Name = "h/b, теория", Color = PlotView.Palette[1], Dashed = true };
            int step = Math.Max(1, th.Tau.Length / 1500);
            for (int i = 0; i < th.Tau.Length; i += step)
            {
                double t = th.Tau[i] / scale;
                if (Math.Abs(th.Alpha[i]) * 180 / Math.PI > 1e3) break;
                ta.Points.Add(new Point(t, th.Alpha[i] * 180 / Math.PI)); thh.Points.Add(new Point(t, th.Xi[i] * 100));
            }
            ForcePlot.Series.Add(ta); ForcePlot.Series.Add(thh);
        }
        ForcePlot.Refresh();
        return true;
    }

    private void PageAeroelasticReport(string tag)
    {
        TaskTitle.Text = "Аэроупругий отклик";
        var s = _p.Setup;
        if (!s.Aeroelastic.Enabled)
        {
            Note("Аэроупругость выключена: включите её на странице «Постановка → Аэроупругость» или командой aeroelastic on.");
            Row().Children.Add(MakeButton("Аэроупругость", () => SelectPage("aeroelastic")));
            return;
        }
        if (_p.Solver is { } sv && AeroelasticReports.Response(sv, s) is { } rep) Note(rep, false);
        else Note("Нет расчёта отклика: постройте сетку, получите стационарное решение и запустите нестационарный расчёт (F6).");
        if (s.Aeroelastic.Validate().Count == 0 && s.Reference.Velocity > 0) Note(AeroelasticReports.Theory(s.Aeroelastic, s.Reference));
        var r = Row();
        r.Children.Add(MakeButton("Отклик по времени", () => { _aeroResponse = true; RefreshForcePlot(); ViewTabs.SelectedIndex = 3; }));
        r.Children.Add(MakeButton("Силы по времени", () => { _aeroResponse = false; RefreshForcePlot(); ViewTabs.SelectedIndex = 3; }));
        r.Children.Add(MakeButton("Диаграмма V–g", PlotVg));
        r.Children.Add(MakeButton("Параметры", () => SelectPage("aeroelastic")));
    }
}
