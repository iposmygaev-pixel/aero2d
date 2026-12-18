using Aero2D.Core.Case;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;
using Aero2D.App.Views;
using Avalonia.Controls;

namespace Aero2D.App;

// Страницы «Геометрия → Решётка» и «Результаты → Отчёты → Решётка».
public partial class MainWindow
{
    private void PageCascade(string tag)
    {
        TaskTitle.Text = "Решётка профилей";
        var c = _p.Cascade;
        var g = NewGrid();
        g.AddObject(c, "Enabled");
        if (c.Enabled) g.AddObject(c, "Pitch", "InletDistance", "OutletDistance");
        g.Changed += name =>
        {
            if (name == "Enabled")
            {
                // таблица свойств уже переключила флажок: включение через проект назначает условия входа и выхода
                bool on = c.Enabled;
                c.Enabled = !on;
                _p.EnableCascade(on);
                Log(on ? "Решётка включена: вход и выход канала — по условиям набегающего потока, сетка — треугольная." : "Решётка выключена.");
            }
            CascadeChanged(tag);
        };
        Note("Решётка — бесконечный ряд одинаковых лопаток с шагом s вдоль оси y. Расчётная область — один межлопаточный канал: " +
             "вход слева, выход справа, нижняя и верхняя границы проходят по средней линии между соседними лопатками и периодичны " +
             "(верхняя — копия нижней, сдвинутая на шаг). Лопатка — первое тело: угол установки задаётся на его странице, " +
             "угол потока на входе — в условии зоны «inlet». Сетка — треугольная или гибридная, периодические стороны сшиваются в одну сетку.");
        if (!c.Enabled) return;
        if (!_p.IsCascade) Note("Решётка строится треугольной или гибридной сеткой: выберите её на странице «Сетка».", false).Res(TextBlock.ForegroundProperty, "A2DErrorText");
        if (_p.Bodies.Count > 0)
        {
            try
            {
                var (le, te) = Parametric.ChordLine(_p.Bodies[0].Build());
                double chord = Vec2.Dist(le, te), lambda = Math.Atan2(te.Y - le.Y, te.X - le.X) * 180 / Math.PI;
                var inl = _p.Setup.Bc(CascadeSpec.InletZone);
                string inc = inl != null ? string.Create(Ci, $", угол потока на входе β₁ = {inl.FlowAngleDeg:G4}°, угол атаки i = β₁ − λ = {inl.FlowAngleDeg - lambda:G4}°") : "";
                Note(string.Create(Ci, $"Хорда c = {chord:G4} м, густота c/s = {chord / c.Pitch:G4}, угол установки λ = {lambda:G4}° (к оси x)") + inc + ".", false);
            }
            catch (Exception ex) when (ex is ArgumentException or InvalidOperationException) { Note(ex.Message, false); }
        }
        if (_p.Mesh is { IsPeriodic: true } m)
            Note(string.Create(Ci, $"Сетка: {m.CellCount} ячеек, периодических граней {m.Periodic.Sum(pp => pp.Faces.Length)}."));
        var r = Row();
        r.Children.Add(MakeButton("Граничное условие входа", () => SelectPage("bc:" + CascadeSpec.InletZone)));
        r.Children.Add(MakeButton("Панельный метод решётки", RunPanel));
        r.Children.Add(MakeButton("Показать геометрию", () => { ShowGeometry(); Graphics.Fit(); }));
        Note("Панельный метод решётки (Хесс–Смит с периодическим ядром) за доли секунды даёт угол выхода, поворот потока и " +
             "распределение давления несжимаемого потенциального течения — удобно для начального приближения: расчёт МКО " +
             "начинается с этого поля. Адаптация сетки и движение тела для решётки не поддерживаются.");
    }

    /// <summary>Параметры решётки изменились: сетка и решение сброшены, геометрия перерисована.</summary>
    private void CascadeChanged(string? reshow)
    {
        _p.Mesh = null; _p.Solver = null; _p.PanelResult = null; _p.CascadePanelResult = null; _quality = null;
        ResetHistory();
        Graphics.SetMesh(null);
        CommitHistory();
        BuildOutline();
        UpdateMeshStatus();
        ShowGeometry();
        Graphics.Fit();
        if (reshow != null) ShowPage(reshow);
    }

    /// <summary>Соседние лопатки, средние линии канала, вход и выход — поверх геометрии и сетки решётки.</summary>
    private List<(Vec2[] Points, uint Color, double Width, bool Dashed)>? CascadeOverlays()
    {
        if (!_p.IsCascade || _p.Bodies.Count == 0) return null;
        try
        {
            var blade = _p.Bodies[0].Build();
            var t = _p.Cascade.Translation;
            var list = new List<(Vec2[], uint, double, bool)>();
            const uint grey = 0xFF8C8C8C, edge = 0xFFB04A2F;
            foreach (int k in new[] { -1, 1, 2 })
                list.Add((blade.Points.Append(blade.Points[0]).Select(q => q + t * k).ToArray(), grey, 1.2, false));
            var lower = CascadeGenerator.PeriodicPieces(blade, _p.Cascade).SelectMany((pc, i) => i == 0 ? pc : pc.Skip(1)).ToArray();
            var upper = lower.Select(q => q + t).ToArray();
            list.Add((lower, edge, 1.4, true));
            list.Add((upper, edge, 1.4, true));
            list.Add((new[] { lower[0], upper[0] }, grey, 1.4, false));
            list.Add((new[] { lower[^1], upper[^1] }, grey, 1.4, false));
            return list;
        }
        catch (Exception ex) when (ex is ArgumentException or InvalidOperationException) { return null; }
    }

    private void PageCascadeReport(string tag)
    {
        TaskTitle.Text = "Характеристики решётки";
        if (!_p.IsCascade)
        {
            Note("Решётка не включена: Геометрия → Решётка.");
            Button("Решётка профилей", () => SelectPage("cascade"));
            return;
        }
        var r = _p.CascadeReport();
        if (r != null) Report(r.ToText());
        else Note("Нет решения: постройте сетку и выполните расчёт.");
        if (_p.CascadePanelResult is { } pr)
        {
            Header("Панельный метод решётки");
            Report(Reports.CascadePanel(pr, _p.Cascade.Pitch) + (r != null ? "\n" + Reports.CascadeComparison(r, pr) : ""));
        }
        var row = Row();
        row.Children.Add(MakeButton("Панельный метод решётки", () => { RunPanel(); ShowPage(tag); }));
        row.Children.Add(MakeButton("Распределение Cp", () => { _wallQuantity = 0; PlotWall(); }));
        if (r != null) row.Children.Add(MakeButton("В консоль", () => Log(r.ToText())));
        Note("Углы — средние по расходу в сечениях входа и выхода, давление — среднее по площади. Коэффициент потерь " +
             "ω = (p₀₁ − p₀₂)/(p₀₁ − p₁): в невязком расчёте — мера численной диссипации, в вязком — профильные потери. " +
             "Cl и Cd — по среднему (векторно) потоку W_m = (W₁ + W₂)/2, отнесённые к ½ρ₁W_m²·c. " +
             "На графике по стенке Cp отсчитывается от давления перед решёткой p₁ и отнесено к ½ρ₁W₁².");
    }
}
