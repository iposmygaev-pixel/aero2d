using Aero2D.App.Services;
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

// Страницы «Результаты»: графика, графики, отчёты, экспорт.
public partial class MainWindow
{
    private void PageGraphics(string tag)
    {
        TaskTitle.Text = "Графика";
        Button("Показать сетку", ShowMesh, true);
        Button("Показать геометрию", ShowGeometry);
        Button("Контуры…", () => SelectPage("contours"));
        Button("Векторы…", () => SelectPage("vectors"));
        if (tag == "show-mesh" && _p.Mesh != null) ShowMesh();
    }

    private void PageContours(string tag)
    {
        TaskTitle.Text = "Контуры";
        var g = NewGrid();
        var kinds = Enum.GetValues<FieldKind>().Where(k => _p.Solver != null || !Fields.NeedsSolution(k))
            .Where(k => _p.Solver == null ? k != FieldKind.TurbulentViscosityRatio && k != FieldKind.TurbulentKineticEnergy && k != FieldKind.SpecificDissipationRate && k != FieldKind.TurbulentDissipation && k != FieldKind.Intermittency && k != FieldKind.TransitionReynolds : Fields.Available(_p.Solver, k))
            .Where(k => _p.Solver == null || _p.Solver.IsCompressible || k is not (FieldKind.Density or FieldKind.Mach) && (k != FieldKind.Temperature || _p.Solver.SolvesEnergy))
            .ToList();
        if (!kinds.Contains(_field)) _field = kinds[0];
        // встроенные величины, затем поля пользователя (калькулятор)
        var custom = CustomFields.ToList();
        var titles = kinds.Select(Fields.Title).Concat(custom.Select(c => Loc.T("Поле") + ": " + c.Title)).ToList();
        int sel = FindCustom(_customField) is { } cur ? kinds.Count + custom.IndexOf(cur) : kinds.IndexOf(_field);
        Combo(g, "Величина", titles, sel, i =>
        {
            if (i < kinds.Count) { _field = kinds[i]; _customField = null; }
            else _customField = custom[i - kinds.Count].Name;
        });
        var banded = new CheckBox { IsChecked = _banded, Content = "Ступенчатая заливка" };
        banded.IsCheckedChanged += (_, _) => _banded = banded.IsChecked == true;
        g.AddRow(new TextBlock { Text = "Вид", VerticalAlignment = VerticalAlignment.Center }, banded);
        var levels = new NumericUpDown { Value = _levels, Minimum = 2, Maximum = 100, Increment = 1, FormatString = "0", MinHeight = 24 };
        levels.ValueChanged += (_, _) => _levels = (int)(levels.Value ?? 20);
        g.AddRow(new TextBlock { Text = "Уровней", VerticalAlignment = VerticalAlignment.Center }, levels);
        var mesh = new CheckBox { IsChecked = _contourMesh, Content = "Рёбра сетки" };
        mesh.IsCheckedChanged += (_, _) => _contourMesh = mesh.IsChecked == true;
        g.AddRow(new TextBlock { Text = "Наложить", VerticalAlignment = VerticalAlignment.Center }, mesh);
        var auto = new CheckBox { IsChecked = _autoRange, Content = "Автодиапазон" };
        var mn = new TextBox { Text = _rangeMin.ToString("G6", Ci), MinHeight = 24 };
        var mx = new TextBox { Text = _rangeMax.ToString("G6", Ci), MinHeight = 24 };
        auto.IsCheckedChanged += (_, _) => { _autoRange = auto.IsChecked == true; mn.IsEnabled = mx.IsEnabled = !_autoRange; };
        mn.IsEnabled = mx.IsEnabled = !_autoRange;
        g.AddRow(new TextBlock { Text = "Диапазон", VerticalAlignment = VerticalAlignment.Center }, auto);
        g.AddRow(new TextBlock { Text = "Минимум", VerticalAlignment = VerticalAlignment.Center }, mn);
        g.AddRow(new TextBlock { Text = "Максимум", VerticalAlignment = VerticalAlignment.Center }, mx);
        Button("Показать", () =>
        {
            if (double.TryParse(mn.Text, NumberStyles.Float, Ci, out var a)) _rangeMin = a;
            if (double.TryParse(mx.Text, NumberStyles.Float, Ci, out var b)) _rangeMax = b;
            _gfx = _customField != null ? (_p.Solver != null ? Gfx.Contours : Gfx.Quality) : Fields.NeedsSolution(_field) ? Gfx.Contours : Gfx.Quality;
            ShowResults();
            if (_autoRange) { mn.Text = Graphics.RangeMin.ToString("G6", Ci); mx.Text = Graphics.RangeMax.ToString("G6", Ci); }
        }, true);
        if (_p.Solver == null) Note("Нет решения — доступны только метрики сетки.");
        Button("Поля пользователя…", () => SelectPage("calc"));
    }

    private void PageVectors(string tag)
    {
        TaskTitle.Text = "Векторы скорости";
        if (_p.Solver == null) { Note("Нет решения."); return; }
        var g = NewGrid();
        var sp = new NumericUpDown { Value = (decimal)Graphics.VectorSpacingPx, Minimum = 6, Maximum = 80, Increment = 2, FormatString = "0", MinHeight = 24 };
        sp.ValueChanged += (_, _) => Graphics.VectorSpacingPx = (double)(sp.Value ?? 16);
        g.AddRow(new TextBlock { Text = "Шаг, пикселей", VerticalAlignment = VerticalAlignment.Center }, sp);
        var under = new CheckBox { Content = "Контуры текущей величины под векторами", IsChecked = Graphics.ShowContours };
        g.AddRow(new TextBlock { Text = "Фон", VerticalAlignment = VerticalAlignment.Center }, under);
        Button("Показать", () => { _gfx = Gfx.Vectors; ShowResults(); Graphics.ShowContours = under.IsChecked == true && Graphics.CellValues != null; Graphics.Refresh(); }, true);
        Note("Векторы прорежены по экранной сетке; длина пропорциональна модулю скорости.");
    }

    private void PageXy(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "XY-график по стенке";
        if (_p.Solver == null && _p.PanelResult == null) { Note("Нет решения."); return; }
        var g = NewGrid();
        var walls = s.Boundaries.Where(b => b.Type == BcType.Wall && (_p.Mesh?.FindZone(b.Zone) != null)).Select(b => b.Zone).ToList();
        if (walls.Count > 0)
        {
            if (!walls.Contains(_wallZone)) _wallZone = walls[0];
            Combo(g, "Зона", walls, walls.IndexOf(_wallZone), i => _wallZone = walls[i]);
        }
        var names = new List<string> { "Коэффициент давления Cp", "Коэффициент трения Cf", "y+", "Давление, Па" };
        if (s.SolvesEnergy && s.Viscous != ViscousModel.Inviscid)
            names.AddRange(new[] { "Тепловой поток q, Вт/м²", "Температура стенки, К", "Число Стантона St", "Число Нуссельта Nu" });
        if (_wallQuantity >= names.Count) _wallQuantity = 0;
        Combo(g, "Величина", names, _wallQuantity, i => _wallQuantity = i);
        Button("Построить", PlotWall, true);
        Note("Ось Cp направлена вниз (как принято для профилей). Если есть результат панельного метода, он добавляется для сравнения.");
        if (names.Count > 4)
            Note(string.Create(Ci, $"Тепловой поток q — из стенки в газ. St = q/(ρ·U·cp·(T_w − T_ref)), Nu = q·L/(λ·(T_w − T_ref)) по опорным величинам (T_ref = {s.Reference.Temperature:G5} К, L = {s.Reference.Length:G4} м)."));
    }

    private void PageResiduals(string tag)
    {
        TaskTitle.Text = "Невязки";
        ViewTabs.SelectedIndex = 1;
        Note("График невязок обновляется во время расчёта.");
        Button("Очистить", ResetHistory);
    }

    private void PageForces(string tag)
    {
        TaskTitle.Text = "Отчёт: силы и моменты";
        if (_p.Solver == null) { Note("Нет решения."); return; }
        Report(ForceReport());
        Button("Вывести в консоль", () => Log(ForceReport()));
    }

    private void PageExport(string tag)
    {
        TaskTitle.Text = "Экспорт";
        AsyncButton("Поля в VTK (ParaView)…", () => Export("vtk"));
        AsyncButton("Данные в ячейках (CSV)…", () => Export("csv"));
        AsyncButton("История невязок и сил (CSV)…", () => Export("hist"));
        AsyncButton("Распределение по стенке (CSV)…", () => Export("wall"));
        AsyncButton("Поляра (CSV)…", () => Export("polar"));
        if (_p.Solver?.Conjugate != null) AsyncButton("Температура твёрдых тел (CSV)…", () => Export("solid"));
    }
}
