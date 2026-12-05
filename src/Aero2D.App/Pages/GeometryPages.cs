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

// Страницы «Геометрия» и «Сетка».
public partial class MainWindow
{
    private void PageGeometry(string tag)
    {
        TaskTitle.Text = "Геометрия";
        var g = NewGrid();
        g.AddProperty(_p, "Name");
        g.Changed += _ => UpdateMeshStatus();
        Header("Тела");
        for (int i = 0; i < _p.Bodies.Count; i++)
        {
            int k = i;
            var b = _p.Bodies[i];
            var r = Row();
            r.Children.Add(MakeButton(b.Name, () => SelectPage("body:" + k)));
            r.Children.Add(new TextBlock { VerticalAlignment = VerticalAlignment.Center, Foreground = Brushes.DimGray,
                Text = $"{Labels(b.Source)}{(b.Source == BodySource.Naca ? " " + b.NacaCode : "")}, хорда {b.Chord.ToString(Ci)} м, зона «{b.Zone}»" });
        }
        var row = Row();
        row.Children.Add(MakeButton("Добавить тело", () =>
        {
            int n = _p.Bodies.Count + 1;
            _p.Bodies.Add(new BodySpec { Name = "body" + n, Zone = "wall" + n, Chord = 0.4, OffsetX = 1.2, OffsetY = -0.15, AngleDeg = 20, NacaCode = "4412" });
            GeometryChanged(); BuildOutline(); SelectPage("body:" + (n - 1));
        }));
        row.Children.Add(MakeButton("Импорт .dat…", () => _ = Safe(() => ImportDat(_p.Bodies.Count))));
        Note("Профили задаются кодом NACA (4 или 5 цифр) или импортом координат в формате Selig/Lednicer. " +
             "Несколько тел (например, профиль с закрылком) поддерживаются треугольными и гибридными сетками.");
        Button("Показать геометрию", () => { ShowGeometry(); Graphics.FitBodies(); });
    }

    private void PageBody(string tag)
    {
        var t = tag;
        int i = int.Parse(t[5..], Ci);
        if (i >= _p.Bodies.Count) { ShowPage("geometry"); return; }
        var b = _p.Bodies[i];
        TaskTitle.Text = "Тело: " + b.Name;
        var g = NewGrid();
        g.AddObject(b, "Name", "Zone", "Source");
        if (b.Source == BodySource.Naca) g.AddObject(b, "NacaCode", "PointsPerSide");
        if (b.Source is BodySource.Circle or BodySource.Ellipse) g.AddObject(b, "PointsPerSide");
        if (b.Source == BodySource.Ellipse) g.AddObject(b, "AspectRatio");
        g.AddObject(b, "Chord", "AngleDeg", "OffsetX", "OffsetY");
        g.Changed += name =>
        {
            if (name is "Name") BuildOutline();
            GeometryChanged();
            if (name is "Source") ShowPage(tag);
        };
        if (b.Source == BodySource.Points) Note($"Импортировано точек: {b.Points.Count}");
        var r = Row();
        r.Children.Add(MakeButton("Импорт .dat…", () => _ = Safe(() => ImportDat(i))));
        if (_p.Bodies.Count > 1)
            r.Children.Add(MakeButton("Удалить тело", () => { _p.Bodies.RemoveAt(i); GeometryChanged(); BuildOutline(); SelectPage("geometry"); }));
        Note("Угол установки — поворот вокруг четверти хорды (положительный — нос вверх). Смещение задаёт положение передней кромки.");
    }

    private void PageMesh(string tag)
    {
        TaskTitle.Text = "Сетка";
        var g = NewGrid();
        g.AddProperty(_p, "MeshKind");
        g.Changed += _ => ShowPage(tag);
        var g2 = NewGrid();
        switch (_p.MeshKind)
        {
            case MeshKind.OGrid:
                g2.AddObject(_p.Structured, "SurfacePoints", "NormalLayers", "FirstCellHeight", "FarfieldDistance", "EdgeClustering", "Smoothing");
                Note("O-сетка: слои маршем по нормали и эллиптическое сглаживание (Уинслоу). Высоты заданы в хордах.");
                break;
            case MeshKind.CGrid:
                g2.AddObject(_p.Structured, "SurfacePoints", "NormalLayers", "FirstCellHeight", "FarfieldDistance", "WakeLength", "WakePoints", "EdgeClustering", "Smoothing");
                Note("C-сетка с разрезом по следу за задней кромкой. Для RANS берите высоту 1-й ячейки ~1e-5 хорды (y+ ≈ 1 при Re ~ 10⁶).");
                break;
            case MeshKind.Triangular:
            case MeshKind.Hybrid:
                g2.AddObject(_p.Unstructured, "Farfield");
                if (_p.Unstructured.Farfield == FarfieldShape.Circle) g2.AddObject(_p.Unstructured, "FarfieldRadius", "FarfieldCenter");
                else g2.AddObject(_p.Unstructured, "RectMin", "RectMax");
                g2.AddObject(_p.Unstructured, "SurfacePoints", "SurfaceClustering", "FarfieldPoints", "MaxCellSize", "GrowthRate", "MinAngle", "SmoothingPasses");
                if (_p.MeshKind == MeshKind.Hybrid)
                {
                    g2.AddHeader("Призматические слои");
                    g2.AddObject(_p.Unstructured, "LayerCount", "FirstLayerHeight", "LayerGrowth");
                }
                Note("Триангуляция Делоне с улучшением Рупперта; размер ячейки растёт от тел к внешней границе.");
                break;
            case MeshKind.Channel:
                g2.AddObject(_p.Channel);
                Note("Прямоугольный канал (вход слева, выход справа) с бугорком на нижней стенке — для внутренних задач и проверки решателя.");
                break;
        }
        g2.Changed += name => { if (name == "Farfield") ShowPage(tag); };
        AsyncButton("Построить сетку", BuildMesh, true);
        if (_p.Mesh != null) Button("Показать сетку", ShowMesh);
    }

    private void PageMeshQuality(string tag)
    {
        TaskTitle.Text = "Качество сетки";
        if (_p.Mesh == null) { Note("Сетка ещё не построена."); return; }
        _quality ??= MeshQuality.Analyze(_p.Mesh);
        Report(_quality.ToString());
        var g = NewGrid();
        Combo(g, "Показать", new[] { "Ортогональное качество", "Скошенность", "Удлинение", "Площадь" }, 0, _ => { });
        var combo = (ComboBox)g.Children[^1];
        var thr = new TextBox { Text = _qualityThreshold.ToString(Ci), MinHeight = 24 };
        g.AddRow(new TextBlock { Text = "Подсветить ОК ниже", VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 1, 8, 1) }, thr);
        var r = Row();
        r.Children.Add(MakeButton("Контуры метрики", () =>
        {
            _field = combo.SelectedIndex switch { 0 => FieldKind.CellOrthogonalQuality, 1 => FieldKind.CellSkewness, 2 => FieldKind.CellAspectRatio, _ => FieldKind.CellArea };
            _gfx = Gfx.Quality; ShowResults();
        }));
        r.Children.Add(MakeButton("Подсветить плохие", () =>
        {
            if (double.TryParse(thr.Text, NumberStyles.Float, Ci, out var v)) _qualityThreshold = v;
            var hl = _quality.CellOrthogonalQuality.Select(q => q < _qualityThreshold).ToArray();
            ShowMesh();
            Graphics.HighlightCells = hl; Graphics.Refresh();
            Log($"Ячеек с ортогональным качеством < {_qualityThreshold.ToString(Ci)}: {hl.Count(x => x)}");
        }));
        Note("Ортогональное качество: 0 — плохо, 1 — идеально (рекомендуется > 0.1). Скошенность: 0 — идеально, > 0.9 — плохо.");
    }

    private void PageZones(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Зоны границ";
        if (_p.Mesh == null) { Note("Сетка ещё не построена."); return; }
        var g = NewGrid();
        foreach (var z in _p.Mesh.Zones)
        {
            var bc = s.Bc(z.Name);
            g.AddRow(new TextBlock { Text = z.Name, FontWeight = FontWeight.SemiBold, Margin = new Thickness(0, 2, 10, 2) },
                new TextBlock { Text = $"{z.FaceCount} граней — {(bc != null ? Aero2D.App.Services.Labels.Enum(bc.Type) : "нет условия")}", VerticalAlignment = VerticalAlignment.Center });
        }
        Note("Цвета зон на графике: стенка — чёрный, далее синий, красный, зелёный…");
    }
}
