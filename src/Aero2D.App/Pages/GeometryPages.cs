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
            r.Children.Add(new TextBlock { VerticalAlignment = VerticalAlignment.Center,
                Text = $"{Services.Labels.Enum(b.Source)}{(b.Source == BodySource.Naca ? " " + b.NacaCode : b.Source == BodySource.Cst ? $" ({b.Cst.Upper.Count}+{b.Cst.Lower.Count} весов)" : "")}, хорда {b.Chord.ToString(Ci)} м, зона «{b.Zone}»" }.Res(TextBlock.ForegroundProperty, "A2DDimText"));
        }
        var row = Row();
        row.Children.Add(MakeButton("Добавить тело", AddBody));
        row.Children.Add(MakeButton("Импорт .dat…", () => ImportDat(_p.Bodies.Count)));
        Note("Профили задаются кодом NACA (4 или 5 цифр, 6-я серия: 65-410, 64(2)-415, 64-212 a=0.5, серия 6A: 64A010), параметрами CST или PARSEC, импортом координат в формате Selig/Lednicer. " +
             "Несколько тел (например, профиль с закрылком) поддерживаются треугольными и гибридными сетками.");
        HighLiftSection(tag);
        Button("Показать геометрию", () => { ShowGeometry(); Graphics.FitBodies(); });
    }

    /// <summary>Щелевой закрылок: тела строятся по зазору, перекрытию и углам; изменение любого параметра перестраивает тела.</summary>
    private void HighLiftSection(string tag)
    {
        Header("Механизация (закрылок, предкрылок)");
        var h = _p.HighLift;
        var g = NewGrid();
        g.AddObject(h, "Kind", "Slat");
        if (h.Enabled) g.AddObject(h, "AngleDeg", "Chord", "MainNaca");
        if (h.Slat)
        {
            g.AddHeader("Предкрылок");
            g.AddObject(h, "SlatNaca", "SlatChord", "SlatDeflectionDeg", "SlatGap", "SlatOverlap");
        }
        if (h.Kind != FlapKind.None)
        {
            if (h.Kind == FlapKind.DoubleSlotted)
            {
                g.AddHeader("Дефлектор (передний элемент)");
                g.AddObject(h, "VaneNaca", "VaneChord", "VaneDeflectionDeg", "VaneGap", "VaneOverlap");
                g.AddHeader("Закрылок (задний элемент)");
            }
            else g.AddHeader("Закрылок");
            g.AddObject(h, "FlapNaca", "FlapChord", "FlapDeflectionDeg", "Gap", "Overlap");
        }
        if (h.Enabled) g.AddObject(h, "PointsPerSide");
        g.Changed += name =>
        {
            // несколько тел структурированная сетка не строит — переход на треугольную
            if (name is "Kind" or "Slat" && h.Enabled && _p.MeshKind is MeshKind.OGrid or MeshKind.CGrid)
            {
                _p.MeshKind = MeshKind.Triangular;
                Log("Сетка переключена на треугольную: структурированная O/C-сетка строится только для одного тела.");
            }
            ApplyHighLift(name is "Kind" or "Slat" ? tag : null);
        };
        if (h.Slat)
            Note("Предкрылок ставится над носком основного профиля: зазор — расстояние от его задней кромки до контура " +
                 "основного профиля, перекрытие — на сколько эта кромка заходит за носок (вдоль хорды), угол — носком вниз.");
        Note(h.Kind == FlapKind.None
            ? "Выберите вид закрылка или включите предкрылок — тела проекта заменятся элементами, заданными параметрами щелей."
            : "Зазор — наименьшее расстояние от задней кромки переднего элемента до следующего; перекрытие — на сколько " +
              "носок следующего элемента выдвинут вперёд кромки (отрицательное — щель позади). Углы закрылка и дефлектора " +
              "отсчитываются от хорды основного профиля (вниз — положительные), угол установки поворачивает всю систему " +
              "вокруг 1/4 хорды. Размеры — в долях хорды. Тела «main», «vane», «flap» перестраиваются при каждом изменении; " +
              "ручные правки тел заменяются.");
    }

    private void ApplyHighLift(string? reshow)
    {
        try
        {
            _p.HighLift.Apply(_p);
            SetStatus(!_p.HighLift.Enabled ? "Механизация отключена: тела не изменены" : "Тела механизации перестроены");
        }
        catch (Exception ex) when (ex is InvalidOperationException or ArgumentException) { Error(ex); }
        BuildOutline();
        GeometryChanged();
        if (reshow != null) ShowPage(reshow);
    }

    private void PageBody(string tag)
    {
        var t = tag;
        int i = int.Parse(t[5..], Ci);
        if (i >= _p.Bodies.Count) { StopContourEdit(); ShowPage("geometry"); return; }
        var b = _p.Bodies[i];
        if (_contourEdit?.Body == i) RefreshContourEdit();
        TaskTitle.Text = "Тело: " + b.Name;
        var g = NewGrid();
        g.AddObject(b, "Name", "Zone", "Source");
        if (b.Source == BodySource.Naca) g.AddObject(b, "NacaCode", "PointsPerSide");
        if (b.Source is BodySource.Circle or BodySource.Ellipse) g.AddObject(b, "PointsPerSide");
        if (b.Source == BodySource.Ellipse) g.AddObject(b, "AspectRatio");
        if (b.Source == BodySource.Cst)
        {
            g.AddObject(b, "PointsPerSide");
            g.AddHeader("Профиль CST (Кульфан)");
            g.AddObject(b.Cst, "UpperText", "LowerText", "TrailingEdgeThickness");
        }
        if (b.Source == BodySource.Parsec)
        {
            g.AddObject(b, "PointsPerSide");
            g.AddHeader("Профиль PARSEC");
            g.AddObject(b.Parsec, "LeadingEdgeRadius", "XUpper", "YUpper", "YxxUpper", "XLower", "YLower", "YxxLower",
                "YTrailingEdge", "TrailingEdgeThickness", "TrailingEdgeDirectionDeg", "TrailingEdgeWedgeDeg");
        }
        g.AddHeader("Положение");
        g.AddObject(b, "Chord", "AngleDeg", "OffsetX", "OffsetY");
        g.Changed += name =>
        {
            if (name is "Name") BuildOutline();
            GeometryChanged();
            if (name is "Source") ShowPage(tag);
        };
        if (b.Source == BodySource.Points) Note($"Импортировано точек: {b.Points.Count}");
        if (b.Source == BodySource.Cst)
            Note("Каждая сторона: y = √x·(1 − x)·Σ wᵢ·Bᵢ(x) + x·Δ/2, Bᵢ — многочлены Бернштейна; веса — числа через пробел " +
                 "(их число задаёт степень, до 16), у нижней стороны обычно отрицательные. Δ — толщина задней кромки.");
        if (b.Source == BodySource.Parsec)
            Note("PARSEC: радиус носка, положение (x, y) и кривизна y'' верхней и нижней точек сторон, ордината и толщина " +
                 "задней кромки, её направление и угол клина. Размеры — в долях хорды.");
        var r = Row();
        r.Children.Add(MakeButton("Импорт .dat…", () => ImportDat(i)));
        if (b.Source != BodySource.Cst)
            r.Children.Add(MakeButton("Подогнать CST", () => FitCst(i, 8)));
        if (_p.Bodies.Count > 1)
            r.Children.Add(MakeButton("Удалить тело", () => { _p.Bodies.RemoveAt(i); GeometryChanged(); BuildOutline(); SelectPage("geometry"); }));
        Note("Угол установки — поворот вокруг четверти хорды (положительный — нос вверх). Смещение задаёт положение передней кромки.");
        Header("Правка мышью");
        ContourEditSection(i);
    }

    /// <summary>Заменить контур тела профилем CST по текущему контуру; отчёт — наибольшее отклонение.</summary>
    private void FitCst(int i, int order)
    {
        var b = _p.Bodies[i];
        try
        {
            var before = b.Build();
            b.ConvertToCst(order);
            var after = b.Build();
            double err = before.Points.Max(q => HighLiftSpec.Distance(after, q)) / Math.Max(b.Chord, 1e-12);
            Log($"Тело «{b.Name}»: профиль CST степени {order} ({order + 1} весов на сторону), отклонение от прежнего контура до {err:G2} хорды.");
        }
        catch (Exception ex) when (ex is InvalidOperationException or ArgumentException) { Error(ex); return; }
        GeometryChanged();
        ShowPage("body:" + i);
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
                    g2.AddObject(_p.Unstructured, "TargetYPlus");
                    if (_p.Unstructured.TargetYPlus <= 0) g2.AddObject(_p.Unstructured, "FirstLayerHeight");
                    g2.AddObject(_p.Unstructured, "LayerGrowth", "AutoLayerCount");
                    g2.AddObject(_p.Unstructured, _p.Unstructured.AutoLayerCount ? new[] { "TransitionRatio", "MaxLayers" } : new[] { "LayerCount" });
                    g2.AddObject(_p.Unstructured, "ProximityLimit");
                }
                Note("Триангуляция Делоне с улучшением Рупперта; размер ячейки растёт от тел к внешней границе.");
                if (_p.MeshKind == MeshKind.Hybrid)
                {
                    Note(YPlusNote());
                    Note("Автоматическое число слоёв: верхний слой по высоте близок к шагу по поверхности — плавный переход к треугольникам. " +
                         "В узких зазорах (между телами, у закрылка) толщина слоёв уменьшается до 40 % зазора, чтобы слои не пересекались.");
                }
                break;
            case MeshKind.Imported:
                g2.AddObject(_p.Import, "Path", "Format", "Scale", "Naming", "MergeTolerance", "Periodic");
                Button("Выбрать файл…", () => _ = Safe(ImportMeshDialog));
                Note("Gmsh: формат 2.2 или 4.1, текстовый или двоичный (треугольники, четырёхугольники; для элементов высокого порядка берутся угловые узлы). " +
                     "Зоны границ — физические группы линий. SU2: ASCII, NDIME= 2, ячейки 5 и 9, зоны — маркеры (MARKER_TAG). CGNS: файл HDF5, двумерная база; неструктурированные зоны (TRI, QUAD, MIXED; зоны границ — разделы BAR и ГУ ZoneBC) и структурированные (ГУ — диапазоны индексов). Plot3D: текстовый или двоичный (записи Фортрана или поток C, одинарная или двойная точность, с iblank или без — вариант определяется по размеру файла), один или несколько блоков, 2D или 3D (берётся плоскость k = 1); " +
                     "совпадающие узлы (разрезы O/C-сеток, стыки блоков) сливаются. В Plot3D нет имён границ — удобно называть зоны по контурам.");
                Note("Периодические пары — зоны, которые сшиваются между собой (например, «periodic-lower:periodic-upper»; несколько пар — через запятую): " +
                     "стороны должны совпадать после сдвига, грань к грани. Сдвиг определяется по зонам, сшитые грани становятся внутренними.");
                break;
            case MeshKind.Channel:
                g2.AddObject(_p.Channel);
                Note("Прямоугольный канал (вход слева, выход справа) с бугорком на нижней стенке — для внутренних задач и проверки решателя.");
                break;
        }
        g2.Changed += name => { if (name is "Farfield" or "TargetYPlus" or "AutoLayerCount") ShowPage(tag); };
        if (_p.Cascade.Enabled && _p.MeshKind is MeshKind.Triangular or MeshKind.Hybrid)
            Note("Решётка профилей: внешняя граница — межлопаточный канал (параметры «Дальнее поле» не используются), периодические стороны сшиваются. Шаг — на странице «Решётка».", false);
        if (_p.Mesh is { IsPeriodic: true } pm)
            foreach (var pp in pm.Periodic)
                Note(string.Create(Ci, $"Периодические границы: «{pp.ZoneA}» ↔ «{pp.ZoneB}», {pp.Faces.Length} граней, сдвиг ({pp.Translation.X:G4}, {pp.Translation.Y:G4}) м."));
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
            _customField = null; _gfx = Gfx.Quality; ShowResults();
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

    private string YPlusNote()
    {
        var u = _p.Unstructured;
        if (_p.Bodies.Count == 0) return "";
        var rf = _p.Setup.Reference;
        double mu = _p.Setup.Material.Mu(rf.Pressure / (rf.Density * _p.Setup.Material.R));
        double L = _p.Bodies[0].Chord;
        double re = rf.Density * rf.Velocity * L / mu;
        double h1 = YPlus.FirstLayerHeight(1, rf.Velocity, rf.Density, mu, L);
        return string.Create(Ci, $"Re по хорде ≈ {re:E2}: для y+ = 1 высота 1-го слоя ≈ {h1:E2} м (оценка по трению пластины). ") +
               (u.TargetYPlus > 0 ? string.Create(Ci, $"Будет использовано {h1 * u.TargetYPlus:E2} м.") : "");
    }

    private void PageAdapt(string tag)
    {
        TaskTitle.Text = "Адаптация сетки";
        var a = _p.Adaptation;
        var g = NewGrid();
        g.AddObject(a, "Criterion");
        switch (a.Criterion)
        {
            case AdaptCriterion.Gradient: g.AddObject(a, "Field", "RefineFraction", "Threshold", "Anisotropic"); break;
            case AdaptCriterion.Shock: g.AddObject(a, "RefineFraction", "Threshold", "Anisotropic"); break;
            case AdaptCriterion.Region: g.AddObject(a, "RegionMin", "RegionMax"); break;
            case AdaptCriterion.Boundary: g.AddObject(a, "Zone", "ZoneLayers"); break;
        }
        g.AddHeader("Ограничения");
        g.AddObject(a, "MaxLevel", "MinCellSize", "MaxCells", "MaxAspectRatio", "ProjectToGeometry");
        g.AddHeader("Огрубление");
        g.AddObject(a, "Coarsen");
        if (a.Coarsen && a.Criterion is AdaptCriterion.Gradient or AdaptCriterion.Shock) g.AddObject(a, "CoarsenBelow");
        g.Changed += name => { if (name is "Criterion" or "Coarsen") ShowPage(tag); };
        int maxLevel = 0;
        if (_p.Mesh is { } m)
        {
            maxLevel = m.CellLevel?.DefaultIfEmpty().Max() ?? 0;
            Note($"Сетка: {m.CellCount} ячеек, максимальный уровень измельчения {maxLevel}.");
        }
        var r = Row();
        r.Children.Add(MakeButton("Отметить ячейки", MarkAdaptCells));
        var b = MakeButton("Адаптировать", AdaptMesh);
        b.Classes.Add("accent");
        r.Children.Add(b);
        if (maxLevel > 0) r.Children.Add(MakeButton("Исходная сетка", UnrefineMesh));
        Note("Отмеченные ячейки делятся на 4 (треугольники) или на четырёхугольники вокруг центра; у соседей появляются висячие узлы — " +
             "такие ячейки считаются многоугольниками. Уровни соседних ячеек отличаются не более чем на 1. Решение переносится " +
             "консервативно (линейная реконструкция с ограничителем), расчёт продолжается с перенесённого поля. " +
             "Анизотропно: четырёхугольник, у которого величина меняется в основном вдоль одной пары рёбер (скачок поперёк C-сетки), " +
             "делится пополам поперёк скачка — ячеек вдвое меньше, чем при дроблении на четыре.");
        Note("Градиент: измельчаются ячейки с наибольшим перепадом величины между соседями. Скачки: перепад давления в зонах сжатия. " +
             "Вытянутые пристеночные ячейки по умолчанию не измельчаются.");
        Note("Огрубление: ячейки, полученные дроблением одной ячейки, сливаются обратно, если индикатор у всех ниже порога " +
             "(у критериев «область» и «граница» — вне области) и их не нужно измельчать; баланс уровней 2:1 сохраняется. " +
             "Решение переносится средним по площади (консервативно). «Исходная сетка» огрубляет всё измельчённое — сетка возвращается " +
             "узел в узел, решение сохраняется; перестраивать сетку (F5) не нужно.");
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
