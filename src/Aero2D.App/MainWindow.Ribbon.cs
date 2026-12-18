using Aero2D.App.Services;
using Aero2D.App.Views;
using Aero2D.Core.Case;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;

namespace Aero2D.App;

// Лента команд: вкладки по этапам работы (как в CAD/CAE-пакетах), группы, иконки.
// Новая команда — строка в BuildRibbon(); иконка — ветка в Views/IconView.Draw.
public partial class MainWindow
{
    /// <summary>Команды, недоступные во время расчёта.</summary>
    private readonly List<Control> _busyDisabled = new();
    /// <summary>Команды, доступные только во время расчёта (стоп).</summary>
    private readonly List<Control> _stopControls = new();
    private readonly Dictionary<MeshKind, ToggleButton> _meshKindButtons = new();
    private ToggleButton? _tgEdges, _tgZones;
    private bool _syncingRibbon;

    private void BuildRibbon()
    {
        var r = RibbonBar;
        Action A(Func<Task> f) => () => _ = Safe(f);
        T Busy<T>(T c) where T : Control { _busyDisabled.Add(c); return c; }
        async Task IfFree(Action a) { if (!_busy && await ConfirmDiscard()) a(); }

        // ---- панель быстрого доступа ----
        Busy(r.Quick("new", "Новый проект (Ctrl+N)", A(() => IfFree(NewProject))));
        Busy(r.Quick("open", "Открыть проект (Ctrl+O)", A(OpenDialog)));
        r.Quick("save", "Сохранить (Ctrl+S)", A(Save));
        r.QuickSeparator();
        r.Quick("undo", "Отменить (Ctrl+Z)", () => UndoRedo(false));
        r.Quick("redo", "Повторить (Ctrl+Y)", () => UndoRedo(true));
        r.QuickSeparator();
        Busy(r.Quick("run", "Запуск расчёта (F6)", A(() => RunSolver())));
        _stopControls.Add(r.Quick("stop", "Остановить расчёт", Stop));

        // ---- Файл ----
        var t = r.Tab("Файл", accent: true);
        var g = t.Group("Проект");
        Busy(g.Large("new", "Новый", "Новый проект (Ctrl+N)", A(() => IfFree(NewProject))));
        Busy(g.LargeMenu("template", "Из шаблона", "Новый проект из шаблона типовой задачи",
            () => CaseTemplates.All.Select(tp => (tp.Title, (string?)tp.Description, A(() => IfFree(() => NewFromTemplate(tp)))))));
        Busy(g.Large("wizard", "Мастер", "Мастер новой задачи: профиль, режим, модель и сетка за несколько шагов", () => SelectPage("wizard")));
        Busy(g.Large("open", "Открыть", "Открыть проект *.a2d (Ctrl+O)", A(OpenDialog)));
        Busy(g.LargeMenu("recent", "Последние", "Недавно открытые и сохранённые проекты", RecentMenu));
        Busy(g.LargeMenu("example", "Примеры", "Открыть готовый пример: проект с сеткой и решением",
            () => Examples.Files().Select(f => (Examples.Title(f), (string?)Path.GetFileName(f), A(async () => { if (!_busy && await ConfirmDiscard()) await OpenExample(f); })))));
        g.Large("save", "Сохранить", "Сохранить проект с сеткой и решением (Ctrl+S)", A(Save));
        g.Small("saveas", "Сохранить как…", "Сохранить под другим именем", A(SaveAs));
        g = t.Group("Импорт");
        Busy(g.Large("import", "Контур профиля", "Импорт координат профиля (Selig/Lednicer, .dat) в первое тело", A(() => ImportDat(0))));
        Busy(g.Large("mesh-import", "Сетка", "Импорт сетки Gmsh (.msh), SU2 (.su2), CGNS (.cgns) или Plot3D (.x, .xyz, .p3d)", A(ImportMeshDialog)));
        g = t.Group("Экспорт");
        g.Small("vtk", "Поля в VTK", "Поля решения для ParaView (*.vtk)", A(() => Export("vtk")));
        g.Small("csv", "Ячейки (CSV)", "Значения в центрах ячеек", A(() => Export("csv")));
        g.Small("csv", "История (CSV)", "История невязок и сил", A(() => Export("hist")));
        g.Small("csv", "По стенке (CSV)", "Распределение Cp и Cf по стенке", A(() => Export("wall")));
        g.Small("csv", "Поляра (CSV)", "Таблица поляры", A(() => Export("polar")));
        g.Small("mesh-export", "Сетка (Gmsh)", "Сетка в формате Gmsh 2.2 (*.msh) с зонами границ", A(() => Export("msh")));
        g.Small("mesh-export", "Сетка (SU2)", "Сетка в формате SU2 (*.su2) с зонами границ", A(() => Export("su2")));
        g.Small("mesh-export", "CGNS", "Сетка, зоны границ и поля решения в формате CGNS/HDF5 (*.cgns)", A(() => Export("cgns")));
        g.Large("image", "Изображение", "Сохранить текущий вид в PNG (Ctrl+P)", A(SaveImage));
        g = t.Group("Отчёт и сравнение");
        g.Large("report", "Отчёт", "Отчёт по расчёту одним файлом: HTML или PDF", () => SelectPage("report"));
        g.Large("compare", "Сравнение", "Сравнить с другим расчётом: силы, Cp, разность полей", () => SelectPage("compare"));
        g.Large("experiment", "Эксперимент", "Экспериментальные точки из CSV на графиках", () => SelectPage("experiments"));
        g = t.Group("Программа");
        g.Small("settings", "Настройки", "Язык интерфейса, автосохранение", () => SelectPage("preferences"));
        g.Small("queue", "Очередь заданий", "Фоновые расчёты проектов и сценариев по очереди", () => SelectPage("queue"));
        g.Small("info", "О программе", "", A(About));
        g.Small("exit", "Выход", "", Close);

        // ---- Геометрия ----
        t = r.Tab("Геометрия");
        g = t.Group("Тела");
        g.Large("airfoil", "Параметры тел", "Код NACA, хорда, угол установки, положение", () => SelectPage("geometry"));
        g.Large("add-body", "Добавить тело", "Добавить второе тело (например, закрылок)", AddBody);
        g.Large("cascade", "Решётка", "Решётка профилей: шаг, периодические границы межлопаточного канала", () => SelectPage("cascade"));
        Busy(g.Large("import", "Импорт .dat", "Добавить тело из файла координат", A(() => ImportDat(_p.Bodies.Count))));
        g = t.Group("Вид");
        g.Large("show-geometry", "Показать геометрию", "", ShowGeometry);
        g.Large("fitbody", "К телу", "Приблизить к телу", () => Graphics.FitBodies());

        // ---- Сетка ----
        t = r.Tab("Сетка");
        g = t.Group("Тип сетки");
        foreach (var (kind, icon, text, tip) in new[]
        {
            (MeshKind.OGrid, "ogrid", "O-сетка", "Структурированная O-сетка вокруг тела"),
            (MeshKind.CGrid, "cgrid", "C-сетка", "Структурированная C-сетка со следом — для профилей с острой кромкой"),
            (MeshKind.Triangular, "trimesh", "Треугольная", "Неструктурированная треугольная сетка, несколько тел"),
            (MeshKind.Hybrid, "hybrid", "Гибридная", "Призматические слои у стенки + треугольники"),
            (MeshKind.Channel, "channel", "Канал", "Канал с бугорком — внутренняя задача"),
            (MeshKind.Imported, "mesh-import", "Из файла", "Сетка из файла Gmsh (.msh), SU2 (.su2), CGNS (.cgns) или Plot3D"),
        })
            _meshKindButtons[kind] = Busy(g.LargeToggle(icon, text, tip, on => SetMeshKind(kind, on)));
        g = t.Group("Построение");
        g.Large("mesh-params", "Параметры", "Параметры сетки выбранного типа", () => SelectPage("mesh"));
        Busy(g.Large("mesh-build", "Построить", "Построить сетку (F5)", A(BuildMesh)));
        g = t.Group("Файл");
        Busy(g.Small("mesh-import", "Импорт…", "Импорт сетки Gmsh (.msh), SU2 (.su2), CGNS (.cgns) или Plot3D (.x, .xyz, .p3d)", A(ImportMeshDialog)));
        g.Small("mesh-export", "Экспорт .msh", "Сетка в формате Gmsh 2.2 с зонами границ", A(() => Export("msh")));
        g.Small("mesh-export", "Экспорт .su2", "Сетка в формате SU2 с зонами границ", A(() => Export("su2")));
        g.Small("mesh-export", "Экспорт .cgns", "Сетка в формате CGNS/HDF5 с зонами границ (и поля, если есть решение)", A(() => Export("cgns")));
        g = t.Group("Адаптация");
        g.Large("adapt", "Параметры", "Критерий адаптации: градиент, скачки, область, граница", () => SelectPage("adapt"));
        Busy(g.Large("adapt-run", "Адаптировать", "Измельчить сетку по критерию (и огрубить, если включено) и перенести решение", A(AdaptMesh)));
        g.Small("mesh-quality", "Отметить", "Показать ячейки, которые будут измельчены", () => _ = Safe(MarkAdaptCells));
        Busy(g.Small("adapt-undo", "Исходная сетка", "Огрубить все измельчённые ячейки — вернуть исходную сетку, решение переносится", A(UnrefineMesh)));
        g = t.Group("Проверка");
        g.Small("mesh-check", "Проверка", "Проверка сетки: объёмы, замкнутость ячеек", MeshCheck);
        g.Small("mesh-quality", "Качество", "Метрики качества и подсветка плохих ячеек", () => SelectPage("mesh-quality"));
        g.Small("zones", "Зоны границ", "Список и переименование граничных зон", () => SelectPage("zones"));
        g = t.Group("Вид");
        g.Large("show-mesh", "Показать сетку", "", () => { ShowMesh(); });

        // ---- Постановка ----
        t = r.Tab("Постановка");
        g = t.Group("Задача");
        g.Large("general", "Общие", "Тип решателя: на основе плотности или несжимаемый", () => SelectPage("general"));
        g.Large("models", "Модели", "Невязкая, ламинарная, турбулентная (SA, k-ω SST, k-ε), уравнение энергии", () => SelectPage("models"));
        g.Large("material", "Материал", "Свойства газа или жидкости", () => SelectPage("materials"));
        g = t.Group("Условия");
        g.Large("bc", "Граничные условия", "Условия на зонах границы", () => SelectPage("bc"));
        g.Large("reference", "Опорные величины", "Опорные величины для коэффициентов", () => SelectPage("reference"));
        g.Large("motion", "Движение тела", "Качание и вертикальные колебания тела (нестационарный расчёт)", () => SelectPage("motion"));
        g.Large("aeroelastic", "Аэроупругость", "Профиль на пружинах (изгиб и кручение): флаттер по расчёту и по теории Теодорсена", () => SelectPage("aeroelastic"));
        g.Large("solid", "Твёрдое тело", "Сопряжённый теплообмен: теплопроводность внутри стенки (материал, источник тепла, полость)", () => SelectPage("solids"));

        // ---- Решение ----
        t = r.Tab("Решение");
        g = t.Group("Настройка");
        g.Large("methods", "Методы", "Схема потоков, порядок, ограничитель", () => SelectPage("methods"));
        g.Large("controls", "Управление", "CFL, схема по времени, линейный решатель", () => SelectPage("controls"));
        g.Large("monitors", "Мониторы", "Критерии сходимости по невязкам и по силам", () => SelectPage("monitors"));
        g.Large("unsteady", "Время", "Стационарный или нестационарный расчёт (двойной шаг по времени)", () => SelectPage("unsteady"));
        g.Large("probe", "Зонды", "Точечные зонды: история величины в точке по итерациям или по времени, спектр", () => SelectPage("probes"));
        g = t.Group("Расчёт");
        Busy(g.Large("init", "Инициализация", "Начальное поле по граничным условиям", () => Initialize()));
        Busy(g.Large("run", "Запуск", "Запустить итерации (F6)", A(() => RunSolver())));
        _stopControls.Add(g.Large("stop", "Стоп", "Прервать расчёт", Stop));
        g.Small("general", "Параметры запуска", "Число итераций, обновление графики", () => SelectPage("run"));
        g = t.Group("Серии и оценки");
        g.Large("polar", "Поляра", "Серия расчётов по углу потока", () => SelectPage("polar"));
        g.Large("series", "Серия", "Серия расчётов по числу Маха, Рейнольдса, параметрам закрылка и предкрылка", () => SelectPage("series"));
        g.Large("panel", "Панельный метод", "Быстрая оценка: панельный метод с пограничным слоем", () => SelectPage("panel"));
        g.Large("queue", "Очередь", "Очередь заданий: расчёты проектов и сценариев в фоне", () => SelectPage("queue"));

        g = t.Group("Проектирование");
        g.Large("sensitivity", "Чувствительность", "Производные Cl, Cd, Cm по форме стенки (сопряжённый метод)", () => SelectPage("sensitivity"));
        g.Large("optimize", "Оптимизация", "Оптимизация формы профиля: минимум Cd или максимум Cl/Cd при ограничениях", () => SelectPage("optimize"));
        g.Large("flap-optimize", "Механизация", "Оптимизация механизации: углы, зазоры и перекрытия закрылка и предкрылка", () => SelectPage("flap-optimize"));

        // ---- Результаты ----
        t = r.Tab("Результаты");
        g = t.Group("Графика");
        g.Large("contours", "Контуры", "Заливка поля величины", () => SelectPage("contours"));
        g.Large("vectors", "Векторы", "Векторы скорости", () => SelectPage("vectors"));
        g.Large("streamlines", "Линии тока", "Линии тока от гребёнки", () => SelectPage("streamlines"));
        g.Large("animation", "Анимация", "Кадры нестационарного расчёта: просмотр, GIF, MP4, PNG", () => SelectPage("animation"));
        g = t.Group("Графики");
        g.Large("wallplot", "По стенке", "Cp, Cf, y+ по стенке", () => SelectPage("xy"));
        g.Large("lineplot", "Вдоль линии", "Величина вдоль произвольного отрезка", () => SelectPage("line-plot"));
        g.Small("residuals", "Невязки", "", () => SelectPage("residuals"));
        g.Small("forcemon", "Мониторы сил", "", () => ViewTabs.SelectedIndex = 3);
        g.Small("polar", "Поляра", "", () => SelectPage("polar"));
        g = t.Group("Обработка");
        g.Large("calc", "Калькулятор", "Поля пользователя: новая величина по формуле из величин решения", () => SelectPage("calc"));
        g.Large("probe", "Зонды", "Точечные зонды: история величины в точке, спектр и число Струхаля", () => SelectPage("probes"));
        g.Large("integral", "Интегралы", "Интеграл, среднее и расход по граничной зоне, отрезку или области", () => SelectPage("integrals"));
        g.Small("spectrum", "Спектр зонда", "Спектр истории выбранного зонда по времени: частота пика, число Струхаля", () =>
        {
            var name = _probeSel ?? _p.Setup.Probes.FirstOrDefault()?.Name;
            if (name == null) { SelectPage("probes"); Log("Зондов нет: добавьте их на странице «Зонды»."); }
            else ProbeSpectrum(name);
        });
        g = t.Group("Отчёты");
        g.Large("forces", "Силы и моменты", "Cl, Cd, Cm, составляющие давления и трения", () => SelectPage("forces"));
        g.Large("cascade", "Решётка", "Характеристики решётки: углы входа и выхода, поворот потока, потери, повышение давления", () => SelectPage("cascade-report"));
        g.Large("aeroelastic", "Аэроупругость", "Аэроупругий отклик: частота и демпфирование колебаний, сравнение с теорией", () => SelectPage("aeroelastic-report"));
        g.Large("solid", "Твёрдое тело", "Температура твёрдых тел и тепловой баланс сопряжённого теплообмена", () => SelectPage("solids-report"));
        g.Large("export", "Экспорт", "VTK, CSV", () => SelectPage("export"));
        g.Large("image", "Изображение", "Сохранить текущий вид в PNG (Ctrl+P)", A(SaveImage));

        // ---- Вид ----
        t = r.Tab("Вид");
        g = t.Group("Масштаб");
        g.Large("fit", "Вписать", "Вся расчётная область (двойной щелчок по графике)", () => Graphics.Fit());
        g.Large("fitbody", "К телу", "Приблизить к телу", () => Graphics.FitBodies());
        g = t.Group("Показ");
        _tgEdges = g.SmallToggle("show-mesh", "Рёбра сетки", "Рёбра сетки поверх заливки", on =>
        {
            if (_syncingRibbon) return;
            _contourMesh = on; Graphics.ShowMesh = on || _gfx == Gfx.Mesh; Graphics.Refresh();
        });
        _tgZones = g.SmallToggle("zone-colors", "Цвета зон", "Граничные зоны разными цветами", on =>
        {
            if (_syncingRibbon) return;
            Graphics.ShowZones = on; Graphics.Refresh();
        });
        g = t.Group("Окна");
        g.Small("view-graphics", "Графика", "", () => ViewTabs.SelectedIndex = 0);
        g.Small("residuals", "Невязки", "", () => ViewTabs.SelectedIndex = 1);
        g.Small("wallplot", "XY-график", "", () => ViewTabs.SelectedIndex = 2);
        g.Small("forcemon", "Мониторы сил", "", () => ViewTabs.SelectedIndex = 3);

        // ---- Справка ----
        t = r.Tab("Справка");
        g = t.Group("Справка");
        g.Large("manual", "Руководство", "Руководство пользователя (Shift+F1)", A(() => ShowManual()));
        g.Large("help", "Справка", "Справка по текущей странице (F1)", A(() => RunHotkey("help")));
        g.Large("keyboard", "Клавиши", "Сочетания клавиш и тема: Параметры программы", () => SelectPage("preferences"));
        g.Large("console", "Команды консоли", "Список команд консоли", A(() => RunCommand("help")));
        g.Large("info", "О программе", "", A(About));

        foreach (var c in _stopControls) c.IsEnabled = false;
        r.Select("Геометрия");
        SyncRibbon();
    }

    /// <summary>Состояние переключателей ленты по проекту и виду.</summary>
    private void SyncRibbon()
    {
        if (_meshKindButtons.Count == 0) return;
        _syncingRibbon = true;
        try
        {
            foreach (var (k, b) in _meshKindButtons) b.IsChecked = k == _p.MeshKind;
            if (_tgEdges != null) _tgEdges.IsChecked = _contourMesh;
            if (_tgZones != null) _tgZones.IsChecked = Graphics.ShowZones;
        }
        finally { _syncingRibbon = false; }
    }

    private void SetMeshKind(MeshKind kind, bool on)
    {
        if (_syncingRibbon) return;
        if (!on || _p.MeshKind == kind) { SyncRibbon(); return; }
        _p.MeshKind = kind;
        if (kind is MeshKind.OGrid or MeshKind.CGrid && _p.Bodies.Count > 1)
            Log("Структурированные O/C-сетки строятся для одного тела — для нескольких тел выберите треугольную или гибридную.");
        CommitHistory();
        SetStatus("Тип сетки: " + Services.Labels.Enum(kind) + " — постройте сетку (F5)");
        SyncRibbon();
        SelectPage("mesh");
    }

    private void AddBody()
    {
        int n = _p.Bodies.Count + 1;
        _p.Bodies.Add(new BodySpec { Name = "body" + n, Zone = "wall" + n, Chord = 0.4, OffsetX = 1.2, OffsetY = -0.15, AngleDeg = 20, NacaCode = "4412" });
        GeometryChanged(); BuildOutline(); SelectPage("body:" + (n - 1));
        CommitHistory();
    }
}
