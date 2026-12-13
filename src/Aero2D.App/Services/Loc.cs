using System.Text;

namespace Aero2D.App.Services;

/// <summary>
/// Перевод интерфейса на английский. Исходные строки программы — русские; <see cref="T"/> подменяет их
/// английскими, если выбран английский язык и перевод есть. Переведены лента, дерево проекта, заголовки
/// страниц, кнопки диалогов и подписи свойств (по именам свойств); длинные пояснения и журнал остаются русскими.
/// </summary>
public static class Loc
{
    /// <summary>Английский интерфейс.</summary>
    public static bool English { get; set; }

    /// <summary>Перевод строки (или сама строка, если перевода нет или язык русский).</summary>
    public static string T(string ru)
    {
        if (!English || string.IsNullOrEmpty(ru)) return ru;
        if (En.TryGetValue(ru, out var en)) return en;
        // «Граничное условие: wall», «Тело: main» — перевод префикса
        int sp = ru.LastIndexOf(' ');
        if (sp > 0 && Units.TryGetValue(ru[(sp + 1)..], out var unit)) return ru[..sp] + " " + unit;
        int c = ru.IndexOf(": ", StringComparison.Ordinal);
        if (c > 0 && En.TryGetValue(ru[..(c + 1)], out var pre)) return pre + ru[(c + 1)..];
        return ru;
    }

    /// <summary>Есть ли перевод (для проверки полноты словаря в тестах).</summary>
    public static bool Has(string ru) => En.ContainsKey(ru);

    /// <summary>Имя свойства или значения перечисления в читаемом виде: «IterationsPerPoint» → «Iterations per point».</summary>
    public static string Humanize(string name)
    {
        if (name.EndsWith("Deg", StringComparison.Ordinal) && name.Length > 3) return Humanize(name[..^3]) + ", °";
        var words = System.Text.RegularExpressions.Regex.Split(name, "(?<=[a-z0-9])(?=[A-Z])|(?<=[A-Z])(?=[A-Z][a-z])")
            .Where(w => w.Length > 0).ToList();
        if (words.Count == 0) return name;
        var sb = new StringBuilder();
        for (int i = 0; i < words.Count; i++)
        {
            var w = words[i];
            bool acronym = w.Length > 1 && w.All(ch => !char.IsLower(ch));
            if (i > 0) sb.Append(' ');
            sb.Append(i == 0 ? char.ToUpperInvariant(w[0]) + w[1..] : acronym ? w : w.ToLowerInvariant());
        }
        return sb.ToString();
    }

    /// <summary>Сокращения после числа в дереве проекта: «11520 яч.» → «11520 cells».</summary>
    private static readonly Dictionary<string, string> Units = new()
    {
        ["яч."] = "cells", ["ит."] = "it.", ["т."] = "pts", ["ш."] = "steps", ["кадр."] = "frames", ["кр."] = "curves",
        ["гот."] = "done", ["работе"] = "running",
    };

    private static readonly Dictionary<string, string> En = new()
    {
        // ---- вкладки и группы ленты ----
        ["Файл"] = "File", ["Геометрия"] = "Geometry", ["Сетка"] = "Mesh", ["Постановка"] = "Setup", ["Решение"] = "Solution",
        ["Результаты"] = "Results", ["Проектирование"] = "Design", ["Справка"] = "Help", ["Вид"] = "View",
        ["Проект"] = "Project", ["Импорт"] = "Import", ["Экспорт"] = "Export", ["Отчёт и сравнение"] = "Report & compare",
        ["Программа"] = "Application", ["Тела"] = "Bodies", ["Построение"] = "Build", ["Тип сетки"] = "Mesh type",
        ["Проверка"] = "Check", ["Показ"] = "Display", ["Задача"] = "Problem", ["Условия"] = "Conditions",
        ["Расчёт"] = "Calculation", ["Настройка"] = "Settings", ["Серии и оценки"] = "Series & estimates",
        ["Графика"] = "Graphics", ["Графики"] = "Plots", ["Отчёты"] = "Reports", ["Окна"] = "Windows", ["Масштаб"] = "Zoom",
        ["Мастер"] = "Wizard", ["Очередь"] = "Queue", ["Очередь заданий"] = "Job queue", ["Последние"] = "Recent",
        ["Настройки"] = "Preferences", ["Параметры программы"] = "Preferences",
        // ---- команды ленты ----
        ["Новый"] = "New", ["Из шаблона"] = "From template", ["Открыть"] = "Open", ["Примеры"] = "Examples",
        ["Сохранить"] = "Save", ["Сохранить как…"] = "Save as…", ["Контур профиля"] = "Airfoil contour",
        ["Поля в VTK"] = "Fields to VTK", ["Ячейки (CSV)"] = "Cells (CSV)", ["История (CSV)"] = "History (CSV)",
        ["По стенке (CSV)"] = "Wall data (CSV)", ["Поляра (CSV)"] = "Polar (CSV)", ["Сетка (Gmsh)"] = "Mesh (Gmsh)",
        ["Сетка (SU2)"] = "Mesh (SU2)", ["Изображение"] = "Image", ["Отчёт"] = "Report", ["Сравнение"] = "Compare",
        ["Эксперимент"] = "Experiment", ["О программе"] = "About", ["Выход"] = "Exit",
        ["Параметры тел"] = "Body parameters", ["Добавить тело"] = "Add body", ["Импорт .dat"] = "Import .dat",
        ["Показать геометрию"] = "Show geometry", ["К телу"] = "Zoom to body", ["Построить"] = "Build",
        ["Параметры"] = "Parameters", ["Импорт…"] = "Import…", ["Экспорт .msh"] = "Export .msh", ["Экспорт .su2"] = "Export .su2", ["Экспорт .cgns"] = "Export .cgns", ["CGNS"] = "CGNS",
        ["O-сетка"] = "O-grid", ["C-сетка"] = "C-grid", ["Треугольная"] = "Triangular", ["Гибридная"] = "Hybrid",
        ["Канал"] = "Channel", ["Из файла"] = "From file", ["Качество"] = "Quality", ["Отметить"] = "Highlight", ["Показать сетку"] = "Show mesh", ["Рёбра сетки"] = "Mesh edges",
        ["Цвета зон"] = "Zone colors", ["Адаптировать"] = "Adapt", ["Общие"] = "General", ["Модели"] = "Models",
        ["Материал"] = "Material", ["Граничные условия"] = "Boundary conditions", ["Опорные величины"] = "Reference values",
        ["Движение тела"] = "Body motion", ["Время"] = "Time", ["Методы"] = "Methods", ["Управление"] = "Controls",
        ["Мониторы"] = "Monitors", ["Инициализация"] = "Initialization", ["Запуск"] = "Run", ["Стоп"] = "Stop",
        ["Параметры запуска"] = "Run settings", ["Поляра"] = "Polar", ["Серия"] = "Series", ["Панельный метод"] = "Panel method",
        ["Чувствительность"] = "Sensitivity", ["Оптимизация"] = "Optimization", ["Контуры"] = "Contours",
        ["Векторы"] = "Vectors", ["Линии тока"] = "Streamlines", ["Анимация"] = "Animation", ["XY-график"] = "XY plot",
        ["Вдоль линии"] = "Along line", ["Невязки"] = "Residuals", ["Мониторы сил"] = "Force monitors",
        ["Силы и моменты"] = "Forces & moments", ["Вписать"] = "Fit", ["Команды консоли"] = "Console commands",
        ["Руководство"] = "Manual", ["Зоны границ"] = "Boundary zones", ["Адаптация"] = "Adaptation",
        // ---- дерево проекта ----
        ["Зоны"] = "Zones", ["Материалы"] = "Materials", ["Запуск расчёта"] = "Run calculation",
        ["Серия расчётов"] = "Parameter series", ["Оптимизация формы"] = "Shape optimization", ["Оптимизация механизации"] = "High-lift optimization", ["Механизация"] = "High lift", ["Форму в геометрию (точки)"] = "Shape to geometry (points)", ["Форму в геометрию (CST)"] = "Shape to geometry (CST)", ["По стенке"] = "Along wall",
        ["Отчёт HTML/PDF"] = "HTML/PDF report", ["Мастер новой задачи"] = "New task wizard",
        // ---- краткие состояния в дереве ----
        ["нет"] = "none", ["сжимаемый"] = "compressible", ["несжимаемый"] = "incompressible", ["Эйлер"] = "Euler",
        ["ламинарное"] = "laminar", ["стенка"] = "wall", ["дальнее поле"] = "far field", ["вход"] = "inlet", ["выход"] = "outlet",
        ["симметрия"] = "symmetry", ["качание"] = "pitching", ["нестац."] = "unsteady", ["стац."] = "steady", ["есть"] = "yes",
        ["круг"] = "circle", ["эллипс"] = "ellipse", ["точки"] = "points",
        // ---- заголовки страниц ----
        ["Панель задачи"] = "Task panel", ["Тело:"] = "Body:", ["Граничное условие:"] = "Boundary condition:",
        ["Качество сетки"] = "Mesh quality", ["Адаптация сетки"] = "Mesh adaptation", ["Общие параметры"] = "General settings",
        ["Материалы — воздух"] = "Materials — air", ["Методы решения"] = "Solution methods", ["Управление решением"] = "Solution controls",
        ["Поляра (серия по углу потока)"] = "Polar (angle of attack sweep)", ["Векторы скорости"] = "Velocity vectors",
        ["XY-график по стенке"] = "XY plot along wall", ["График вдоль линии"] = "Line plot", ["Отчёт: силы и моменты"] = "Report: forces & moments",
        ["Чувствительность к форме (сопряжённый метод)"] = "Shape sensitivity (adjoint)", ["Сравнение расчётов"] = "Compare runs",
        ["Экспериментальные данные"] = "Experimental data",
        // ---- элементы страниц ----
        ["1. Профиль"] = "1. Airfoil", ["2. Режим обтекания"] = "2. Flow conditions", ["3. Модель и сетка"] = "3. Model and mesh",
        ["Cp: A и B"] = "Cp: A and B", ["Автодиапазон"] = "Auto range", ["Векторы…"] = "Vectors…", ["Величина"] = "Quantity",
        ["Видео MP4…"] = "MP4 video…", ["Выбрать файл…"] = "Choose file…", ["Вывести в консоль"] = "Print to console",
        ["График"] = "Plot", ["График по хорде"] = "Plot along chord", ["Данные в ячейках (CSV)…"] = "Cell data (CSV)…",
        ["Загружено"] = "Loaded", ["Загрузить CSV…"] = "Load CSV…", ["Задать гребёнку мышью"] = "Pick rake with mouse",
        ["Задать мышью"] = "Pick with mouse", ["Закрылок"] = "Flap", ["Закрыть"] = "Close", ["Зона"] = "Zone",
        ["Импорт .dat…"] = "Import .dat…", ["Инициализировать"] = "Initialize", ["История"] = "History", ["Кадры PNG…"] = "PNG frames…",
        ["Контуры метрики"] = "Metric contours", ["Контуры…"] = "Contours…", ["Ограничения"] = "Constraints",
        ["Открыть расчёт B…"] = "Open run B…", ["Отметить ячейки"] = "Mark cells", ["Очистить"] = "Clear",
        ["Очистить графики"] = "Clear plots", ["Петля Cl(α)"] = "Cl(α) loop", ["Подогнать CST"] = "Fit CST", ["Править контур мышью"] = "Edit contour with mouse", ["Закончить правку"] = "Finish editing", ["Правка мышью"] = "Mouse editing",
        ["Подсветить плохие"] = "Highlight poor cells", ["Показать"] = "Show", ["Показать график"] = "Show plot",
        ["Показать на контуре"] = "Show on contour", ["Положение"] = "Position", ["Поля в VTK (ParaView)…"] = "Fields to VTK (ParaView)…",
        ["Поляра (CSV)…"] = "Polar (CSV)…", ["Построить сетку"] = "Build mesh", ["Предкрылок"] = "Slat",
        ["Призматические слои"] = "Prism layers", ["Профиль CST (Кульфан)"] = "CST airfoil (Kulfan)", ["Профиль PARSEC"] = "PARSEC airfoil",
        ["Разность B − A"] = "Difference B − A", ["Рассчитать"] = "Calculate", ["Силы"] = "Forces", ["Силы по времени"] = "Forces vs time",
        ["Снимки окон в отчёте"] = "Window snapshots in report", ["Состояние"] = "State", ["Сохранить GIF…"] = "Save GIF…",
        ["Сохранить HTML…"] = "Save HTML…", ["Сохранить PDF…"] = "Save PDF…", ["Ступенчатая заливка"] = "Banded fill",
        ["Текущее решение"] = "Current solution", ["Текущий график XY"] = "Current XY plot", ["Убрать"] = "Remove",
        ["Удалить все"] = "Delete all", ["Удалить кадры"] = "Delete frames", ["Удалить тело"] = "Delete body",
        ["Формы на графике"] = "Shapes on plot", ["Экспорт CSV…"] = "Export CSV…", ["■ Стоп"] = "■ Stop",
        ["▶ Воспроизвести"] = "▶ Play", ["▶ Оптимизировать"] = "▶ Optimize", ["▶ Рассчитать"] = "▶ Calculate",
        ["▶ Рассчитать поляру"] = "▶ Calculate polar", ["▶ Рассчитать серию"] = "▶ Run series", ["▶ Расчёт"] = "▶ Run",
        ["❚❚ Пауза"] = "❚❚ Pause", ["Уровней"] = "Levels", ["Наложить"] = "Overlay", ["Диапазон"] = "Range",
        ["Минимум"] = "Minimum", ["Максимум"] = "Maximum", ["Очередь пуста."] = "Queue is empty.",
        // ---- диалоги и кнопки ----
        ["Несохранённые изменения"] = "Unsaved changes", ["Не сохранять"] = "Don't save", ["Отмена"] = "Cancel",
        ["Восстановить"] = "Restore", ["Удалить"] = "Delete", ["Позже"] = "Later", ["Восстановление проекта"] = "Project recovery",
        ["Сетки нет"] = "No mesh", ["Дерево проекта"] = "Project tree", ["Консоль"] = "Console",
        ["команда (help — список команд)"] = "command (help — list of commands)",
        ["Перетащите, чтобы изменить ширину дерева; двойной щелчок — подогнать по содержимому"] = "Drag to resize the tree; double-click to fit its contents", ["Готово"] = "Ready",
        ["Создать проект"] = "Create project", ["Создать и построить сетку"] = "Create and build mesh",
        ["Добавить проект…"] = "Add project…", ["Добавить сценарий…"] = "Add script…", ["Добавить текущий проект"] = "Add current project",
        ["Отменить выбранное"] = "Cancel selected", ["Отменить всё"] = "Cancel all", ["Убрать завершённые"] = "Remove finished",
        ["Открыть результат"] = "Open result", ["Язык интерфейса"] = "Interface language", ["Автосохранение, мин (0 — выкл.)"] = "Autosave, min (0 — off)",
    };
}
