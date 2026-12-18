namespace Aero2D.App.Services;

/// <summary>Контекстная справка: страница дерева проекта → раздел руководства (заголовок docs/manual.md).</summary>
public static class ContextHelp
{
    private static readonly (string Prefix, string Section)[] Map =
    {
        ("body:", "Геометрия"),
        ("geometry", "Геометрия"),
        ("cascade", "Решётка профилей"), ("cascade-report", "Решётка профилей"),
        ("mesh-quality", "Качество сетки"),
        ("adapt", "Адаптация"),
        ("zones", "Сетка"),
        ("mesh", "Сетка"),
        ("bc:", "Граничные условия"), ("bc", "Граничные условия"),
        ("motion", "Движение тела"), ("aeroelastic", "Аэроупругость"), ("aeroelastic-report", "Аэроупругость"),
        ("solids-report", "Сопряжённый теплообмен"), ("solids", "Сопряжённый теплообмен"),
        ("setup", "Постановка задачи"), ("general", "Постановка задачи"), ("models", "Постановка задачи"),
        ("materials", "Постановка задачи"), ("reference", "Постановка задачи"),
        ("run", "Запуск и сходимость"), ("monitors", "Запуск и сходимость"),
        ("solution", "Решение"), ("methods", "Решение"), ("controls", "Решение"), ("unsteady", "Решение"), ("init", "Решение"),
        ("panel", "Панельный метод"),
        ("polar", "Поляра"),
        ("series", "Серия расчётов"),
        ("sensitivity", "Чувствительность к форме"),
        ("optimize", "Оптимизация формы"),
        ("flap-optimize", "Оптимизация механизации"),
        ("animation", "Анимация"),
        ("probes", "Зонды"), ("calc", "Поля пользователя (калькулятор)"), ("integrals", "Интегралы"),
        ("export", "Импорт и экспорт"),
        ("report", "Отчёт"),
        ("compare", "Сравнение расчётов"),
        ("experiments", "Экспериментальные данные"),
        ("wizard", "Мастер новой задачи"),
        ("queue", "Очередь заданий"),
        ("preferences", "Настройки программы и язык"),
        ("results", "Результаты"), ("graphics", "Результаты"), ("show-mesh", "Результаты"), ("contours", "Результаты"),
        ("vectors", "Результаты"), ("streamlines", "Результаты"), ("line-plot", "Результаты"), ("plots", "Результаты"),
        ("xy", "Результаты"), ("residuals", "Результаты"), ("reports", "Результаты"), ("forces", "Результаты"),
    };

    /// <summary>Заголовок раздела руководства для страницы; для неизвестной — «Интерфейс».</summary>
    public static string Section(string pageTag)
    {
        foreach (var (p, s) in Map)
            if (p.EndsWith(':') ? pageTag.StartsWith(p, StringComparison.Ordinal) : pageTag == p) return s;
        return "Интерфейс";
    }

    /// <summary>Все разделы, на которые ссылается справка.</summary>
    public static IEnumerable<string> Sections() => Map.Select(m => m.Section).Append("Интерфейс").Distinct();
}
