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

// Страницы «Решение»: методы, управление, мониторы, инициализация, запуск, панельный метод.
public partial class MainWindow
{
    private void PageMethods(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Методы решения";
        var g = NewGrid();
        g.AddObject(s.Methods, "Flux", "Order", "Limiter", "Stencil");
        if (s.Methods.Limiter == LimiterKind.Venkatakrishnan) g.AddObject(s.Methods, "VenkatK");
        if (s.Methods.Limiter != LimiterKind.None) g.AddObject(s.Methods, "FreezeLimiter");
        if (s.Methods.Limiter != LimiterKind.None && s.Methods.FreezeLimiter) g.AddObject(s.Methods, "FreezeLimiterBelow");
        if (s.Solver == SolverKind.DensityBased && s.Methods.Flux == FluxScheme.Roe) g.AddObject(s.Methods, "LowMachCorrection");
        if (!s.Axisymmetric && !s.BuoyancyActive) g.AddObject(s.Methods, "FarfieldVortex");
        if (s.IsTurbulent) g.AddObject(s.Methods, "TurbulenceOrder");
        if (s.IsSst) g.AddObject(s.Methods, "SstSustainingTerms");
        if (s.Viscous == ViscousModel.KEpsilon) g.AddObject(s.Methods, "KEpsilonSustainingTerms");
        g.Changed += n => { SetupChanged(); if (n is "Limiter" or "Flux" or "FreezeLimiter") ShowPage(tag); };
        Note("Градиенты — взвешенный МНК. Шаблон «авто»: у треугольников — все ячейки с общим узлом (кроме лежащих за стенкой), " +
             "у четырёхугольников — соседи по граням. Второй порядок — MUSCL-реконструкция с ограничителем. " +
             "Первые итерации выполняются с первым порядком (см. «Управление»).");
        if (s.Solver == SolverKind.DensityBased)
            Note(s.Methods.Flux switch
            {
                FluxScheme.Roe => "Роу: точное разрешение контактных разрывов и пограничного слоя; поправка для малых чисел Маха.",
                FluxScheme.Hllc => "HLLC: приближённый решатель Римана с контактной волной; надёжен на сильных скачках, сохраняет положительность давления и плотности.",
                FluxScheme.AusmPlusUp => "AUSM+-up: расщепление на конвективный поток и давление, пригоден от малых до гиперзвуковых чисел Маха. " +
                    "Мало диссипирует на скачках: на трансзвуке используйте ограничитель Венкатакришнана с K ≈ 5 и остановку по силам.",
                _ => "Русанов: самая диссипативная и самая надёжная схема; размывает пограничный слой и скачки.",
            });
        else if (s.Methods.Flux is FluxScheme.AusmPlusUp or FluxScheme.Hllc)
            Note("Для несжимаемого решателя схемы AUSM+-up и HLLC заменяются схемой Роу для искусственной сжимаемости.");
        if (s.LimiterOptional)
            Note("Течение дозвуковое (M∞ < 0.3), скачков нет — ограничитель не обязателен. В пограничном слое он добавляет диссипацию, " +
                 "а если невязка застывает и ограничитель замораживается, ответ зависит от момента заморозки " +
                 "(щелевой закрылок: Cl 2.69…2.76). Без ограничителя решение единственно и сходится до машинной точности (Cl 2.617, шаблон «flap1-sa»).");
    }

    private void PageControls(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Управление решением";
        var g = NewGrid();
        g.AddObject(s.Controls, "TimeScheme", "Cfl", "CflMax", "CflRamp", "FirstOrderIterations");
        if (s.Controls.TimeScheme == TimeScheme.ImplicitGmres) g.AddObject(s.Controls, "MatrixFree", "GmresRestart", "GmresMaxIterations", "GmresTolerance", "PreconditionerFill", "LineOrdering", "LowMachPreconditioning", "Multigrid");
        if (s.Controls.TimeScheme == TimeScheme.ImplicitGmres && s.Controls.MatrixFree) g.AddObject(s.Controls, "PreconditionerReuse");
        if (s.Controls.TimeScheme == TimeScheme.ImplicitLuSgs) g.AddObject(s.Controls, "ImplicitSweeps");
        if (s.Solver == SolverKind.PressureBasedIncompressible) g.AddObject(s.Controls, "ArtificialCompressibility");
        g.AddObject(s.Controls, "UnderRelaxation");
        g.AddObject(s, "ConvergenceCriterion");
        g.AddObject(s.Controls, "Threads");
        g.Changed += n => { SetupChanged(); if (n == "TimeScheme") ShowPage(tag); };
        Note(s.Controls.TimeScheme switch
        {
            TimeScheme.ImplicitGmres => "Ньютон–Крылов: GMRES с ILU(k) якобиана первого порядка; в безматричном режиме GMRES работает с точным якобианом второго порядка (устойчивее, особенно на треугольных сетках, но итерация дороже). CFL растёт до максимального — сходимость за десятки–сотни итераций. " +
                "Ускорение: ILU(1) без модели турбулентности сокращает время расчёта на 10–40 %; с моделью турбулентности «Авто» включает ILU(1) после переходного этапа (невязка течения < 5·10⁻², CFL ≥ 0.2 от наибольшего) — RANS быстрее на 10–27 %; ILU исключает ячейки по линиям пограничного слоя и по направлению потока; предобусловливание малых M (Вайсс–Смит, только в псевдовремени, решение не меняется) допускает CFL до ~1000 при M < 0.3. Многосеточный предобуславливатель — экспериментальный.",
            TimeScheme.ImplicitLuSgs => "LU-SGS: дешёвая неявная схема, CFL до ~10–50.",
            _ => "Явная схема Рунге–Кутты: CFL ≤ 2, медленная сходимость; для проверки и отладки.",
        });
        Note($"Параллельный счёт: невязка, сборка якобиана, ILU (по подобластям сетки) и GMRES выполняются на {Par.Resolve(s.Controls.Threads)} из {Environment.ProcessorCount} логических ядер. " +
             "Результат не зависит от числа потоков. Сетка крупнее ~5 тыс. ячеек разбивается на подобласти для параллельного ILU.");
    }

    private void PageUnsteady(string tag)
    {
        var s = _p.Setup; var u = s.Unsteady;
        TaskTitle.Text = "Время";
        var g = NewGrid();
        g.AddObject(u, "Enabled");
        if (u.Enabled) g.AddObject(u, "TimeStep", "Steps", "InnerIterations", "InnerTolerance", "Order");
        g.Changed += n => { SetupChanged(); if (n == "Enabled") { ShowPage(tag); BuildOutline(); } };
        if (!u.Enabled)
        {
            Note("Стационарный расчёт: итерации по псевдовремени до сходимости.");
            return;
        }
        Note("Двойной шаг по времени: производная по физическому времени аппроксимируется неявно (BDF2 — второй порядок, " +
             "первый шаг — BDF1), на каждом шаге решатель выполняет внутренние итерации по псевдовремени. " +
             "Внутренние итерации прекращаются, когда сумма нормированных невязок уменьшилась в 1/«допуск» раз. " +
             "Шаг выбирают так, чтобы на период процесса приходилось 30–100 шагов.");
        var rf = s.Reference;
        if (rf.Velocity > 0)
            Note(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"Безразмерный шаг Δt·U/L = {u.TimeStep * rf.Velocity / rf.Length:G3}; время одного запуска {u.Steps * u.TimeStep:G4} с " +
                $"= {u.Steps * u.TimeStep * rf.Velocity / rf.Length:G4} L/U."));
        if (_p.Solver is { TimeStepIndex: > 0 } sv)
            Note(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"Выполнено шагов: {sv.TimeStepIndex}, t = {sv.PhysicalTime:G6} с. Запуск продолжает расчёт с текущего момента."));
    }

    private void PageMonitors(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Мониторы";
        Note("Невязки нормируются на максимум первых пяти итераций; расчёт останавливается, когда все невязки ниже критерия сходимости " +
             "или (если задано) когда Cl и Cd перестали меняться: размах за окно итераций меньше заданной доли их величины.");
        var g = NewGrid();
        g.AddObject(s, "ConvergenceCriterion", "ForceTolerance", "ForceWindow");
        g.Changed += _ => SetupChanged();
        Header("Силы считаются по зонам");
        var walls = s.Boundaries.Where(b => b.Type == BcType.Wall).Select(b => b.Zone).ToList();
        foreach (var w in walls)
        {
            var cb = new CheckBox { Content = w, IsChecked = s.ForceZones.Count == 0 || s.ForceZones.Contains(w) };
            cb.IsCheckedChanged += (_, _) =>
            {
                var sel = TaskPanel.Children.OfType<CheckBox>().Where(c => c.IsChecked == true).Select(c => (string)c.Content!).ToList();
                s.ForceZones = sel.Count == walls.Count ? new List<string>() : sel;
                SetupChanged();
            };
            TaskPanel.Children.Add(cb);
        }
        var r = Row();
        r.Children.Add(MakeButton("Невязки", () => ViewTabs.SelectedIndex = 1));
        r.Children.Add(MakeButton("Силы", () => ViewTabs.SelectedIndex = 3));
        r.Children.Add(MakeButton("Очистить графики", ResetHistory));
    }

    private void PageInit(string tag)
    {
        TaskTitle.Text = "Инициализация";
        Note("Стандартная инициализация задаёт во всех ячейках параметры дальнего поля (или входа).");
        Button("Инициализировать", () => Initialize(), true);
        bool canPotential = _p.Bodies.Count == 1 && _p.MeshKind != MeshKind.Channel;
        if (canPotential)
        {
            Header("Гибридная инициализация");
            Note("Поле скорости потенциального обтекания из панельного метода — ускоряет установление, особенно для несжимаемого решателя.");
            Button("Инициализировать потенциальным течением", () => Initialize(true));
        }
    }

    private void PageRun(string tag)
    {
        TaskTitle.Text = "Запуск расчёта";
        var g = NewGrid();
        g.AddProperty(_p, "IterationsToRun");
        var upd = new TextBox { Text = _liveUpdateEvery.ToString(Ci), MinHeight = 24 };
        upd.LostFocus += (_, _) => { if (int.TryParse(upd.Text, NumberStyles.Integer, Ci, out var v)) _liveUpdateEvery = Math.Max(0, v); upd.Text = _liveUpdateEvery.ToString(Ci); };
        g.AddRow(new TextBlock { Text = "Обновлять графику каждые N итераций (0 — нет)", TextWrapping = TextWrapping.Wrap, MaxWidth = 170, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 1, 8, 1) }, upd);
        var r = Row();
        var run = MakeButton("▶ Расчёт", () => RunSolver(), accent: true);
        r.Children.Add(run);
        r.Children.Add(MakeButton("■ Стоп", Stop));
        Note(_p.Solver == null ? "Решение будет инициализировано автоматически." : $"Текущая итерация: {_itOffset + _p.Solver.Iteration}. Расчёт продолжится с текущего поля.");
        if (_p.Solver != null)
        {
            var t0 = _p.Solver.Timing;
            Note(string.Create(Ci, $"Время по этапам (с): сборка якобиана {t0[0] / 1000:F1}, ILU {t0[1] / 1000:F1}, GMRES {t0[2] / 1000:F1}, невязка {t0[3] / 1000:F1}; потоков {Par.Resolve(_p.Setup.Controls.Threads)}"));
        }
    }

    private void PagePanel(string tag)
    {
        TaskTitle.Text = "Панельный метод";
        if (_p.IsCascade)
        {
            var g0 = NewGrid();
            g0.AddObject(_p.Panel, "Panels");
            Note("Решётка: панельный метод Хесса–Смита с периодическим ядром (бесконечный ряд лопаток с шагом s), несжимаемый " +
                 "потенциальный поток без пограничного слоя. Угол потока на входе — из условия зоны «inlet», шаг — из параметров решётки.");
            var cr = Row();
            cr.Children.Add(MakeButton("Рассчитать", () => RunPanel(), accent: true));
            cr.Children.Add(MakeButton("Решётка…", () => SelectPage("cascade")));
            if (_p.CascadePanelResult is { } cpr) Report(Reports.CascadePanel(cpr, _p.Cascade.Pitch));
            return;
        }
        var g = NewGrid();
        g.AddObject(_p.Panel, "AlphaDeg", "Reynolds", "Mach", "Panels", "ForcedTransitionUpper", "ForcedTransitionLower");
        Note("Метод Хесса–Смита (источники + вихрь, условие Кутты) с поправкой Кармана–Цяня; пограничный слой: Туэйтс → переход по Мишелю → турбулентный слой Хеда; сопротивление по Сквайру–Янгу. Расчёт занимает доли секунды. Угол атаки отсчитывается от хорды профиля «Тело 1» без угла установки.");
        var pr = Row();
        var calc = MakeButton("Рассчитать", () => RunPanel(), accent: true);
        pr.Children.Add(calc);
        pr.Children.Add(MakeButton("Взять α, M, Re из постановки", () => { PanelFromSetup(); ShowPage(tag); }));
        if (_p.PanelResult != null) Report(Reports.Panel(_p.PanelResult, _p.Panel));
    }

    private int _polarPlot;

    private void PagePolar(string tag)
    {
        TaskTitle.Text = "Поляра (серия по углу потока)";
        Note("Серия расчётов по углу потока во всех зонах дальнего поля и входа. Каждая точка стартует с решения предыдущей; " +
             "точка считается сошедшейся по невязкам или по установлению сил.");
        var g = NewGrid();
        g.AddObject(_p.PolarSettings, "AlphaStart", "AlphaEnd", "AlphaStep", "IterationsPerPoint", "ForceTolerance");
        var r = Row();
        var run = MakeButton("▶ Рассчитать поляру", RunPolar, accent: true);
        r.Children.Add(run);
        r.Children.Add(MakeButton("■ Стоп", Stop));
        Note($"Точек: {_p.PolarSettings.Angles().Count}. Угол отсчитывается от оси x; при угле установки тела θ угол атаки = угол потока + θ.");
        if (_p.Polar.Count > 0)
        {
            var g2 = NewGrid();
            Combo(g2, "График", PlotData.PolarPlotNames, _polarPlot, i => { _polarPlot = i; PlotPolar(); });
            var r2 = Row();
            r2.Children.Add(MakeButton("Показать график", PlotPolar));
            r2.Children.Add(MakeButton("Экспорт CSV…", () => Export("polar")));
            Report(PolarSweep.Report(_p.Polar));
        }
    }
}
