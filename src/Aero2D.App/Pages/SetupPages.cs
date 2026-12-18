using System.Diagnostics;
using System.Globalization;
using System.Text;
using Aero2D.App.Services;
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

// Страницы «Постановка»: решатель, модели, материалы, граничные условия, опорные величины.
public partial class MainWindow
{
    private void PageGeneral(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Общие параметры";
        var g = NewGrid();
        g.AddObject(s, "Solver");
        if (s.Solver == SolverKind.DensityBased) g.AddObject(s, "Axisymmetric");
        g.Changed += n => { SetupChanged(); if (n == "Axisymmetric" && _p.Mesh != null) SetStatus("Постановка изменена — перестройте сетку (ось симметрии)"); ShowPage(tag); };
        Note(s.Solver == SolverKind.DensityBased
            ? "Сжимаемый решатель на основе плотности: консервативные переменные, схема Роу/Русанова, неявное интегрирование по псевдовремени. Подходит для дозвуковых и трансзвуковых течений."
            : "Несжимаемый решатель (метод искусственной сжимаемости Чорина): переменные p/ρ, u, v, с уравнением энергии — ещё T. Граничные условия задаются скоростью, плотность постоянна.");
        if (s.Axisymmetric)
            Note("Осесимметричная постановка: ось x — ось вращения, y — радиус. Считается полуплоскость y ≥ 0; сетка вокруг тела " +
                 "обрезается по оси автоматически (зона «axis», условие симметрии), у канала нижняя сторона становится осью трубы. " +
                 "Силы, расходы и тепловые потоки — на полный оборот, площадь отсчёта — миделево сечение πr².");
        Header("Сетка");
        Note(_p.Mesh == null ? "нет" : $"{_p.Mesh.CellCount} ячеек, область {Fmt(_p.Mesh.Bounds())}");
        Header("Состояние");
        Note(_p.Solver == null ? "Решение не инициализировано." : $"Выполнено итераций: {_itOffset + _p.Solver.Iteration}");
    }

    /// <summary>
    /// «Модели»: выбор модели течения списком с кратким описанием и числом уравнений, параметры выбранной модели,
    /// турбулентность набегающего потока сразу во всех входных зонах (с рекомендуемыми значениями и производными
    /// k∞, ω∞, ε∞, ν̃∞), уравнение энергии, проверка пристенного шага по y⁺ и справочные константы.
    /// </summary>
    private void PageModels(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Модели";
        void Changed() { SetupChanged(); CommitHistory(); ShowPage(tag); }

        Header("Модель течения");
        var list = new StackPanel { Spacing = 2, Margin = new Thickness(0, 0, 0, 4) };
        foreach (var m in ModelInfo.Order)
        {
            var text = new StackPanel { Spacing = 0 };
            text.Children.Add(new TextBlock { Text = Loc.T(Aero2D.App.Services.Labels.Enum(m)), FontWeight = FontWeight.SemiBold });
            text.Children.Add(new TextBlock { Text = Loc.T(ModelInfo.Summary(m)), TextWrapping = TextWrapping.Wrap, FontSize = 11.5 }
                .Res(TextBlock.ForegroundProperty, "A2DDimText"));
            var rb = new RadioButton { GroupName = "viscous-model", Content = text, IsChecked = s.Viscous == m, Tag = m };
            var model = m;
            rb.IsCheckedChanged += (_, _) =>
            {
                if (rb.IsChecked != true || s.Viscous == model) return;
                s.Viscous = model;
                Log("Модель: " + Aero2D.App.Services.Labels.Enum(model));
                Changed();
            };
            list.Children.Add(rb);
        }
        TaskPanel.Children.Add(list);
        Note(string.Create(Ci, $"Уравнений: {ModelInfo.EquationCount(s)} (течение — {ModelInfo.EquationCount(s) - ModelInfo.TurbulenceEquations(s.Viscous)}, турбулентность — {ModelInfo.TurbulenceEquations(s.Viscous)})."));

        if (s.IsTurbulent)
        {
            Header("Параметры модели");
            var g = NewGrid();
            if (s.WallTreatmentSelectable) g.AddObject(s, "WallTreatment");
            if (s.Viscous == ViscousModel.KEpsilon) g.AddObject(s, "KEpsilonVariant");
            if (s.Viscous == ViscousModel.SpalartAllmaras) g.AddObject(s, "SaNegative", "SaRotationCurvature");
            if (s.IsSst) g.AddObject(s.Methods, "SstSustainingTerms");
            if (s.Viscous == ViscousModel.KEpsilon) g.AddObject(s.Methods, "KEpsilonSustainingTerms");
            g.AddObject(s.Methods, "TurbulenceOrder");
            g.Changed += n => { SetupChanged(); if (n is "WallTreatment" or "KEpsilonVariant") CommitHistory(); ShowPage(tag); };
            if (s.Viscous == ViscousModel.SpalartAllmaras && (s.SaNegative || s.SaRotationCurvature))
                Note((s.SaNegative ? "SA-neg: ν̃ может быть отрицательной, уравнение остаётся устойчивым на грубых сетках и при больших CFL. " : "") +
                     (s.SaRotationCurvature ? "SA-RC: порождение умножается на f_r1 — μt снижается в вихрях и на выпуклых стенках, растёт на вогнутых." : ""));
            Note(s.Viscous switch
            {
                ViscousModel.KOmegaSst => "k-ω SST (Ментер, 2003): k-ω у стенки, k-ε во внешнем потоке; ограничение μt по модулю скоростей деформации. " +
                    "Поддерживающие члены сохраняют турбулентность набегающего потока до тела; по умолчанию выключены (эталоны NASA TMR получены без них).",
                ViscousModel.TransitionSst => "Модель перехода γ–Re_θt (Лэнгтри–Ментер, 2009): перемежаемость γ и число Рейнольдса начала перехода Re_θt. " +
                    "Положение перехода зависит от Tu набегающего потока и градиента давления, учитывается отрывной переход. " +
                    "Нужна сетка с y⁺ ≈ 1 и сгущением вдоль стенки в зоне перехода; чтобы Tu не затухала до тела, включите поддерживающие члены.",
                ViscousModel.KEpsilon when s.KEpsilonVariant == KEpsilonVariant.Standard =>
                    "Стандартная k-ε (Лаундер–Сполдинг, 1974): C_μ = 0.09, без демпфирующих функций — только с пристенными функциями, " +
                    "первая ячейка в логарифмическом слое (y⁺ 30–300). Надёжна в присоединённых слоях; в точке торможения " +
                    "завышает k, отрыв при положительном градиенте давления запаздывает.",
                ViscousModel.KEpsilon when s.KEpsilonVariant == KEpsilonVariant.Realizable =>
                    "Реализуемая k-ε (Shih и др., 1995): переменный C_μ = 1/(A₀ + A_s·U*·k/ε) и уравнение ε с порождением C₁·S·ε — " +
                    "нормальные напряжения остаются положительными, нет завышения k в точке торможения. С пристенными функциями (y⁺ 30–300).",
                ViscousModel.KEpsilon => "Низкорейнольдсовая k-ε Абэ–Кондо–Нагано (1994): уравнения k и ε до стенки (y⁺ ≈ 1), демпфирование по y* = (νε)^¼·d/ν " +
                    "и Re_t = k²/(νε) — без скорости трения, поэтому применима и в отрывных зонах. При малой турбулентности набегающего потока " +
                    "(Tu ≈ 0.1 %) пограничный слой остаётся ламинарным вплоть до ламинарного отрыва — задайте Tu ≈ 1 %, μt/μ ≈ 10 " +
                    "и оставьте поддерживающие члены включёнными.",
                _ => "Спаларт–Аллмарас (1992), стандартный вариант без f_t2: одно уравнение для ν̃. Высота первой ячейки ~10⁻⁵…10⁻⁶ хорды.",
            });
            if (s.WallFunctionsActive)
                Note("Пристенные функции: трение на стенке — по закону стенки Сполдинга (κ = 0.41, B = 5.2) для скорости в пристенной ячейке, " +
                     "теплообмен — по аналогии Рейнольдса. " + (s.Viscous switch
                     {
                         ViscousModel.SpalartAllmaras => "ν̃ = 0 на стенке: логарифмический слой ν̃ = κu_τy — решение самой модели.",
                         ViscousModel.KOmegaSst => "k — без потока через стенку, ω в пристенной ячейке — смешение подслоя и логарифмического слоя.",
                         _ => "k — без потока через стенку, ε в пристенной ячейке — C_μ^¾·k^{3/2}/(κy), в подслое — 2νk/y².",
                     }) + " Сетка грубее в 20–100 раз по высоте первой ячейки, расчёт — в разы быстрее.");

            Header("Турбулентность набегающего потока");
            if (ModelInfo.InflowTurbulence(s) is { } it)
            {
                var proxy = new BoundaryCondition { TurbIntensity = it.Tu, TurbViscosityRatio = it.Ratio };
                var gt = NewGrid();
                if (s.HasKineticEnergy) gt.AddObject(proxy, "TurbIntensity");
                gt.AddObject(proxy, "TurbViscosityRatio");
                gt.Changed += n =>
                {
                    int k = ModelInfo.SetInflowTurbulence(s, n == "TurbIntensity" ? proxy.TurbIntensity : null,
                        n == "TurbViscosityRatio" ? proxy.TurbViscosityRatio : null);
                    Log($"Турбулентность набегающего потока задана в {k} зонах.");
                    SetupChanged(); ShowPage(tag);
                };
                Note(it.Uniform
                    ? "Значения задаются сразу во всех входных зонах (дальнее поле, входы) и на выходах — для обратного тока."
                    : "Внимание: во входных зонах заданы разные значения; показаны значения первой зоны, правка задаст их во всех зонах.");
                if (ModelInfo.Recommended(s.Viscous) is { } rec)
                {
                    string recText = s.HasKineticEnergy
                        ? string.Create(Ci, $"Рекомендуемые: Tu = {rec.Tu:G3} %, μt/μ = {rec.Ratio:G3}")
                        : string.Create(Ci, $"Рекомендуемые: μt/μ = {rec.Ratio:G3}");
                    var row = Row();
                    row.Children.Add(MakeButton("Задать рекомендуемые", () =>
                    {
                        ModelInfo.SetInflowTurbulence(s, s.HasKineticEnergy ? rec.Tu : null, rec.Ratio);
                        Log(recText + " — заданы во входных зонах");
                        Changed();
                    }));
                    row.Children.Add(new TextBlock { Text = Loc.T(recText), VerticalAlignment = VerticalAlignment.Center }.Res(TextBlock.ForegroundProperty, "A2DDimText"));
                }
                try
                {
                    var fv = ModelInfo.FreestreamTurbulence(s);
                    if (fv.Count > 0)
                        Note("В набегающем потоке: " + string.Join(", ", fv.Select(v => string.Create(Ci, $"{ModelInfo.VariableLabel(v.Name).Split(',')[0]} = {v.Value:G4}"))));
                }
                catch (Exception ex) when (ex is ArgumentException or InvalidOperationException or NotSupportedException) { }
                if (s.Viscous == ViscousModel.KEpsilon && !s.HighReKEpsilon && (it.Tu < 0.5 || !s.Methods.KEpsilonSustainingTerms))
                    Note("⚠ Для k-ε малая Tu или выключенные поддерживающие члены — пограничный слой, вероятно, останется ламинарным.", false);
            }
            else Note("Входных зон нет — турбулентность набегающего потока не задаётся.");
        }

        Header("Уравнение энергии");
        if (s.Solver == SolverKind.DensityBased)
        {
            var cb = new CheckBox { Content = Loc.T("Уравнение энергии (решается всегда)"), IsChecked = true, IsEnabled = false };
            TaskPanel.Children.Add(cb);
            Note("Сжимаемый решатель всегда решает уравнение полной энергии ρE: температура, теплообмен на стенках (q, T_w, St, Nu), " +
                 "тепловые условия стенок — в «Граничных условиях», cp = γR/(γ − 1), Pr — в «Материалах».");
        }
        else
        {
            var ge = NewGrid();
            ge.AddObject(s, "EnergyEquation");
            ge.Changed += _ =>
            {
                // плавучесть без уравнения энергии не действует — выключается тем же шагом истории
                if (!s.EnergyEquation && s.Buoyancy) { s.Buoyancy = false; _history.Amend(_p); }
                Changed();
            };
            Note(s.EnergyEquation
                ? "Температура переносится как пассивный скаляр: ∂T/∂t + ∇·(uT) = ∇·((ν/Pr + νt/Prt)∇T); плотность и вязкость от неё не зависят. " +
                  "cp и Pr — в «Материалах», температура на входах и тепловые условия стенок — в «Граничных условиях»; " +
                  "результаты — поле температуры, тепловой поток, St и Nu."
                : "Без уравнения энергии несжимаемый решатель считает только поле скорости и давления (T = 288.15 К всюду).");
            if (s.EnergyEquation) PageModelsBuoyancy(s, Changed);
        }

        if (s.Viscous != ViscousModel.Inviscid && _p.Mesh != null && ModelInfo.WallYPlus(s, _p.Mesh, _p.Solver) is { } yp)
        {
            Header("Пристенный шаг сетки");
            string source = yp.FromSolution ? "по решению" : "оценка до расчёта по турбулентной пластине";
            Note(string.Create(Ci, $"y⁺ центров пристенных ячеек ({source}): медиана {yp.Median:G3}, наибольший {yp.Max:G3} ({yp.Faces} граней)."), false);
            if (s.IsTurbulent)
            {
                var (advice, ok) = ModelInfo.YPlusAdvice(s, yp);
                Note(advice, ok);
            }
        }

        var consts = ModelInfo.Constants(s);
        if (consts.Count > 0)
        {
            Header("Константы модели");
            Note(string.Join(", ", consts.Select(c => string.Create(Ci, $"{c.Symbol} = {c.Value:G4}"))));
        }
    }

    /// <summary>
    /// «Модели», несжимаемый решатель с уравнением энергии: плавучесть по Буссинеску — g, опорная температура T₀,
    /// справка с числами Рэлея и Прандтля, перепадом температур и масштабом скорости естественной конвекции.
    /// </summary>
    private void PageModelsBuoyancy(FlowSetup s, Action changed)
    {
        Header("Плавучесть");
        var gb = NewGrid();
        gb.AddObject(s, "Buoyancy");
        if (s.Buoyancy) gb.AddObject(s, "Gravity", "BuoyancyReferenceTemperature");
        gb.Changed += n =>
        {
            if (n == "Buoyancy") Log(s.Buoyancy ? "Плавучесть (Буссинеск) включена" : "Плавучесть выключена");
            changed();
        };
        if (!s.Buoyancy)
        {
            Note("Естественная и смешанная конвекция: в уравнения импульса добавляется сила −β·(T − T₀)·g (приближение Буссинеска; " +
                 "плотность в остальном постоянна).");
            return;
        }
        var (t0, dT) = s.BuoyancyTemperatures();
        var (ra, pr) = s.RayleighNumber();
        Note(string.Create(Ci, $"Сила плавучести −β·(T − T₀)·g, β = {s.Material.ThermalExpansion:G3} 1/К (в «Материалах»), T₀ = {t0:G5} К, ΔT = {dT:G4} К (по граничным условиям)."));
        Note(string.Create(Ci, $"Ra = gβΔT·L³/(ν·a) = {Reports.Sci(ra)}, Pr = {pr:G3} (L = {s.Reference.Length:G4} м — опорная длина), масштаб скорости U = √(gβΔT·L) = {s.BuoyancyVelocity():G3} м/с."));
        Note(ra > 1e8
            ? "⚠ Ra > 10⁸: в вертикальном слое возможен переход к турбулентности — ламинарное решение может не установиться."
            : "Давление в решении — без гидростатической части ρ₀·g·x. Каверна de Vahl Davis на сетке 48×48 со сгущением к стенкам " +
              "при Ra = 10⁵ сходится примерно за 300 итераций.", ra <= 1e8);
    }

    private void PageMaterials(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Материалы — воздух";
        var g = NewGrid();
        if (s.Solver == SolverKind.DensityBased)
        {
            g.AddObject(s.Material, "Name", "Gamma", "R", "ViscosityLaw");
            if (s.Material.ViscosityLaw == ViscosityLaw.Sutherland) g.AddObject(s.Material, "SutherlandMu0", "SutherlandT0", "SutherlandS");
            else g.AddObject(s.Material, "Viscosity");
            g.AddObject(s.Material, "Prandtl", "TurbulentPrandtl");
        }
        else
        {
            g.AddObject(s.Material, "Name", "Density", "Viscosity");
            if (s.EnergyEquation) g.AddObject(s.Material, "SpecificHeat", "Prandtl");
            if (s.EnergyEquation && s.IsTurbulent) g.AddObject(s.Material, "TurbulentPrandtl");
            if (s.BuoyancyActive) g.AddObject(s.Material, "ThermalExpansion");
            Note(s.EnergyEquation
                ? "Уравнение энергии: температуропроводность α = ν/Pr, теплопроводность λ = ρ·cp·ν/Pr (вода при 20 °C: cp = 4182, Pr ≈ 7)."
                : "Уравнение энергии выключено (Модели) — теплоёмкость и число Прандтля не нужны.");
        }
        g.Changed += n => { SetupChanged(); if (n == "ViscosityLaw") ShowPage(tag); };
    }

    private void PageBc(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Граничные условия";
        var zones = _p.Mesh?.Zones.Select(z => z.Name).ToList() ?? s.Boundaries.Select(b => b.Zone).ToList();
        var g = NewGrid();
        foreach (var z in zones)
        {
            var bc = s.Bc(z);
            var btn = new Button { Content = z, HorizontalAlignment = HorizontalAlignment.Stretch, Margin = new Thickness(0, 1, 8, 1) };
            btn.Click += (_, _) => SelectPage("bc:" + z);
            g.AddRow(btn, new TextBlock { Text = bc != null ? Aero2D.App.Services.Labels.Enum(bc.Type) : "—", VerticalAlignment = VerticalAlignment.Center });
        }
        Button("Скопировать параметры дальнего поля во все зоны дальнего поля", () =>
        {
            var ff = s.Boundaries.FirstOrDefault(b => b.Type == BcType.PressureFarfield);
            if (ff == null) return;
            foreach (var b in s.Boundaries.Where(b => b.Type == BcType.PressureFarfield && b != ff))
            { b.Mach = ff.Mach; b.Velocity = ff.Velocity; b.FlowAngleDeg = ff.FlowAngleDeg; b.Pressure = ff.Pressure; b.Temperature = ff.Temperature; b.TurbViscosityRatio = ff.TurbViscosityRatio; }
            SetupChanged(); Log($"Параметры зоны «{ff.Zone}» скопированы во все зоны дальнего поля.");
        });
    }

    private void PageBcZone(string tag)
    {
        var s = _p.Setup;
        var t = tag;
        string zone = t[3..];
        var bc = s.Bc(zone);
        if (bc == null) { bc = new BoundaryCondition { Zone = zone, Type = BcType.Wall }; s.Boundaries.Add(bc); }
        TaskTitle.Text = "Граничное условие: " + zone;
        var g = NewGrid();
        g.AddObject(bc, "Type");
        bool comp = s.Solver == SolverKind.DensityBased;
        bool energy = s.SolvesEnergy; // температура на входах и тепловые условия стенок
        bool sa = s.IsTurbulent;
        bool sst = s.HasKineticEnergy;
        switch (bc.Type)
        {
            case BcType.Wall:
                g.AddObject(bc, "SlipWall");
                if (s.Viscous != ViscousModel.Inviscid && !bc.SlipWall) g.AddObject(bc, "WallSpeed", "WallAngleDeg");
                if (energy && s.Viscous != ViscousModel.Inviscid && !bc.SlipWall)
                {
                    g.AddObject(bc, "Thermal");
                    switch (bc.Thermal)
                    {
                        case WallThermal.Temperature: g.AddObject(bc, "WallTemperature"); break;
                        case WallThermal.HeatFlux: g.AddObject(bc, "WallHeatFlux"); break;
                        case WallThermal.Convection: g.AddObject(bc, "HeatTransferCoefficient", "ExternalTemperature", "WallThickness", "WallConductivity"); break;
                    }
                }
                break;
            case BcType.PressureInlet:
                g.AddObject(bc, "TotalPressure");
                if (energy) g.AddObject(bc, "TotalTemperature");
                g.AddObject(bc, "FlowAngleDeg", "Pressure");
                if (sa) g.AddObject(bc, "TurbViscosityRatio");
                if (sst) g.AddObject(bc, "TurbIntensity");
                break;
            case BcType.MassFlowInlet:
                g.AddObject(bc, "MassFlux");
                if (energy) g.AddObject(bc, "TotalTemperature");
                g.AddObject(bc, "FlowAngleDeg", "Pressure");
                if (sa) g.AddObject(bc, "TurbViscosityRatio");
                if (sst) g.AddObject(bc, "TurbIntensity");
                break;
            case BcType.SupersonicInlet:
                g.AddObject(bc, "Mach", "FlowAngleDeg", "Pressure", "Temperature");
                if (sa) g.AddObject(bc, "TurbViscosityRatio");
                if (sst) g.AddObject(bc, "TurbIntensity");
                break;
            case BcType.PressureFarfield:
                g.AddObject(bc, comp ? "Mach" : "Velocity");
                g.AddObject(bc, "FlowAngleDeg");
                if (comp) g.AddObject(bc, "Pressure", "Temperature");
                else if (energy) g.AddObject(bc, "Temperature");
                if (sa) g.AddObject(bc, "TurbViscosityRatio");
                if (sst) g.AddObject(bc, "TurbIntensity");
                break;
            case BcType.VelocityInlet:
                g.AddObject(bc, "Velocity", "FlowAngleDeg");
                if (comp) g.AddObject(bc, "Pressure", "Temperature");
                else if (energy) g.AddObject(bc, "Temperature");
                if (sa) g.AddObject(bc, "TurbViscosityRatio");
                if (sst) g.AddObject(bc, "TurbIntensity");
                break;
            case BcType.PressureOutlet:
                g.AddObject(bc, "Pressure");
                if (energy) g.AddObject(bc, "Temperature");
                if (sa) g.AddObject(bc, "TurbViscosityRatio");
                if (sst) g.AddObject(bc, "TurbIntensity");
                break;
        }
        g.Changed += n =>
        {
            if (n == "Thermal" && bc.Thermal == WallThermal.Temperature && double.IsNaN(bc.WallTemperature))
                bc.WallTemperature = Math.Round(s.Reference.Temperature + 100);
            SetupChanged();
            if (n is "Type" or "SlipWall" or "Thermal") ShowPage(tag);
        };
        if (bc.Type == BcType.PressureInlet)
            Note("Вход по полному давлению: статическое давление берётся из потока, скорость — из изэнтропы (p0, T0). «Статическое давление» — только для начального поля и опорных величин.");
        if (bc.Type == BcType.MassFlowInlet)
        {
            double len = _p.Mesh?.Zones.Where(z => z.Name == zone).Sum(z => _p.Mesh.ZoneFaces(z.Id).Sum(f => _p.Mesh.FaceLength[f])) ?? 0;
            Note("Вход по расходу: задана нормальная к границе плотность потока массы G = ρ·Vn" + (comp ? " и полная температура T0" : "") +
                 "; статическое давление берётся из потока, модуль скорости подбирается так, чтобы расход был равен заданному. " +
                 "«Статическое давление» — только для начального поля и опорных величин." +
                 (len > 0 ? string.Create(Ci, $" Длина зоны {len:G4} м, расход на 1 м размаха {bc.MassFlux * len:G4} кг/с.") : ""));
        }
        if (_p.Solver != null && bc.Type is not (BcType.Wall or BcType.Symmetry) && _p.Mesh?.Zones.Any(z => z.Name == zone) == true)
            Note(string.Create(Ci, $"Текущий расход через зону: {_p.Solver.ZoneMassFlow(zone):G5} кг/с на 1 м размаха (положительный — из области)."));
        if (bc.Type == BcType.SupersonicInlet && !comp)
            Note("Сверхзвуковой вход доступен только для сжимаемого решателя.");
        if (bc.Type == BcType.Wall && energy && s.Viscous != ViscousModel.Inviscid && !bc.SlipWall)
        {
            Note(bc.Thermal switch
            {
                WallThermal.Adiabatic => "Теплоизолированная стенка: тепловой поток равен нулю, температура поверхности — восстановления.",
                WallThermal.Temperature => "Изотермическая стенка: задана температура поверхности.",
                WallThermal.HeatFlux => "Заданный тепловой поток из стенки в газ (отрицательный — стенка охлаждает газ).",
                _ => "Теплоотдача наружу через стенку: q = (T_внеш − T_w)/(1/h + δ/λ). Это сопряжённый теплообмен в приближении тонкой стенки: " +
                     "теплопроводность вдоль стенки не учитывается. При δ = 0 — только теплоотдача с внешней стороны.",
            });
            if (_p.Solver != null && _p.Mesh?.FindZone(zone) != null)
                Note(string.Create(Ci, $"Тепловой поток из зоны в газ: {_p.Solver.ZoneHeatFlow(zone):G5} Вт на 1 м размаха."));
        }
        if (bc.Type == BcType.Wall && bc.WallSpeed != 0)
            Note("Подвижная стенка: учитывается касательная к стенке составляющая скорости; трение считается по относительной скорости.");
        if (bc.Type == BcType.PressureFarfield && comp)
        {
            double a = Math.Sqrt(s.Material.Gamma * s.Material.R * bc.Temperature);
            double rho = bc.Pressure / (s.Material.R * bc.Temperature);
            double V = bc.Mach * a;
            double re = s.Viscous == ViscousModel.Inviscid ? double.NaN : rho * V * s.Reference.Length / s.Material.Mu(bc.Temperature);
            Note($"V∞ = {V:F2} м/с, ρ∞ = {rho:F4} кг/м³" + (double.IsNaN(re) ? "" : $", Re (по опорной длине) = {re:E3}"));
        }
        if (bc.Type == BcType.PressureFarfield)
            Note("Дальнее поле: характеристическое условие (инварианты Римана) — направление потока задаётся углом (угол атаки).");
    }

    private void PageReference(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Опорные величины";
        var cb = new CheckBox { Content = "Вычислять по дальнему полю / входу автоматически", IsChecked = _autoReference };
        cb.IsCheckedChanged += (_, _) => { _autoReference = cb.IsChecked == true; ShowPage(tag); };
        TaskPanel.Children.Add(cb);
        if (_autoReference) _p.UpdateReference();
        var g = NewGrid();
        g.AddObject(s.Reference, "Area", "Length", "Velocity", "Density", "Pressure", "MomentCenter");
        g.IsEnabled = !_autoReference;
        g.Changed += _ => SetupChanged();
        Note("Используются для коэффициентов Cp, Cl, Cd, Cm. Площадь для 2D — хорда × 1 м.");
    }

    private void PageMotion(string tag)
    {
        var s = _p.Setup; var m = s.Motion;
        TaskTitle.Text = "Движение тела";
        var g = NewGrid();
        g.AddObject(m, "Enabled");
        if (m.Enabled) g.AddObject(m, "PitchAmplitudeDeg", "PitchMeanDeg", "Frequency", "Pivot", "PlungeAmplitude", "PlungePhaseDeg");
        g.Changed += n => { SetupChanged(); ShowPage(tag); if (n == "Enabled") BuildOutline(); };
        Note("Гармоническое движение тела как целого: качание θ(t) = θₘ + θ₀·sin ωt вокруг оси и вертикальные колебания " +
             "h(t) = h₀·sin(ωt + φ). Расчёт ведётся в системе координат, связанной с телом: сетка не деформируется, " +
             "потоки через грани считаются по скорости относительно сетки, в уравнение импульса добавляется источник −Ω×ρu, " +
             "направление набегающего потока поворачивается вместе с телом. Положительный угол — нос вверх (рост угла атаки).");
        if (!m.Enabled) return;
        var rf = s.Reference;
        double k = m.ReducedFrequency(rf.Length, rf.Velocity);
        if (rf.Velocity > 0)
            Note(string.Create(Ci, $"Приведённая частота k = ωL/(2U) = {k:G3}; период {1 / Math.Max(m.Frequency, 1e-12):G4} с = {rf.Velocity / Math.Max(m.Frequency, 1e-12) / rf.Length:G4} L/U.") +
                " Квазистационарный режим — k < 0.05, сильная нестационарность — k > 0.2.", false);
        var problems = new List<string>();
        if (s.Aeroelastic.Enabled) problems.Add("выключите аэроупругость (заданное движение и аэроупругость несовместимы)");
        var bad = s.Boundaries.Where(b => b.Type is not (BcType.Wall or BcType.PressureFarfield or BcType.Symmetry)).Select(b => b.Zone).ToList();
        if (bad.Count > 0) problems.Add("допустимы только стенка, дальнее поле и симметрия (зоны: " + string.Join(", ", bad) + ")");
        if (!s.Unsteady.Enabled) problems.Add("включите нестационарный расчёт (страница «Время»)");
        if (problems.Count > 0) Note("Требуется: " + string.Join("; ", problems) + ".", false).Res(TextBlock.ForegroundProperty, "A2DErrorText");
        var r = Row();
        r.Children.Add(MakeButton("Шаг: 48 на период", () =>
        {
            s.Unsteady.Enabled = true; s.Unsteady.TimeStep = 1 / (Math.Max(m.Frequency, 1e-12) * 48);
            if (s.Unsteady.Steps < 96) s.Unsteady.Steps = 144;
            SetupChanged(); BuildOutline(); ShowPage(tag);
            Log(string.Create(Ci, $"Шаг по времени {s.Unsteady.TimeStep:G4} с (48 шагов на период), {s.Unsteady.Steps} шагов за запуск."));
        }));
        r.Children.Add(MakeButton("Петля Cl(α)", () => { _forceVsAngle = true; RefreshForcePlot(); ViewTabs.SelectedIndex = 3; }));
        r.Children.Add(MakeButton("Силы по времени", () => { _forceVsAngle = false; RefreshForcePlot(); ViewTabs.SelectedIndex = 3; }));
        Note("Начинать удобно со стационарного решения в среднем положении: первый период — переходный, петлю гистерезиса " +
             "и гармоники Cl оценивают по последующим периодам (отчёт в консоли после расчёта).");
    }
}
