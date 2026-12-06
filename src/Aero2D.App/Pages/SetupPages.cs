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

// Страницы «Постановка»: решатель, модели, материалы, граничные условия, опорные величины.
public partial class MainWindow
{
    private void PageGeneral(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Общие параметры";
        var g = NewGrid();
        g.AddObject(s, "Solver");
        g.Changed += _ => { SetupChanged(); ShowPage(tag); };
        Note(s.Solver == SolverKind.DensityBased
            ? "Сжимаемый решатель на основе плотности: консервативные переменные, схема Роу/Русанова, неявное интегрирование по псевдовремени. Подходит для дозвуковых и трансзвуковых течений."
            : "Несжимаемый решатель (метод искусственной сжимаемости Чорина): переменные p/ρ, u, v. Граничные условия задаются скоростью, плотность постоянна.");
        Header("Сетка");
        Note(_p.Mesh == null ? "нет" : $"{_p.Mesh.CellCount} ячеек, область {Fmt(_p.Mesh.Bounds())}");
        Header("Состояние");
        Note(_p.Solver == null ? "Решение не инициализировано." : $"Выполнено итераций: {_itOffset + _p.Solver.Iteration}");
    }

    private void PageModels(string tag)
    {
        var s = _p.Setup;
        TaskTitle.Text = "Модели";
        var g = NewGrid();
        g.AddObject(s, "Viscous");
        g.Changed += _ => { SetupChanged(); ShowPage(tag); };
        Note(s.Viscous switch
        {
            ViscousModel.Inviscid => "Уравнения Эйлера: вязкость не учитывается, на стенке — условие непротекания.",
            ViscousModel.Laminar => "Ламинарные уравнения Навье–Стокса. Нужна сетка, разрешающая пограничный слой.",
            ViscousModel.KOmegaSst => "RANS с двухпараметрической моделью k-ω SST (Ментер, 2003): k-ω у стенки, k-ε во внешнем потоке. Лучше предсказывает отрыв при положительном градиенте давления. Сетка у стенки — y+ ≈ 1. На входе задаются μt/μ и интенсивность турбулентности. Максимальный CFL — не выше ~50 (Решение → Управление).",
            _ => "RANS с однопараметрической моделью Спаларта–Аллмараса. Сетка у стенки — y+ ≈ 1 (высота 1-й ячейки ~1e-5…1e-6 хорды).",
        });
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
        else g.AddObject(s.Material, "Name", "Density", "Viscosity");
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
        bool sa = s.Viscous is ViscousModel.SpalartAllmaras or ViscousModel.KOmegaSst;
        bool sst = s.Viscous == ViscousModel.KOmegaSst;
        switch (bc.Type)
        {
            case BcType.Wall:
                g.AddObject(bc, "SlipWall");
                if (s.Viscous != ViscousModel.Inviscid && !bc.SlipWall) g.AddObject(bc, "WallSpeed", "WallAngleDeg");
                if (comp && s.Viscous != ViscousModel.Inviscid) g.AddObject(bc, "WallTemperature");
                break;
            case BcType.PressureInlet:
                g.AddObject(bc, "TotalPressure");
                if (comp) g.AddObject(bc, "TotalTemperature");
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
                if (sa) g.AddObject(bc, "TurbViscosityRatio");
                if (sst) g.AddObject(bc, "TurbIntensity");
                break;
            case BcType.VelocityInlet:
                g.AddObject(bc, "Velocity", "FlowAngleDeg");
                if (comp) g.AddObject(bc, "Pressure", "Temperature");
                if (sa) g.AddObject(bc, "TurbViscosityRatio");
                if (sst) g.AddObject(bc, "TurbIntensity");
                break;
            case BcType.PressureOutlet:
                g.AddObject(bc, "Pressure");
                if (comp) g.AddObject(bc, "Temperature");
                if (sa) g.AddObject(bc, "TurbViscosityRatio");
                if (sst) g.AddObject(bc, "TurbIntensity");
                break;
        }
        g.Changed += n => { SetupChanged(); if (n is "Type" or "SlipWall") ShowPage(tag); };
        if (bc.Type == BcType.PressureInlet)
            Note("Вход по полному давлению: статическое давление берётся из потока, скорость — из изэнтропы (p0, T0). «Статическое давление» — только для начального поля и опорных величин.");
        if (bc.Type == BcType.SupersonicInlet && !comp)
            Note("Сверхзвуковой вход доступен только для сжимаемого решателя.");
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
}
