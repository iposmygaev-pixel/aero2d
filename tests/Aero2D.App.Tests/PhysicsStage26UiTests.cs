using Aero2D.Core.Solvers;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.LogicalTree;
using Xunit;
using static Aero2D.App.Tests.Helpers;

namespace Aero2D.App.Tests;

/// <summary>Этап 26 в интерфейсе: новая страница «Модели» (k-ε, турбулентность набегающего потока, уравнение энергии).</summary>
public class PhysicsStage26UiTests
{
    private static List<T> InPanel<T>(MainWindow w) where T : ILogical =>
        w.TaskPanelControl.GetLogicalDescendants().OfType<T>().ToList();

    private static RadioButton ModelRadio(MainWindow w, ViscousModel m) =>
        InPanel<RadioButton>(w).Single(r => r.GroupName == "viscous-model" && Equals(r.Tag, m));

    /// <summary>Модель выбирается переключателем со списком всех моделей и кратким описанием; страница показывает параметры выбранной.</summary>
    [AvaloniaFact]
    public async Task ModelsPage_RadioListParametersAndConstants()
    {
        var w = WindowTests.Create();
        await Run(w, "template rans-sa");
        var s = w.CurrentProject.Setup;
        w.Open("models");
        var radios = InPanel<RadioButton>(w);
        Assert.Equal(ModelInfo.Order.Length, radios.Count);
        Assert.True(ModelRadio(w, ViscousModel.SpalartAllmaras).IsChecked);
        Assert.Single(radios, r => r.IsChecked == true);
        var texts = w.TaskPanelTexts();
        Assert.Contains("Модель течения", texts);
        Assert.Contains("Параметры модели", texts);
        Assert.Contains("Турбулентность набегающего потока", texts);
        Assert.Contains("Константы модели", texts);
        Assert.Contains(texts, t => t.StartsWith("Уравнений: 5", StringComparison.Ordinal));
        Assert.Contains(texts, t => t.Contains("c_b1 = 0.1355"));
        Assert.Contains(texts, t => t.StartsWith("В набегающем потоке: ν̃", StringComparison.Ordinal));
        // SA: Tu не нужна — только μt/μ
        Assert.DoesNotContain(texts, t => t.Contains("Интенсивность турбулентности"));

        ModelRadio(w, ViscousModel.KEpsilon).IsChecked = true;
        Assert.Equal(ViscousModel.KEpsilon, s.Viscous);
        Assert.True(ModelRadio(w, ViscousModel.KEpsilon).IsChecked); // страница перестроена
        texts = w.TaskPanelTexts();
        Assert.Contains(texts, t => t.Contains("Абэ–Кондо–Нагано"));
        Assert.Contains(texts, t => t.Contains("C_ε2 = 1.9"));
        Assert.Contains(texts, t => t.StartsWith("Уравнений: 6", StringComparison.Ordinal));
        Assert.Contains(texts, t => t.StartsWith("В набегающем потоке: k", StringComparison.Ordinal) && t.Contains('ε'));
        Assert.Contains(texts, t => t.Contains("поддержка турбулентности набегающего потока"));
        // шаблон SA задаёт Tu = 0.1 % — для k-ε предупреждение
        Assert.Contains(texts, t => t.StartsWith("⚠ Для k-ε малая Tu", StringComparison.Ordinal));

        var rec = InPanel<Button>(w).Single(b => b.Content as string == "Задать рекомендуемые");
        rec.RaiseEvent(new Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent));
        Assert.All(s.Boundaries.Where(b => ModelInfo.IsInflow(b.Type)), b =>
        {
            Assert.Equal(1, b.TurbIntensity);
            Assert.Equal(10, b.TurbViscosityRatio);
        });
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.StartsWith("⚠ Для k-ε малая Tu", StringComparison.Ordinal));

        ModelRadio(w, ViscousModel.Laminar).IsChecked = true;
        texts = w.TaskPanelTexts();
        Assert.Equal(ViscousModel.Laminar, s.Viscous);
        Assert.DoesNotContain("Параметры модели", texts);
        Assert.DoesNotContain("Константы модели", texts);
        Assert.Contains(texts, t => t.StartsWith("Уравнений: 4", StringComparison.Ordinal));

        // отмена возвращает модель
        await Run(w, "undo");
        Assert.Equal(ViscousModel.KEpsilon, w.CurrentProject.Setup.Viscous);
        WindowTests.AssertNoErrors(w);
    }

    /// <summary>Значение Tu/μt/μ, введённое на странице «Модели», задаётся сразу во всех входных зонах.</summary>
    [AvaloniaFact]
    public async Task ModelsPage_InflowTurbulenceAppliesToAllInflowZones()
    {
        var w = WindowTests.Create();
        await Run(w, "template rans-sst");
        var s = w.CurrentProject.Setup;
        w.Open("models");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Интенсивность турбулентности"));
        // сетка «Турбулентность набегающего потока»: первая строка — Tu
        var grid = InPanel<Views.PropertyGrid>(w).Single(g => g.GetLogicalDescendants().OfType<TextBlock>()
            .Any(t => t.Text == "Интенсивность турбулентности, %"));
        var tb = grid.GetLogicalDescendants().OfType<TextBox>().First();
        Assert.Equal(0.05, double.Parse(tb.Text!.Replace(',', '.'), System.Globalization.CultureInfo.InvariantCulture));
        tb.Text = "0.3";
        tb.RaiseEvent(new Avalonia.Input.KeyEventArgs { RoutedEvent = Avalonia.Input.InputElement.KeyDownEvent, Key = Avalonia.Input.Key.Enter });
        Assert.All(s.Boundaries.Where(b => ModelInfo.IsInflow(b.Type)), b => Assert.Equal(0.3, b.TurbIntensity));
        Assert.Contains(w.ConsoleLog.Split('\n'), l => l.Contains("Турбулентность набегающего потока задана в"));
        WindowTests.AssertNoErrors(w);
    }

    /// <summary>
    /// Уравнение энергии: в сжимаемом решателе — всегда (флажок недоступен), в несжимаемом — флажком; с ним появляются cp,
    /// температура на входе и тепловые условия стенок, поле температуры и теплообмен.
    /// </summary>
    [AvaloniaFact]
    public async Task EnergyEquation_ToggleAndPagesFollow()
    {
        var w = WindowTests.Create();
        await Run(w, "template subsonic");
        w.Open("models");
        var fixedBox = InPanel<CheckBox>(w).Single(c => c.Content as string == "Уравнение энергии (решается всегда)");
        Assert.False(fixedBox.IsEnabled);
        Assert.True(fixedBox.IsChecked);

        w.Close();
        w = WindowTests.Create();
        await Run(w, "template cylinder");
        var p = w.CurrentProject;
        var s = p.Setup;
        Assert.False(s.EnergyEquation);
        w.Open("models");
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Без уравнения энергии", StringComparison.Ordinal));
        w.Open("materials");
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.Contains("Удельная теплоёмкость"));
        w.Open("bc:cylinder");
        Assert.DoesNotContain(w.TaskPanelTexts(), t => t.Contains("Тепловое условие"));

        w.Open("models");
        var energy = InPanel<CheckBox>(w).Single(c => c.IsEnabled);
        energy.IsChecked = true;
        Assert.True(s.EnergyEquation);
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Температура переносится как пассивный скаляр", StringComparison.Ordinal));
        Assert.Contains(w.TaskPanelTexts(), t => t.StartsWith("Уравнений: 4", StringComparison.Ordinal));
        w.Open("materials");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Удельная теплоёмкость cp"));
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Число Прандтля"));
        w.Open("bc:cylinder");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("Тепловое условие"));
        await Run(w, "undo");
        Assert.False(w.CurrentProject.Setup.EnergyEquation);
        WindowTests.AssertNoErrors(w);
    }

    /// <summary>Шаблоны этапа: k-ε (поле ε) и нагретый цилиндр в несжимаемой постановке (температура, тепловой поток).</summary>
    [AvaloniaFact]
    public async Task Templates_KEpsilonAndIncompressibleHeat()
    {
        var w = WindowTests.Create();
        await Run(w, "template rans-ke");
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it 3", "contour epsilon");
        var p = w.CurrentProject;
        Assert.Equal(ViscousModel.KEpsilon, p.Setup.Viscous);
        Assert.Equal(new[] { "k", "epsilon" }, p.Solver!.Turbulence!.EquationNames);
        Assert.Contains("ε", w.GraphicsControl.Title);
        w.Open("models");
        Assert.Contains(w.TaskPanelTexts(), t => t.Contains("по решению"));
        WindowTests.AssertNoErrors(w);
        w.Close();

        // новое окно: смена шаблона в изменённом проекте спросила бы о сохранении
        w = WindowTests.Create();
        await Run(w, "template cylinder-heat-inc");
        Coarse(w.CurrentProject);
        await Run(w, "mesh", "init", "it 5", "contour t", "heat");
        p = w.CurrentProject;
        Assert.True(p.Setup.EnergyEquation);
        Assert.True(p.Solver!.SolvesEnergy);
        Assert.Contains("Температура", w.GraphicsControl.Title);
        Assert.Contains(w.ConsoleLog.Split('\n'), l => l.Contains("Вт/м размаха"));
        Assert.Equal(OpenAllPages(w), w.OutlineTags().Count);
        WindowTests.AssertNoErrors(w);
    }
}
