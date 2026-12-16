using System.Globalization;
using System.Reflection;
using Aero2D.App.Services;
using Aero2D.Core.Geometry;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;

namespace Aero2D.App.Views;

/// <summary>Простая панель свойств: подписи слева, редакторы справа (число, текст, флажок, список, вектор).</summary>
public sealed class PropertyGrid : Grid
{
    private static readonly CultureInfo Ci = CultureInfo.InvariantCulture;
    public event Action<string>? Changed;

    /// <summary>Подписи свойств: их ширина ограничивается долей ширины таблицы (см. <see cref="MeasureOverride"/>).</summary>
    private readonly List<TextBlock> _labels = new();

    /// <summary>Наибольшая доля ширины таблицы под подписи: длинная подпись переносится, а не вытесняет редактор.</summary>
    public const double LabelShare = 0.6;

    public PropertyGrid()
    {
        ColumnDefinitions = new ColumnDefinitions("Auto,*");
        Margin = new Thickness(0, 2);
    }

    protected override Size MeasureOverride(Size availableSize)
    {
        // столбец подписей — «по содержимому»: длинная подпись без ограничения сжимала редакторы до нуля
        // и расширяла всю панель за край окна
        if (double.IsFinite(availableSize.Width))
        {
            double max = Math.Max(100, availableSize.Width * LabelShare);
            foreach (var l in _labels) if (l.MaxWidth != max) l.MaxWidth = max;
        }
        return base.MeasureOverride(availableSize);
    }

    /// <summary>Добавить заголовок раздела.</summary>
    public void AddHeader(string text)
    {
        var tb = new TextBlock { Text = Aero2D.App.Services.Loc.T(text), FontWeight = FontWeight.SemiBold, Margin = new Thickness(0, 8, 0, 3) };
        AddRow(tb, null);
    }

    /// <summary>Показать свойства объекта; names — порядок и отбор (null — все публичные свойства простых типов).</summary>
    public void AddObject(object target, params string[]? names)
    {
        var t = target.GetType();
        IEnumerable<PropertyInfo> props = names is { Length: > 0 }
            ? names.Select(n => t.GetProperty(n) ?? throw new ArgumentException(n))
            : t.GetProperties(BindingFlags.Public | BindingFlags.Instance).Where(p => p.CanWrite && IsSimple(p.PropertyType));
        foreach (var p in props) AddProperty(target, p);
    }

    public void AddProperty(object target, string name) => AddProperty(target, target.GetType().GetProperty(name)!);

    private static bool IsSimple(Type t) =>
        t == typeof(double) || t == typeof(int) || t == typeof(string) || t == typeof(bool) || t.IsEnum || t == typeof(Vec2);

    public void AddProperty(object target, PropertyInfo p)
    {
        var label = new TextBlock
        {
            Text = Labels.Prop(p.DeclaringType ?? target.GetType(), p.Name),
            VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 1, 8, 1),
            TextWrapping = TextWrapping.Wrap,
        };
        _labels.Add(label);
        ToolTip.SetTip(label, p.Name);
        Control editor;
        var pt = p.PropertyType;
        if (pt == typeof(bool))
        {
            var cb = new CheckBox { IsChecked = (bool)p.GetValue(target)!, Margin = new Thickness(0) };
            cb.IsCheckedChanged += (_, _) => { p.SetValue(target, cb.IsChecked == true); Changed?.Invoke(p.Name); };
            editor = cb;
        }
        else if (pt.IsEnum)
        {
            var values = System.Enum.GetValues(pt).Cast<object>().ToList();
            var combo = new ComboBox
            {
                ItemsSource = values.Select(Labels.Enum).ToList(),
                SelectedIndex = values.IndexOf(p.GetValue(target)!),
                HorizontalAlignment = HorizontalAlignment.Stretch, MinHeight = 24,
            };
            combo.SelectionChanged += (_, _) =>
            {
                if (combo.SelectedIndex < 0) return;
                p.SetValue(target, values[combo.SelectedIndex]); Changed?.Invoke(p.Name);
            };
            editor = combo;
        }
        else if (pt == typeof(Vec2))
        {
            var v = (Vec2)p.GetValue(target)!;
            var tx = NumBox(v.X); var ty = NumBox(v.Y);
            void Commit()
            {
                if (TryParse(tx.Text, false, out double x) && TryParse(ty.Text, false, out double y))
                { p.SetValue(target, new Vec2(x, y)); Changed?.Invoke(p.Name); }
                var cur = (Vec2)p.GetValue(target)!; tx.Text = Fmt(cur.X); ty.Text = Fmt(cur.Y);
            }
            Hook(tx, Commit); Hook(ty, Commit);
            var g = new Grid { ColumnDefinitions = new ColumnDefinitions("*,4,*") };
            g.Children.Add(tx); Grid.SetColumn(ty, 2); g.Children.Add(ty);
            editor = g;
        }
        else
        {
            var tb = new TextBox { Text = Format(p.GetValue(target)), MinHeight = 24, Padding = new Thickness(4, 2) };
            void Commit()
            {
                var old = p.GetValue(target);
                try
                {
                    object val = pt == typeof(double) ? (TryParse(tb.Text, NaNAllowed(p), out double d) ? d : throw new FormatException())
                               : pt == typeof(int) ? int.Parse(tb.Text ?? "", Ci)
                               : (object)(tb.Text ?? "");
                    if (!Equals(val, old)) { p.SetValue(target, val); Changed?.Invoke(p.Name); }
                }
                catch (FormatException) { }
                catch (OverflowException) { }
                tb.Text = Format(p.GetValue(target));
            }
            Hook(tb, Commit);
            editor = tb;
        }
        // подпись может занять две строки — редактор остаётся своей высоты, по центру строки
        editor.VerticalAlignment = VerticalAlignment.Center;
        AddRow(label, editor);
    }

    /// <summary>Строка с произвольным содержимым (например, кнопка).</summary>
    public void AddRow(Control left, Control? right)
    {
        int row = RowDefinitions.Count;
        RowDefinitions.Add(new RowDefinition(GridLength.Auto));
        Grid.SetRow(left, row);
        if (right == null) Grid.SetColumnSpan(left, 2);
        Children.Add(left);
        if (right != null)
        {
            right.Margin = new Thickness(0, 1);
            Grid.SetRow(right, row); Grid.SetColumn(right, 1);
            Children.Add(right);
        }
    }

    public void AddWide(Control c) => AddRow(c, null);

    private static TextBox NumBox(double v) => new() { Text = Fmt(v), MinHeight = 24, Padding = new Thickness(4, 2) };

    private static void Hook(TextBox tb, Action commit)
    {
        tb.LostFocus += (_, _) => commit();
        tb.KeyDown += (_, e) => { if (e.Key == Key.Enter) { commit(); e.Handled = true; } };
    }

    private static string Fmt(double v) => double.IsNaN(v) ? "нет" : v.ToString("G10", Ci);

    private static string Format(object? v) => v switch
    {
        double d => Fmt(d),
        int i => i.ToString(Ci),
        null => "",
        _ => v.ToString() ?? "",
    };

    /// <summary>
    /// Разбор числа. Пустое поле, «нет» и «-» означают NaN («не задано») только там, где NaN — допустимое значение
    /// (<paramref name="allowNaN"/>): раньше очищенное поле любого свойства (числа Маха, хорды…) молча становилось NaN.
    /// </summary>
    public static bool TryParse(string? s, bool allowNaN, out double v)
    {
        s = (s ?? "").Trim().Replace(',', '.');
        if (s is "" or "нет" or "-" || s.Equals("nan", StringComparison.OrdinalIgnoreCase)) { v = double.NaN; return allowNaN; }
        return double.TryParse(s, NumberStyles.Float, Ci, out v) && double.IsFinite(v);
    }

    private static readonly Dictionary<PropertyInfo, bool> _nanAllowed = new();

    /// <summary>NaN допустим, если это значение свойства по умолчанию (температура стенки — адиабатическая, свободный переход…).</summary>
    public static bool NaNAllowed(PropertyInfo p)
    {
        lock (_nanAllowed)
        {
            if (_nanAllowed.TryGetValue(p, out bool ok)) return ok;
            var t = p.DeclaringType;
            ok = t?.GetConstructor(Type.EmptyTypes) != null && p.GetValue(Activator.CreateInstance(t)) is double d && double.IsNaN(d);
            return _nanAllowed[p] = ok;
        }
    }
}
