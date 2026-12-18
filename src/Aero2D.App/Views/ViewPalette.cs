using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;
using Avalonia.Media.Immutable;
using Avalonia.Styling;

namespace Aero2D.App.Views;

/// <summary>
/// Цвета видов, которые рисуют сами (графика, графики, значки): светлая или тёмная палитра по теме окна.
/// Цвета величин (шкала, кривые) от темы не зависят. Снимки PNG и анимация пишутся в светлой палитре
/// (<see cref="ForceLight"/>) — для отчётов и статей.
/// </summary>
public static class ViewPalette
{
    /// <summary>Рисовать светлую палитру независимо от темы (на время записи PNG).</summary>
    public static bool ForceLight { get; set; }

    public static bool Dark => !ForceLight && Application.Current?.ActualThemeVariant == ThemeVariant.Dark;

    private static readonly IBrush PaperDark = new ImmutableSolidColorBrush(Color.FromRgb(0x1B, 0x1F, 0x24));
    private static readonly IBrush InkDark = new ImmutableSolidColorBrush(Color.FromRgb(0xE4, 0xE8, 0xEC));
    private static readonly IBrush DimDark = new ImmutableSolidColorBrush(Color.FromRgb(0x9A, 0xA3, 0xAE));
    private static readonly IBrush FrameDark = new ImmutableSolidColorBrush(Color.FromRgb(0x6A, 0x73, 0x7E));
    private static readonly IBrush GridLight = new ImmutableSolidColorBrush(Color.FromRgb(0xE2, 0xE5, 0xEA));
    private static readonly IBrush GridDark = new ImmutableSolidColorBrush(Color.FromRgb(0x33, 0x39, 0x41));
    private static readonly IBrush VeilLight = new ImmutableSolidColorBrush(Color.FromArgb(220, 255, 255, 255));
    private static readonly IBrush VeilDark = new ImmutableSolidColorBrush(Color.FromArgb(220, 0x1B, 0x1F, 0x24));
    private static readonly IBrush BodyLight = new ImmutableSolidColorBrush(Color.FromRgb(0xC8, 0xD2, 0xE0));
    private static readonly IBrush BodyDark = new ImmutableSolidColorBrush(Color.FromRgb(0x4A, 0x55, 0x63));
    private static readonly IBrush BodyMeshLight = new ImmutableSolidColorBrush(Color.FromRgb(0x9A, 0xA4, 0xB2));
    private static readonly IBrush BodyMeshDark = new ImmutableSolidColorBrush(Color.FromRgb(0x3A, 0x43, 0x4F));

    /// <summary>Фон вида.</summary>
    public static IBrush Paper => Dark ? PaperDark : Brushes.White;
    /// <summary>Основной цвет линий и текста.</summary>
    public static IBrush Ink => Dark ? InkDark : Brushes.Black;
    /// <summary>Второстепенный текст.</summary>
    public static IBrush Dim => Dark ? DimDark : Brushes.DimGray;
    /// <summary>Рамка области графика.</summary>
    public static IBrush Frame => Dark ? FrameDark : Brushes.Gray;
    /// <summary>Линии сетки графика.</summary>
    public static IBrush Grid => Dark ? GridDark : GridLight;
    /// <summary>Полупрозрачная подложка легенды.</summary>
    public static IBrush Veil => Dark ? VeilDark : VeilLight;
    /// <summary>Заливка тела: без сетки и поверх сетки.</summary>
    public static IBrush Body(bool overMesh) => overMesh ? (Dark ? BodyMeshDark : BodyMeshLight) : (Dark ? BodyDark : BodyLight);

    /// <summary>Растровые цвета (ARGB) графического окна.</summary>
    public static uint PaperArgb => Dark ? 0xFF1B1F24u : 0xFFFFFFFFu;
    public static uint PlainCellArgb => Dark ? 0xFF262B32u : 0xFFF4F6F9u;
    /// <summary>Заливка твёрдого тела без поля (сопряжённый теплообмен).</summary>
    public static uint SolidArgb => Dark ? 0xFF5B5347u : 0xFFD9CDB8u;
    public static uint MeshEdgeArgb(bool overContours) => overContours ? (Dark ? 0x60FFFFFFu : 0x60000000u) : (Dark ? 0xFF7C8592u : 0xFF5A6270u);
    public static uint WallArgb => Dark ? 0xFFE4E8ECu : 0xFF000000u;

    /// <summary>Привязать свойство элемента к ресурсу темы (A2D…): цвет меняется вместе с темой.</summary>
    public static T Res<T>(this T c, AvaloniaProperty p, string key) where T : Control
    {
        c.Bind(p, c.GetResourceObservable(key));
        return c;
    }
}
