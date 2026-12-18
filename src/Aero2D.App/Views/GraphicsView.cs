using System.Globalization;
using System.Runtime.InteropServices;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Platform;

namespace Aero2D.App.Views;

/// <summary>
/// Графическое окно: сетка, контуры (растеризация с интерполяцией по узлам), векторы, контуры тел,
/// шкала цветов. Панорамирование — левая/средняя кнопка (на тачпаде — нажать и вести), масштаб — колесо,
/// прокрутка двумя пальцами или щипок (тачпад, сенсорный экран), вписать — двойной щелчок.
/// </summary>
public sealed class GraphicsView : Control
{
    // ----- содержимое -----
    public Mesh2D? Mesh { get; private set; }
    public IReadOnlyList<Polyline> Bodies { get; set; } = Array.Empty<Polyline>();
    public bool ShowMesh { get; set; } = true;
    public bool ShowContours { get; set; }
    public bool ShowVectors { get; set; }
    public bool ShowZones { get; set; } = true;
    public bool Banded { get; set; } = false;
    public int Levels { get; set; } = 20;
    public double[]? NodeValues { get; private set; }
    public double[]? CellValues { get; private set; }
    public Vec2[]? CellVectors { get; set; }
    public double VectorSpacingPx { get; set; } = 16;
    public double RangeMin { get; private set; }
    public double RangeMax { get; private set; }
    public string Title { get; set; } = "";
    public string Subtitle { get; set; } = "";
    /// <summary>Подсветка ячеек (например, плохого качества).</summary>
    public bool[]? HighlightCells { get; set; }

    /// <summary>Сообщение о положении курсора: мировые координаты и индекс ячейки (−1 — вне сетки).</summary>
    public event Action<Vec2, int>? Probe;

    /// <summary>Щелчок левой кнопкой без перемещения (мировые координаты).</summary>
    public event Action<Vec2>? Clicked;

    /// <summary>Линии тока (мировые координаты), рисуются поверх поля.</summary>
    public List<Vec2[]>? Streamlines { get; set; }

    /// <summary>Дополнительные контуры поверх поля (например, исходная и оптимизированная форма): точки, цвет ARGB, толщина, пунктир.</summary>
    public List<(Vec2[] Points, uint Color, double Width, bool Dashed)>? Overlays { get; set; }
    /// <summary>
    /// Твёрдые тела (сопряжённый теплообмен): сетка и значения в узлах в той же шкале, что и поле газа
    /// (null — заливка цветом тела). Тела с сеткой не закрашиваются поверх.
    /// </summary>
    public List<(Mesh2D Mesh, double[]? NodeValues)>? Solids { get; set; }

    /// <summary>
    /// «Щетина» по стенке: из точки по нормали отрезок длиной, пропорциональной |значению|, наружу при значении &gt; 0;
    /// цвет — красный для положительных, синий для отрицательных (карта чувствительности).
    /// </summary>
    public (Vec2[] Points, Vec2[] Normals, double[] Values)? Hairs { get; set; }
    /// <summary>Наибольшая длина «щетины», пикселей.</summary>
    public double HairLengthPx { get; set; } = 40;

    /// <summary>Опорные точки для правки мышью (в координатах области) или null.</summary>
    public IReadOnlyList<Vec2>? Handles { get; set; }
    /// <summary>Опорная точка под указателем или перетаскиваемая (−1 — нет).</summary>
    public int ActiveHandle { get; private set; } = -1;
    /// <summary>Перетаскивание опорной точки: номер и новое положение; Dropped — по отпускании кнопки.</summary>
    public event Action<int, Vec2>? HandleDragged;
    public event Action<int, Vec2>? HandleDropped;
    /// <summary>Радиус захвата опорной точки, логических пикселей.</summary>
    public const double HandlePickRadius = 8;
    private bool _dragHandle;

    /// <summary>Опорная точка в пределах <see cref="HandlePickRadius"/> от точки экрана или −1.</summary>
    public int HandleAt(Point p)
    {
        if (Handles == null) return -1;
        int best = -1; double bd = HandlePickRadius * HandlePickRadius;
        for (int i = 0; i < Handles.Count; i++)
        {
            var q = ToScreen(Handles[i]);
            double d = (q.X - p.X) * (q.X - p.X) + (q.Y - p.Y) * (q.Y - p.Y);
            if (d <= bd) { bd = d; best = i; }
        }
        return best;
    }

    /// <summary>Перетащить опорную точку из точки экрана <paramref name="from"/> в <paramref name="to"/> (как мышью).</summary>
    public bool DragHandle(Point from, Point to)
    {
        int h = HandleAt(from);
        if (h < 0) return false;
        HandleDragged?.Invoke(h, ToWorld(to));
        HandleDropped?.Invoke(h, ToWorld(to));
        return true;
    }

    /// <summary>Отрезок выборки для графика вдоль линии.</summary>
    public (Vec2 A, Vec2 B)? ProbeLine { get; set; }

    /// <summary>Точечные зонды: маркер и подпись в мировых координатах (выделенный — крупнее).</summary>
    public List<(Vec2 P, string Label, bool Selected)>? Markers { get; set; }

    // ----- вид -----
    private Vec2 _center = new(0.5, 0);
    private double _scale = 300; // пикселей (логических) на метр
    private bool _dirty = true;
    private bool _darkDrawn;
    private WriteableBitmap? _bmp;
    private int[] _pix = Array.Empty<int>();
    private int[] _cellId = Array.Empty<int>();
    private int _bw, _bh;
    private double _rs = 1;
    private Point? _panStart;
    private bool _panMoved;
    private Vec2 _panCenter;
    private double _pinchScale = 1;

    private static readonly uint[] ZoneColors =
    {
        0xFF000000, 0xFF1F4FD8, 0xFFD02020, 0xFF15A040, 0xFFB050C0, 0xFFE08000, 0xFF008080, 0xFF806040,
    };

    public GraphicsView()
    {
        ClipToBounds = true;
        Focusable = true;
        // Щипок на тачпаде macOS приходит как жест «увеличение» с приращением масштаба.
        AddHandler(Gestures.PointerTouchPadGestureMagnifyEvent, (_, e) =>
        {
            ZoomAt(e.GetPosition(this), 1 + e.Delta.X);
            e.Handled = true;
        });
        // Щипок двумя пальцами на сенсорном экране: масштаб накапливается от начала жеста.
        GestureRecognizers.Add(new PinchGestureRecognizer());
        AddHandler(Gestures.PinchEvent, (_, e) =>
        {
            if (e.Scale > 0) ZoomAt(e.ScaleOrigin, e.Scale / _pinchScale);
            _pinchScale = e.Scale > 0 ? e.Scale : 1;
            _panStart = null;
            e.Handled = true;
        });
        AddHandler(Gestures.PinchEndedEvent, (_, _) => _pinchScale = 1);
    }

    public void SetMesh(Mesh2D? m)
    {
        Mesh = m; NodeValues = null; CellValues = null; CellVectors = null; HighlightCells = null;
        Refresh();
    }

    public void SetField(double[]? cellValues, double[]? nodeValues, double? min = null, double? max = null)
    {
        CellValues = cellValues; NodeValues = nodeValues;
        if (cellValues is { Length: > 0 })
        {
            double lo = double.MaxValue, hi = double.MinValue;
            foreach (var v in cellValues) if (double.IsFinite(v)) { lo = Math.Min(lo, v); hi = Math.Max(hi, v); }
            if (lo > hi) { lo = 0; hi = 1; }
            RangeMin = min ?? lo; RangeMax = max ?? hi;
            if (RangeMax - RangeMin < 1e-30 * Math.Max(1, Math.Abs(RangeMax))) { RangeMin -= 0.5; RangeMax += 0.5; }
        }
        Refresh();
    }

    public void Refresh() { _dirty = true; InvalidateVisual(); }

    /// <summary>Вписать в окно сетку (или тела).</summary>
    public void Fit()
    {
        Vec2 mn, mx;
        if (Mesh != null) (mn, mx) = Mesh.Bounds();
        else if (Bodies.Count > 0)
        {
            mn = new Vec2(double.MaxValue, double.MaxValue); mx = new Vec2(double.MinValue, double.MinValue);
            foreach (var b in Bodies) { var (a, c) = b.Bounds(); mn = new Vec2(Math.Min(mn.X, a.X), Math.Min(mn.Y, a.Y)); mx = new Vec2(Math.Max(mx.X, c.X), Math.Max(mx.Y, c.Y)); }
        }
        else return;
        FitBox(mn, mx);
    }

    /// <summary>Вписать прямоугольник (с полями).</summary>
    public void FitBox(Vec2 mn, Vec2 mx)
    {
        double w = Math.Max(Bounds.Width, 100), h = Math.Max(Bounds.Height, 100);
        _center = 0.5 * (mn + mx);
        _scale = 0.9 * Math.Min(w / Math.Max(mx.X - mn.X, 1e-9), h / Math.Max(mx.Y - mn.Y, 1e-9));
        Refresh();
    }

    /// <summary>Приблизить к телам (вид «профиль»).</summary>
    public void FitBodies()
    {
        if (Bodies.Count == 0) { Fit(); return; }
        Vec2 mn = new(double.MaxValue, double.MaxValue), mx = new(double.MinValue, double.MinValue);
        foreach (var b in Bodies) { var (a, c) = b.Bounds(); mn = new Vec2(Math.Min(mn.X, a.X), Math.Min(mn.Y, a.Y)); mx = new Vec2(Math.Max(mx.X, c.X), Math.Max(mx.Y, c.Y)); }
        var pad = 0.35 * (mx - mn).Length;
        FitBox(mn - new Vec2(pad, pad), mx + new Vec2(pad, pad));
    }

    public Vec2 ToWorld(Point p) => new(_center.X + (p.X - Bounds.Width / 2) / _scale, _center.Y - (p.Y - Bounds.Height / 2) / _scale);
    public Point ToScreen(Vec2 v) => new((v.X - _center.X) * _scale + Bounds.Width / 2, Bounds.Height / 2 - (v.Y - _center.Y) * _scale);

    // ================= взаимодействие =================

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e);
        Focus();
        var pt = e.GetCurrentPoint(this);
        if (e.ClickCount == 2) { Fit(); return; }
        if (pt.Properties.IsLeftButtonPressed && HandleAt(pt.Position) is var h and >= 0)
        {
            ActiveHandle = h; _dragHandle = true;
            e.Pointer.Capture(this);
            return;
        }
        if (pt.Properties.IsLeftButtonPressed || pt.Properties.IsMiddleButtonPressed)
        {
            _panStart = pt.Position; _panCenter = _center; _panMoved = false;
            e.Pointer.Capture(this);
        }
    }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e);
        if (_dragHandle)
        {
            _dragHandle = false;
            e.Pointer.Capture(null);
            HandleDropped?.Invoke(ActiveHandle, ToWorld(e.GetPosition(this)));
            return;
        }
        if (_panStart != null && !_panMoved && e.InitialPressMouseButton == MouseButton.Left)
            Clicked?.Invoke(ToWorld(e.GetPosition(this)));
        _panStart = null; e.Pointer.Capture(null);
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e);
        var p = e.GetPosition(this);
        if (_dragHandle) { HandleDragged?.Invoke(ActiveHandle, ToWorld(p)); return; }
        if (Handles != null)
        {
            int h = HandleAt(p);
            if (h != ActiveHandle) { ActiveHandle = h; InvalidateVisual(); }
            Cursor = h >= 0 ? new Cursor(StandardCursorType.Hand) : Cursor.Default;
        }
        if (_panStart is { } s && (_panMoved || Math.Abs(p.X - s.X) + Math.Abs(p.Y - s.Y) > 3))
        {
            _panMoved = true;
            _center = _panCenter - new Vec2((p.X - s.X) / _scale, -(p.Y - s.Y) / _scale);
            Refresh();
        }
        int px = (int)(p.X * _rs), py = (int)(p.Y * _rs);
        int id = px >= 0 && py >= 0 && px < _bw && py < _bh && _cellId.Length == _bw * _bh ? _cellId[py * _bw + px] : -1;
        Probe?.Invoke(ToWorld(p), id);
    }

    protected override void OnPointerWheelChanged(PointerWheelEventArgs e)
    {
        base.OnPointerWheelChanged(e);
        // Колесо мыши и прокрутка двумя пальцами по тачпаду (дробные приращения) — масштаб.
        ZoomAt(e.GetPosition(this), Math.Pow(1.2, e.Delta.Y));
        e.Handled = true;
    }

    /// <summary>Изменить масштаб в <paramref name="f"/> раз; точка <paramref name="p"/> экрана остаётся на месте.</summary>
    public void ZoomAt(Point p, double f)
    {
        if (!double.IsFinite(f) || f <= 0) return;
        var w = ToWorld(p);
        _scale = Math.Clamp(_scale * f, 1e-3, 1e9);
        _center = w - new Vec2((p.X - Bounds.Width / 2) / _scale, -(p.Y - Bounds.Height / 2) / _scale);
        Refresh();
    }

    /// <summary>Масштаб вида, логических пикселей на метр.</summary>
    public double Scale => _scale;

    /// <summary>Освободить растр картинки, когда элемент убран из окна (растр создаётся заново при показе).</summary>
    protected override void OnDetachedFromVisualTree(VisualTreeAttachmentEventArgs e)
    {
        base.OnDetachedFromVisualTree(e);
        _bmp?.Dispose();
        _bmp = null;
    }

    protected override void OnSizeChanged(SizeChangedEventArgs e)
    {
        base.OnSizeChanged(e);
        _dirty = true;
    }

    // ================= отрисовка =================

    public override void Render(DrawingContext ctx)
    {
        var b = Bounds;
        ctx.FillRectangle(ViewPalette.Paper, new Rect(b.Size));
        if (_darkDrawn != ViewPalette.Dark) { _darkDrawn = ViewPalette.Dark; _dirty = true; }
        if (b.Width < 2 || b.Height < 2) return;
        _rs = VisualRoot?.RenderScaling ?? 1;
        int w = Math.Max(1, (int)(b.Width * _rs)), h = Math.Max(1, (int)(b.Height * _rs));
        if (_bmp == null || w != _bw || h != _bh)
        {
            _bmp?.Dispose();
            _bmp = new WriteableBitmap(new PixelSize(w, h), new Vector(96 * _rs, 96 * _rs), PixelFormat.Bgra8888, AlphaFormat.Premul);
            _bw = w; _bh = h; _pix = new int[w * h]; _cellId = new int[w * h];
            _dirty = true;
        }
        if (_dirty) { Rasterize(); _dirty = false; }
        ctx.DrawImage(_bmp, new Rect(0, 0, _bw, _bh), new Rect(b.Size));

        DrawBodies(ctx);
        DrawStreamlines(ctx);
        DrawOverlays(ctx);
        DrawHairs(ctx);
        DrawProbeLine(ctx);
        DrawMarkers(ctx);
        if (ShowVectors && CellVectors != null && Mesh != null) DrawVectors(ctx);
        if (ShowContours && CellValues != null) DrawLegend(ctx);
        DrawTitle(ctx);
        DrawAxes(ctx);
    }

    private void Rasterize()
    {
        Array.Fill(_pix, unchecked((int)ViewPalette.PaperArgb));
        Array.Fill(_cellId, -1);
        var m = Mesh;
        if (m != null)
        {
            int nn = m.NodeCount;
            var sx = new double[nn]; var sy = new double[nn];
            double sc = _scale * _rs, ox = _bw / 2.0, oy = _bh / 2.0;
            for (int i = 0; i < nn; i++) { sx[i] = (m.Nodes[i].X - _center.X) * sc + ox; sy[i] = oy - (m.Nodes[i].Y - _center.Y) * sc; }

            // значения от прежней сетки (например, запоздавшее обновление после адаптации) не рисуются
            bool contours = ShowContours && NodeValues?.Length == nn && CellValues?.Length == m.CellCount;
            var highlight = HighlightCells?.Length == m.CellCount ? HighlightCells : null;
            var lut = BuildLut();
            double lo = RangeMin, inv = 1.0 / (RangeMax - RangeMin);
            uint fillPlain = ViewPalette.PlainCellArgb;
            for (int c = 0; c < m.CellCount; c++)
            {
                var cell = m.Cells[c];
                // быстрый отсев ячеек вне экрана
                double minx = double.MaxValue, maxx = double.MinValue, miny = double.MaxValue, maxy = double.MinValue;
                foreach (int n in cell) { minx = Math.Min(minx, sx[n]); maxx = Math.Max(maxx, sx[n]); miny = Math.Min(miny, sy[n]); maxy = Math.Max(maxy, sy[n]); }
                if (maxx < 0 || maxy < 0 || minx >= _bw || miny >= _bh) continue;
                bool hl = highlight != null && highlight[c];
                for (int k = 1; k + 1 < cell.Length; k++)
                {
                    int a = cell[0], bb = cell[k], cc = cell[k + 1];
                    if (contours)
                        FillTri(sx[a], sy[a], sx[bb], sy[bb], sx[cc], sy[cc],
                            (NodeValues![a] - lo) * inv, (NodeValues[bb] - lo) * inv, (NodeValues[cc] - lo) * inv, lut, c, 0);
                    else
                        FillTri(sx[a], sy[a], sx[bb], sy[bb], sx[cc], sy[cc], 0, 0, 0, null, c, hl ? 0xFFFF8080 : fillPlain);
                }
            }
            if (Solids != null) RasterizeSolids(contours, lut, lo, inv, sc, ox, oy);
            // рёбра сетки
            if (ShowMesh)
            {
                uint col = ViewPalette.MeshEdgeArgb(contours);
                double minLen = 0;
                for (int f = 0; f < m.InternalFaceCount; f++)
                {
                    int a = m.FaceN0[f], bb = m.FaceN1[f];
                    if (Math.Abs(sx[a] - sx[bb]) + Math.Abs(sy[a] - sy[bb]) < minLen) continue;
                    Line(sx[a], sy[a], sx[bb], sy[bb], col, 1);
                }
            }
            // граничные зоны
            for (int f = m.InternalFaceCount; f < m.FaceCount; f++)
            {
                int a = m.FaceN0[f], bb = m.FaceN1[f];
                int zi = m.FaceZoneId[f] % ZoneColors.Length;
                uint col = ShowZones && zi > 0 ? ZoneColors[zi] : ViewPalette.WallArgb;
                Line(sx[a], sy[a], sx[bb], sy[bb], col, Math.Max(1, (int)Math.Round(1.5 * _rs)));
            }
        }
        using var fb = _bmp!.Lock();
        for (int y = 0; y < _bh; y++)
            Marshal.Copy(_pix, y * _bw, fb.Address + y * fb.RowBytes, _bw);
    }

    private void RasterizeSolids(bool contours, uint[] lut, double lo, double inv, double sc, double ox, double oy)
    {
        uint plain = ViewPalette.SolidArgb;
        foreach (var (sm, nv) in Solids!)
        {
            int nn = sm.NodeCount;
            var sx = new double[nn]; var sy = new double[nn];
            for (int i = 0; i < nn; i++) { sx[i] = (sm.Nodes[i].X - _center.X) * sc + ox; sy[i] = oy - (sm.Nodes[i].Y - _center.Y) * sc; }
            bool values = contours && nv?.Length == nn;
            foreach (var cell in sm.Cells)
                for (int k = 1; k + 1 < cell.Length; k++)
                {
                    int a = cell[0], b = cell[k], c = cell[k + 1];
                    if (values)
                        FillTri(sx[a], sy[a], sx[b], sy[b], sx[c], sy[c], (nv![a] - lo) * inv, (nv[b] - lo) * inv, (nv[c] - lo) * inv, lut, -1, 0);
                    else
                        FillTri(sx[a], sy[a], sx[b], sy[b], sx[c], sy[c], 0, 0, 0, null, -1, plain);
                }
            if (!ShowMesh) continue;
            uint col = ViewPalette.MeshEdgeArgb(values);
            for (int f = 0; f < sm.InternalFaceCount; f++)
                Line(sx[sm.FaceN0[f]], sy[sm.FaceN0[f]], sx[sm.FaceN1[f]], sy[sm.FaceN1[f]], col, 1);
        }
    }

    private uint[] BuildLut()
    {
        const int N = 256;
        var lut = new uint[N];
        for (int i = 0; i < N; i++)
        {
            double t = i / (N - 1.0);
            if (Banded) { int L = Math.Max(2, Levels); t = Math.Min(Math.Floor(t * L), L - 1) / (L - 1); }
            lut[i] = ColorMap(t);
        }
        return lut;
    }

    /// <summary>Радужная шкала синий → голубой → зелёный → жёлтый → красный.</summary>
    public static uint ColorMap(double t)
    {
        t = Math.Clamp(t, 0, 1);
        double r, g, b;
        if (t < 0.25) { r = 0; g = 4 * t; b = 1; }
        else if (t < 0.5) { r = 0; g = 1; b = 1 - 4 * (t - 0.25); }
        else if (t < 0.75) { r = 4 * (t - 0.5); g = 1; b = 0; }
        else { r = 1; g = 1 - 4 * (t - 0.75); b = 0; }
        return 0xFF000000 | ((uint)(r * 255) << 16) | ((uint)(g * 255) << 8) | (uint)(b * 255);
    }

    private void FillTri(double x0, double y0, double x1, double y1, double x2, double y2,
                         double v0, double v1, double v2, uint[]? lut, int cellId, uint plain)
    {
        double area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
        if (Math.Abs(area) < 1e-12) return;
        int xa = Math.Max(0, (int)Math.Floor(Math.Min(x0, Math.Min(x1, x2))));
        int xb = Math.Min(_bw - 1, (int)Math.Ceiling(Math.Max(x0, Math.Max(x1, x2))));
        int ya = Math.Max(0, (int)Math.Floor(Math.Min(y0, Math.Min(y1, y2))));
        int yb = Math.Min(_bh - 1, (int)Math.Ceiling(Math.Max(y0, Math.Max(y1, y2))));
        double ia = 1 / area;
        int nl = lut?.Length ?? 1;
        for (int y = ya; y <= yb; y++)
        {
            double py = y + 0.5;
            for (int x = xa; x <= xb; x++)
            {
                double px = x + 0.5;
                double w0 = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) * ia;
                double w1 = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) * ia;
                double w2 = 1 - w0 - w1;
                const double eps = -1e-9;
                if (w0 < eps || w1 < eps || w2 < eps) continue;
                int idx = y * _bw + x;
                if (lut != null)
                {
                    double t = w0 * v0 + w1 * v1 + w2 * v2;
                    int li = (int)(Math.Clamp(t, 0, 1) * (nl - 1) + 0.5);
                    _pix[idx] = unchecked((int)lut[li]);
                }
                else _pix[idx] = unchecked((int)plain);
                _cellId[idx] = cellId;
            }
        }
    }

    /// <summary>Отрезок с отсечением (Лианг–Барски) и альфа-смешением.</summary>
    private void Line(double x0, double y0, double x1, double y1, uint argb, int width)
    {
        double t0 = 0, t1 = 1, dx = x1 - x0, dy = y1 - y0;
        if (!ClipLb(-dx, x0, ref t0, ref t1) || !ClipLb(dx, _bw - 1 - x0, ref t0, ref t1) ||
            !ClipLb(-dy, y0, ref t0, ref t1) || !ClipLb(dy, _bh - 1 - y0, ref t0, ref t1)) return;
        double ax = x0 + t0 * dx, ay = y0 + t0 * dy, bx = x0 + t1 * dx, by = y0 + t1 * dy;
        int steps = (int)Math.Ceiling(Math.Max(Math.Abs(bx - ax), Math.Abs(by - ay)));
        uint alpha = argb >> 24; uint cr = (argb >> 16) & 255, cg = (argb >> 8) & 255, cb = argb & 255;
        int half = (width - 1) / 2;
        for (int i = 0; i <= steps; i++)
        {
            double t = steps == 0 ? 0 : (double)i / steps;
            int x = (int)(ax + t * (bx - ax)), y = (int)(ay + t * (by - ay));
            for (int oy = -half; oy <= width - 1 - half; oy++)
                for (int ox = -half; ox <= width - 1 - half; ox++)
                {
                    int xx = x + ox, yy = y + oy;
                    if ((uint)xx >= (uint)_bw || (uint)yy >= (uint)_bh) continue;
                    int idx = yy * _bw + xx;
                    if (alpha == 255) { _pix[idx] = unchecked((int)argb); continue; }
                    uint d = unchecked((uint)_pix[idx]);
                    uint r = (cr * alpha + ((d >> 16) & 255) * (255 - alpha)) / 255;
                    uint g = (cg * alpha + ((d >> 8) & 255) * (255 - alpha)) / 255;
                    uint bl = (cb * alpha + (d & 255) * (255 - alpha)) / 255;
                    _pix[idx] = unchecked((int)(0xFF000000 | (r << 16) | (g << 8) | bl));
                }
        }
    }

    private static bool ClipLb(double p, double q, ref double t0, ref double t1)
    {
        if (Math.Abs(p) < 1e-15) return q >= 0;
        double r = q / p;
        if (p < 0) { if (r > t1) return false; if (r > t0) t0 = r; }
        else { if (r < t0) return false; if (r < t1) t1 = r; }
        return true;
    }

    private void DrawStreamlines(DrawingContext ctx)
    {
        if (Streamlines == null) return;
        var pen = new Pen(ViewPalette.Ink, 1.0);
        foreach (var line in Streamlines)
        {
            if (line.Length < 2) continue;
            var g = new StreamGeometry();
            using (var gc = g.Open())
            {
                gc.BeginFigure(ToScreen(line[0]), false);
                for (int i = 1; i < line.Length; i++) gc.LineTo(ToScreen(line[i]));
                gc.EndFigure(false);
            }
            ctx.DrawGeometry(null, pen, g);
            // стрелка направления посередине
            int k = line.Length / 2;
            var a = ToScreen(line[k - 1]); var b = ToScreen(line[k]);
            var d = b - a; double len = Math.Sqrt(d.X * d.X + d.Y * d.Y);
            if (len < 1e-6) continue;
            var t = new Vector(d.X / len, d.Y / len); var nrm = new Vector(-t.Y, t.X);
            ctx.DrawLine(pen, b, b - t * 6 + nrm * 3);
            ctx.DrawLine(pen, b, b - t * 6 - nrm * 3);
        }
    }

    private void DrawOverlays(DrawingContext ctx)
    {
        if (Overlays == null) return;
        foreach (var (pts, color, width, dashed) in Overlays)
        {
            if (pts.Length < 2) continue;
            var pen = new Pen(new SolidColorBrush(Color.FromUInt32(color)), width, dashed ? new DashStyle(new double[] { 5, 3 }, 0) : null);
            var g = new StreamGeometry();
            using (var gc = g.Open())
            {
                gc.BeginFigure(ToScreen(pts[0]), false);
                for (int i = 1; i < pts.Length; i++) gc.LineTo(ToScreen(pts[i]));
                gc.EndFigure(false);
            }
            ctx.DrawGeometry(null, pen, g);
        }
    }

    private void DrawHairs(DrawingContext ctx)
    {
        if (Hairs is not { } h || h.Values.Length == 0) return;
        double vmax = h.Values.Max(Math.Abs);
        if (!(vmax > 0)) return;
        var pos = new Pen(new SolidColorBrush(Color.FromRgb(0xD0, 0x20, 0x20)), 1.4);
        var neg = new Pen(new SolidColorBrush(Color.FromRgb(0x20, 0x40, 0xD0)), 1.4);
        for (int i = 0; i < h.Points.Length; i++)
        {
            double t = h.Values[i] / vmax;
            var a = ToScreen(h.Points[i]);
            var n = h.Normals[i];
            // ось y экрана направлена вниз
            var b = a + new Vector(n.X, -n.Y) * (HairLengthPx * Math.Abs(t));
            ctx.DrawLine(t >= 0 ? pos : neg, a, b);
        }
    }

    private void DrawProbeLine(DrawingContext ctx)
    {
        if (ProbeLine is not { } l) return;
        var pen = new Pen(new SolidColorBrush(Color.FromRgb(0xC0, 0x00, 0xC0)), 1.6, new DashStyle(new double[] { 4, 3 }, 0));
        var a = ToScreen(l.A); var b = ToScreen(l.B);
        ctx.DrawLine(pen, a, b);
        var mark = new SolidColorBrush(Color.FromRgb(0xC0, 0x00, 0xC0));
        ctx.DrawEllipse(mark, null, a, 3.5, 3.5);
        ctx.DrawEllipse(mark, null, b, 3.5, 3.5);
    }

    private void DrawMarkers(DrawingContext ctx)
    {
        if (Markers is not { Count: > 0 } ms) return;
        var ink = new SolidColorBrush(Color.FromRgb(0xD0, 0x10, 0x10));
        var halo = new Pen(Brushes.White, 1.4);
        foreach (var (p, label, sel) in ms)
        {
            var s = ToScreen(p);
            double r = sel ? 5.5 : 4;
            ctx.DrawEllipse(ink, halo, s, r, r);
            ctx.DrawLine(new Pen(ink, 1.2), s + new Vector(-r - 3, 0), s + new Vector(r + 3, 0));
            ctx.DrawLine(new Pen(ink, 1.2), s + new Vector(0, -r - 3), s + new Vector(0, r + 3));
            if (string.IsNullOrEmpty(label)) continue;
            var ft = new FormattedText(label, System.Globalization.CultureInfo.InvariantCulture, FlowDirection.LeftToRight,
                new Typeface(FontFamily.Default, FontStyle.Normal, sel ? FontWeight.Bold : FontWeight.SemiBold), 11, ink);
            var at = s + new Vector(r + 4, -ft.Height - 1);
            ctx.DrawRectangle(new SolidColorBrush(Color.FromArgb(0xC8, 0xFF, 0xFF, 0xFF)), null, new Rect(at, new Size(ft.Width + 2, ft.Height)));
            ctx.DrawText(ft, at + new Vector(1, 0));
        }
    }

    private void DrawBodies(DrawingContext ctx)
    {
        if (Bodies.Count == 0) return;
        var pen = new Pen(ViewPalette.Ink, Mesh == null ? 1.6 : 1.0);
        var fill = Solids != null ? null : ViewPalette.Body(Mesh != null);
        foreach (var b in Bodies)
        {
            var g = new StreamGeometry();
            using (var gc = g.Open())
            {
                gc.BeginFigure(ToScreen(b.Points[0]), true);
                for (int i = 1; i < b.Points.Count; i++) gc.LineTo(ToScreen(b.Points[i]));
                gc.EndFigure(b.Closed);
            }
            ctx.DrawGeometry(fill, pen, g);
            if (Mesh == null)
                foreach (var p in b.Points)
                {
                    var s = ToScreen(p);
                    ctx.FillRectangle(Brushes.DarkRed, new Rect(s.X - 1.5, s.Y - 1.5, 3, 3));
                }
        }
        if (Handles == null) return;
        var hp = new Pen(Brushes.White, 1.2);
        for (int i = 0; i < Handles.Count; i++)
        {
            var s = ToScreen(Handles[i]);
            double r = i == ActiveHandle ? 6 : 4.5;
            ctx.DrawRectangle(i == ActiveHandle ? Brushes.OrangeRed : Brushes.RoyalBlue, hp, new Rect(s.X - r, s.Y - r, 2 * r, 2 * r));
        }
    }

    private void DrawVectors(DrawingContext ctx)
    {
        var m = Mesh!; var V = CellVectors!;
        double sp = Math.Max(6, VectorSpacingPx);
        int gw = (int)(Bounds.Width / sp) + 1, gh = (int)(Bounds.Height / sp) + 1;
        var pick = new int[gw * gh]; Array.Fill(pick, -1);
        var best = new double[gw * gh];
        double vmax = 0;
        for (int c = 0; c < m.CellCount; c++)
        {
            var s = ToScreen(m.CellCenter[c]);
            if (s.X < 0 || s.Y < 0 || s.X >= Bounds.Width || s.Y >= Bounds.Height) continue;
            int gx = (int)(s.X / sp), gy = (int)(s.Y / sp);
            // ближайшая к центру клетки
            double dx = s.X - (gx + 0.5) * sp, dy = s.Y - (gy + 0.5) * sp, d = dx * dx + dy * dy;
            int k = gy * gw + gx;
            if (pick[k] < 0 || d < best[k]) { pick[k] = c; best[k] = d; }
            vmax = Math.Max(vmax, V[c].Length);
        }
        if (vmax <= 0) return;
        var pen = new Pen(ViewPalette.Ink, 1);
        foreach (int c in pick)
        {
            if (c < 0) continue;
            var v = V[c]; double len = v.Length / vmax * sp * 0.95;
            if (len < 0.5) continue;
            var dir = v / v.Length;
            var a = ToScreen(m.CellCenter[c]);
            var e = new Point(a.X + dir.X * len, a.Y - dir.Y * len);
            IBrush br = ShowContours ? ViewPalette.Ink : new SolidColorBrush(Color.FromUInt32(ColorMap(v.Length / vmax)));
            var p = ShowContours ? pen : new Pen(br, 1.2);
            ctx.DrawLine(p, a, e);
            double hs = Math.Min(4, 0.35 * len);
            var nx = -dir.Y; var ny = dir.X; // перпендикуляр в мировых осях
            var l = new Point(e.X - dir.X * hs + nx * hs * 0.5, e.Y + dir.Y * hs - ny * hs * 0.5);
            var r = new Point(e.X - dir.X * hs - nx * hs * 0.5, e.Y + dir.Y * hs + ny * hs * 0.5);
            ctx.DrawLine(p, e, l); ctx.DrawLine(p, e, r);
        }
    }

    private static readonly Typeface Face = new(FontFamily.Default);

    private static FormattedText Text(string s, double size, IBrush? brush = null, bool bold = false) =>
        new(Aero2D.App.Services.Loc.T(s), CultureInfo.InvariantCulture, FlowDirection.LeftToRight,
            bold ? new Typeface(FontFamily.Default, FontStyle.Normal, FontWeight.SemiBold) : Face, size, brush ?? ViewPalette.Ink);

    private void DrawLegend(DrawingContext ctx)
    {
        double x = 12, top = 40, hgt = Math.Min(320, Bounds.Height - 80), wid = 18;
        if (hgt < 60) return;
        int L = Banded ? Math.Max(2, Levels) : 128;
        ctx.FillRectangle(ViewPalette.Veil, new Rect(x - 6, top - 22, 120, hgt + 34));
        for (int i = 0; i < L; i++)
        {
            double t0 = (double)i / L;
            double t = Banded ? i / (L - 1.0) : (i + 0.5) / L;
            var y1 = top + hgt * (1 - t0);
            var y0 = top + hgt * (1 - (double)(i + 1) / L);
            ctx.FillRectangle(new SolidColorBrush(Color.FromUInt32(ColorMap(t))), new Rect(x, y0, wid, y1 - y0 + 0.5));
        }
        ctx.DrawRectangle(new Pen(ViewPalette.Ink, 0.8), new Rect(x, top, wid, hgt));
        int ticks = 10;
        for (int i = 0; i <= ticks; i++)
        {
            double t = (double)i / ticks;
            double v = RangeMin + t * (RangeMax - RangeMin);
            double y = top + hgt * (1 - t);
            ctx.DrawLine(new Pen(ViewPalette.Ink, 0.8), new Point(x + wid, y), new Point(x + wid + 4, y));
            var ft = Text(FormatNum(v), 10.5);
            ctx.DrawText(ft, new Point(x + wid + 6, y - ft.Height / 2));
        }
    }

    public static string FormatNum(double v)
    {
        double a = Math.Abs(v);
        if (a != 0 && (a < 1e-3 || a >= 1e5)) return v.ToString("0.000e+00", CultureInfo.InvariantCulture);
        return v.ToString("G5", CultureInfo.InvariantCulture);
    }

    private void DrawTitle(DrawingContext ctx)
    {
        if (!string.IsNullOrEmpty(Title))
        {
            var ft = Text(Title, 13, null, true);
            ctx.DrawText(ft, new Point(12, 8));
        }
        if (!string.IsNullOrEmpty(Subtitle))
        {
            var ft = Text(Subtitle, 11, ViewPalette.Dim);
            ctx.DrawText(ft, new Point(Bounds.Width - ft.Width - 10, Bounds.Height - ft.Height - 6));
        }
    }

    /// <summary>Значок осей и масштабная линейка в правом нижнем углу.</summary>
    private void DrawAxes(DrawingContext ctx)
    {
        var o = new Point(20, Bounds.Height - 20);
        var pen = new Pen(ViewPalette.Ink, 1.2);
        ctx.DrawLine(pen, o, new Point(o.X + 28, o.Y));
        ctx.DrawLine(pen, o, new Point(o.X, o.Y - 28));
        ctx.DrawText(Text("X", 10), new Point(o.X + 30, o.Y - 7));
        ctx.DrawText(Text("Y", 10), new Point(o.X - 3, o.Y - 42));
        // линейка: «круглая» длина ~100 пикселей
        double target = 100 / _scale;
        double p10 = Math.Pow(10, Math.Floor(Math.Log10(target)));
        double len = target / p10 < 2 ? p10 : target / p10 < 5 ? 2 * p10 : 5 * p10;
        double px = len * _scale;
        double x0 = 70, y0 = Bounds.Height - 18;
        ctx.DrawLine(pen, new Point(x0, y0), new Point(x0 + px, y0));
        ctx.DrawLine(pen, new Point(x0, y0 - 4), new Point(x0, y0 + 2));
        ctx.DrawLine(pen, new Point(x0 + px, y0 - 4), new Point(x0 + px, y0 + 2));
        ctx.DrawText(Text(FormatNum(len) + " м", 10), new Point(x0 + px + 4, y0 - 8));
    }
}
