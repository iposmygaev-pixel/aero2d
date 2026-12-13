using Aero2D.Core.Geometry;

namespace Aero2D.App;

/// <summary>Параметры правки контура мышью.</summary>
public sealed class ContourEditSettings
{
    /// <summary>Число опорных точек на контуре.</summary>
    public int Handles { get; set; } = 16;
    /// <summary>Радиус влияния опорной точки, доля периметра контура.</summary>
    public double Influence { get; set; } = 0.12;
}

// Правка контура тела мышью: опорные точки в окне графики, перетаскивание с плавным затуханием по дуге.
public partial class MainWindow
{
    private sealed class ContourEditState
    {
        public int Body;
        public Vec2[] World = Array.Empty<Vec2>();
        public int[] Handles = Array.Empty<int>();
    }

    private ContourEditState? _contourEdit;
    private readonly ContourEditSettings _contourSettings = new();
    private bool _contourEventsHooked;

    /// <summary>Номер тела, контур которого правится мышью (−1 — правки нет).</summary>
    internal int ContourEditBody => _contourEdit?.Body ?? -1;

    private void StartContourEdit(int i)
    {
        if (i < 0 || i >= _p.Bodies.Count) return;
        if (!_contourEventsHooked)
        {
            Graphics.HandleDragged += ContourHandleDragged;
            Graphics.HandleDropped += ContourHandleDropped;
            _contourEventsHooked = true;
        }
        _contourEdit = new ContourEditState { Body = i };
        if (_gfx != Gfx.Geometry) ShowGeometry();
        RefreshContourEdit();
        Log($"Правка контура «{_p.Bodies[i].Name}» мышью: перетаскивайте синие квадраты. Двойной щелчок по пустому месту — вписать вид.");
    }

    private void StopContourEdit()
    {
        if (_contourEdit == null) return;
        _contourEdit = null;
        Graphics.Handles = null;
        Graphics.Refresh();
    }

    /// <summary>Опорные точки по текущему контуру тела (после правки, отмены или смены числа точек).</summary>
    private void RefreshContourEdit()
    {
        var st = _contourEdit;
        if (st == null) return;
        if (st.Body >= _p.Bodies.Count) { StopContourEdit(); return; }
        try { st.World = _p.Bodies[st.Body].Build().Points.ToArray(); }
        catch (Exception ex) when (ex is InvalidOperationException or ArgumentException) { Error(ex); StopContourEdit(); return; }
        st.Handles = ContourEditor.Handles(st.World, _contourSettings.Handles);
        Graphics.Handles = st.Handles.Select(h => st.World[h]).ToArray();
        Graphics.Refresh();
    }

    private Vec2[]? DraggedContour(int h, Vec2 to)
    {
        var st = _contourEdit;
        if (st == null || h < 0 || h >= st.Handles.Length) return null;
        int v = st.Handles[h];
        double radius = Math.Max(_contourSettings.Influence, 0.01) * ContourEditor.ArcLength(st.World)[^1];
        return ContourEditor.Drag(st.World, v, to - st.World[v], radius);
    }

    /// <summary>Предпросмотр при перетаскивании: контур и опорные точки следуют за указателем.</summary>
    private void ContourHandleDragged(int h, Vec2 to)
    {
        var st = _contourEdit;
        var pts = DraggedContour(h, to);
        if (st == null || pts == null) return;
        var bodies = SafeBodies();
        if (st.Body < bodies.Count) bodies[st.Body] = new Polyline(pts, true, _p.Bodies[st.Body].Name);
        Graphics.Bodies = bodies;
        Graphics.Handles = st.Handles.Select(k => pts[k]).ToArray();
        Graphics.Refresh();
    }

    /// <summary>Отпускание: контур записывается в тело (точками), правка — шаг отмены.</summary>
    private void ContourHandleDropped(int h, Vec2 to)
    {
        var st = _contourEdit;
        var pts = DraggedContour(h, to);
        if (st == null || pts == null) return;
        if (ContourEditor.SelfIntersects(pts))
        {
            Log("Контур после правки пересекает сам себя — правка отменена. Уменьшите сдвиг или радиус влияния.");
            SetStatus("Правка отменена: самопересечение контура");
            Graphics.Bodies = SafeBodies();
            RefreshContourEdit();
            return;
        }
        var b = _p.Bodies[st.Body];
        b.SetWorldContour(pts);
        GeometryChanged();
        CommitHistory();
        RefreshContourEdit();
        SetStatus($"Контур «{b.Name}» изменён" + (_p.Mesh != null ? " — перестройте сетку" : ""));
        if (_currentPage == "body:" + st.Body) ShowPage(_currentPage);
    }

    /// <summary>Раздел правки мышью на странице тела.</summary>
    private void ContourEditSection(int i)
    {
        if (_contourEdit?.Body == i)
        {
            var g = NewGrid();
            g.AddObject(_contourSettings, "Handles", "Influence");
            g.Changed += _ => RefreshContourEdit();
            var row = Row();
            row.Children.Add(MakeButton("Закончить правку", () => { StopContourEdit(); ShowPage("body:" + i); }));
            Note("Перетаскивайте синие квадраты в окне «Геометрия»; соседние точки контура сдвигаются плавно в пределах радиуса " +
                 "влияния (доля периметра). Каждая правка — шаг отмены (Ctrl+Z). После правки тело хранится точками в координатах области: " +
                 "хорда — его длина по x, угол установки 0.");
        }
        else
        {
            var row = Row();
            row.Children.Add(MakeButton("Править контур мышью", () => { StartContourEdit(i); ShowPage("body:" + i); }));
        }
    }
}
