using Aero2D.Core.Geometry;

namespace Aero2D.Core.Case;

/// <summary>Вид механизации задней кромки.</summary>
public enum FlapKind
{
    /// <summary>Без механизации: тела задаются вручную.</summary>
    None,
    /// <summary>Однощелевой закрылок: основной профиль и закрылок.</summary>
    SingleSlotted,
    /// <summary>Двухщелевой закрылок: основной профиль, дефлектор (передний элемент) и закрылок.</summary>
    DoubleSlotted,
}

/// <summary>
/// Профиль со щелевым закрылком, заданный параметрами: зазор и перекрытие каждой щели, углы отклонения элементов,
/// угол установки всей системы. Элементы — отдельные профили NACA; по параметрам строятся тела проекта
/// (<see cref="Apply"/>). Размеры — в долях хорды основного профиля.
/// <para>
/// Зазор — наименьшее расстояние от задней кромки переднего элемента до контура следующего; перекрытие —
/// на сколько передняя кромка следующего элемента выдвинута вперёд задней кромки переднего (вдоль хорды
/// основного профиля; отрицательное — щель позади кромки). Отклонение — поворот элемента задней кромкой вниз
/// относительно хорды основного профиля.
/// </para>
/// </summary>
public sealed class HighLiftSpec
{
    public FlapKind Kind { get; set; } = FlapKind.None;
    /// <summary>Угол установки профиля (всей системы), °: поворот вокруг 1/4 хорды основного профиля, + нос вверх.</summary>
    public double AngleDeg { get; set; }
    /// <summary>Хорда основного профиля, м.</summary>
    public double Chord { get; set; } = 1;
    public string MainNaca { get; set; } = "4412";

    /// <summary>Закрылок (задний элемент).</summary>
    public string FlapNaca { get; set; } = "4415";
    /// <summary>Хорда закрылка, доля хорды основного профиля.</summary>
    public double FlapChord { get; set; } = 0.4;
    /// <summary>Угол отклонения закрылка, ° (вниз — положительный).</summary>
    public double FlapDeflectionDeg { get; set; } = 20;
    /// <summary>Зазор щели перед закрылком, доля хорды.</summary>
    public double Gap { get; set; } = 0.02;
    /// <summary>Перекрытие щели перед закрылком, доля хорды.</summary>
    public double Overlap { get; set; } = 0.01;

    /// <summary>Дефлектор (передний элемент двухщелевого закрылка).</summary>
    public string VaneNaca { get; set; } = "4412";
    /// <summary>Хорда дефлектора, доля хорды основного профиля.</summary>
    public double VaneChord { get; set; } = 0.15;
    /// <summary>Угол отклонения дефлектора, ° (вниз — положительный).</summary>
    public double VaneDeflectionDeg { get; set; } = 15;
    /// <summary>Зазор между основным профилем и дефлектором, доля хорды.</summary>
    public double VaneGap { get; set; } = 0.015;
    /// <summary>Перекрытие основного профиля и дефлектора, доля хорды.</summary>
    public double VaneOverlap { get; set; } = 0.01;

    /// <summary>Предкрылок перед передней кромкой основного профиля (с закрылком или без него).</summary>
    public bool Slat { get; set; }
    public string SlatNaca { get; set; } = "4412";
    /// <summary>Хорда предкрылка, доля хорды основного профиля.</summary>
    public double SlatChord { get; set; } = 0.15;
    /// <summary>Угол отклонения предкрылка, ° (носок вниз — положительный).</summary>
    public double SlatDeflectionDeg { get; set; } = 25;
    /// <summary>Зазор между задней кромкой предкрылка и основным профилем, доля хорды.</summary>
    public double SlatGap { get; set; } = 0.02;
    /// <summary>Перекрытие: на сколько задняя кромка предкрылка заходит за переднюю кромку основного профиля, доля хорды.</summary>
    public double SlatOverlap { get; set; } = 0.02;

    public int PointsPerSide { get; set; } = 120;

    /// <summary>Механизация задана: закрылок или предкрылок.</summary>
    public bool Enabled => Kind != FlapKind.None || Slat;

    /// <summary>Заменить тела проекта элементами механизации (без закрылка и предкрылка тела не меняются).</summary>
    public void Apply(Project p)
    {
        if (!Enabled) return;
        var bodies = BuildBodies();
        p.Bodies.Clear();
        p.Bodies.AddRange(bodies);
    }

    /// <summary>
    /// Тела: «main» (зона wall), при предкрылке — «slat» (зона slat), для двухщелевого — «vane» (зона vane), «flap» (зона flap).
    /// </summary>
    public List<BodySpec> BuildBodies()
    {
        if (!Enabled) throw new InvalidOperationException("Механизация не выбрана");
        Validate();
        double c = Chord;
        var main = new BodySpec { Name = "main", Zone = "wall", NacaCode = MainNaca, Chord = c, PointsPerSide = PointsPerSide };
        Place(main, new Vec2(0, 0), 0);
        var list = new List<BodySpec> { main };
        if (Slat)
        {
            var slat = new BodySpec { Name = "slat", Zone = "slat", NacaCode = SlatNaca, Chord = SlatChord * c, PointsPerSide = PointsPerSide };
            InFront(main, slat, -SlatDeflectionDeg, SlatGap * c, SlatOverlap * c);
            list.Add(slat);
        }
        if (Kind != FlapKind.None)
        {
            var front = main;
            if (Kind == FlapKind.DoubleSlotted)
            {
                var vane = new BodySpec { Name = "vane", Zone = "vane", NacaCode = VaneNaca, Chord = VaneChord * c, PointsPerSide = PointsPerSide };
                Behind(front, vane, VaneDeflectionDeg, VaneGap * c, VaneOverlap * c);
                list.Add(vane);
                front = vane;
            }
            var flap = new BodySpec { Name = "flap", Zone = "flap", NacaCode = FlapNaca, Chord = FlapChord * c, PointsPerSide = PointsPerSide };
            Behind(front, flap, FlapDeflectionDeg, Gap * c, Overlap * c);
            list.Add(flap);
        }
        // угол установки всей системы: поворот вокруг 1/4 хорды основного профиля
        if (AngleDeg != 0)
        {
            var pivot = new Vec2(0.25 * c, 0);
            double a = -AngleDeg * Math.PI / 180;
            foreach (var b in list) Place(b, pivot + (LeadingEdge(b) - pivot).Rotate(a), b.AngleDeg + AngleDeg);
        }
        return list;
    }

    private void Validate()
    {
        static void Check(bool ok, string msg) { if (!ok) throw new InvalidOperationException(msg); }
        Check(Chord > 0, "Хорда основного профиля должна быть положительной");
        Check(PointsPerSide is >= 20 and <= 2000, "Точек на сторону — от 20 до 2000");
        void Naca(string code, string what) { if (Airfoils.CheckNaca(code) is { } e) throw new InvalidOperationException($"{what}: {e}"); }
        Naca(MainNaca, "Основной профиль");
        if (Slat)
        {
            Naca(SlatNaca, "Предкрылок");
            Check(SlatChord is > 0.02 and <= 0.5, "Хорда предкрылка — от 0.02 до 0.5 хорды основного профиля");
            Check(SlatGap is > 0 and < 0.2, "Зазор предкрылка — от 0 до 0.2 хорды");
            Check(SlatOverlap is > -0.2 and < 0.2, "Перекрытие предкрылка — от −0.2 до 0.2 хорды");
            Check(Math.Abs(SlatDeflectionDeg) <= 70, "Угол отклонения предкрылка — не больше 70°");
        }
        if (Kind == FlapKind.None) return;
        Naca(FlapNaca, "Закрылок");
        Check(FlapChord is > 0.02 and <= 1, "Хорда закрылка — от 0.02 до 1 хорды основного профиля");
        Check(Gap is > 0 and < 0.2, "Зазор щели — от 0 до 0.2 хорды (0 — элементы касаются, сетку не построить)");
        Check(Math.Abs(FlapDeflectionDeg) <= 70, "Угол отклонения закрылка — не больше 70°");
        if (Kind == FlapKind.DoubleSlotted)
        {
            Naca(VaneNaca, "Дефлектор");
            Check(VaneChord is > 0.02 and <= 1, "Хорда дефлектора — от 0.02 до 1 хорды основного профиля");
            Check(VaneGap is > 0 and < 0.2, "Зазор щели дефлектора — от 0 до 0.2 хорды");
            Check(Math.Abs(VaneDeflectionDeg) <= 70, "Угол отклонения дефлектора — не больше 70°");
        }
    }

    // ---------- положение элемента ----------

    /// <summary>Смещение относительно базовой формы (передняя кромка) — вектор от 1/4 хорды к передней кромке.</summary>
    private static Vec2 PivotToLe(BodySpec b) => new(-0.25 * b.Chord, 0);

    /// <summary>Поставить переднюю кромку тела в точку <paramref name="le"/> при угле установки <paramref name="angleDeg"/>.</summary>
    public static void Place(BodySpec b, Vec2 le, double angleDeg)
    {
        // BodySpec.Build: точка передней кромки переходит в Offset + R·v − v (поворот вокруг 1/4 хорды, v — от неё к кромке)
        var v = PivotToLe(b);
        var off = le - v.Rotate(-angleDeg * Math.PI / 180) + v;
        b.AngleDeg = angleDeg; b.OffsetX = off.X; b.OffsetY = off.Y;
    }

    /// <summary>Передняя кромка построенного тела.</summary>
    public static Vec2 LeadingEdge(BodySpec b)
    {
        var v = PivotToLe(b);
        return new Vec2(b.OffsetX, b.OffsetY) + v.Rotate(-b.AngleDeg * Math.PI / 180) - v;
    }

    /// <summary>Задняя кромка — точка контура, самая далёкая от передней кромки.</summary>
    public static Vec2 TrailingEdge(BodySpec b, Polyline? shape = null)
    {
        var le = LeadingEdge(b);
        return (shape ?? b.Build()).Points.MaxBy(p => Vec2.Dist(p, le));
    }

    /// <summary>
    /// Поставить элемент <paramref name="e"/> за элементом <paramref name="front"/>: угол <paramref name="angleDeg"/>,
    /// передняя кромка — на <paramref name="overlap"/> впереди задней кромки переднего элемента (вдоль оси x),
    /// по высоте — так, чтобы расстояние от задней кромки переднего элемента до контура было равно <paramref name="gap"/>
    /// (элемент — под кромкой).
    /// </summary>
    private static void Behind(BodySpec front, BodySpec e, double angleDeg, double gap, double overlap)
    {
        var te = TrailingEdge(front);
        double x = te.X - overlap;
        // со знаком: внутри контура — отрицательное
        double Signed(double y)
        {
            Place(e, new Vec2(x, y), angleDeg);
            var shape = e.Build();
            double d = Distance(shape, te);
            return shape.Contains(te) ? -d : d;
        }
        double hi = te.Y, lo = te.Y - 2 * e.Chord - 2 * gap;
        if (Signed(hi) >= gap) { Place(e, new Vec2(x, hi), angleDeg); return; } // щель позади кромки шире заданной
        if (Signed(lo) < gap) throw new InvalidOperationException($"Элемент «{e.Name}»: не удалось подобрать положение для зазора {gap:G3}");
        for (int it = 0; it < 60; it++)
        {
            double mid = 0.5 * (lo + hi);
            if (Signed(mid) < gap) hi = mid; else lo = mid;
        }
        Place(e, new Vec2(x, lo), angleDeg);
        // перекрытие могло завести элемент под нижнюю поверхность переднего: проверка пересечения контуров
        if (Clearance(front.Build(), e.Build()) < 0.5 * gap)
            throw new InvalidOperationException($"Элемент «{e.Name}» задевает «{front.Name}»: уменьшите перекрытие или увеличьте зазор");
    }

    /// <summary>
    /// Поставить предкрылок <paramref name="e"/> перед элементом <paramref name="main"/>: угол <paramref name="angleDeg"/>,
    /// задняя кромка — на <paramref name="overlap"/> позади передней кромки основного (вдоль оси x), над его верхней
    /// стороной на расстоянии <paramref name="gap"/> от контура.
    /// </summary>
    private static void InFront(BodySpec main, BodySpec e, double angleDeg, double gap, double overlap)
    {
        var mainShape = main.Build();
        var le = LeadingEdge(main);
        double x = le.X + overlap;
        // задняя кромка предкрылка относительно его передней кромки при заданном угле
        Place(e, Vec2.Zero, angleDeg);
        var teRel = TrailingEdge(e);
        void PutTe(double y) => Place(e, new Vec2(x, y) - teRel, angleDeg);
        double Signed(double y)
        {
            var te = new Vec2(x, y);
            double d = Distance(mainShape, te);
            return mainShape.Contains(te) ? -d : d;
        }
        double lo = le.Y - 2 * main.Chord, hi = le.Y + main.Chord + 2 * gap;
        // нижняя граница поиска — внутри контура или под ним: идём вверх от точки верхней стороны над x
        double top = mainShape.Points.Where(p => Math.Abs(p.X - x) < 0.05 * main.Chord).Select(p => p.Y).DefaultIfEmpty(le.Y).Max();
        lo = Math.Max(lo, Math.Min(top, le.Y));
        if (Signed(hi) < gap) throw new InvalidOperationException("Предкрылок: не удалось подобрать положение для зазора");
        if (Signed(lo) >= gap) { PutTe(lo); }
        else
        {
            for (int it = 0; it < 60; it++)
            {
                double mid = 0.5 * (lo + hi);
                if (Signed(mid) < gap) lo = mid; else hi = mid;
            }
            PutTe(hi);
        }
        if (Clearance(mainShape, e.Build()) < 0.5 * gap)
            throw new InvalidOperationException("Предкрылок задевает основной профиль: уменьшите перекрытие или угол отклонения, увеличьте зазор");
    }

    /// <summary>Наименьшее расстояние между контурами (отрицательное — контуры пересекаются).</summary>
    public static double Clearance(Polyline a, Polyline b)
    {
        double d = double.MaxValue;
        foreach (var p in b.Points) { if (a.Contains(p)) return -1; d = Math.Min(d, Distance(a, p)); }
        foreach (var p in a.Points) { if (b.Contains(p)) return -1; d = Math.Min(d, Distance(b, p)); }
        return d;
    }

    /// <summary>Расстояние от точки до замкнутого контура.</summary>
    public static double Distance(Polyline shape, Vec2 p)
    {
        double best = double.MaxValue;
        var pts = shape.Points;
        for (int i = 0; i < pts.Count; i++)
        {
            var a = pts[i]; var b = pts[(i + 1) % pts.Count];
            var ab = b - a;
            double t = ab.LengthSq > 0 ? Math.Clamp(Vec2.Dot(p - a, ab) / ab.LengthSq, 0, 1) : 0;
            best = Math.Min(best, Vec2.Dist(p, a + ab * t));
        }
        return best;
    }
}
