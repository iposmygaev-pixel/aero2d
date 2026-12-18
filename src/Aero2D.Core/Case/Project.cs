using System.Text.Json;
using System.Text.Json.Serialization;
using Aero2D.Core.Design;
using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Case;

public enum BodySource { Naca, Points, Circle, Ellipse, Cst, Parsec }

public enum MeshKind { OGrid, CGrid, Triangular, Hybrid, Channel, Imported }

/// <summary>Описание тела (геометрия задаётся параметрически или точками).</summary>
public sealed class BodySpec
{
    public string Name { get; set; } = "profile";
    public string Zone { get; set; } = "wall";
    public BodySource Source { get; set; } = BodySource.Naca;
    public string NacaCode { get; set; } = "0012";
    public int PointsPerSide { get; set; } = 150;
    /// <summary>Координаты для импортированного контура.</summary>
    public List<Vec2> Points { get; set; } = new();
    /// <summary>Параметры профиля CST (Кульфан).</summary>
    public CstParams Cst { get; set; } = new();
    /// <summary>Параметры профиля PARSEC.</summary>
    public ParsecParams Parsec { get; set; } = new();
    /// <summary>Хорда / диаметр, м.</summary>
    public double Chord { get; set; } = 1;
    /// <summary>Отношение осей эллипса (b/a).</summary>
    public double AspectRatio { get; set; } = 0.5;
    /// <summary>Установочный угол (поворот вокруг 1/4 хорды, + нос вверх), градусы.</summary>
    public double AngleDeg { get; set; } = 0;
    public double OffsetX { get; set; } = 0;
    public double OffsetY { get; set; } = 0;

    /// <summary>Контур до масштабирования, поворота и смещения (хорда порядка 1).</summary>
    public Polyline BaseShape()
    {
        Polyline baseShape = Source switch
        {
            BodySource.Naca => Airfoils.Naca(NacaCode, PointsPerSide),
            BodySource.Points => new Polyline(Points, true, Name),
            BodySource.Circle => Polyline.Circle(new Vec2(0.5, 0), 0.5, 2 * PointsPerSide, Name),
            BodySource.Ellipse => Polyline.Ellipse(new Vec2(0.5, 0), 0.5, 0.5 * AspectRatio, 2 * PointsPerSide, Name),
            BodySource.Cst => Parametric.Cst(Cst, PointsPerSide),
            BodySource.Parsec => Parametric.Parsec(Parsec, PointsPerSide),
            _ => throw new NotSupportedException(),
        };
        if (baseShape.Points.Count < 3) throw new InvalidOperationException($"Тело «{Name}»: недостаточно точек контура");
        return baseShape.SignedArea < 0 ? baseShape.Reversed() : baseShape;
    }

    /// <summary>
    /// Заменить контур профилем CST, подогнанным по текущему (степень <paramref name="order"/>): хорда, угол и
    /// смещение сохраняются.
    /// </summary>
    public void ConvertToCst(int order = 8)
    {
        var (le0, te0) = Parametric.ChordLine(Build());
        Cst = Parametric.FitCst(BaseShape(), order);
        Source = BodySource.Cst;
        // CST отсчитывает хорду от носка до кромки, тело — по габариту: носок и кромка возвращаются на прежние места
        var (le1, te1) = Parametric.ChordLine(Build());
        Chord *= Vec2.Dist(le0, te0) / Vec2.Dist(le1, te1);
        double rot = Math.Atan2(te0.Y - le0.Y, te0.X - le0.X) - Math.Atan2(te1.Y - le1.Y, te1.X - le1.X);
        AngleDeg -= rot * 180 / Math.PI;
        var (le2, _) = Parametric.ChordLine(Build());
        OffsetX += le0.X - le2.X; OffsetY += le0.Y - le2.Y;
    }

    /// <summary>
    /// Задать контур точками в координатах области (после правки мышью): тело становится контуром из точек,
    /// хорда, смещение и угол подбираются так, чтобы <see cref="Build"/> вернул эти точки без изменений.
    /// </summary>
    public void SetWorldContour(IReadOnlyList<Vec2> world)
    {
        if (world.Count < 3) throw new ArgumentException($"Тело «{Name}»: недостаточно точек контура");
        double mnX = world.Min(p => p.X), mxX = world.Max(p => p.X);
        Source = BodySource.Points;
        Points = world.ToList();
        Chord = Math.Max(mxX - mnX, 1e-12);
        AngleDeg = 0; OffsetX = mnX; OffsetY = 0;
    }

    public Polyline Build()
    {
        var baseShape = BaseShape();
        // нормировать хорду базовой формы к 1 (для импортированных контуров)
        var (mn, mx) = baseShape.Bounds();
        double c0 = Math.Max(mx.X - mn.X, 1e-12);
        var pivot = new Vec2(mn.X + 0.25 * c0, 0);
        double k = Chord / c0, ang = -AngleDeg * Math.PI / 180;
        // передняя кромка базовой формы -> (OffsetX, OffsetY); поворот вокруг 1/4 хорды
        var le = new Vec2(mn.X, 0);
        var shift = new Vec2(OffsetX, OffsetY) - (pivot + (le - pivot) * k);
        var res = new Polyline(baseShape.Points.Select(p => pivot + ((p - pivot) * k).Rotate(ang) + shift), true, Name);
        return res;
    }
}

/// <summary>Канал (внутренняя задача) с необязательным бугорком на нижней стенке.</summary>
public sealed class ChannelSpec
{
    public double Length { get; set; } = 3;
    public double Height { get; set; } = 1;
    public int Nx { get; set; } = 150;
    public int Ny { get; set; } = 50;
    /// <summary>Коэффициент сгущения к нижней стенке (1 — равномерно).</summary>
    public double WallGrowth { get; set; } = 1.0;
    /// <summary>Высота бугорка (доля высоты канала; 0 — без бугорка).</summary>
    public double BumpHeight { get; set; } = 0.1;
    public double BumpStart { get; set; } = 1;
    public double BumpEnd { get; set; } = 2;
    /// <summary>Замкнутая каверна: зоны left-wall, right-wall, bottom-wall и lid (подвижная крышка).</summary>
    public bool Cavity { get; set; } = false;
    /// <summary>
    /// Сгущение сетки каверны ко всем четырём стенкам (tanh), параметр δ: 0 — равномерно, 3 — шаг у стенки в ~3.3 раза
    /// меньше среднего (пограничные слои естественной конвекции).
    /// </summary>
    public double CavityClustering { get; set; } = 0;
}

/// <summary>Проект: геометрия, сетка, постановка, результаты (аналог case + data).</summary>
public sealed class Project
{
    public string Name { get; set; } = "Новый проект";
    public List<BodySpec> Bodies { get; set; } = new() { new BodySpec() };
    /// <summary>Профиль со щелевым закрылком: при выбранном виде тела строятся по его параметрам.</summary>
    public HighLiftSpec HighLift { get; set; } = new();
    /// <summary>Решётка профилей: область — межлопаточный канал с периодическими границами (треугольная или гибридная сетка).</summary>
    public CascadeSpec Cascade { get; set; } = new();
    public MeshKind MeshKind { get; set; } = MeshKind.CGrid;
    public StructuredMeshSettings Structured { get; set; } = new();
    public UnstructuredMeshSettings Unstructured { get; set; } = new();
    public ChannelSpec Channel { get; set; } = new();
    /// <summary>Импорт внешней сетки (Gmsh, Plot3D).</summary>
    public MeshImportSettings Import { get; set; } = new();
    public AdaptSettings Adaptation { get; set; } = new();
    public FlowSetup Setup { get; set; } = DefaultSetup();
    public PanelSettings Panel { get; set; } = new();
    public int IterationsToRun { get; set; } = 500;
    public PolarSettings PolarSettings { get; set; } = new();
    /// <summary>Результат последнего расчёта поляры (сохраняется в проекте).</summary>
    public List<PolarPoint> Polar { get; set; } = new();
    /// <summary>Экспериментальные точки для наложения на графики.</summary>
    public List<ExperimentCurve> Experiments { get; set; } = new();
    /// <summary>Серия расчётов по параметру: настройки и результат последней серии.</summary>
    public SeriesSettings Series { get; set; } = new();
    public List<SeriesPoint> SeriesResult { get; set; } = new();
    public SeriesParameter SeriesResultParameter { get; set; }
    /// <summary>Оптимизация формы: настройки (сохраняются) и результат последнего запуска (только в сеансе).</summary>
    public OptimizationSettings OptimizationSettings { get; set; } = new();
    [JsonIgnore] public OptimizationResult? Optimization { get; set; }
    /// <summary>Параметры оптимизации механизации (углы, зазоры, перекрытия).</summary>
    public HighLiftOptimizationSettings HighLiftOptimizationSettings { get; set; } = new();
    [JsonIgnore] public HighLiftOptimizationResult? HighLiftOptimization { get; set; }
    /// <summary>Последняя карта чувствительности (сопряжённый метод), только в сеансе.</summary>
    [JsonIgnore] public SurfaceSensitivity? Sensitivity { get; set; }
    /// <summary>Целевая функция для карты чувствительности.</summary>
    public DesignObjective SensitivityObjective { get; set; } = DesignObjective.Drag;

    [JsonIgnore] public Mesh2D? Mesh { get; set; }
    [JsonIgnore] public FvSolver? Solver { get; set; }
    [JsonIgnore] public PanelResult? PanelResult { get; set; }
    /// <summary>Последний расчёт панельным методом решётки (углы, поворот потока), только в сеансе.</summary>
    [JsonIgnore] public CascadePanelResult? CascadePanelResult { get; set; }

    /// <summary>Характеристики решётки по текущему решению (null — не решётка или нет решения).</summary>
    public Post.CascadeReport? CascadeReport()
    {
        if (!IsCascade || Solver == null || Mesh == null || Solver.Mesh != Mesh || !Mesh.IsPeriodic || Bodies.Count == 0) return null;
        var (le, te) = Parametric.ChordLine(Bodies[0].Build());
        return Post.CascadeReport.Compute(Solver, Cascade.Pitch, Vec2.Dist(le, te), CascadeSpec.InletZone, CascadeSpec.OutletZone);
    }

    public static FlowSetup DefaultSetup()
    {
        var s = new FlowSetup { Solver = SolverKind.DensityBased, Viscous = ViscousModel.Inviscid };
        s.Boundaries.Add(new BoundaryCondition { Zone = "farfield", Type = BcType.PressureFarfield, Mach = 0.5, FlowAngleDeg = 2 });
        s.Boundaries.Add(new BoundaryCondition { Zone = "outlet", Type = BcType.PressureFarfield, Mach = 0.5, FlowAngleDeg = 2 });
        s.Boundaries.Add(new BoundaryCondition { Zone = "wall", Type = BcType.Wall });
        s.Controls.Cfl = 5; s.Controls.CflMax = 200; s.Controls.CflRamp = 1.2; s.Controls.FirstOrderIterations = 20;
        s.Methods.VenkatK = 20;
        return s;
    }

    public IEnumerable<Polyline> BuildBodies() => Bodies.Select(b => b.Build());

    /// <summary>Расчёт решётки профилей (область — межлопаточный канал).</summary>
    [JsonIgnore] public bool IsCascade => Cascade.Enabled && MeshKind is MeshKind.Triangular or MeshKind.Hybrid;

    /// <summary>
    /// Включить или выключить решётку. При включении структурированная сетка заменяется треугольной, а входу и выходу
    /// канала назначаются условия по набегающему потоку (первое дальнее поле или вход): вход — скорость, угол и температура
    /// (скорость — по числу Маха, если задано оно), выход — статическое давление, равное опорному. Уже настроенные зоны входа и выхода
    /// не меняются. Сетка и решение сбрасываются.
    /// </summary>
    public void EnableCascade(bool on)
    {
        if (Cascade.Enabled == on) return;
        Cascade.Enabled = on;
        Mesh = null; Solver = null; PanelResult = null; CascadePanelResult = null;
        if (!on) return;
        if (MeshKind is not (MeshKind.Triangular or MeshKind.Hybrid)) MeshKind = MeshKind.Triangular;
        var src = Setup.Boundaries.FirstOrDefault(b => b.Type == BcType.PressureFarfield)
               ?? Setup.Boundaries.FirstOrDefault(b => b.Type is BcType.VelocityInlet or BcType.PressureInlet or BcType.MassFlowInlet);
        var inl = Setup.Bc(CascadeSpec.InletZone);
        if (inl == null || inl.Type is not (BcType.VelocityInlet or BcType.PressureInlet or BcType.MassFlowInlet))
        {
            Setup.Boundaries.Remove(inl!);
            inl = new BoundaryCondition { Zone = CascadeSpec.InletZone, Type = BcType.VelocityInlet };
            if (src != null)
            {
                inl.Temperature = src.Temperature; inl.Pressure = src.Pressure; inl.FlowAngleDeg = src.FlowAngleDeg;
                inl.TurbIntensity = src.TurbIntensity; inl.TurbViscosityRatio = src.TurbViscosityRatio;
                inl.Velocity = src.Type == BcType.PressureFarfield && Setup.Solver == SolverKind.DensityBased
                    ? src.Mach * Math.Sqrt(Setup.Material.Gamma * Setup.Material.R * src.Temperature) : src.Velocity;
            }
            Setup.Boundaries.Add(inl);
        }
        var outl = Setup.Bc(CascadeSpec.OutletZone);
        if (outl == null || outl.Type != BcType.PressureOutlet)
        {
            Setup.Boundaries.Remove(outl!);
            // давление выхода — то же, что опорное (давление условия входа): Cp отсчитывается от давления за решёткой
            outl = new BoundaryCondition { Zone = CascadeSpec.OutletZone, Type = BcType.PressureOutlet, Pressure = inl.Pressure, Temperature = inl.Temperature };
            Setup.Boundaries.Add(outl);
        }
    }

    public Mesh2D BuildMesh()
    {
        if (Setup.Axisymmetric && IsCascade) throw new InvalidOperationException("Решётка профилей несовместима с осесимметричной постановкой");
        var m = BuildPlanarMesh();
        // осесимметричная задача: остаётся полуплоскость y ≥ 0, грани на оси — зона «axis» (условие симметрии)
        return Setup.Axisymmetric && MeshKind != MeshKind.Imported ? AxisCut.Cut(m) : m;
    }

    /// <summary>Сетка без учёта осесимметричной постановки (полная плоскость).</summary>
    public Mesh2D BuildPlanarMesh()
    {
        switch (MeshKind)
        {
            case MeshKind.OGrid:
            case MeshKind.CGrid:
            {
                if (Cascade.Enabled) throw new InvalidOperationException("Решётка профилей строится треугольной или гибридной сеткой: выберите её на странице «Сетка».");
                if (Bodies.Count != 1) throw new InvalidOperationException("Структурированные O/C-сетки строятся для одного тела. Для нескольких тел используйте треугольную или гибридную сетку.");
                Structured.WallZone = Bodies[0].Zone;
                var body = Bodies[0].Build();
                // Расстояния заданы в хордах — пересчёт в метры
                var st = Clone(Structured);
                st.FarfieldDistance *= Bodies[0].Chord; st.WakeLength *= Bodies[0].Chord; st.FirstCellHeight *= Bodies[0].Chord;
                return MeshKind == MeshKind.OGrid ? StructuredGenerator.OGrid(body, st) : StructuredGenerator.CGrid(body, st);
            }
            case MeshKind.Triangular:
            case MeshKind.Hybrid:
            {
                var u = Clone(Unstructured);
                u.PrismLayers = MeshKind == MeshKind.Hybrid;
                if (u.PrismLayers && u.TargetYPlus > 0 && Bodies.Count > 0)
                {
                    UpdateReference();
                    var rf = Setup.Reference;
                    double mu = Setup.Material.Mu(rf.Pressure / (rf.Density * Setup.Material.R));
                    u.FirstLayerHeight = YPlus.FirstLayerHeight(u.TargetYPlus, rf.Velocity, rf.Density, mu, Bodies[0].Chord);
                }
                var defs = Bodies.Select(b => new BodyDef { Shape = b.Build(), Zone = b.Zone }).ToList();
                return Cascade.Enabled ? CascadeGenerator.Generate(defs, u, Cascade) : UnstructuredGenerator.Generate(defs, u);
            }
            case MeshKind.Imported:
            {
                var m = MeshImport.Load(Import);
                var pairs = MeshImportSettings.ParsePeriodic(Import.Periodic);
                return pairs.Count > 0 ? m.WithPeriodic(pairs) : m;
            }
            case MeshKind.Channel:
            {
                var c = Channel;
                double bh = c.BumpHeight * c.Height, x0 = c.BumpStart, x1 = c.BumpEnd;
                Func<double, double>? bump = bh > 0 && x1 > x0
                    ? x => x <= x0 || x >= x1 ? 0 : bh * Math.Sin(Math.PI * (x - x0) / (x1 - x0)) * Math.Sin(Math.PI * (x - x0) / (x1 - x0))
                    : null;
                if (c.Cavity)
                    return StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(c.Length, c.Height), c.Nx, c.Ny, c.WallGrowth,
                        "left-wall", "right-wall", "bottom-wall", "lid", bump, Math.Max(c.CavityClustering, 0));
                // в осесимметричной задаче нижняя сторона канала — ось трубы
                return StructuredGenerator.Rectangle(new Vec2(0, 0), new Vec2(c.Length, c.Height), c.Nx, c.Ny, c.WallGrowth,
                    "inlet", "outlet", Setup.Axisymmetric ? AxisCut.AxisZone : "bottom-wall", "top-wall", bump);
            }
        }
        throw new NotSupportedException();
    }

    /// <summary>Построить сетку, дополнить граничные условия для её зон и обновить опорные величины.</summary>
    public Mesh2D PrepareMesh()
    {
        Mesh = BuildMesh();
        SyncBoundaries();
        UpdateReference();
        return Mesh;
    }

    private static T Clone<T>(T o) => JsonSerializer.Deserialize<T>(JsonSerializer.Serialize(o, CaseIO.Options), CaseIO.Options)!;

    /// <summary>Дополнить ГУ для зон новой сетки (существующие сохраняются).</summary>
    public void SyncBoundaries()
    {
        if (Mesh == null) return;
        var zones = Mesh.Zones.Select(z => z.Name).ToList();
        Setup.AutoAssign(zones);
        var ff = Setup.Boundaries.FirstOrDefault(b => b.Type == BcType.PressureFarfield);
        if (ff == null) return;
        foreach (var b in Setup.Boundaries.Where(b => zones.Contains(b.Zone) && b.Type == BcType.PressureFarfield && b != ff))
        { b.Mach = ff.Mach; b.Velocity = ff.Velocity; b.FlowAngleDeg = ff.FlowAngleDeg; b.Pressure = ff.Pressure; b.Temperature = ff.Temperature; b.TurbViscosityRatio = ff.TurbViscosityRatio; b.TurbIntensity = ff.TurbIntensity; }
    }

    /// <summary>Опорные величины: по первому дальнему полю/входу (в решётке — по входу канала), длина — хорда первого тела.</summary>
    public void UpdateReference()
    {
        // в решётке — по входу канала (дальнее поле исходной постановки в сетке решётки не участвует)
        var src = (IsCascade ? Setup.Bc(CascadeSpec.InletZone) : null)
               ?? Setup.Boundaries.FirstOrDefault(b => b.Type == BcType.PressureFarfield)
               ?? Setup.Boundaries.FirstOrDefault(b => b.Type is BcType.VelocityInlet or BcType.SupersonicInlet or BcType.PressureInlet or BcType.MassFlowInlet);
        if (src != null) Setup.ComputeReferenceFrom(src);
        if (MeshKind == MeshKind.Imported)
        {
            // Опорная длина — размах самой длинной стенки по x
            var m = Mesh;
            var wall = m?.Zones.Where(z => Setup.Bc(z.Name)?.Type == BcType.Wall)
                .Select(z => m.ZoneFaces(z.Id).ToList()).Where(l => l.Count > 0)
                .Select(l => (Min: l.Min(f => Math.Min(m.Nodes[m.FaceN0[f]].X, m.Nodes[m.FaceN1[f]].X)),
                              Max: l.Max(f => Math.Max(m.Nodes[m.FaceN0[f]].X, m.Nodes[m.FaceN1[f]].X)), Y: l.Average(f => m.FaceCenter[f].Y)))
                .OrderByDescending(t => t.Max - t.Min).FirstOrDefault();
            if (m != null && wall is { } w && w.Max > w.Min)
            {
                double c = w.Max - w.Min;
                Setup.Reference.Length = c; Setup.Reference.Area = c;
                Setup.Reference.MomentCenter = new Vec2(w.Min + 0.25 * c, w.Y);
            }
        }
        else if (MeshKind != MeshKind.Channel && HighLift.Enabled && Bodies.Any(b => b.Name == "main"))
        {
            // механизация: опорная хорда — хорда основного профиля, момент — относительно её 1/4 (ось поворота системы)
            double c = HighLift.Chord;
            Setup.Reference.Length = c; Setup.Reference.Area = c;
            Setup.Reference.MomentCenter = new Vec2(0.25 * c, 0);
        }
        else if (MeshKind != MeshKind.Channel && Bodies.Count > 0)
        {
            Setup.Reference.Length = Bodies[0].Chord;
            Setup.Reference.Area = Bodies[0].Chord;
            Setup.Reference.MomentCenter = new Vec2(Bodies[0].OffsetX + 0.25 * Bodies[0].Chord, Bodies[0].OffsetY);
        }
        if (Setup.Axisymmetric && MeshKind != MeshKind.Channel && MeshKind != MeshKind.Imported && Bodies.Count > 0)
        {
            // тело вращения: опорная площадь — площадь миделя π·r²
            double r = Bodies[0].Build().Points.Max(p => Math.Abs(p.Y));
            if (r > 0) Setup.Reference.Area = Math.PI * r * r;
        }
    }
}

/// <summary>Сохранение/загрузка проекта вместе с сеткой и полем решения (один файл JSON *.a2d).</summary>
public static class CaseIO
{
    public static readonly JsonSerializerOptions Options = new()
    {
        WriteIndented = true,
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
        Converters = { new JsonStringEnumConverter() },
    };

    private sealed class MeshDto
    {
        public double[] Xy { get; set; } = Array.Empty<double>();
        public int[][] Cells { get; set; } = Array.Empty<int[]>();
        /// <summary>Граничные рёбра: n0, n1, индекс зоны.</summary>
        public int[] Boundary { get; set; } = Array.Empty<int>();
        public string[] Zones { get; set; } = Array.Empty<string>();
        /// <summary>Уровни адаптации ячеек (если сетка адаптирована).</summary>
        public int[]? Levels { get; set; }
        /// <summary>История адаптации для огрубления: число узлов исходной сетки, семьи ячеек, семьи [родитель, детей, углы…].</summary>
        public int OriginalNodes { get; set; }
        public int[]? CellFamily { get; set; }
        public int[][]? Families { get; set; }
        /// <summary>Периодические пары зон «A:B» (их грани записаны в Boundary с обеих сторон).</summary>
        public string[]? Periodic { get; set; }
    }

    private sealed class FileDto
    {
        public string Format { get; set; } = "Aero2D-1";
        public Project Project { get; set; } = new();
        public MeshDto? Mesh { get; set; }
        public double[]? Data { get; set; }
        public int Iteration { get; set; }
    }

    public static void Save(string path, Project p)
    {
        var dto = new FileDto { Project = p };
        if (p.Mesh is { } m)
        {
            var edges = m.BoundaryZoneEdges();
            var md = new MeshDto
            {
                Xy = m.Nodes.SelectMany(v => new[] { v.X, v.Y }).ToArray(),
                Cells = m.Cells,
                Zones = edges.Select(z => z.Zone).ToArray(),
                Periodic = m.IsPeriodic ? m.Periodic.Select(pp => pp.ZoneA + ":" + pp.ZoneB).ToArray() : null,
                Levels = m.CellLevel,
                OriginalNodes = m.History?.OriginalNodeCount ?? 0,
                CellFamily = m.History?.CellFamily,
                Families = m.History?.FamiliesToArrays(),
            };
            var b = new List<int>();
            for (int z = 0; z < edges.Count; z++) foreach (var (n0, n1) in edges[z].Edges) { b.Add(n0); b.Add(n1); b.Add(z); }
            md.Boundary = b.ToArray();
            dto.Mesh = md;
            if (p.Solver != null && p.Solver.Mesh == m) { dto.Data = p.Solver.ExportState(); dto.Iteration = p.Solver.Iteration; }
        }
        File.WriteAllText(path, JsonSerializer.Serialize(dto, Options));
    }

    public static Project Load(string path)
    {
        var dto = JsonSerializer.Deserialize<FileDto>(File.ReadAllText(path), Options) ?? throw new InvalidDataException("Пустой файл");
        var p = dto.Project;
        if (dto.Mesh is { } md)
        {
            var nodes = new List<Vec2>();
            for (int i = 0; i + 1 < md.Xy.Length; i += 2) nodes.Add(new Vec2(md.Xy[i], md.Xy[i + 1]));
            var tags = EdgeKey.Map<string>();
            for (int i = 0; i + 2 < md.Boundary.Length; i += 3) tags[DelaunayMesher.Key(md.Boundary[i], md.Boundary[i + 1])] = md.Zones[md.Boundary[i + 2]];
            p.Mesh = new Mesh2D(nodes, md.Cells, (a, b) => tags.TryGetValue(DelaunayMesher.Key(a, b), out var z) ? z : null);
            if (md.Periodic is { Length: > 0 } per) p.Mesh = p.Mesh.WithPeriodic(MeshImportSettings.ParsePeriodic(string.Join(",", per)));
            if (md.Levels is { } lv && lv.Length == p.Mesh.CellCount) p.Mesh.CellLevel = lv;
            if (p.Mesh.CellLevel != null && md.OriginalNodes > 0 && md.OriginalNodes <= p.Mesh.NodeCount)
                p.Mesh.History = RefinementHistory.FromArrays(md.OriginalNodes, md.CellFamily, md.Families, p.Mesh.CellCount);
            if (dto.Data != null)
            {
                var s = new FvSolver(p.Mesh, p.Setup);
                if (dto.Data.Length == s.W.Length) { s.ImportState(dto.Data, dto.Iteration); p.Solver = s; }
            }
        }
        return p;
    }
}
