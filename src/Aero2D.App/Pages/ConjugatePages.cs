using Aero2D.Core.Case;
using Aero2D.Core.Conjugate;
using Aero2D.Core.Post;
using Aero2D.App.Views;
using Avalonia.Controls;

namespace Aero2D.App;

// Страницы «Постановка → Твёрдые тела» и «Результаты → Отчёты → Твёрдые тела» (сопряжённый теплообмен).
public partial class MainWindow
{
    /// <summary>Зона стенки, выбранная на странице твёрдых тел.</summary>
    private string? _solidZone;

    private void PageSolids(string tag)
    {
        TaskTitle.Text = "Твёрдые тела (сопряжённый теплообмен)";
        var s = _p.Setup;
        var walls = SolidCommands.WallZones(_p);
        Note("Сопряжённый теплообмен: внутри стенки решается уравнение теплопроводности (материал, источник тепла, полость с " +
             "заданной температурой или потоком), на поверхности тела температура и тепловой поток газа и тела совпадают. " +
             "Сетка тела строится по граням стенки сетки газа (треугольники, сгущение к поверхности).");
        if (walls.Count == 0)
        {
            Note("Нет стенок: постройте сетку (зоны стенок задаются граничными условиями).", false).Res(TextBlock.ForegroundProperty, "A2DErrorText");
            return;
        }
        if (_solidZone == null || !walls.Contains(_solidZone)) _solidZone = s.Solids.FirstOrDefault(z => walls.Contains(z.Zone))?.Zone ?? walls[0];
        var g = NewGrid();
        Combo(g, "Стенка", walls, walls.IndexOf(_solidZone), i => { _solidZone = walls[i]; ShowPage(tag); });
        var z = s.Solids.FirstOrDefault(x => x.Zone == _solidZone);
        if (z == null)
        {
            Note($"В стенке «{_solidZone}» твёрдого тела нет: стенка считается по своему граничному условию.");
            Row().Children.Add(MakeButton("Добавить твёрдое тело", () =>
            {
                SolidCommands.Enable(_p, _solidZone, true);
                Log(ConjugateReports.Settings(s.Solids.First(x => x.Zone == _solidZone)));
                SetupChanged(); BuildOutline(); ShowPage(tag);
            }, true));
            OtherSolids(s, walls);
            return;
        }
        g.AddObject(z, "Enabled");
        if (z.Enabled)
        {
            g.AddObject(z, "Material");
            if (z.Material == SolidMaterial.Custom) g.AddObject(z, "Conductivity");
            g.AddObject(z, "HeatSource", "Cavity");
            if (z.Cavity)
            {
                g.AddObject(z, "CavityRadius", "CavityCenter", "CavityCondition");
                g.AddObject(z, z.CavityCondition == CavityCondition.Temperature ? "CavityTemperature" : "CavityHeatFlux");
            }
            g.AddObject(z, "CellSize");
        }
        g.Changed += name =>
        {
            if (name == "Enabled" && z.Enabled) SolidCommands.Enable(_p, z.Zone, true); // включает уравнение энергии
            if (name is "Material" or "Enabled" or "Cavity" or "CavityCondition") BuildOutline();
            _solidPreview = null;
            SetupChanged(); ShowPage(tag);
        };
        Note(ConjugateReports.Settings(z), false);
        if (z.Enabled)
        {
            var err = s.Validate().Where(e => e.Contains("Сопряжённый", StringComparison.Ordinal) || e.Contains("Твёрдое тело", StringComparison.Ordinal)).ToList();
            if (err.Count > 0) Note("Требуется: " + string.Join("; ", err) + ".", false).Res(TextBlock.ForegroundProperty, "A2DErrorText");
        }
        var r = Row();
        r.Children.Add(MakeButton("Сетка тела", PreviewSolidMesh));
        r.Children.Add(MakeButton("Отчёт", () => SelectPage("solids-report")));
        r.Children.Add(MakeButton("Удалить тело", () =>
        {
            s.Solids.Remove(z); _solidPreview = null;
            Log($"Твёрдое тело в стенке «{z.Zone}» удалено.");
            SetupChanged(); BuildOutline(); ShowPage(tag);
        }));
        OtherSolids(s, walls);
        Note("Связь газа и тела — итерационная: перед каждой итерацией газа решается задача теплопроводности в теле по " +
             "текущей температуре газа у стенки, затем газу задаётся поток с тела. Поле скорости сходится раньше теплового " +
             "баланса; следите за строкой «баланс» в отчёте. Температура тела не сохраняется в проекте: после загрузки она " +
             "устанавливается заново за несколько сотен итераций.");
    }

    /// <summary>Тела в других стенках (одной строкой каждое).</summary>
    private void OtherSolids(Core.Solvers.FlowSetup s, List<string> walls)
    {
        var other = s.Solids.Where(x => x.Zone != _solidZone).ToList();
        if (other.Count == 0) return;
        Header("Другие тела");
        foreach (var o in other)
            Note(ConjugateReports.Settings(o) + (walls.Contains(o.Zone) ? "" : " — нет такой стенки"), walls.Contains(o.Zone));
    }

    /// <summary>Построить сетки включённых тел и показать их вместе с сеткой газа.</summary>
    private void PreviewSolidMesh()
    {
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return; }
        var list = new List<Core.Mesh.Mesh2D>();
        foreach (var z in _p.Setup.Solids.Where(x => x.Enabled))
        {
            try
            {
                var sm = SolidMesher.Build(_p.Mesh, z);
                list.Add(sm.Mesh);
                Log(string.Create(Ci, $"Сетка тела «{z.Zone}»: {sm.Mesh.CellCount} ячеек, {sm.Mesh.NodeCount} узлов, граней на стенке {sm.FluidFace.Length}."));
            }
            catch (Exception ex) { Log($"Твёрдое тело «{z.Zone}»: {ex.Message}"); }
        }
        if (list.Count == 0) { Log("Нет включённых твёрдых тел."); return; }
        _solidPreview = (_p.Mesh, list);
        ShowMesh();
    }

    private void PageSolidsReport(string tag)
    {
        TaskTitle.Text = "Твёрдые тела: температура и баланс";
        var s = _p.Setup;
        if (!s.Solids.Any(z => z.Enabled))
        {
            Note("Твёрдых тел нет: добавьте тело на странице «Постановка → Твёрдые тела» или командой solid on.");
            Row().Children.Add(MakeButton("Твёрдые тела", () => SelectPage("solids")));
            return;
        }
        if (_p.Solver is { } sv && ConjugateReports.Results(sv) is { } rep) Report(rep);
        else
        {
            foreach (var z in s.Solids) Note(ConjugateReports.Settings(z), false);
            Note("Нет расчёта: постройте сетку и выполните расчёт (F5) — тела решаются вместе с газом.");
        }
        var r = Row();
        r.Children.Add(MakeButton("Температура", () => { _customField = null; _field = FieldKind.Temperature; _gfx = Gfx.Contours; ShowResults(); }));
        r.Children.Add(MakeButton("Сетка тела", PreviewSolidMesh));
        if (_p.Solver?.Conjugate != null) r.Children.Add(MakeButton("Экспорт CSV…", () => Export("solid")));
        r.Children.Add(MakeButton("Параметры", () => SelectPage("solids")));
    }
}
