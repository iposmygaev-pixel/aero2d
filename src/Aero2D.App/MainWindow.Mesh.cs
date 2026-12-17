using System.Diagnostics;
using Aero2D.Core.Case;
using Aero2D.Core.Mesh;
using Aero2D.Core.Post;
using Aero2D.Core.Solvers;

namespace Aero2D.App;

// Сетка: построение, проверка, импорт и экспорт, адаптация.
public partial class MainWindow
{
    private async Task ImportMeshDialog()
    {
        if (_busy) return;
        if (await Dialogs.OpenAsync("Импорт сетки", "Сетки Gmsh, SU2, CGNS и Plot3D", "*.msh", "*.su2", "*.cgns", "*.x", "*.xyz", "*.p3d", "*.grd", "*.g", "*.fmt", "*.p2d") is { } path)
            await ImportMesh(path);
    }

    /// <summary>Переключить проект на импортированную сетку и прочитать файл.</summary>
    private async Task ImportMesh(string path)
    {
        _p.MeshKind = MeshKind.Imported;
        _p.Import.Path = path;
        var fmt = MeshImport.Detect(path);
        // В Plot3D нет имён границ — по умолчанию зоны по контурам
        if (_p.Import.Format == MeshFileFormat.Auto)
            _p.Import.Naming = fmt == MeshFileFormat.Plot3D ? ZoneNaming.ByLoops : ZoneNaming.FromFile;
        CommitHistory();
        SyncRibbon();
        await BuildMesh();
        if (_p.Mesh != null) { BuildOutline(); SelectPage("zones"); Graphics.Fit(); }
    }

    /// <summary>Ячейки, которые будут измельчены при текущих параметрах адаптации.</summary>
    /// <summary>Есть сетка и (если критерий его требует) решение на ней; иначе — сообщение в консоль.</summary>
    private bool CanAdapt(out Mesh2D mesh, out FvSolver? solver)
    {
        mesh = _p.Mesh!; solver = null;
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return false; }
        solver = _p.Solver != null && _p.Solver.Mesh == mesh ? _p.Solver : null;
        if (Adaptation.NeedsSolution(_p.Adaptation.Criterion) && solver == null) { Log("Для этого критерия нужно решение: выполните расчёт."); return false; }
        return true;
    }

    private async Task MarkAdaptCells()
    {
        if (_busy) return;
        if (!CanAdapt(out var m, out var s)) return;
        var mark = await Task.Run(() => Adaptation.Mark(m, Adaptation.Indicator(m, s, _p.Adaptation), _p.Adaptation));
        ShowMesh();
        Graphics.HighlightCells = mark; Graphics.Refresh();
        Log($"Отмечено для измельчения: {mark.Count(x => x)} из {m.CellCount} ячеек (без учёта баланса 2:1).");
    }

    private async Task AdaptMesh()
    {
        if (_busy || !CanAdapt(out _, out _)) return;
        if (_setupChanged && _p.Solver != null) Log("Постановка изменена — решение переносится как есть, новые параметры применятся при запуске.");
        SetBusy(true, "Адаптация сетки…");
        var sw = Stopwatch.StartNew();
        try
        {
            int it = _p.Solver?.Iteration ?? 0;
            var rep = await Task.Run(() => Adaptation.Adapt(_p));
            var m = _p.Mesh!;
            _quality = await Task.Run(() => MeshQuality.Analyze(m));
            if (_p.Solver != null) { _itOffset += it; _eqNames = _p.Solver.EquationNames; }
            else ResetHistory();
            Graphics.SetMesh(null);
            BuildOutline();
            UpdateMeshStatus();
            if (_p.Solver != null && _gfx is Gfx.Contours or Gfx.Vectors) ShowResults(); else ShowMesh();
            Log(rep + $" ({sw.Elapsed.TotalSeconds:F1} с).");
            Log(string.Create(Ci, $"Качество: мин. ортогональное {_quality.MinOrthogonalQuality:F3}, многоугольных ячеек (висячие узлы) {m.CellCount - m.CountCells(3) - m.CountCells(4)}."));
            SetStatus("Сетка адаптирована");
            if (_currentPage is "adapt" or "mesh" or "mesh-quality") ShowPage(_currentPage);
        }
        finally { SetBusy(false); }
    }

    /// <summary>Вернуть исходную сетку: огрубить все семьи адаптации, решение переносится средним по площади.</summary>
    private async Task UnrefineMesh()
    {
        if (_busy) return;
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return; }
        if (_p.Mesh.History == null)
        {
            Log(_p.Mesh.CellLevel is { Length: > 0 }
                ? "У сетки нет истории адаптации (проект сохранён прежней версией) — чтобы вернуться к исходной сетке, постройте её заново (F5)."
                : "Сетка не адаптировалась.");
            return;
        }
        SetBusy(true, "Огрубление сетки…");
        try
        {
            int it = _p.Solver?.Iteration ?? 0, before = _p.Mesh.CellCount;
            int merged = await Task.Run(() => Adaptation.Unrefine(_p));
            var m = _p.Mesh!;
            _quality = await Task.Run(() => MeshQuality.Analyze(m));
            if (_p.Solver != null) { _itOffset += it; _eqNames = _p.Solver.EquationNames; }
            else ResetHistory();
            Graphics.SetMesh(null);
            BuildOutline();
            UpdateMeshStatus();
            if (_p.Solver != null && _gfx is Gfx.Contours or Gfx.Vectors) ShowResults(); else ShowMesh();
            Log(merged > 0 ? $"Исходная сетка восстановлена: слито {merged} групп ячеек, ячеек {before} → {m.CellCount}" + (_p.Solver != null ? "; решение перенесено." : ".")
                : "Огрублять нечего: сетка не измельчалась.");
            SetStatus("Исходная сетка");
            if (_currentPage is "adapt" or "mesh" or "mesh-quality") ShowPage(_currentPage);
        }
        finally { SetBusy(false); }
    }

    private async Task BuildMesh()
    {
        if (_busy) return;
        if (_p.Solver != null) Log("Перестроение сетки сбросит текущее решение.");
        SetBusy(true, "Построение сетки…");
        Log($"Построение сетки: {Aero2D.App.Services.Labels.Enum(_p.MeshKind)}…");
        var sw = Stopwatch.StartNew();
        try
        {
            var m = await Task.Run(() => _p.BuildMesh());
            _p.Mesh = m; _p.Solver = null;
            _quality = await Task.Run(() => MeshQuality.Analyze(m));
            _p.SyncBoundaries();
            if (_autoReference) _p.UpdateReference();
            ResetHistory();
            BuildOutline();
            UpdateMeshStatus();
            Graphics.SetMesh(null);
            ShowMesh();
            Log(Reports.MeshSummary(m, _quality, sw.Elapsed.TotalSeconds));
            SetStatus("Сетка построена");
            if (_currentPage is "mesh" or "mesh-quality" or "zones") ShowPage(_currentPage);
        }
        finally { SetBusy(false); }
    }

    private void MeshCheck()
    {
        if (_p.Mesh == null) { Log("Сетки нет."); return; }
        Log(Reports.MeshCheck(_p.Mesh));
    }
}
