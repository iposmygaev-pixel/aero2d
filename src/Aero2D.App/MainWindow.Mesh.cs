using System.Diagnostics;
using Aero2D.Core.Case;
using Aero2D.Core.Mesh;
using Avalonia.Platform.Storage;

namespace Aero2D.App;

// Импорт/экспорт сетки и адаптация.
public partial class MainWindow
{
    private async Task ImportMeshDialog()
    {
        if (_busy) return;
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Импорт сетки",
            FileTypeFilter = new[]
            {
                new FilePickerFileType("Сетки Gmsh и Plot3D") { Patterns = new[] { "*.msh", "*.x", "*.xyz", "*.p3d", "*.grd", "*.g", "*.fmt", "*.p2d" } },
                FilePickerFileTypes.All,
            },
        });
        var path = files.FirstOrDefault()?.TryGetLocalPath();
        if (path != null) await ImportMesh(path);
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
    private async Task MarkAdaptCells()
    {
        if (_busy) return;
        if (_p.Mesh is not { } m) { Log("Сначала постройте сетку."); return; }
        var s = _p.Solver != null && _p.Solver.Mesh == m ? _p.Solver : null;
        if (Adaptation.NeedsSolution(_p.Adaptation.Criterion) && s == null) { Log("Для этого критерия нужно решение: выполните расчёт."); return; }
        var mark = await Task.Run(() => Adaptation.Mark(m, Adaptation.Indicator(m, s, _p.Adaptation), _p.Adaptation));
        ShowMesh();
        Graphics.HighlightCells = mark; Graphics.Refresh();
        Log($"Отмечено для измельчения: {mark.Count(x => x)} из {m.CellCount} ячеек (без учёта баланса 2:1).");
    }

    private async Task AdaptMesh()
    {
        if (_busy) return;
        if (_p.Mesh == null) { Log("Сначала постройте сетку."); return; }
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
}
