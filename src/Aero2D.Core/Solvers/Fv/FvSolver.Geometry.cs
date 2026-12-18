using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

// Конечно-объёмный решатель: МНК-веса, расстояние до стенки.
public sealed partial class FvSolver
{
    // ================= геометрические заготовки =================

    private void BuildLeastSquares()
    {
        // шаблон: соседи по граням (граничная грань — её центр), для «узловых» ячеек — ещё ячейки с общим узлом
        var stencil = Setup.Methods.Stencil;
        int[][]? nodeCells = null;
        List<int>?[]? nodeBFaces = null;
        if (stencil != GradientStencil.Faces)
        {
            var cnt = new int[Mesh.NodeCount];
            foreach (var cell in Mesh.Cells) foreach (int n in cell) cnt[n]++;
            nodeCells = new int[Mesh.NodeCount][];
            for (int n = 0; n < cnt.Length; n++) { nodeCells[n] = new int[cnt[n]]; cnt[n] = 0; }
            for (int c = 0; c < _nc; c++) foreach (int n in Mesh.Cells[c]) nodeCells[n][cnt[n]++] = c;
            // граничные грани у каждого узла: сосед по узлу «за стенкой» (по другую сторону острой кромки) не берётся
            nodeBFaces = new List<int>?[Mesh.NodeCount];
            for (int f = Mesh.InternalFaceCount; f < Mesh.FaceCount; f++)
            {
                (nodeBFaces[Mesh.FaceN0[f]] ??= new()).Add(f);
                (nodeBFaces[Mesh.FaceN1[f]] ??= new()).Add(f);
            }
        }
        // сосед и вектор до него от центра ячейки (через периодическую грань — до образа соседа)
        var lists = new List<(int Nb, Vec2 D)>[_nc];
        Par.For(_nc, Threads, (c0, c1) =>
        {
            var seen = new HashSet<int>();
            for (int c = c0; c < c1; c++)
            {
                var l = new List<(int, Vec2)>(Mesh.CellFaces[c].Length);
                var xc = Mesh.CellCenter[c];
                seen.Clear(); seen.Add(c);
                foreach (int f in Mesh.CellFaces[c])
                {
                    int nb = Mesh.Owner[f] == c ? Mesh.Neighbour[f] : Mesh.Owner[f];
                    if (nb >= 0) { if (seen.Add(nb)) l.Add((nb, Mesh.CellCenter[nb] + Mesh.NeighbourOffset(f, c) - xc)); }
                    else l.Add((-1 - (f - Mesh.InternalFaceCount), Mesh.FaceCenter[f] - xc));
                }
                bool nodes = stencil == GradientStencil.Nodes || (stencil == GradientStencil.Auto && Mesh.Cells[c].Length == 3);
                if (nodes)
                    foreach (int n in Mesh.Cells[c])
                        foreach (int nb in nodeCells![n])
                            if (!seen.Contains(nb) && Visible(c, nb, nodeBFaces![n])) { seen.Add(nb); l.Add((nb, Mesh.CellCenter[nb] - xc)); }
                lists[c] = l;
            }
        }, 512);
        _lsStart = new int[_nc + 1];
        for (int c = 0; c < _nc; c++) _lsStart[c + 1] = _lsStart[c] + lists[c].Count;
        int m = _lsStart[_nc];
        _lsWx = new double[m]; _lsWy = new double[m]; _lsNb = new int[m]; _lsD = new Vec2[m];
        for (int c = 0; c < _nc; c++)
        {
            double a = 0, b = 0, cc = 0;
            foreach (var (_, d) in lists[c])
            {
                double w = LsWeight(d);
                a += w * d.X * d.X; b += w * d.X * d.Y; cc += w * d.Y * d.Y;
            }
            double det = a * cc - b * b;
            if (Math.Abs(det) < 1e-300) det = 1e-300;
            _lsA[c] = cc / det; _lsB[c] = -b / det; _lsC[c] = a / det;
            // веса: ∇q = Σ (wx, wy)·(q_nb − q_c) — без пересчёта геометрии при каждом вычислении градиентов
            int i = _lsStart[c];
            foreach (var (nb, d) in lists[c])
            {
                double w = LsWeight(d);
                _lsWx[i] = w * (_lsA[c] * d.X + _lsB[c] * d.Y);
                _lsWy[i] = w * (_lsB[c] * d.X + _lsC[c] * d.Y);
                _lsD[i] = d;
                _lsNb[i++] = nb;
            }
        }
    }

    /// <summary>Отрезок между центрами ячеек не пересекает граничные грани (стенку у острой кромки, узкую щель).</summary>
    private bool Visible(int c, int nb, List<int>? boundaryFaces)
    {
        if (boundaryFaces == null) return true;
        Vec2 a = Mesh.CellCenter[c], b = Mesh.CellCenter[nb];
        foreach (int f in boundaryFaces)
            if (UnstructuredGenerator.SegmentsCross(a, b, Mesh.Nodes[Mesh.FaceN0[f]], Mesh.Nodes[Mesh.FaceN1[f]])) return false;
        return true;
    }

    /// <summary>Шаблон МНК-градиента ячейки: номера соседних ячеек (граничные грани — отрицательные коды).</summary>
    internal ReadOnlySpan<int> StencilOf(int c) => _lsNb.AsSpan(_lsStart[c], _lsStart[c + 1] - _lsStart[c]);

    /// <summary>Вектор от центра ячейки до точки соседа в шаблоне (номер — как в <see cref="StencilOf"/>).</summary>
    internal ReadOnlySpan<Vec2> StencilOffsets(int c) => _lsD.AsSpan(_lsStart[c], _lsStart[c + 1] - _lsStart[c]);

    private int[] _lsStart = Array.Empty<int>(), _lsNb = Array.Empty<int>();
    private Vec2[] _lsD = Array.Empty<Vec2>();
    private double[] _lsWx = Array.Empty<double>(), _lsWy = Array.Empty<double>();

    /// <summary>
    /// Вес МНК-градиента 1/|d|. Вес 1/|d|² на сильно вытянутых ячейках (след C-сетки, удлинение ~10³)
    /// усиливает ошибки градиента при реконструкции на дальние грани и приводит к срыву сходимости.
    /// </summary>
    private static double LsWeight(Vec2 d) => 1.0 / Math.Sqrt(Math.Max(d.LengthSq, 1e-300));

    /// <summary>Расстояние до ближайшей стенки с прилипанием (перебором по граням стенок).</summary>
    /// <summary>Расстояние от центров ячеек до ближайшей стенки с прилипанием (дерево отрезков стенки, O(n·log m)).</summary>
    private double[] ComputeWallDistance()
    {
        var d = new double[_nc];
        var segs = new List<(Vec2, Vec2)>();
        for (int f = Mesh.InternalFaceCount; f < _nf; f++)
            if (_zone[Mesh.FaceZoneId[f]].IsNoSlipWall) segs.Add((Mesh.Nodes[Mesh.FaceN0[f]], Mesh.Nodes[Mesh.FaceN1[f]]));
        // решётка: стенки соседних лопаток — образы стенок со сдвигом на шаг (±1 и ±2 шага)
        int own = segs.Count;
        foreach (var p in Mesh.Periodic)
            for (int k = -2; k <= 2; k++)
                if (k != 0)
                    for (int i = 0; i < own; i++) segs.Add((segs[i].Item1 + p.Translation * k, segs[i].Item2 + p.Translation * k));
        var tree = new SegmentTree(segs);
        Par.For(_nc, Threads, (c0, c1) =>
        {
            for (int c = c0; c < c1; c++)
                d[c] = segs.Count > 0 ? Math.Sqrt(tree.NearestDistanceSq(Mesh.CellCenter[c])) : 1e10;
        }, 1024);
        return d;
    }
}
