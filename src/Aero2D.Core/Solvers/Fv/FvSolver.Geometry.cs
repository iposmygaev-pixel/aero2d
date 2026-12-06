using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

// Конечно-объёмный решатель: МНК-веса, расстояние до стенки.
public sealed partial class FvSolver
{
    // ================= геометрические заготовки =================

    private void BuildLeastSquares()
    {
        for (int c = 0; c < _nc; c++)
        {
            double a = 0, b = 0, cc = 0;
            foreach (int f in Mesh.CellFaces[c])
            {
                var d = NeighbourPoint(c, f) - Mesh.CellCenter[c];
                double w = LsWeight(d);
                a += w * d.X * d.X; b += w * d.X * d.Y; cc += w * d.Y * d.Y;
            }
            double det = a * cc - b * b;
            if (Math.Abs(det) < 1e-300) det = 1e-300;
            _lsA[c] = cc / det; _lsB[c] = -b / det; _lsC[c] = a / det;
        }
        // веса граней: ∇q = Σ (wx, wy)·(q_nb − q_c) — без пересчёта геометрии при каждом вычислении градиентов
        _lsStart = new int[_nc + 1];
        for (int c = 0; c < _nc; c++) _lsStart[c + 1] = _lsStart[c] + Mesh.CellFaces[c].Length;
        int m = _lsStart[_nc];
        _lsWx = new double[m]; _lsWy = new double[m]; _lsNb = new int[m];
        for (int c = 0; c < _nc; c++)
        {
            var faces = Mesh.CellFaces[c];
            for (int j = 0; j < faces.Length; j++)
            {
                int f = faces[j], i = _lsStart[c] + j;
                var d = NeighbourPoint(c, f) - Mesh.CellCenter[c];
                double w = LsWeight(d);
                _lsWx[i] = w * (_lsA[c] * d.X + _lsB[c] * d.Y);
                _lsWy[i] = w * (_lsB[c] * d.X + _lsC[c] * d.Y);
                int nb = Mesh.Owner[f] == c ? Mesh.Neighbour[f] : Mesh.Owner[f];
                _lsNb[i] = nb >= 0 ? nb : -1 - (f - Mesh.InternalFaceCount);
            }
        }
    }

    private int[] _lsStart = Array.Empty<int>(), _lsNb = Array.Empty<int>();
    private double[] _lsWx = Array.Empty<double>(), _lsWy = Array.Empty<double>();

    /// <summary>
    /// Вес МНК-градиента 1/|d|. Вес 1/|d|² на сильно вытянутых ячейках (след C-сетки, удлинение ~10³)
    /// усиливает ошибки градиента при реконструкции на дальние грани и приводит к срыву сходимости.
    /// </summary>
    private static double LsWeight(Vec2 d) => 1.0 / Math.Sqrt(Math.Max(d.LengthSq, 1e-300));

    private Vec2 NeighbourPoint(int c, int f)
    {
        int nb = Mesh.Owner[f] == c ? Mesh.Neighbour[f] : Mesh.Owner[f];
        return nb >= 0 ? Mesh.CellCenter[nb] : Mesh.FaceCenter[f];
    }

    /// <summary>Расстояние до ближайшей стенки с прилипанием (перебором по граням стенок).</summary>
    private double[] ComputeWallDistance()
    {
        var d = new double[_nc];
        var segs = new List<(Vec2, Vec2)>();
        for (int f = Mesh.InternalFaceCount; f < _nf; f++)
            if (_zone[Mesh.FaceZoneId[f]].IsNoSlipWall) segs.Add((Mesh.Nodes[Mesh.FaceN0[f]], Mesh.Nodes[Mesh.FaceN1[f]]));
        Parallel.For(0, _nc, Par.Options(Threads), c =>
        {
            var p = Mesh.CellCenter[c];
            double best = double.MaxValue;
            foreach (var (a, b) in segs)
            {
                var ab = b - a; double t = Math.Clamp(Vec2.Dot(p - a, ab) / Math.Max(ab.LengthSq, 1e-300), 0, 1);
                best = Math.Min(best, (a + ab * t - p).LengthSq);
            }
            d[c] = segs.Count > 0 ? Math.Sqrt(best) : 1e10;
        });
        return d;
    }
}
