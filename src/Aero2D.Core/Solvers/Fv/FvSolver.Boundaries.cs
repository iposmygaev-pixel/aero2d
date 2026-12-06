using Aero2D.Core.Geometry;
using Aero2D.Core.Mesh;

namespace Aero2D.Core.Solvers;

// Конечно-объёмный решатель: граничные состояния.
public sealed partial class FvSolver
{
    // ================= граничные состояния =================

    private void BoundaryState(int f, ReadOnlySpan<double> qi, Span<double> qb)
    {
        var h = _zone[Mesh.FaceZoneId[f]];
        var n = Mesh.FaceNormal[f] / Mesh.FaceLength[f];
        if (_frameOn)
        {
            // состояние ищется в системе грани (относительные скорости), затем возвращается к абсолютным
            var vg = _frame.GridVelocity(Mesh.FaceCenter[f]);
            Span<double> qr = stackalloc double[qi.Length];
            qi.CopyTo(qr); qr[1] -= vg.X; qr[2] -= vg.Y;
            h.StateInFrame(n, _frame, vg, qr, qb);
            qb[1] += vg.X; qb[2] += vg.Y;
        }
        else h.State(n, qi, qb);
        if (Turbulence != null && _viscous && h.IsNoSlipWall)
        {
            int c = Mesh.Owner[f];
            double d = Math.Max(Math.Abs(Vec2.Dot(Mesh.CellCenter[c] - Mesh.FaceCenter[f], n)), 1e-14);
            // ν на стенке фиксируется на итерацию: иначе значение ω на стенке (∝ ν/d²) даёт в якобиане
            // огромные производные по плотности пристенной ячейки и портит предобуславливатель
            int b = f - Mesh.InternalFaceCount;
            double nu = _wallNu != null && _wallNu[b] > 0 ? _wallNu[b] : Flow.LaminarViscosity(qi) / Flow.Density(qi);
            Turbulence.WallValue(qb[_nFlow..], nu, d);
        }
    }

    private double[]? _wallNu;

    /// <summary>Кинематическая вязкость в пристенных ячейках (для значений турбулентности на стенке).</summary>
    private void UpdateWallViscosity()
    {
        if (Turbulence == null || !_viscous) return;
        int nInt = Mesh.InternalFaceCount;
        _wallNu ??= new double[_nf - nInt];
        for (int f = nInt; f < _nf; f++)
        {
            int c = Mesh.Owner[f];
            var q = Q.AsSpan(c * NVar, NVar);
            _wallNu[f - nInt] = Flow.LaminarViscosity(q) / Flow.Density(q);
        }
    }

    private void ComputeBoundaryStates()
    {
        int nInt = Mesh.InternalFaceCount;
        Span<double> qb = stackalloc double[NVar];
        for (int f = nInt; f < _nf; f++)
        {
            int c = Mesh.Owner[f];
            BoundaryState(f, Q.AsSpan(c * NVar, NVar), qb);
            qb.CopyTo(_qb.AsSpan((f - nInt) * NVar, NVar));
        }
    }

    private double NeighbourValue(int c, int f, int k)
    {
        int nb = Mesh.Owner[f] == c ? Mesh.Neighbour[f] : Mesh.Owner[f];
        return nb >= 0 ? Q[nb * NVar + k] : _qb[(f - Mesh.InternalFaceCount) * NVar + k];
    }
}
