using Aero2D.Core.Geometry;

namespace Aero2D.Core.Mesh;

/// <summary>Показатели качества сетки (определения как в распространённых CFD-пакетах).</summary>
public sealed class MeshQualityReport
{
    public int Cells, Faces, Nodes, Triangles, Quads, Polygons, NegativeCells;
    public double MinArea, MaxArea, TotalArea;
    public double MinOrthogonalQuality = 1, MeanOrthogonalQuality;
    public double MaxSkewness, MeanSkewness;
    public double MaxAspectRatio, MeanAspectRatio;
    public double[] CellOrthogonalQuality = Array.Empty<double>();
    public double[] CellSkewness = Array.Empty<double>();
    public double[] CellAspectRatio = Array.Empty<double>();

    public override string ToString() =>
        $"Ячеек: {Cells} (треуг. {Triangles}, четырёхуг. {Quads}, многоуг. {Polygons}), граней: {Faces}, узлов: {Nodes}\n" +
        $"Площадь: мин {MinArea:E3}, макс {MaxArea:E3}, сумма {TotalArea:G6}; отрицательных ячеек: {NegativeCells}\n" +
        $"Ортогональное качество: мин {MinOrthogonalQuality:F4}, сред {MeanOrthogonalQuality:F4}\n" +
        $"Скошенность (equiangle): макс {MaxSkewness:F4}, сред {MeanSkewness:F4}\n" +
        $"Удлинение (aspect ratio): макс {MaxAspectRatio:G4}, сред {MeanAspectRatio:G4}";
}

public static class MeshQuality
{
    public static MeshQualityReport Analyze(Mesh2D m)
    {
        int nc = m.CellCount;
        var r = new MeshQualityReport
        {
            Cells = nc, Faces = m.FaceCount, Nodes = m.NodeCount,
            Triangles = m.CountCells(3), Quads = m.CountCells(4),
            CellOrthogonalQuality = new double[nc], CellSkewness = new double[nc], CellAspectRatio = new double[nc],
            MinArea = double.MaxValue, MaxArea = double.MinValue,
        };
        r.Polygons = nc - r.Triangles - r.Quads;
        for (int c = 0; c < nc; c++)
        {
            double a = m.CellArea[c];
            if (a <= 0) r.NegativeCells++;
            r.MinArea = Math.Min(r.MinArea, a); r.MaxArea = Math.Max(r.MaxArea, a); r.TotalArea += a;

            // Ортогональное качество: min по граням cos угла между нормалью и вектором центр→центр (или центр→грань)
            double oq = 1;
            foreach (int f in m.CellFaces[c])
            {
                var n = m.FaceNormal[f];
                if (m.Owner[f] != c) n = -n;
                Vec2 d = m.Neighbour[f] >= 0
                    ? m.CellCenter[m.Owner[f] == c ? m.Neighbour[f] : m.Owner[f]] + m.NeighbourOffset(f, c) - m.CellCenter[c]
                    : m.FaceCenter[f] - m.CellCenter[c];
                Vec2 df = m.FaceCenterFrom(f, c) - m.CellCenter[c];
                double q1 = Vec2.Dot(n, d) / (n.Length * d.Length + 1e-300);
                double q2 = Vec2.Dot(n, df) / (n.Length * df.Length + 1e-300);
                oq = Math.Min(oq, Math.Min(q1, q2));
            }
            r.CellOrthogonalQuality[c] = oq;

            // Equiangle skewness
            var cell = m.Cells[c];
            int k = cell.Length;
            double theta = Math.PI * (k - 2) / k;
            double amin = double.MaxValue, amax = double.MinValue, lmin = double.MaxValue, lmax = 0;
            for (int i = 0; i < k; i++)
            {
                var p = m.Nodes[cell[(i - 1 + k) % k]]; var q = m.Nodes[cell[i]]; var s = m.Nodes[cell[(i + 1) % k]];
                var u = p - q; var v = s - q;
                double ang = Math.Atan2(Math.Abs(Vec2.Cross(u, v)), Vec2.Dot(u, v));
                if (Vec2.Cross(v, u) < 0) ang = 2 * Math.PI - ang; // вогнутый угол
                amin = Math.Min(amin, ang); amax = Math.Max(amax, ang);
                double l = v.Length; lmin = Math.Min(lmin, l); lmax = Math.Max(lmax, l);
            }
            double sk = Math.Max((amax - theta) / (Math.PI - theta), (theta - amin) / theta);
            r.CellSkewness[c] = Math.Clamp(sk, 0, 1);
            r.CellAspectRatio[c] = lmax / Math.Max(lmin, 1e-300);
        }
        if (nc > 0)
        {
            r.MinOrthogonalQuality = r.CellOrthogonalQuality.Min(); r.MeanOrthogonalQuality = r.CellOrthogonalQuality.Average();
            r.MaxSkewness = r.CellSkewness.Max(); r.MeanSkewness = r.CellSkewness.Average();
            r.MaxAspectRatio = r.CellAspectRatio.Max(); r.MeanAspectRatio = r.CellAspectRatio.Average();
        }
        return r;
    }
}
