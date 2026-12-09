using KtdCam.Core.Geometry;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Golden.Tests;

/// <summary>
/// Đo kiểm kích thước hình học gia công từ toolpath (bù ngược bán kính dao R) so với bản vẽ DXF với dung sai ±0.01 mm (T21).
/// </summary>
public static class ToolpathDimensionVerifier
{
    public sealed record CutBounds(double MinX, double MaxX, double MinY, double MaxY, double MinZ)
    {
        public double Width => MaxX - MinX;
        public double Height => MaxY - MinY;
    }

    /// <summary>
    /// Đo kích thước bao hốc/lỗ cắt được ở Z &lt; 0 sau khi bù ngược bán kính dao ra ngoài (+R).
    /// </summary>
    public static CutBounds MeasureMachinedInternalBounds(Toolpath path, double toolDiameter)
    {
        double r = toolDiameter * 0.5;
        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
        double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
        double minZ = double.PositiveInfinity;

        Point3D cur = path.Start;
        foreach (var item in path.Items)
        {
            if (item is not Move m)
            {
                continue;
            }

            if (m.Type != MoveType.Rapid && (m.End.Z < -Tol.Eps || cur.Z < -Tol.Eps))
            {
                if (m.Type == MoveType.Linear)
                {
                    IncludePoint(m.End, ref minX, ref maxX, ref minY, ref maxY, ref minZ);
                }
                else if (m.Center is { } c)
                {
                    // Rời rạc cung để lấy chính xác cực trị X/Y của quỹ đạo tâm dao
                    double arcR = double.Hypot(cur.X - c.X, cur.Y - c.Y);
                    double a0 = Math.Atan2(cur.Y - c.Y, cur.X - c.X);
                    double a1 = Math.Atan2(m.End.Y - c.Y, m.End.X - c.X);
                    bool ccw = m.Type == MoveType.ArcCCW;
                    double sweep = ccw ? a1 - a0 : a0 - a1;
                    while (sweep <= Tol.Eps) sweep += 2.0 * Math.PI;
                    int steps = 36;
                    double dir = ccw ? 1.0 : -1.0;
                    for (int i = 0; i <= steps; i++)
                    {
                        double a = a0 + dir * sweep * i / steps;
                        double z = cur.Z + (m.End.Z - cur.Z) * i / steps;
                        IncludePoint(new Point3D(c.X + arcR * Math.Cos(a), c.Y + arcR * Math.Sin(a), z),
                            ref minX, ref maxX, ref minY, ref maxY, ref minZ);
                    }
                }
            }

            cur = m.End;
        }

        if (!double.IsFinite(minX))
        {
            return new CutBounds(0, 0, 0, 0, 0);
        }

        // Bù ngược bán kính dao ra thành hốc
        return new CutBounds(minX - r, maxX + r, minY - r, maxY + r, minZ);
    }

    private static void IncludePoint(
        Point3D p,
        ref double minX,
        ref double maxX,
        ref double minY,
        ref double maxY,
        ref double minZ)
    {
        if (p.X < minX) minX = p.X;
        if (p.X > maxX) maxX = p.X;
        if (p.Y < minY) minY = p.Y;
        if (p.Y > maxY) maxY = p.Y;
        if (p.Z < minZ) minZ = p.Z;
    }
}
