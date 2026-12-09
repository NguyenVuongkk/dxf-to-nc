using KtdCam.Core.Geometry;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Tiện ích hình học 2D nội bộ cho các chiến lược gia công trong KtdCam.Kernel.
/// </summary>
internal static class StrategyGeometryUtil
{
    public static double Distance(Point2D a, Point2D b) => double.Hypot(b.X - a.X, b.Y - a.Y);

    public static List<Point2D> FlattenContour(Contour contour, double chordTol = Tol.Flatten)
    {
        var pts = new List<Point2D>();
        foreach (var seg in contour.Segments)
        {
            var segPts = FlattenSegment(seg, chordTol);
            for (int i = 0; i < segPts.Count; i++)
            {
                if (pts.Count > 0 && i == 0 && Distance(pts[^1], segPts[0]) <= 1e-6)
                {
                    continue;
                }

                pts.Add(segPts[i]);
            }
        }

        return pts;
    }

    public static List<Point2D> FlattenSegment(Segment seg, double chordTol = Tol.Flatten)
    {
        if (seg.Kind == SegmentKind.Line)
        {
            return [seg.Start, seg.End];
        }

        double r = Distance(seg.Start, seg.Center);
        if (r <= Tol.Eps)
        {
            return [seg.Start, seg.End];
        }

        double a0 = Math.Atan2(seg.Start.Y - seg.Center.Y, seg.Start.X - seg.Center.X);
        double a1 = Math.Atan2(seg.End.Y - seg.Center.Y, seg.End.X - seg.Center.X);
        double sweep = seg.Ccw ? a1 - a0 : a0 - a1;
        while (sweep <= Tol.Eps)
        {
            sweep += 2.0 * Math.PI;
        }

        double cosArg = Math.Clamp(1.0 - chordTol / r, -1.0, 1.0);
        double maxStep = 2.0 * Math.Acos(cosArg);
        int count = maxStep > Tol.Eps ? Math.Max(2, (int)Math.Ceiling(sweep / maxStep)) : 16;
        double dir = seg.Ccw ? 1.0 : -1.0;

        var pts = new List<Point2D>(count + 1) { seg.Start };
        for (int i = 1; i < count; i++)
        {
            double ang = a0 + dir * sweep * i / count;
            pts.Add(new Point2D(seg.Center.X + r * Math.Cos(ang), seg.Center.Y + r * Math.Sin(ang)));
        }

        pts.Add(seg.End);
        return pts;
    }

    public static double SignedArea(Contour contour)
    {
        var pts = FlattenContour(contour, Tol.Flatten);
        if (pts.Count < 3)
        {
            return 0.0;
        }

        double sum = 0.0;
        for (int i = 0; i < pts.Count; i++)
        {
            var a = pts[i];
            var b = pts[(i + 1) % pts.Count];
            sum += (a.X * b.Y - b.X * a.Y);
        }

        return 0.5 * sum;
    }

    public static Contour EnsureOrientation(Contour contour, bool wantCcw)
    {
        double area = SignedArea(contour);
        bool isCcw = area >= 0;
        if (isCcw == wantCcw)
        {
            return contour;
        }

        var rev = new List<Segment>(contour.Segments.Count);
        for (int i = contour.Segments.Count - 1; i >= 0; i--)
        {
            var s = contour.Segments[i];
            rev.Add(s.Kind == SegmentKind.Line
                ? new Segment(SegmentKind.Line, s.End, s.Start)
                : new Segment(SegmentKind.Arc, s.End, s.Start, s.Center, !s.Ccw));
        }

        return contour with { Segments = rev };
    }

    public static (Point2D Min, Point2D Max) ComputeBBox(IEnumerable<Contour> contours)
    {
        double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
        bool any = false;

        foreach (var c in contours)
        {
            foreach (var p in FlattenContour(c, 0.05))
            {
                any = true;
                if (p.X < minX) minX = p.X;
                if (p.Y < minY) minY = p.Y;
                if (p.X > maxX) maxX = p.X;
                if (p.Y > maxY) maxY = p.Y;
            }
        }

        return any
            ? (new Point2D(minX, minY), new Point2D(maxX, maxY))
            : (new Point2D(0, 0), new Point2D(0, 0));
    }

    public static Point2D Rotate(Point2D p, double cos, double sin) =>
        new(p.X * cos - p.Y * sin, p.X * sin + p.Y * cos);
}
