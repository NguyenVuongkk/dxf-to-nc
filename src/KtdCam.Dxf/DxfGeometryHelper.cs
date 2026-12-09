using KtdCam.Core.Geometry;

namespace KtdCam.Dxf;

/// <summary>
/// Tiện ích hình học 2D nội bộ cho bước đọc DXF (chuyển đổi bulge ↔ tâm cung, phép biến đổi 2D, bbox, kiểm tra điểm trong đa giác).
/// </summary>
internal static class DxfGeometryHelper
{
    public readonly record struct Transform2D(
        double M11, double M12,
        double M21, double M22,
        double Tx, double Ty)
    {
        public static Transform2D Identity => new(1, 0, 0, 1, 0, 0);

        public double Determinant => M11 * M22 - M12 * M21;

        public bool IsMirrored => Determinant < 0;

        public bool IsUniformScale =>
            Math.Abs(double.Hypot(M11, M21) - double.Hypot(M12, M22)) <= 1e-6 &&
            Math.Abs(M11 * M12 + M21 * M22) <= 1e-6;

        public double UniformScaleFactor => double.Hypot(M11, M21);

        public Point2D Apply(Point2D p) => new(
            M11 * p.X + M12 * p.Y + Tx,
            M21 * p.X + M22 * p.Y + Ty);

        public static Transform2D FromInsert(Point2D position, double rotationDeg, double scaleX, double scaleY)
        {
            double rad = rotationDeg * Math.PI / 180.0;
            double cos = Math.Cos(rad);
            double sin = Math.Sin(rad);
            // Scale first, then rotate, then translate
            return new Transform2D(
                cos * scaleX, -sin * scaleY,
                sin * scaleX, cos * scaleY,
                position.X, position.Y);
        }

        public static Transform2D Multiply(Transform2D outer, Transform2D inner) => new(
            outer.M11 * inner.M11 + outer.M12 * inner.M21,
            outer.M11 * inner.M12 + outer.M12 * inner.M22,
            outer.M21 * inner.M11 + outer.M22 * inner.M21,
            outer.M21 * inner.M12 + outer.M22 * inner.M22,
            outer.M11 * inner.Tx + outer.M12 * inner.Ty + outer.Tx,
            outer.M21 * inner.Tx + outer.M22 * inner.Ty + outer.Ty);
    }

    public static double Distance(Point2D a, Point2D b) => double.Hypot(b.X - a.X, b.Y - a.Y);

    /// <summary>
    /// Chuyển đoạn polyline có bulge (tan(theta/4), + = CCW) sang 1 hoặc 2 Segment (tách nếu >= 360°).
    /// </summary>
    public static IReadOnlyList<Segment> FromBulge(Point2D start, Point2D end, double bulge)
    {
        double chord = Distance(start, end);
        if (chord <= Tol.Eps)
        {
            return [];
        }

        if (Math.Abs(bulge) <= 1e-9)
        {
            return [new Segment(SegmentKind.Line, start, end)];
        }

        double theta = 4.0 * Math.Atan(Math.Abs(bulge));
        double halfChord = chord * 0.5;
        double sinHalf = Math.Sin(theta * 0.5);
        if (Math.Abs(sinHalf) <= Tol.Eps)
        {
            return [new Segment(SegmentKind.Line, start, end)];
        }

        double radius = halfChord / sinHalf;
        double sagittaOffset = radius * Math.Cos(theta * 0.5);

        double mx = (start.X + end.X) * 0.5;
        double my = (start.Y + end.Y) * 0.5;
        double ux = (end.X - start.X) / chord;
        double uy = (end.Y - start.Y) / chord;

        // Pháp tuyến trái của vector start->end là (-uy, ux)
        bool ccw = bulge > 0;
        double side = ccw ? 1.0 : -1.0;
        var center = new Point2D(
            mx + side * (-uy) * sagittaOffset,
            my + side * ux * sagittaOffset);

        return CreateArcSegments(start, end, center, ccw);
    }

    /// <summary>
    /// Tạo 1 hoặc 2 Segment cung (luôn tách nếu cung >= 360° theo quy ước hợp đồng).
    /// </summary>
    public static IReadOnlyList<Segment> CreateArcSegments(Point2D start, Point2D end, Point2D center, bool ccw)
    {
        double r = Distance(start, center);
        if (r <= Tol.Eps)
        {
            return [];
        }

        double a0 = Math.Atan2(start.Y - center.Y, start.X - center.X);
        double a1 = Math.Atan2(end.Y - center.Y, end.X - center.X);
        double sweep = ccw ? a1 - a0 : a0 - a1;
        while (sweep <= Tol.Eps)
        {
            sweep += 2.0 * Math.PI;
        }

        if (sweep >= 2.0 * Math.PI - 1e-5)
        {
            double midAngle = a0 + (ccw ? Math.PI : -Math.PI);
            var mid = new Point2D(center.X + r * Math.Cos(midAngle), center.Y + r * Math.Sin(midAngle));
            return
            [
                new Segment(SegmentKind.Arc, start, mid, center, ccw),
                new Segment(SegmentKind.Arc, mid, end, center, ccw),
            ];
        }

        return [new Segment(SegmentKind.Arc, start, end, center, ccw)];
    }

    public static Segment Reverse(Segment seg) => seg.Kind == SegmentKind.Line
        ? new Segment(SegmentKind.Line, seg.End, seg.Start)
        : new Segment(SegmentKind.Arc, seg.End, seg.Start, seg.Center, !seg.Ccw);

    public static IReadOnlyList<Segment> TransformSegment(Segment seg, Transform2D xform)
    {
        if (seg.Kind == SegmentKind.Line)
        {
            var s = xform.Apply(seg.Start);
            var e = xform.Apply(seg.End);
            return Distance(s, e) > Tol.Eps ? [new Segment(SegmentKind.Line, s, e)] : [];
        }

        if (xform.IsUniformScale)
        {
            var s = xform.Apply(seg.Start);
            var e = xform.Apply(seg.End);
            var c = xform.Apply(seg.Center);
            bool ccw = xform.IsMirrored ? !seg.Ccw : seg.Ccw;
            return CreateArcSegments(s, e, c, ccw);
        }

        // Tỷ lệ không đồng nhất biến cung thành elip -> làm phẳng sang các đoạn thẳng
        var pts = FlattenSegment(seg, Tol.Flatten);
        var result = new List<Segment>(pts.Count - 1);
        for (int i = 0; i < pts.Count - 1; i++)
        {
            var a = xform.Apply(pts[i]);
            var b = xform.Apply(pts[i + 1]);
            if (Distance(a, b) > Tol.Eps)
            {
                result.Add(new Segment(SegmentKind.Line, a, b));
            }
        }

        return result;
    }

    public static List<Point2D> FlattenSegment(Segment seg, double chordTol)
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

    public static (Point2D Min, Point2D Max) ComputeBBox(IReadOnlyList<Point2D> pts)
    {
        double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
        foreach (var p in pts)
        {
            if (p.X < minX) minX = p.X;
            if (p.Y < minY) minY = p.Y;
            if (p.X > maxX) maxX = p.X;
            if (p.Y > maxY) maxY = p.Y;
        }

        return (new Point2D(minX, minY), new Point2D(maxX, maxY));
    }

    public static bool PointInOrOnPolygon(Point2D pt, IReadOnlyList<Point2D> poly, double boundaryTol = 1e-3)
    {
        if (poly.Count < 3)
        {
            return false;
        }

        bool inside = false;
        for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
        {
            var a = poly[j];
            var b = poly[i];

            if (PointToSegmentDistance(pt, a, b) <= boundaryTol)
            {
                return true;
            }

            bool intersect = ((a.Y > pt.Y) != (b.Y > pt.Y)) &&
                (pt.X < (b.X - a.X) * (pt.Y - a.Y) / (b.Y - a.Y) + a.X);
            if (intersect)
            {
                inside = !inside;
            }
        }

        return inside;
    }

    public static double PointToSegmentDistance(Point2D p, Point2D a, Point2D b)
    {
        double vx = b.X - a.X;
        double vy = b.Y - a.Y;
        double wx = p.X - a.X;
        double wy = p.Y - a.Y;
        double lenSq = vx * vx + vy * vy;
        if (lenSq <= Tol.Eps)
        {
            return Distance(p, a);
        }

        double t = Math.Clamp((wx * vx + wy * vy) / lenSq, 0.0, 1.0);
        var proj = new Point2D(a.X + t * vx, a.Y + t * vy);
        return Distance(p, proj);
    }

    public static bool SegmentsIntersect(Point2D a1, Point2D a2, Point2D b1, Point2D b2)
    {
        static double Cross(Point2D o, Point2D a, Point2D b) =>
            (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);

        static bool OnSeg(Point2D p, Point2D q, Point2D r) =>
            q.X <= Math.Max(p.X, r.X) + 1e-6 && q.X >= Math.Min(p.X, r.X) - 1e-6 &&
            q.Y <= Math.Max(p.Y, r.Y) + 1e-6 && q.Y >= Math.Min(p.Y, r.Y) - 1e-6;

        double d1 = Cross(a1, a2, b1);
        double d2 = Cross(a1, a2, b2);
        double d3 = Cross(b1, b2, a1);
        double d4 = Cross(b1, b2, a2);

        if (((d1 > 1e-9 && d2 < -1e-9) || (d1 < -1e-9 && d2 > 1e-9)) &&
            ((d3 > 1e-9 && d4 < -1e-9) || (d3 < -1e-9 && d4 > 1e-9)))
        {
            return true;
        }

        if (Math.Abs(d1) <= 1e-9 && OnSeg(a1, b1, a2)) return true;
        if (Math.Abs(d2) <= 1e-9 && OnSeg(a1, b2, a2)) return true;
        if (Math.Abs(d3) <= 1e-9 && OnSeg(b1, a1, b2)) return true;
        if (Math.Abs(d4) <= 1e-9 && OnSeg(b1, a2, b2)) return true;
        return false;
    }
}
