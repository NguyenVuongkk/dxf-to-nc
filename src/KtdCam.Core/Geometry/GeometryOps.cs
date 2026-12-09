namespace KtdCam.Core.Geometry;

/// <summary>
/// Các phép toán hình học 2D chuẩn xác cho Segment và Contour (T02):
/// vector, độ dài, bbox, tiếp tuyến, bulge ↔ tâm cung, diện tích có dấu (tính đúng phần cung tròn),
/// làm phẳng cung, đảo chiều, đối xứng (mirror đảo Ccw), biến đổi affine, bo góc FilletPoly và bán kính góc trong nhỏ nhất.
/// </summary>
public static class GeometryOps
{
    public readonly record struct BBox2D(double MinX, double MinY, double MaxX, double MaxY)
    {
        public double Width => MaxX - MinX;
        public double Height => MaxY - MinY;
        public Point2D Min => new(MinX, MinY);
        public Point2D Max => new(MaxX, MaxY);
        public Point2D Center => new(0.5 * (MinX + MaxX), 0.5 * (MinY + MaxY));
        public bool IsValid => double.IsFinite(MinX) && MinX <= MaxX && MinY <= MaxY;
    }

    // --- Vector ops ---
    public static Point2D Add(Point2D a, Point2D b) => new(a.X + b.X, a.Y + b.Y);
    public static Point2D Sub(Point2D a, Point2D b) => new(a.X - b.X, a.Y - b.Y);
    public static Point2D Scale(Point2D v, double s) => new(v.X * s, v.Y * s);
    public static double Dot(Point2D a, Point2D b) => a.X * b.X + a.Y * b.Y;
    public static double Cross(Point2D a, Point2D b) => a.X * b.Y - a.Y * b.X;
    public static double LengthSq(Point2D v) => v.X * v.X + v.Y * v.Y;
    public static double Length(Point2D v) => double.Hypot(v.X, v.Y);
    public static double Distance(Point2D a, Point2D b) => double.Hypot(b.X - a.X, b.Y - a.Y);
    public static Point2D PerpLeft(Point2D v) => new(-v.Y, v.X);
    public static Point2D PerpRight(Point2D v) => new(v.Y, -v.X);

    public static Point2D Normalize(Point2D v)
    {
        double len = Length(v);
        return len > Tol.Eps ? new Point2D(v.X / len, v.Y / len) : new Point2D(0, 0);
    }

    public static double PointToSegmentDistance(Point2D p, Point2D a, Point2D b)
    {
        double vx = b.X - a.X;
        double vy = b.Y - a.Y;
        double lenSq = vx * vx + vy * vy;
        if (lenSq <= Tol.Eps)
        {
            return Distance(p, a);
        }

        double t = Math.Clamp(((p.X - a.X) * vx + (p.Y - a.Y) * vy) / lenSq, 0.0, 1.0);
        return Distance(p, new Point2D(a.X + t * vx, a.Y + t * vy));
    }

    // --- Segment ops ---
    public static double ArcRadius(Segment seg) =>
        seg.Kind == SegmentKind.Arc ? Distance(seg.Start, seg.Center) : 0.0;

    /// <summary>
    /// Góc quét dương (rad) của cung trong (0, 2π].
    /// </summary>
    public static double ArcSweepRad(Segment seg)
    {
        if (seg.Kind != SegmentKind.Arc)
        {
            return 0.0;
        }

        double a0 = Math.Atan2(seg.Start.Y - seg.Center.Y, seg.Start.X - seg.Center.X);
        double a1 = Math.Atan2(seg.End.Y - seg.Center.Y, seg.End.X - seg.Center.X);
        double sweep = seg.Ccw ? a1 - a0 : a0 - a1;
        while (sweep <= Tol.Eps)
        {
            sweep += 2.0 * Math.PI;
        }

        while (sweep > 2.0 * Math.PI + 1e-6)
        {
            sweep -= 2.0 * Math.PI;
        }

        return sweep;
    }

    public static double SegmentLength(Segment seg) => seg.Kind == SegmentKind.Line
        ? Distance(seg.Start, seg.End)
        : ArcRadius(seg) * ArcSweepRad(seg);

    public static Point2D PointAt(Segment seg, double t)
    {
        t = Math.Clamp(t, 0.0, 1.0);
        if (seg.Kind == SegmentKind.Line)
        {
            return new Point2D(
                seg.Start.X + (seg.End.X - seg.Start.X) * t,
                seg.Start.Y + (seg.End.Y - seg.Start.Y) * t);
        }

        double r = ArcRadius(seg);
        double a0 = Math.Atan2(seg.Start.Y - seg.Center.Y, seg.Start.X - seg.Center.X);
        double sweep = ArcSweepRad(seg);
        double ang = a0 + (seg.Ccw ? 1.0 : -1.0) * sweep * t;
        return new Point2D(seg.Center.X + r * Math.Cos(ang), seg.Center.Y + r * Math.Sin(ang));
    }

    public static Point2D TangentAt(Segment seg, double t)
    {
        if (seg.Kind == SegmentKind.Line)
        {
            return Normalize(Sub(seg.End, seg.Start));
        }

        var pt = PointAt(seg, t);
        var rad = Normalize(Sub(pt, seg.Center));
        return seg.Ccw ? PerpLeft(rad) : PerpRight(rad);
    }

    public static BBox2D SegmentBBox(Segment seg)
    {
        double minX = Math.Min(seg.Start.X, seg.End.X);
        double maxX = Math.Max(seg.Start.X, seg.End.X);
        double minY = Math.Min(seg.Start.Y, seg.End.Y);
        double maxY = Math.Max(seg.Start.Y, seg.End.Y);

        if (seg.Kind == SegmentKind.Arc)
        {
            double r = ArcRadius(seg);
            double a0 = Math.Atan2(seg.Start.Y - seg.Center.Y, seg.Start.X - seg.Center.X);
            double sweep = ArcSweepRad(seg);
            double[] cardinals = [0.0, Math.PI * 0.5, Math.PI, -Math.PI * 0.5];
            foreach (double c in cardinals)
            {
                double delta = seg.Ccw ? NormalizeAnglePos(c - a0) : NormalizeAnglePos(a0 - c);
                if (delta < sweep - Tol.Eps)
                {
                    double px = seg.Center.X + r * Math.Cos(c);
                    double py = seg.Center.Y + r * Math.Sin(c);
                    if (px < minX) minX = px;
                    if (px > maxX) maxX = px;
                    if (py < minY) minY = py;
                    if (py > maxY) maxY = py;
                }
            }
        }

        return new BBox2D(minX, minY, maxX, maxY);
    }

    /// <summary>
    /// Chuyển bulge = tan(θ/4) (+ = CCW, - = CW) thành 1 hoặc 2 Segment (tách nếu ≥ 360°).
    /// </summary>
    public static IReadOnlyList<Segment> BulgeToSegments(Point2D start, Point2D end, double bulge)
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
        double sinHalf = Math.Sin(theta * 0.5);
        if (Math.Abs(sinHalf) <= Tol.Eps)
        {
            return [new Segment(SegmentKind.Line, start, end)];
        }

        double r = (chord * 0.5) / sinHalf;
        double offset = r * Math.Cos(theta * 0.5);
        double mx = 0.5 * (start.X + end.X);
        double my = 0.5 * (start.Y + end.Y);
        double ux = (end.X - start.X) / chord;
        double uy = (end.Y - start.Y) / chord;
        bool ccw = bulge > 0;
        double sign = ccw ? 1.0 : -1.0;

        var center = new Point2D(mx + sign * (-uy) * offset, my + sign * ux * offset);
        return SplitArcIfFull(start, end, center, ccw);
    }

    public static double SegmentToBulge(Segment seg)
    {
        if (seg.Kind == SegmentKind.Line)
        {
            return 0.0;
        }

        double sweep = ArcSweepRad(seg);
        double mag = Math.Tan(sweep * 0.25);
        return seg.Ccw ? mag : -mag;
    }

    public static IReadOnlyList<Segment> SplitArcIfFull(Point2D start, Point2D end, Point2D center, bool ccw)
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
            double midAng = a0 + (ccw ? Math.PI : -Math.PI);
            var mid = new Point2D(center.X + r * Math.Cos(midAng), center.Y + r * Math.Sin(midAng));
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

    // --- Contour ops ---
    /// <summary>
    /// Diện tích có dấu chính xác của contour kín (dương = CCW, âm = CW), tính cả phần hình viên phân của cung tròn.
    /// </summary>
    public static double SignedArea(Contour contour)
    {
        if (contour.Segments.Count == 0)
        {
            return 0.0;
        }

        double area = 0.0;
        foreach (var seg in contour.Segments)
        {
            // Công thức Shoelace cho dây cung Start -> End
            area += 0.5 * (seg.Start.X * seg.End.Y - seg.End.X * seg.Start.Y);

            if (seg.Kind == SegmentKind.Arc)
            {
                double r = ArcRadius(seg);
                double theta = ArcSweepRad(seg);
                // Diện tích hình viên phân = 0.5 * R^2 * (theta - sin(theta))
                double segArea = 0.5 * r * r * (theta - Math.Sin(theta));
                area += seg.Ccw ? segArea : -segArea;
            }
        }

        return area;
    }

    public static bool IsCcw(Contour contour) => SignedArea(contour) >= 0.0;

    public static double ContourLength(Contour contour) =>
        contour.Segments.Sum(SegmentLength);

    public static BBox2D ContourBBox(Contour contour)
    {
        double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
        foreach (var seg in contour.Segments)
        {
            var b = SegmentBBox(seg);
            if (b.MinX < minX) minX = b.MinX;
            if (b.MinY < minY) minY = b.MinY;
            if (b.MaxX > maxX) maxX = b.MaxX;
            if (b.MaxY > maxY) maxY = b.MaxY;
        }

        return new BBox2D(minX, minY, maxX, maxY);
    }

    public static Contour Reverse(Contour contour)
    {
        var rev = new List<Segment>(contour.Segments.Count);
        for (int i = contour.Segments.Count - 1; i >= 0; i--)
        {
            rev.Add(Reverse(contour.Segments[i]));
        }

        return contour with { Segments = rev };
    }

    public static Contour EnsureOrientation(Contour contour, bool wantCcw) =>
        IsCcw(contour) == wantCcw ? contour : Reverse(contour);

    /// <summary>
    /// Biến đổi contour bằng phép biến đổi điểm đẳng hướng (có cờ isMirrored để đảo Ccw các cung).
    /// </summary>
    public static Contour Transform(Contour contour, Func<Point2D, Point2D> map, bool isMirrored = false)
    {
        var segs = new List<Segment>(contour.Segments.Count);
        foreach (var s in contour.Segments)
        {
            var ns = map(s.Start);
            var ne = map(s.End);
            if (s.Kind == SegmentKind.Line)
            {
                segs.Add(new Segment(SegmentKind.Line, ns, ne));
            }
            else
            {
                var nc = map(s.Center);
                segs.Add(new Segment(SegmentKind.Arc, ns, ne, nc, isMirrored ? !s.Ccw : s.Ccw));
            }
        }

        return contour with { Segments = segs };
    }

    /// <summary>
    /// Đối xứng qua trục X (y -> 2*axisY - y); đảo Ccw mọi cung, giữ nguyên trị tuyệt đối diện tích.
    /// </summary>
    public static Contour MirrorAboutX(Contour contour, double axisY = 0.0) =>
        Transform(contour, p => new Point2D(p.X, 2.0 * axisY - p.Y), isMirrored: true);

    /// <summary>
    /// Đối xứng qua trục Y (x -> 2*axisX - x); đảo Ccw mọi cung, giữ nguyên trị tuyệt đối diện tích.
    /// </summary>
    public static Contour MirrorAboutY(Contour contour, double axisX = 0.0) =>
        Transform(contour, p => new Point2D(2.0 * axisX - p.X, p.Y), isMirrored: true);

    /// <summary>
    /// Làm phẳng cung tròn thành danh sách điểm với số đoạn = ceil(θ / (2·acos(1 − tol/R))).
    /// </summary>
    public static List<Point2D> Flatten(Contour contour, double chordTol = Tol.Flatten)
    {
        var pts = new List<Point2D>();
        double tol = Math.Max(chordTol, 1e-6);

        foreach (var seg in contour.Segments)
        {
            if (seg.Kind == SegmentKind.Line)
            {
                AppendUnique(pts, seg.Start);
                AppendUnique(pts, seg.End);
            }
            else
            {
                double r = ArcRadius(seg);
                if (r <= Tol.Eps)
                {
                    AppendUnique(pts, seg.Start);
                    AppendUnique(pts, seg.End);
                    continue;
                }

                double sweep = ArcSweepRad(seg);
                double ratio = Math.Clamp(1.0 - tol / r, -1.0, 1.0);
                double stepAngle = 2.0 * Math.Acos(ratio);
                int count = stepAngle > Tol.Eps ? Math.Max(2, (int)Math.Ceiling(sweep / stepAngle)) : 64;
                double a0 = Math.Atan2(seg.Start.Y - seg.Center.Y, seg.Start.X - seg.Center.X);
                double dir = seg.Ccw ? 1.0 : -1.0;

                AppendUnique(pts, seg.Start);
                for (int i = 1; i < count; i++)
                {
                    double ang = a0 + dir * sweep * i / count;
                    pts.Add(new Point2D(seg.Center.X + r * Math.Cos(ang), seg.Center.Y + r * Math.Sin(ang)));
                }

                AppendUnique(pts, seg.End);
            }
        }

        if (contour.IsClosed && pts.Count > 1 && Distance(pts[^1], pts[0]) <= 1e-6)
        {
            pts.RemoveAt(pts.Count - 1);
        }

        return pts;
    }

    /// <summary>
    /// Bo tròn các đỉnh nhọn giữa các đoạn thẳng của contour đa giác bằng cung bán kính r (port fillet_poly).
    /// </summary>
    public static Contour FilletPoly(Contour contour, double radius)
    {
        if (radius <= Tol.Eps || contour.Segments.Count < 2)
        {
            return contour;
        }

        var segs = contour.Segments;
        int n = segs.Count;
        bool closed = contour.IsClosed;

        var trimStart = new double[n];
        var trimEnd = new double[n];
        var fillets = new Segment?[n];

        int cornerCount = closed ? n : n - 1;
        for (int i = 0; i < cornerCount; i++)
        {
            int j = (i + 1) % n;
            var s1 = segs[i];
            var s2 = segs[j];
            if (s1.Kind != SegmentKind.Line || s2.Kind != SegmentKind.Line)
            {
                continue;
            }

            double len1 = SegmentLength(s1);
            double len2 = SegmentLength(s2);
            if (len1 <= Tol.Eps || len2 <= Tol.Eps)
            {
                continue;
            }

            // Vector đi vào đỉnh từ s1 và đi ra khỏi đỉnh theo s2
            var vIn = Normalize(Sub(s1.Start, s1.End));
            var vOut = Normalize(Sub(s2.End, s2.Start));
            double dot = Math.Clamp(Dot(vIn, vOut), -1.0, 1.0);
            double cornerAngle = Math.Acos(dot);
            if (cornerAngle < 1e-4 || Math.Abs(cornerAngle - Math.PI) < 1e-4)
            {
                continue;
            }

            double tanDist = radius / Math.Tan(cornerAngle * 0.5);
            double maxTrim = Math.Min(len1, len2) * 0.49;
            double actualR = radius;
            if (tanDist > maxTrim)
            {
                tanDist = maxTrim;
                actualR = tanDist * Math.Tan(cornerAngle * 0.5);
            }

            if (actualR <= Tol.Eps)
            {
                continue;
            }

            var vertex = s1.End;
            var t1 = Add(vertex, Scale(vIn, tanDist));
            var t2 = Add(vertex, Scale(vOut, tanDist));

            var bisector = Normalize(Add(vIn, vOut));
            double centerDist = actualR / Math.Sin(cornerAngle * 0.5);
            var center = Add(vertex, Scale(bisector, centerDist));

            // Cross của hướng đi tới (-vIn) và hướng đi tiếp (vOut) > 0 => rẽ trái (CCW)
            var d1 = Normalize(Sub(s1.End, s1.Start));
            bool ccw = Cross(d1, vOut) > 0;

            trimEnd[i] = tanDist;
            trimStart[j] = tanDist;
            fillets[i] = new Segment(SegmentKind.Arc, t1, t2, center, ccw);
        }

        var result = new List<Segment>(n * 2);
        for (int i = 0; i < n; i++)
        {
            var s = segs[i];
            if (s.Kind == SegmentKind.Line)
            {
                double len = SegmentLength(s);
                var dir = Normalize(Sub(s.End, s.Start));
                var pStart = trimStart[i] > 0 ? Add(s.Start, Scale(dir, trimStart[i])) : s.Start;
                var pEnd = trimEnd[i] > 0 ? Sub(s.End, Scale(dir, trimEnd[i])) : s.End;
                if (Distance(pStart, pEnd) > Tol.Eps && trimStart[i] + trimEnd[i] < len - Tol.Eps)
                {
                    result.Add(new Segment(SegmentKind.Line, pStart, pEnd));
                }
            }
            else
            {
                result.Add(s);
            }

            if (fillets[i] is { } arc)
            {
                result.Add(arc);
            }
        }

        return contour with { Segments = result };
    }

    /// <summary>
    /// Tính bán kính góc trong nhỏ nhất của contour hốc kín (trả về 0 nếu có góc vuông/nhọn không bo, hoặc +∞ nếu không có góc trong).
    /// </summary>
    public static double MinInternalCornerRadius(Contour contour)
    {
        if (contour.Segments.Count == 0)
        {
            return double.PositiveInfinity;
        }

        // Chuẩn hóa hốc về CCW: góc lõm vào trong (rẽ trái, Cross > 0 hoặc cung CCW) là góc trong cần dao nhỏ hơn
        var ccwContour = contour.IsClosed ? EnsureOrientation(contour, wantCcw: true) : contour;
        double minR = double.PositiveInfinity;

        int n = ccwContour.Segments.Count;
        for (int i = 0; i < n; i++)
        {
            var s = ccwContour.Segments[i];
            if (s.Kind == SegmentKind.Arc && s.Ccw)
            {
                double r = ArcRadius(s);
                if (r < minR)
                {
                    minR = r;
                }
            }

            int nextIdx = (i + 1) % n;
            if (!ccwContour.IsClosed && nextIdx == 0)
            {
                continue;
            }

            var tEnd = TangentAt(s, 1.0);
            var tStart = TangentAt(ccwContour.Segments[nextIdx], 0.0);
            double cross = Cross(tEnd, tStart);
            double dot = Dot(tEnd, tStart);

            // Rẽ trái đột ngột (góc nhọn nội tại không có cung bo) -> bán kính góc = 0
            if (cross > 0.05 || (cross >= -1e-4 && dot < 0.98))
            {
                return 0.0;
            }
        }

        return minR;
    }

    private static void AppendUnique(List<Point2D> pts, Point2D p)
    {
        if (pts.Count == 0 || Distance(pts[^1], p) > 1e-7)
        {
            pts.Add(p);
        }
    }

    private static double NormalizeAnglePos(double ang)
    {
        double twoPi = 2.0 * Math.PI;
        double m = ang % twoPi;
        return m < 0 ? m + twoPi : m;
    }
}
