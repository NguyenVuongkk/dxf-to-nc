namespace KtdCam.Core.Geometry;

/// <summary>Phép toán trên một Segment (đường thẳng / cung). Góc tính bằng radian.</summary>
public static class SegmentOps
{
    public static Segment Line(Point2D a, Point2D b) => new(SegmentKind.Line, a, b);

    public static Segment Arc(Point2D start, Point2D end, Point2D center, bool ccw) =>
        new(SegmentKind.Arc, start, end, center, ccw);

    public static double Radius(Segment s) => s.Kind == SegmentKind.Arc ? GeoMath.Dist(s.Start, s.Center) : double.PositiveInfinity;

    public static double StartAngle(Segment s) => GeoMath.AngleOf(GeoMath.Sub(s.Start, s.Center));
    public static double EndAngle(Segment s) => GeoMath.AngleOf(GeoMath.Sub(s.End, s.Center));

    /// <summary>
    /// Góc quét có dấu: dương = CCW, âm = CW; 0 với đoạn thẳng. Cung có Start≡End (suy biến) coi là 0
    /// (hợp đồng cấm cung 360° trong 1 Segment).
    /// </summary>
    public static double Sweep(Segment s)
    {
        if (s.Kind == SegmentKind.Line) return 0;
        double a0 = StartAngle(s), a1 = EndAngle(s);
        double d = s.Ccw ? GeoMath.NormalizeAngle(a1 - a0) : GeoMath.NormalizeAngle(a0 - a1);
        if (d < 1e-12 || GeoMath.TwoPi - d < 1e-12) return 0;
        return s.Ccw ? d : -d;
    }

    public static double Length(Segment s) =>
        s.Kind == SegmentKind.Line ? GeoMath.Dist(s.Start, s.End) : Radius(s) * Math.Abs(Sweep(s));

    /// <summary>Điểm tại tham số t∈[0,1] (t=0 → Start, t=1 → End chính xác).</summary>
    public static Point2D PointAt(Segment s, double t)
    {
        if (t <= 0) return s.Start;
        if (t >= 1) return s.End;
        if (s.Kind == SegmentKind.Line) return GeoMath.Lerp(s.Start, s.End, t);
        double ang = StartAngle(s) + Sweep(s) * t, r = Radius(s);
        return new Point2D(s.Center.X + r * Math.Cos(ang), s.Center.Y + r * Math.Sin(ang));
    }

    /// <summary>Tiếp tuyến đơn vị theo chiều đi tại tham số t.</summary>
    public static Point2D TangentAt(Segment s, double t)
    {
        if (s.Kind == SegmentKind.Line) return GeoMath.Normalize(GeoMath.Sub(s.End, s.Start));
        double ang = StartAngle(s) + Sweep(s) * Math.Clamp(t, 0, 1);
        return s.Ccw ? new Point2D(-Math.Sin(ang), Math.Cos(ang)) : new Point2D(Math.Sin(ang), -Math.Cos(ang));
    }

    public static (Point2D Min, Point2D Max) BBox(Segment s)
    {
        double minX = Math.Min(s.Start.X, s.End.X), maxX = Math.Max(s.Start.X, s.End.X);
        double minY = Math.Min(s.Start.Y, s.End.Y), maxY = Math.Max(s.Start.Y, s.End.Y);
        if (s.Kind == SegmentKind.Arc)
        {
            double r = Radius(s), a0 = StartAngle(s), sw = Math.Abs(Sweep(s));
            for (int q = 0; q < 4; q++)
            {
                double theta = q * Math.PI / 2;
                double rel = s.Ccw ? GeoMath.NormalizeAngle(theta - a0) : GeoMath.NormalizeAngle(a0 - theta);
                if (rel <= sw)
                {
                    double x = s.Center.X + r * Math.Cos(theta), y = s.Center.Y + r * Math.Sin(theta);
                    minX = Math.Min(minX, x); maxX = Math.Max(maxX, x);
                    minY = Math.Min(minY, y); maxY = Math.Max(maxY, y);
                }
            }
        }
        return (new Point2D(minX, minY), new Point2D(maxX, maxY));
    }

    /// <summary>Đảo chiều đi: Start↔End, Ccw đảo.</summary>
    public static Segment Reverse(Segment s) =>
        s.Kind == SegmentKind.Line ? new Segment(SegmentKind.Line, s.End, s.Start)
                                   : new Segment(SegmentKind.Arc, s.End, s.Start, s.Center, !s.Ccw);

    /// <summary>Bulge = tan(θ/4); dấu + = CCW. Đoạn thẳng → 0.</summary>
    public static double ToBulge(Segment s) => s.Kind == SegmentKind.Line ? 0 : Math.Tan(Sweep(s) / 4);

    /// <summary>Tạo Segment từ 2 điểm và bulge (|bulge|≈0 → Line).</summary>
    public static Segment FromBulge(Point2D p0, Point2D p1, double bulge)
    {
        double chord = GeoMath.Dist(p0, p1);
        if (Math.Abs(bulge) < 1e-12 || chord < Tol.Eps) return Line(p0, p1);
        // 1/tan(θ/2) = (1 - b²)/(2b) với b = tan(θ/4); b = ±1 cho tâm đúng trung điểm.
        double d = (chord / 2) * (1 - bulge * bulge) / (2 * bulge);
        var left = GeoMath.Perp(GeoMath.Normalize(GeoMath.Sub(p1, p0)));
        var center = GeoMath.Add(GeoMath.Mid(p0, p1), GeoMath.Mul(left, d));
        return Arc(p0, p1, center, bulge > 0);
    }

    /// <summary>Điểm gần nhất trên đoạn (đoạn thẳng hoặc cung, kể cả đầu mút) tới p.</summary>
    public static Point2D NearestPoint(Segment s, Point2D p)
    {
        if (s.Kind == SegmentKind.Line)
        {
            var d = GeoMath.Sub(s.End, s.Start);
            double l2 = GeoMath.Dot(d, d);
            if (l2 < Tol.Eps) return s.Start;
            double t = Math.Clamp(GeoMath.Dot(GeoMath.Sub(p, s.Start), d) / l2, 0, 1);
            return t <= 0 ? s.Start : t >= 1 ? s.End : GeoMath.Lerp(s.Start, s.End, t);
        }
        double r = Radius(s), sw = Math.Abs(Sweep(s));
        var v = GeoMath.Sub(p, s.Center);
        double a = GeoMath.AngleOf(v);
        double rel = s.Ccw ? GeoMath.NormalizeAngle(a - StartAngle(s)) : GeoMath.NormalizeAngle(StartAngle(s) - a);
        if (rel <= sw && GeoMath.Length(v) > Tol.Eps)
            return new Point2D(s.Center.X + r * Math.Cos(a), s.Center.Y + r * Math.Sin(a));
        return GeoMath.Dist(p, s.Start) <= GeoMath.Dist(p, s.End) ? s.Start : s.End;
    }

    /// <summary>Cắt đoạn tại điểm p (nằm trên đoạn) thành 2 đoạn cùng loại; null nếu p trùng đầu mút.</summary>
    public static (Segment A, Segment B)? SplitAt(Segment s, Point2D p)
    {
        if (GeoMath.Dist(p, s.Start) < 1e-7 || GeoMath.Dist(p, s.End) < 1e-7) return null;
        return s.Kind == SegmentKind.Line
            ? (Line(s.Start, p), Line(p, s.End))
            : (Arc(s.Start, p, s.Center, s.Ccw), Arc(p, s.End, s.Center, s.Ccw));
    }
}
