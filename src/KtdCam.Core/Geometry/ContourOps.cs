using KtdCam.Core.Model;

namespace KtdCam.Core.Geometry;

/// <summary>Phép toán trên Contour: diện tích có dấu, chiều, đảo, đối xứng, biến đổi, làm phẳng.</summary>
public static class ContourOps
{
    /// <summary>
    /// Diện tích có dấu (dương = CCW), có tính cung theo định lý Green. Contour hở được coi như khép bằng đoạn thẳng End→Start.
    /// </summary>
    public static double SignedArea(Contour c)
    {
        double a = 0;
        foreach (var s in c.Segments)
        {
            if (s.Kind == SegmentKind.Line)
                a += 0.5 * GeoMath.Cross(s.Start, s.End);
            else
            {
                double r = SegmentOps.Radius(s), sw = SegmentOps.Sweep(s);
                a += 0.5 * (s.Center.X * (s.End.Y - s.Start.Y) - s.Center.Y * (s.End.X - s.Start.X) + r * r * sw);
            }
        }
        if (c.Segments.Count > 0)
        {
            var first = c.Segments[0].Start;
            var last = c.Segments[^1].End;
            a += 0.5 * GeoMath.Cross(last, first);
        }
        return a;
    }

    public static double Area(Contour c) => Math.Abs(SignedArea(c));
    public static bool IsCcw(Contour c) => SignedArea(c) > 0;

    public static double Length(Contour c) => c.Segments.Sum(SegmentOps.Length);

    /// <summary>Đảo chiều: đảo thứ tự đoạn và từng đoạn.</summary>
    public static Contour Reverse(Contour c)
    {
        var segs = new List<Segment>(c.Segments.Count);
        for (int i = c.Segments.Count - 1; i >= 0; i--) segs.Add(SegmentOps.Reverse(c.Segments[i]));
        return c with { Segments = segs };
    }

    /// <summary>
    /// Đối xứng: AboutX = qua trục X (y → -y), AboutY = qua trục Y (x → -x). Cung đảo Ccw; KHÔNG đảo thứ tự đoạn
    /// (việc giữ quy ước Outer CCW là của SetupTransform T13). FlipAxis.None → trả nguyên.
    /// </summary>
    public static Contour Mirror(Contour c, FlipAxis axis) => axis switch
    {
        FlipAxis.AboutX => Transform(c, Affine2D.MirrorAboutX),
        FlipAxis.AboutY => Transform(c, Affine2D.MirrorAboutY),
        _ => c,
    };

    public static CircleFeature Mirror(CircleFeature c, FlipAxis axis) => axis switch
    {
        FlipAxis.AboutX => c with { Center = Affine2D.MirrorAboutX.Apply(c.Center) },
        FlipAxis.AboutY => c with { Center = Affine2D.MirrorAboutY.Apply(c.Center) },
        _ => c,
    };

    /// <summary>Biến đổi affine; nếu định thức &lt; 0 (có đối xứng) thì Ccw của cung bị đảo.</summary>
    public static Contour Transform(Contour c, Affine2D m)
    {
        bool flip = m.Determinant < 0;
        var segs = new List<Segment>(c.Segments.Count);
        foreach (var s in c.Segments)
        {
            segs.Add(s.Kind == SegmentKind.Line
                ? new Segment(SegmentKind.Line, m.Apply(s.Start), m.Apply(s.End))
                : new Segment(SegmentKind.Arc, m.Apply(s.Start), m.Apply(s.End), m.Apply(s.Center), flip ? !s.Ccw : s.Ccw));
        }
        return c with { Segments = segs };
    }

    public static CircleFeature Transform(CircleFeature c, Affine2D m) =>
        c with { Center = m.Apply(c.Center), Radius = c.Radius * Math.Sqrt(Math.Abs(m.Determinant)) };

    public static (Point2D Min, Point2D Max) BBox(Contour c)
    {
        if (c.Segments.Count == 0) return (default, default);
        double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
        foreach (var s in c.Segments)
        {
            var (mn, mx) = SegmentOps.BBox(s);
            minX = Math.Min(minX, mn.X); minY = Math.Min(minY, mn.Y);
            maxX = Math.Max(maxX, mx.X); maxY = Math.Max(maxY, mx.Y);
        }
        return (new Point2D(minX, minY), new Point2D(maxX, maxY));
    }

    /// <summary>Số đoạn ≥ 1, điểm cuối ≡ điểm đầu trong dung sai Tol.Chain.</summary>
    public static bool IsGeometricallyClosed(Contour c) =>
        c.Segments.Count > 0 && GeoMath.Dist(c.Segments[0].Start, c.Segments[^1].End) <= Tol.Chain;

    /// <summary>
    /// Làm phẳng thành chuỗi điểm: số đoạn cung = ceil(θ / (2·acos(1 − tol/R))). Điểm đầu giữ nguyên;
    /// contour kín thì điểm cuối trùng điểm đầu (được thêm vào danh sách).
    /// </summary>
    public static List<Point2D> Flatten(Contour c, double chordTol = Tol.Flatten)
    {
        var pts = new List<Point2D>();
        if (c.Segments.Count == 0) return pts;
        pts.Add(c.Segments[0].Start);
        foreach (var s in c.Segments)
        {
            if (s.Kind == SegmentKind.Arc)
            {
                double r = SegmentOps.Radius(s), sw = Math.Abs(SegmentOps.Sweep(s));
                int n = ArcSegmentCount(r, sw, chordTol);
                for (int i = 1; i < n; i++) pts.Add(SegmentOps.PointAt(s, (double)i / n));
            }
            pts.Add(s.End);
        }
        return pts;
    }

    /// <summary>Điểm gần nhất của contour tới p và khoảng cách.</summary>
    public static (Point2D Point, double Dist, int SegIndex) Nearest(Contour c, Point2D p)
    {
        Point2D best = default; double bd = double.MaxValue; int bi = -1;
        for (int i = 0; i < c.Segments.Count; i++)
        {
            var q = SegmentOps.NearestPoint(c.Segments[i], p);
            double d = GeoMath.Dist(p, q);
            if (d < bd) { bd = d; best = q; bi = i; }
        }
        return (best, bd, bi);
    }

    /// <summary>Quay contour KÍN để bắt đầu (và kết thúc) tại điểm p nằm trên contour (cắt đoạn nếu cần).</summary>
    public static Contour RotateStart(Contour c, Point2D p)
    {
        if (!c.IsClosed || c.Segments.Count == 0) return c;
        var (pt, _, idx) = Nearest(c, p);
        var segs = c.Segments;
        var split = SegmentOps.SplitAt(segs[idx], pt);
        var res = new List<Segment>(segs.Count + 1);
        if (split == null)
        {
            // p trùng đầu hoặc cuối đoạn idx
            int start = GeoMath.Dist(pt, segs[idx].Start) < 1e-7 ? idx : (idx + 1) % segs.Count;
            for (int k = 0; k < segs.Count; k++) res.Add(segs[(start + k) % segs.Count]);
        }
        else
        {
            res.Add(split.Value.B);
            for (int k = 1; k < segs.Count; k++) res.Add(segs[(idx + k) % segs.Count]);
            res.Add(split.Value.A);
        }
        return c with { Segments = res };
    }

    /// <summary>Điểm p có nằm trong đa giác (làm phẳng) của contour kín không (even-odd).</summary>
    public static bool Contains(Contour c, Point2D p, double flattenTol = 0.01)
    {
        var poly = Flatten(c, flattenTol);
        bool inside = false;
        for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
        {
            var a = poly[i]; var b = poly[j];
            if ((a.Y > p.Y) != (b.Y > p.Y) && p.X < (b.X - a.X) * (p.Y - a.Y) / (b.Y - a.Y) + a.X) inside = !inside;
        }
        return inside;
    }

    public static int ArcSegmentCount(double radius, double sweepAbs, double chordTol)
    {
        if (sweepAbs < Tol.Eps || radius < Tol.Eps) return 1;
        double ratio = Math.Clamp(1 - chordTol / radius, -1, 1);
        double step = 2 * Math.Acos(ratio);
        if (step < 1e-9) step = 1e-9;
        return Math.Max(1, (int)Math.Ceiling(sweepAbs / step));
    }
}
