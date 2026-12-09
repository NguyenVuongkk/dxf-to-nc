namespace KtdCam.Core.Geometry;

/// <summary>Bo góc đa giác và đo bán kính góc trong nhỏ nhất.</summary>
public static class Fillet
{
    /// <summary>
    /// Bo tròn mọi góc (lồi và lõm) của contour chỉ gồm Line bằng cung tiếp tuyến bán kính r.
    /// Nếu 2 cạnh kề quá ngắn, bán kính góc đó tự giảm sao cho độ dài tiếp tuyến ≤ 1/2 cạnh ngắn hơn.
    /// Contour hở: đầu mút giữ nguyên. Gặp Segment không phải Line → ArgumentException.
    /// </summary>
    public static Contour FilletPoly(Contour contour, double r)
    {
        if (r <= 0) return contour;
        if (contour.Segments.Any(s => s.Kind != SegmentKind.Line))
            throw new ArgumentException("FilletPoly chỉ nhận contour gồm các đoạn thẳng (hãy làm phẳng cung trước).", nameof(contour));
        var segs = contour.Segments;
        int m = segs.Count;
        if (m < 2) return contour;

        bool closed = contour.IsClosed;
        // đỉnh thứ k là điểm Start của đoạn k (k=0..m-1) và (khi hở) End của đoạn m-1
        int cornerCount = closed ? m : m - 1;           // số góc: giữa đoạn k-1 và k
        var cornerPts = new List<(Point2D inT, Point2D outT, Point2D center, bool ccw, bool filleted, Point2D vertex)>();

        for (int c = 0; c < cornerCount; c++)
        {
            // góc tại điểm nối đoạn a → đoạn b
            int ia = closed ? (c + m - 1) % m : c;
            int ib = closed ? c : c + 1;
            var sa = segs[ia]; var sb = segs[ib];
            var v = sb.Start;
            var d1 = GeoMath.Normalize(GeoMath.Sub(sa.End, sa.Start));
            var d2 = GeoMath.Normalize(GeoMath.Sub(sb.End, sb.Start));
            double phi = Math.Atan2(GeoMath.Cross(d1, d2), GeoMath.Dot(d1, d2));
            double aphi = Math.Abs(phi);
            if (aphi < 1e-9 || Math.PI - aphi < 1e-9)
            {
                cornerPts.Add((v, v, default, true, false, v));
                continue;
            }
            double len1 = SegmentOps.Length(sa), len2 = SegmentOps.Length(sb);
            double tanHalf = Math.Tan(aphi / 2);
            double t = r * tanHalf;
            double tmax = 0.5 * Math.Min(len1, len2);
            if (t > tmax) t = tmax;
            double reff = t / tanHalf;
            var inT = GeoMath.Sub(v, GeoMath.Mul(d1, t));
            var outT = GeoMath.Add(v, GeoMath.Mul(d2, t));
            var center = GeoMath.Add(inT, GeoMath.Mul(GeoMath.Perp(d1), reff * Math.Sign(phi)));
            cornerPts.Add((inT, outT, center, phi > 0, true, v));
        }

        var outSegs = new List<Segment>();
        if (closed)
        {
            for (int c = 0; c < cornerCount; c++)
            {
                var cur = cornerPts[c];
                if (cur.filleted) outSegs.Add(SegmentOps.Arc(cur.inT, cur.outT, cur.center, cur.ccw));
                var next = cornerPts[(c + 1) % cornerCount];
                if (GeoMath.Dist(cur.outT, next.inT) > Tol.Eps) outSegs.Add(SegmentOps.Line(cur.outT, next.inT));
            }
        }
        else
        {
            var cursor = segs[0].Start;
            for (int c = 0; c < cornerCount; c++)
            {
                var cp = cornerPts[c];
                if (GeoMath.Dist(cursor, cp.inT) > Tol.Eps) outSegs.Add(SegmentOps.Line(cursor, cp.inT));
                if (cp.filleted) outSegs.Add(SegmentOps.Arc(cp.inT, cp.outT, cp.center, cp.ccw));
                cursor = cp.outT;
            }
            var end = segs[m - 1].End;
            if (GeoMath.Dist(cursor, end) > Tol.Eps) outSegs.Add(SegmentOps.Line(cursor, end));
        }
        return contour with { Segments = outSegs };
    }

    /// <summary>
    /// Bán kính góc trong (lõm) nhỏ nhất của contour: góc nhọn giữa 2 đoạn → 0; cung lõm → R của cung.
    /// "Lõm" xác định theo chiều contour (CCW: rẽ phải / cung CW là lõm). Không có góc lõm → +∞.
    /// Contour hở được xét theo chiều đi như đã cho (coi là CCW).
    /// </summary>
    public static double MinInternalCornerRadius(Contour c)
    {
        var segs = c.Segments;
        if (segs.Count == 0) return double.PositiveInfinity;
        bool ccw = !c.IsClosed || ContourOps.SignedArea(c) >= 0;
        double best = double.PositiveInfinity;

        foreach (var s in segs)
        {
            if (s.Kind == SegmentKind.Arc && s.Ccw != ccw) best = Math.Min(best, SegmentOps.Radius(s));
        }

        int pairs = c.IsClosed ? segs.Count : segs.Count - 1;
        for (int k = 0; k < pairs; k++)
        {
            var a = segs[k]; var b = segs[(k + 1) % segs.Count];
            var ta = SegmentOps.TangentAt(a, 1); var tb = SegmentOps.TangentAt(b, 0);
            double cross = GeoMath.Cross(ta, tb), dot = GeoMath.Dot(ta, tb);
            double turn = Math.Atan2(cross, dot);
            if (Math.Abs(turn) < 1e-6) continue;           // tiếp tuyến liên tục
            bool concave = ccw ? turn < 0 : turn > 0;
            if (concave) best = 0;
        }
        return best;
    }
}
