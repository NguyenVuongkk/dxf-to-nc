namespace KtdCam.Core.Geometry;

/// <summary>
/// Khớp đường tròn Kasa least-squares và khớp cung tham lam + fallback Biarc (T02).
/// Đảm bảo sai số điểm ≤ tol, không sinh cung R > maxArcRadius (chuyển thành Line), tách cung 360° thành 2 nửa.
/// </summary>
public static class ArcFitter
{
    public sealed record CircleFitResult(Point2D Center, double Radius, double MaxError, double RmsError);

    /// <summary>
    /// Khớp đường tròn theo phương pháp bình phương tối thiểu đại số Kasa (port fit_ring) trên tọa độ đã dời tâm để tránh sai số dấu phẩy động.
    /// </summary>
    public static CircleFitResult? FitCircleKasa(IReadOnlyList<Point2D> points)
    {
        int n = points.Count;
        if (n < 3)
        {
            return null;
        }

        double mx = 0, my = 0;
        for (int i = 0; i < n; i++)
        {
            mx += points[i].X;
            my += points[i].Y;
        }

        mx /= n;
        my /= n;

        double sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0;
        for (int i = 0; i < n; i++)
        {
            double u = points[i].X - mx;
            double v = points[i].Y - my;
            double z = u * u + v * v;
            sxx += u * u;
            syy += v * v;
            sxy += u * v;
            sxz += u * z;
            syz += v * z;
        }

        double det = sxx * syy - sxy * sxy;
        if (Math.Abs(det) <= 1e-18)
        {
            return null;
        }

        double uc = 0.5 * (sxz * syy - syz * sxy) / det;
        double vc = 0.5 * (sxx * syz - sxy * sxz) / det;

        var center = new Point2D(mx + uc, my + vc);

        // Tính bán kính trung bình thực tế và sai số hướng tâm lớn nhất
        double sumR = 0;
        for (int i = 0; i < n; i++)
        {
            sumR += GeometryOps.Distance(points[i], center);
        }

        double radius = sumR / n;
        if (!double.IsFinite(radius) || radius <= Tol.Eps)
        {
            return null;
        }

        double maxErr = 0;
        double sumSqErr = 0;
        for (int i = 0; i < n; i++)
        {
            double err = Math.Abs(GeometryOps.Distance(points[i], center) - radius);
            if (err > maxErr) maxErr = err;
            sumSqErr += err * err;
        }

        return new CircleFitResult(center, radius, maxErr, Math.Sqrt(sumSqErr / n));
    }

    /// <summary>
    /// Khớp biarc (2 cung tiếp tuyến liên tục) giữa 2 điểm đầu/cuối với 2 vector tiếp tuyến t0, t1.
    /// </summary>
    public static IReadOnlyList<Segment> FitBiarc(Point2D p0, Point2D t0, Point2D p1, Point2D t1, double maxArcRadius = 5000.0)
    {
        var v = GeometryOps.Sub(p1, p0);
        double distSq = GeometryOps.LengthSq(v);
        if (distSq <= Tol.Eps)
        {
            return [];
        }

        t0 = GeometryOps.Normalize(t0);
        t1 = GeometryOps.Normalize(t1);
        var sumT = GeometryOps.Add(t0, t1);
        double denom = 2.0 * (1.0 - GeometryOps.Dot(t0, t1));

        double d;
        if (Math.Abs(denom) < 1e-9)
        {
            double vDotT = GeometryOps.Dot(v, t0);
            if (Math.Abs(vDotT) < 1e-9)
            {
                return [new Segment(SegmentKind.Line, p0, p1)];
            }

            d = distSq / (4.0 * vDotT);
        }
        else
        {
            double b = GeometryOps.Dot(v, sumT);
            double disc = b * b + denom * distSq;
            if (disc < 0)
            {
                return [new Segment(SegmentKind.Line, p0, p1)];
            }

            d = (-b + Math.Sqrt(disc)) / denom;
        }

        if (!double.IsFinite(d) || Math.Abs(d) <= Tol.Eps)
        {
            return [new Segment(SegmentKind.Line, p0, p1)];
        }

        var pm = GeometryOps.Scale(
            GeometryOps.Add(
                GeometryOps.Add(p0, p1),
                GeometryOps.Scale(GeometryOps.Sub(t0, t1), d)),
            0.5);

        var seg1 = ArcFromPointTangentEnd(p0, t0, pm, maxArcRadius);
        var seg2 = ArcFromPointTangentEnd(pm, GeometryOps.Normalize(GeometryOps.Sub(
            GeometryOps.Scale(GeometryOps.Sub(pm, p0), 2.0 * GeometryOps.Dot(GeometryOps.Sub(pm, p0), t0) / Math.Max(Tol.Eps, GeometryOps.LengthSq(GeometryOps.Sub(pm, p0)))),
            t0)), p1, maxArcRadius);

        return [.. seg1, .. seg2];
    }

    /// <summary>
    /// Khớp polyline điểm thành Contour gồm Line và Arc với sai số ≤ tol (T02).
    /// Ưu tiên đoạn thẳng dài (thẳng hàng trong tol), sau đó mở rộng tham lam cung Kasa dài nhất có tiếp tuyến liên tục.
    /// </summary>
    public static Contour FitArcs(
        IReadOnlyList<Point2D> points,
        double tol = Tol.ArcFit,
        double maxArcRadius = 5000.0,
        bool isClosed = false,
        string layer = "",
        string id = "FIT")
    {
        var pts = DeduplicatePoints(points, isClosed);
        if (pts.Count < 2)
        {
            return new Contour(id, [], false, layer);
        }

        if (isClosed)
        {
            pts.Add(pts[0]);
        }

        // Nếu toàn bộ polyline kín nằm trên đúng 1 đường tròn -> khớp luôn 1 vòng tròn (tách 2 nửa cung)
        if (isClosed && pts.Count >= 5)
        {
            var fullCircle = TryFitWholeCircle(pts, tol, maxArcRadius);
            if (fullCircle is not null)
            {
                return new Contour(id, fullCircle, IsClosed: true, layer);
            }
        }

        // Phát hiện các góc nhọn (sharp corners) để chia polyline thành các cung/đoạn trơn độc lập
        var breakIndices = FindSharpCorners(pts, isClosed, angleDegThreshold: 25.0);

        var allSegments = new List<Segment>();
        for (int b = 0; b < breakIndices.Count - 1; b++)
        {
            int from = breakIndices[b];
            int to = breakIndices[b + 1];
            FitSmoothChain(pts, from, to, tol, maxArcRadius, allSegments);
        }

        // Bảo đảm khép kín chính xác nếu isClosed
        if (isClosed && allSegments.Count > 0 && GeometryOps.Distance(allSegments[^1].End, allSegments[0].Start) <= Math.Max(tol, Tol.Chain))
        {
            var last = allSegments[^1];
            allSegments[^1] = last with { End = allSegments[0].Start };
        }

        return new Contour(id, allSegments, isClosed && allSegments.Count > 0, layer);
    }

    private static IReadOnlyList<Segment>? TryFitWholeCircle(List<Point2D> closedPts, double tol, double maxArcRadius)
    {
        // closedPts[^1] == closedPts[0]; cần ít nhất 8 đỉnh để phân biệt đường tròn đã làm phẳng với đa giác (hình chữ nhật 4 đỉnh luôn nội tiếp đường tròn!)
        var ring = closedPts.GetRange(0, closedPts.Count - 1);
        if (ring.Count < 8)
        {
            return null;
        }

        var fit = FitCircleKasa(ring);
        if (fit is null || fit.Radius > maxArcRadius || fit.MaxError > tol)
        {
            return null;
        }

        // Kiểm tra độ võng dây cung (sagitta) giữa mọi cặp đỉnh liên tiếp <= max(2*tol, 0.02)
        double maxAllowedSagitta = Math.Max(tol * 2.0, 0.02);
        for (int i = 0; i < ring.Count; i++)
        {
            double chord = GeometryOps.Distance(ring[i], ring[(i + 1) % ring.Count]);
            if (ChordSagitta(fit.Radius, chord) > maxAllowedSagitta)
            {
                return null;
            }
        }

        // Kiểm tra chiều quay đơn điệu
        double signedArea = 0;
        for (int i = 0; i < ring.Count; i++)
        {
            var a = ring[i];
            var b = ring[(i + 1) % ring.Count];
            signedArea += a.X * b.Y - b.X * a.Y;
        }

        bool ccw = signedArea >= 0;
        return GeometryOps.SplitArcIfFull(ring[0], ring[0], fit.Center, ccw);
    }

    private static double ChordSagitta(double radius, double chord)
    {
        double half = chord * 0.5;
        if (half >= radius)
        {
            return radius;
        }

        return radius - Math.Sqrt(radius * radius - half * half);
    }

    private static void FitSmoothChain(
        List<Point2D> pts,
        int startIdx,
        int endIdx,
        double tol,
        double maxArcRadius,
        List<Segment> output)
    {
        int i = startIdx;
        while (i < endIdx)
        {
            // 1. Thử mở rộng đoạn thẳng dài nhất nằm trong tol
            int lineEnd = ExtendLine(pts, i, endIdx, tol);

            // 2. Thử mở rộng cung tròn Kasa dài nhất nằm trong tol
            int arcEnd = i + 1;
            Segment? bestArc = null;
            if (endIdx - i >= 3)
            {
                (arcEnd, bestArc) = ExtendArc(pts, i, endIdx, tol, maxArcRadius);
            }

            // Ưu tiên đoạn thẳng nếu nó dài bằng hoặc hơn đáng kể, hoặc nếu cung có R quá lớn / quá ngắn
            int lineSpan = lineEnd - i;
            int arcSpan = arcEnd - i;

            if (bestArc is not null && arcSpan > lineSpan && arcSpan >= 3)
            {
                // Bảo đảm không sinh cung 360° trong 1 Segment
                output.AddRange(GeometryOps.SplitArcIfFull(bestArc.Start, bestArc.End, bestArc.Center, bestArc.Ccw));
                i = arcEnd;
            }
            else
            {
                var pStart = pts[i];
                var pEnd = pts[lineEnd];
                if (GeometryOps.Distance(pStart, pEnd) > Tol.Eps)
                {
                    output.Add(new Segment(SegmentKind.Line, pStart, pEnd));
                }

                i = lineEnd;
            }
        }
    }

    private static int ExtendLine(List<Point2D> pts, int start, int limit, double tol)
    {
        int best = start + 1;
        for (int end = start + 2; end <= limit; end++)
        {
            if (MaxLineDeviation(pts, start, end) <= tol)
            {
                best = end;
            }
            else
            {
                break;
            }
        }

        return best;
    }

    private static double MaxLineDeviation(List<Point2D> pts, int start, int end)
    {
        var a = pts[start];
        var b = pts[end];
        double maxDev = 0;
        for (int k = start + 1; k < end; k++)
        {
            double d = GeometryOps.PointToSegmentDistance(pts[k], a, b);
            if (d > maxDev)
            {
                maxDev = d;
            }
        }

        return maxDev;
    }

    private static (int EndIdx, Segment? Arc) ExtendArc(
        List<Point2D> pts,
        int start,
        int limit,
        double tol,
        double maxArcRadius)
    {
        int bestEnd = start + 1;
        Segment? bestSeg = null;

        // Mở rộng tham lam để tìm cung dài nhất thỏa sai số <= tol và góc quét đơn điệu
        int curEnd = start + 2;
        while (curEnd <= limit)
        {
            if (TryBuildValidArc(pts, start, curEnd, tol, maxArcRadius, out var seg))
            {
                bestEnd = curEnd;
                bestSeg = seg;
                curEnd++;
            }
            else
            {
                // Nếu đã tìm thấy cung dài, dừng ngay
                if (bestSeg is not null)
                {
                    break;
                }

                // Thử thêm tối đa 2 điểm trong trường hợp 3 điểm đầu gần thẳng hàng
                if (curEnd - start <= 5 && curEnd < limit)
                {
                    curEnd++;
                    continue;
                }

                break;
            }
        }

        return (bestEnd, bestSeg);
    }

    private static bool TryBuildValidArc(
        List<Point2D> pts,
        int start,
        int end,
        double tol,
        double maxArcRadius,
        out Segment? segment)
    {
        segment = null;
        int count = end - start + 1;
        if (count < 4)
        {
            return false;
        }

        // Bỏ qua nếu đoạn này thực chất là đường thẳng (độ võng < tol * 0.5)
        if (MaxLineDeviation(pts, start, end) <= tol * 0.5)
        {
            return false;
        }

        var slice = new Point2D[count];
        for (int i = 0; i < count; i++)
        {
            slice[i] = pts[start + i];
        }

        var fit = FitCircleKasa(slice);
        if (fit is null || fit.Radius > maxArcRadius || fit.MaxError > tol)
        {
            return false;
        }

        // Kiểm tra sagitta giữa các điểm liên tiếp để không gộp cạnh thẳng dài vào cung
        double maxAllowedSagitta = Math.Max(tol * 2.5, 0.02);
        for (int i = 0; i < count - 1; i++)
        {
            double subChord = GeometryOps.Distance(slice[i], slice[i + 1]);
            if (ChordSagitta(fit.Radius, subChord) > maxAllowedSagitta)
            {
                return false;
            }
        }

        // Điều chỉnh tâm chính xác đi qua 2 điểm đầu/cuối với bán kính đã khớp để tránh lệch PS0020
        var p0 = slice[0];
        var p1 = slice[^1];
        double chord = GeometryOps.Distance(p0, p1);
        if (chord <= Tol.Eps)
        {
            return false;
        }

        // Xác định chiều quay CCW/CW từ các góc liên tiếp quanh fit.Center
        double totalSignedSweep = 0;
        double prevAng = Math.Atan2(slice[0].Y - fit.Center.Y, slice[0].X - fit.Center.X);
        int posSteps = 0, negSteps = 0;

        for (int i = 1; i < count; i++)
        {
            double ang = Math.Atan2(slice[i].Y - fit.Center.Y, slice[i].X - fit.Center.X);
            double dAng = NormalizeAngleSigned(ang - prevAng);
            if (dAng > 1e-6) posSteps++;
            else if (dAng < -1e-6) negSteps++;
            totalSignedSweep += dAng;
            prevAng = ang;
        }

        // Phải đơn điệu 1 chiều và không quá 355° trong 1 đoạn mở
        if ((posSteps > 0 && negSteps > 0) || Math.Abs(totalSignedSweep) < 1e-4 || Math.Abs(totalSignedSweep) > 2.0 * Math.PI - 0.05)
        {
            return false;
        }

        bool ccw = totalSignedSweep > 0;

        // Chiếu tâm lên đường trung trực của dây cung (p0, p1) để |p0 - c| == |p1 - c| tuyệt đối!
        var mid = new Point2D(0.5 * (p0.X + p1.X), 0.5 * (p0.Y + p1.Y));
        var perp = GeometryOps.Normalize(GeometryOps.PerpLeft(GeometryOps.Sub(p1, p0)));
        double projDist = GeometryOps.Dot(GeometryOps.Sub(fit.Center, mid), perp);
        var exactCenter = GeometryOps.Add(mid, GeometryOps.Scale(perp, projDist));
        double exactR = GeometryOps.Distance(p0, exactCenter);

        if (exactR > maxArcRadius || exactR <= Tol.Eps)
        {
            return false;
        }

        // Kiểm tra lại sai số hướng tâm với exactCenter/exactR
        for (int i = 1; i < count - 1; i++)
        {
            double err = Math.Abs(GeometryOps.Distance(slice[i], exactCenter) - exactR);
            if (err > tol)
            {
                return false;
            }
        }

        // Kiểm tra điểm giữa nằm đúng phía cung (không bị lật cung bù 360°-θ)
        var candidate = new Segment(SegmentKind.Arc, p0, p1, exactCenter, ccw);
        double midSweep = GeometryOps.ArcSweepRad(candidate);
        if (Math.Abs(midSweep - Math.Abs(totalSignedSweep)) > 0.35)
        {
            return false;
        }

        segment = candidate;
        return true;
    }

    private static IReadOnlyList<Segment> ArcFromPointTangentEnd(Point2D p0, Point2D t0, Point2D p1, double maxArcRadius)
    {
        var chord = GeometryOps.Sub(p1, p0);
        double chordLenSq = GeometryOps.LengthSq(chord);
        if (chordLenSq <= Tol.Eps)
        {
            return [];
        }

        var n0 = GeometryOps.PerpLeft(t0);
        double denom = 2.0 * GeometryOps.Dot(chord, n0);
        if (Math.Abs(denom) <= 1e-9)
        {
            return [new Segment(SegmentKind.Line, p0, p1)];
        }

        double signedR = chordLenSq / denom;
        if (!double.IsFinite(signedR) || Math.Abs(signedR) > maxArcRadius)
        {
            return [new Segment(SegmentKind.Line, p0, p1)];
        }

        var center = GeometryOps.Add(p0, GeometryOps.Scale(n0, signedR));
        bool ccw = signedR > 0;
        return GeometryOps.SplitArcIfFull(p0, p1, center, ccw);
    }

    private static List<int> FindSharpCorners(List<Point2D> pts, bool isClosed, double angleDegThreshold)
    {
        int n = pts.Count;
        var breaks = new List<int> { 0 };
        double cosThresh = Math.Cos(angleDegThreshold * Math.PI / 180.0);

        // Chú ý: nếu isClosed, pts[^1] == pts[0]
        int lastInterior = n - 2;
        for (int i = 1; i <= lastInterior; i++)
        {
            var vPrev = GeometryOps.Normalize(GeometryOps.Sub(pts[i], pts[i - 1]));
            var vNext = GeometryOps.Normalize(GeometryOps.Sub(pts[i + 1], pts[i]));
            double dot = GeometryOps.Dot(vPrev, vNext);
            if (dot < cosThresh)
            {
                breaks.Add(i);
            }
        }

        breaks.Add(n - 1);
        return breaks;
    }

    private static List<Point2D> DeduplicatePoints(IReadOnlyList<Point2D> points, bool isClosed)
    {
        var list = new List<Point2D>(points.Count);
        foreach (var p in points)
        {
            if (list.Count == 0 || GeometryOps.Distance(list[^1], p) > 1e-7)
            {
                list.Add(p);
            }
        }

        if (isClosed && list.Count > 1 && GeometryOps.Distance(list[^1], list[0]) <= 1e-7)
        {
            list.RemoveAt(list.Count - 1);
        }

        return list;
    }

    private static double NormalizeAngleSigned(double ang)
    {
        while (ang > Math.PI) ang -= 2.0 * Math.PI;
        while (ang <= -Math.PI) ang += 2.0 * Math.PI;
        return ang;
    }
}
