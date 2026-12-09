using KtdCam.Core.Geometry;

namespace KtdCam.Dxf;

/// <summary>
/// Nối chuỗi các đoạn thẳng/cung rời theo từng layer trong dung sai nối (mặc định 0.006 mm),
/// tự đảo chiều đoạn khi cần, và gộp các cung đồng tâm khép kín 360° thành CircleFeature.
/// </summary>
public static class SegmentChainer
{
    public sealed record ChainResult(
        IReadOnlyList<Contour> Contours,
        IReadOnlyList<CircleFeature> MergedCircles);

    public static ChainResult Chain(
        IReadOnlyList<Segment> segments,
        string layer,
        double chainTol,
        ref int contourCounter,
        ref int circleCounter)
    {
        var remaining = new List<Segment>(segments.Where(s =>
            s.Kind == SegmentKind.Arc || DxfGeometryHelper.Distance(s.Start, s.End) > Tol.Eps));

        var contours = new List<Contour>();
        var circles = new List<CircleFeature>();

        while (remaining.Count > 0)
        {
            var chain = new List<Segment> { remaining[0] };
            remaining.RemoveAt(0);

            // Mở rộng về phía cuối chuỗi
            while (TryFindAndTakeNearest(remaining, chain[^1].End, chainTol, appendAtEnd: true, out var next))
            {
                chain.Add(SnapStart(next, chain[^1].End));
            }

            // Mở rộng về phía đầu chuỗi
            while (TryFindAndTakeNearest(remaining, chain[0].Start, chainTol, appendAtEnd: false, out var prev))
            {
                chain.Insert(0, SnapEnd(prev, chain[0].Start));
            }

            bool isClosed = DxfGeometryHelper.Distance(chain[^1].End, chain[0].Start) <= chainTol;
            if (isClosed)
            {
                chain[^1] = SnapEnd(chain[^1], chain[0].Start);

                if (TryMergeAsCircle(chain, chainTol, out var center, out double radius))
                {
                    circleCounter++;
                    circles.Add(new CircleFeature($"CIR_{circleCounter}", center, radius, layer));
                    continue;
                }
            }

            contourCounter++;
            contours.Add(new Contour($"CTR_{contourCounter}", chain, isClosed, layer));
        }

        return new ChainResult(contours, circles);
    }

    private static bool TryFindAndTakeNearest(
        List<Segment> pool,
        Point2D target,
        double tol,
        bool appendAtEnd,
        out Segment matched)
    {
        int bestIdx = -1;
        bool bestNeedsReverse = false;
        double bestDist = tol + 1e-12;

        for (int i = 0; i < pool.Count; i++)
        {
            var seg = pool[i];
            double dStart = DxfGeometryHelper.Distance(target, seg.Start);
            double dEnd = DxfGeometryHelper.Distance(target, seg.End);

            if (appendAtEnd)
            {
                // Cần seg.Start nối vào target (hoặc đảo seg để seg.End nối vào target)
                if (dStart < bestDist)
                {
                    bestDist = dStart;
                    bestIdx = i;
                    bestNeedsReverse = false;
                }

                if (dEnd < bestDist)
                {
                    bestDist = dEnd;
                    bestIdx = i;
                    bestNeedsReverse = true;
                }
            }
            else
            {
                // Chèn trước đầu chuỗi: cần seg.End nối vào target (hoặc đảo seg để seg.Start nối vào target)
                if (dEnd < bestDist)
                {
                    bestDist = dEnd;
                    bestIdx = i;
                    bestNeedsReverse = false;
                }

                if (dStart < bestDist)
                {
                    bestDist = dStart;
                    bestIdx = i;
                    bestNeedsReverse = true;
                }
            }
        }

        if (bestIdx < 0)
        {
            matched = default!;
            return false;
        }

        var chosen = pool[bestIdx];
        pool.RemoveAt(bestIdx);
        matched = bestNeedsReverse ? DxfGeometryHelper.Reverse(chosen) : chosen;
        return true;
    }

    private static Segment SnapStart(Segment seg, Point2D start) =>
        seg with { Start = start };

    private static Segment SnapEnd(Segment seg, Point2D end) =>
        seg with { End = end };

    private static bool TryMergeAsCircle(
        IReadOnlyList<Segment> chain,
        double tol,
        out Point2D center,
        out double radius)
    {
        center = default;
        radius = 0;

        if (chain.Count < 2 || chain.Any(s => s.Kind != SegmentKind.Arc))
        {
            return false;
        }

        bool expectedCcw = chain[0].Ccw;
        var refCenter = chain[0].Center;
        double refRadius = DxfGeometryHelper.Distance(chain[0].Start, refCenter);
        if (refRadius <= Tol.Eps)
        {
            return false;
        }

        double sumCx = 0, sumCy = 0, sumR = 0, totalSweep = 0;

        foreach (var seg in chain)
        {
            if (seg.Ccw != expectedCcw)
            {
                return false;
            }

            if (DxfGeometryHelper.Distance(seg.Center, refCenter) > tol)
            {
                return false;
            }

            double r = DxfGeometryHelper.Distance(seg.Start, seg.Center);
            if (Math.Abs(r - refRadius) > tol)
            {
                return false;
            }

            double a0 = Math.Atan2(seg.Start.Y - seg.Center.Y, seg.Start.X - seg.Center.X);
            double a1 = Math.Atan2(seg.End.Y - seg.Center.Y, seg.End.X - seg.Center.X);
            double sweep = seg.Ccw ? a1 - a0 : a0 - a1;
            while (sweep <= Tol.Eps)
            {
                sweep += 2.0 * Math.PI;
            }

            totalSweep += sweep;
            sumCx += seg.Center.X;
            sumCy += seg.Center.Y;
            sumR += r;
        }

        // Phải tạo thành đúng 1 vòng tròn kín (~2*pi)
        if (Math.Abs(totalSweep - 2.0 * Math.PI) > 0.05)
        {
            return false;
        }

        center = new Point2D(sumCx / chain.Count, sumCy / chain.Count);
        radius = sumR / chain.Count;
        return true;
    }
}
