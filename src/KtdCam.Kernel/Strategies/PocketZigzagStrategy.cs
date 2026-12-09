using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Chiến lược phay hốc Zig-Zag (T09): cắt song song theo góc ZigAngleDeg trong vùng R0 = Offset(region, −(Rdao + StockXY)),
/// nối các đoạn kề nhau trong vùng không nhấc dao, vào dao Ramp ở đường đầu tiên, và luôn thêm vòng contour bao R0 phay thuận.
/// </summary>
public sealed class PocketZigzagStrategy : IToolpathStrategy
{
    private readonly IGeometryKernel _kernel;

    public PocketZigzagStrategy(IGeometryKernel kernel)
    {
        _kernel = kernel ?? throw new ArgumentNullException(nameof(kernel));
    }

    public OpKind Kind => OpKind.PocketZigzag;

    public StrategyResult Generate(StrategyInput input)
    {
        var issues = new List<Issue>();
        var op = input.Op;
        var tool = input.Tool;
        var cut = op.Cut;

        if (op.Params is not PocketParams pp)
        {
            issues.Add(new Issue(Severity.Error, "ZIGZAG_INVALID_PARAMS",
                $"Nguyên công '{op.Name}' không chứa tham số PocketParams hợp lệ.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        if (tool.Diameter <= Tol.Eps || cut.Depth <= Tol.Eps)
        {
            issues.Add(new Issue(Severity.Error, "ZIGZAG_INVALID_INPUT",
                $"Đường kính dao ({tool.Diameter}) và độ sâu ({cut.Depth}) phải dương.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var selectedContours = SelectClosedContours(input.Geometry, op.GeometryIds);
        if (selectedContours.Count == 0)
        {
            issues.Add(new Issue(Severity.Error, "ZIGZAG_NO_GEOMETRY",
                $"Không có biên dạng kín nào cho nguyên công hốc Zig-Zag '{op.Name}'.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var regions = _kernel.BuildRegions(selectedContours);
        double toolRadius = tool.Diameter * 0.5;
        double roughOffset = -(toolRadius + Math.Max(0.0, cut.StockXY));
        var r0 = _kernel.Offset(regions, roughOffset);

        if (r0.Count == 0)
        {
            issues.Add(new Issue(Severity.Warning, "ZIGZAG_TOOL_TOO_LARGE",
                $"Dao Ø{tool.Diameter:0.##} quá lớn so với hốc '{op.Name}' (vùng R0 rỗng sau khi bù bán kính dao + lượng dư).",
                SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        double stepoverPct = pp.StepoverPct > 1.0 && pp.StepoverPct <= 95.0 ? pp.StepoverPct : 50.0;
        double stepover = tool.Diameter * (stepoverPct / 100.0);
        double rampAngleDeg = pp.RampAngleDeg > 0.5 && pp.RampAngleDeg < 45.0 ? pp.RampAngleDeg : 3.0;

        // Sinh danh sách các đoạn song song bị cắt theo R0 ở góc ZigAngleDeg
        var scanSegments = GenerateClippedScanSegments(r0, stepover, pp.ZigAngleDeg);

        // Gom chuỗi các đoạn có thể nối trực tiếp trong R0 nhằm giảm số lần nhấc dao
        var chains = ChainScanSegments(scanSegments, r0, stepover);

        // Chuẩn bị các lớp Z
        double roughDepth = Math.Max(0.0, cut.Depth - Math.Max(0.0, cut.StockZ));
        double stepDown = cut.StepDown > Tol.Eps ? cut.StepDown : cut.Depth;
        var zLevels = BuildZLevels(roughDepth, cut.Depth, stepDown);

        double rPlane = cut.RetractZ > Tol.Eps ? cut.RetractZ : 2.0;
        double clearanceZ = Math.Max(cut.ClearanceZ > Tol.Eps ? cut.ClearanceZ : input.Machine.SafeZ, rPlane + 1.0);
        double feedXY = cut.FeedXY > Tol.Eps ? cut.FeedXY : 800.0;
        double feedZ = cut.FeedZ > Tol.Eps ? cut.FeedZ : feedXY * 0.35;

        var items = new List<PathItem>
        {
            new PathComment($"POCKET ZIGZAG T{tool.Number} D{tool.Diameter:0.##} STEPOVER={stepover:0.##}"),
        };

        Point2D firstPt = chains.Count > 0 ? chains[0][0].A : r0[0].Outer.Segments[0].Start;
        var start = new Point3D(firstPt.X, firstPt.Y, clearanceZ);
        double prevLayerZ = 0.0;

        foreach (double z in zLevels)
        {
            bool hasCurrentPos = false;
            Point2D curXY = firstPt;

            foreach (var chain in chains)
            {
                var entrySeg = chain[0];
                // Nhấc lên RetractZ rồi chạy nhanh tới đầu chuỗi mới
                if (hasCurrentPos)
                {
                    items.Add(new Move(MoveType.Rapid, new Point3D(curXY.X, curXY.Y, rPlane)));
                }

                items.Add(new Move(MoveType.Rapid, new Point3D(entrySeg.A.X, entrySeg.A.Y, hasCurrentPos ? rPlane : clearanceZ)));
                if (!hasCurrentPos)
                {
                    items.Add(new Move(MoveType.Rapid, new Point3D(entrySeg.A.X, entrySeg.A.Y, rPlane)));
                }

                // Vào dao Ramp dọc theo đoạn đầu tiên của chuỗi
                EmitRampEntry(items, entrySeg.A, entrySeg.B, Math.Min(rPlane, prevLayerZ + 0.5), z, rampAngleDeg, feedXY, feedZ);

                // Cắt hết đoạn đầu tiên ở cao độ Z
                items.Add(new Move(MoveType.Linear, new Point3D(entrySeg.B.X, entrySeg.B.Y, z), null, feedXY));
                curXY = entrySeg.B;
                hasCurrentPos = true;

                // Nối các đoạn tiếp theo trong cùng chuỗi (đi theo biên nếu cần để không lẹm đảo)
                for (int i = 1; i < chain.Count; i++)
                {
                    var seg = chain[i];
                    var linkPts = BuildSafeLinkPath(curXY, chain[i - 1].A, seg.A, seg.B, r0, stepover);
                    foreach (var lp in linkPts)
                    {
                        if (StrategyGeometryUtil.Distance(curXY, lp) > Tol.Eps)
                        {
                            items.Add(new Move(MoveType.Linear, new Point3D(lp.X, lp.Y, z), null, feedXY));
                            curXY = lp;
                        }
                    }

                    items.Add(new Move(MoveType.Linear, new Point3D(seg.B.X, seg.B.Y, z), null, feedXY));
                    curXY = seg.B;
                }
            }

            // Luôn thêm 1 vòng contour làm sạch biên R0 theo hướng phay thuận
            EmitBoundaryCleanup(items, r0, z, rPlane, feedXY, feedZ, cut.Dir, ref curXY, ref hasCurrentPos);
            prevLayerZ = z;

            if (hasCurrentPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(curXY.X, curXY.Y, rPlane)));
            }
        }

        // Vòng tinh thành (FinishWall) nếu yêu cầu và có StockXY > 0
        if (pp.FinishWall && cut.StockXY > Tol.Eps)
        {
            var rFinish = _kernel.Offset(regions, -toolRadius);
            if (rFinish.Count > 0)
            {
                bool hasPos = false;
                Point2D cur = firstPt;
                EmitBoundaryCleanup(items, rFinish, -cut.Depth, rPlane, feedXY, feedZ, cut.Dir, ref cur, ref hasPos);
                if (hasPos)
                {
                    items.Add(new Move(MoveType.Rapid, new Point3D(cur.X, cur.Y, clearanceZ)));
                }
            }
        }
        else if (items[^1] is Move lastMove)
        {
            items.Add(new Move(MoveType.Rapid, new Point3D(lastMove.End.X, lastMove.End.Y, clearanceZ)));
        }

        var path = new Toolpath(op.Id, op.SetupId, tool.Number, cut.Rpm, Coolant: true, start, items);
        return new StrategyResult(path, issues);
    }

    private sealed record ScanSeg(int RowIndex, Point2D A, Point2D B);

    private List<ScanSeg> GenerateClippedScanSegments(IReadOnlyList<Region> r0, double stepover, double angleDeg)
    {
        double rad = angleDeg * Math.PI / 180.0;
        double cosNeg = Math.Cos(-rad);
        double sinNeg = Math.Sin(-rad);
        double cosPos = Math.Cos(rad);
        double sinPos = Math.Sin(rad);

        double uMin = double.PositiveInfinity, uMax = double.NegativeInfinity;
        double vMin = double.PositiveInfinity, vMax = double.NegativeInfinity;

        foreach (var reg in r0)
        {
            foreach (var p in StrategyGeometryUtil.FlattenContour(reg.Outer, 0.05))
            {
                var uv = StrategyGeometryUtil.Rotate(p, cosNeg, sinNeg);
                if (uv.X < uMin) uMin = uv.X;
                if (uv.X > uMax) uMax = uv.X;
                if (uv.Y < vMin) vMin = uv.Y;
                if (uv.Y > vMax) vMax = uv.Y;
            }
        }

        if (!double.IsFinite(uMin))
        {
            return [];
        }

        double pad = Math.Max(2.0, stepover);
        var rawLines = new List<IReadOnlyList<Point2D>>();
        var rowIndices = new List<int>();
        int row = 0;

        for (double v = vMin + stepover * 0.5; v <= vMax + 1e-6; v += stepover)
        {
            var pA = StrategyGeometryUtil.Rotate(new Point2D(uMin - pad, v), cosPos, sinPos);
            var pB = StrategyGeometryUtil.Rotate(new Point2D(uMax + pad, v), cosPos, sinPos);
            rawLines.Add([pA, pB]);
            rowIndices.Add(row++);
        }

        if (rawLines.Count == 0)
        {
            double midV = 0.5 * (vMin + vMax);
            var pA = StrategyGeometryUtil.Rotate(new Point2D(uMin - pad, midV), cosPos, sinPos);
            var pB = StrategyGeometryUtil.Rotate(new Point2D(uMax + pad, midV), cosPos, sinPos);
            rawLines.Add([pA, pB]);
            rowIndices.Add(0);
        }

        var result = new List<ScanSeg>();
        for (int i = 0; i < rawLines.Count; i++)
        {
            var clipped = _kernel.ClipOpen([rawLines[i]], r0);
            foreach (var poly in clipped)
            {
                if (poly.Count >= 2 && StrategyGeometryUtil.Distance(poly[0], poly[^1]) > Tol.Chain)
                {
                    result.Add(new ScanSeg(rowIndices[i], poly[0], poly[^1]));
                }
            }
        }

        return result;
    }

    private List<List<ScanSeg>> ChainScanSegments(List<ScanSeg> segments, IReadOnlyList<Region> r0, double stepover)
    {
        var remaining = new List<ScanSeg>(segments);
        var chains = new List<List<ScanSeg>>();
        double maxLinkDist = Math.Max(stepover * 6.0, 18.0);

        while (remaining.Count > 0)
        {
            // Bắt đầu từ đoạn có RowIndex nhỏ nhất còn lại
            int seedIdx = 0;
            for (int i = 1; i < remaining.Count; i++)
            {
                if (remaining[i].RowIndex < remaining[seedIdx].RowIndex)
                {
                    seedIdx = i;
                }
            }

            var current = remaining[seedIdx];
            remaining.RemoveAt(seedIdx);
            var chain = new List<ScanSeg> { current };

            while (true)
            {
                var tail = chain[^1];
                int bestIdx = -1;
                bool bestFlip = false;
                double bestScore = double.PositiveInfinity;

                for (int i = 0; i < remaining.Count; i++)
                {
                    var cand = remaining[i];
                    int rowDiff = Math.Abs(cand.RowIndex - tail.RowIndex);
                    if (rowDiff != 1)
                    {
                        continue;
                    }

                    double dA = StrategyGeometryUtil.Distance(tail.B, cand.A);
                    double dB = StrategyGeometryUtil.Distance(tail.B, cand.B);

                    if (dA <= maxLinkDist && dA < bestScore && CanLinkSafely(tail.B, tail.A, cand.A, cand.B, r0, maxLinkDist))
                    {
                        bestScore = dA;
                        bestIdx = i;
                        bestFlip = false;
                    }

                    if (dB <= maxLinkDist && dB < bestScore && CanLinkSafely(tail.B, tail.A, cand.B, cand.A, r0, maxLinkDist))
                    {
                        bestScore = dB;
                        bestIdx = i;
                        bestFlip = true;
                    }
                }

                if (bestIdx < 0)
                {
                    break;
                }

                var chosen = remaining[bestIdx];
                remaining.RemoveAt(bestIdx);
                chain.Add(bestFlip ? new ScanSeg(chosen.RowIndex, chosen.B, chosen.A) : chosen);
            }

            chains.Add(chain);
        }

        return chains;
    }

    private bool CanLinkSafely(
        Point2D fromEnd,
        Point2D fromOther,
        Point2D toStart,
        Point2D toOther,
        IReadOnlyList<Region> r0,
        double maxDist)
    {
        if (IsDirectLinkInsideRegion(fromEnd, fromOther, toStart, toOther, r0))
        {
            return true;
        }

        return TryBuildBoundaryLink(fromEnd, toStart, r0, maxDist * 1.6) is not null;
    }

    private IReadOnlyList<Point2D> BuildSafeLinkPath(
        Point2D fromEnd,
        Point2D fromOther,
        Point2D toStart,
        Point2D toOther,
        IReadOnlyList<Region> r0,
        double stepover)
    {
        if (IsDirectLinkInsideRegion(fromEnd, fromOther, toStart, toOther, r0))
        {
            return [toStart];
        }

        double maxLen = Math.Max(stepover * 10.0, 30.0);
        var boundaryPath = TryBuildBoundaryLink(fromEnd, toStart, r0, maxLen);
        return boundaryPath ?? [toStart];
    }

    private bool IsDirectLinkInsideRegion(
        Point2D a,
        Point2D aInteriorRef,
        Point2D b,
        Point2D bInteriorRef,
        IReadOnlyList<Region> r0)
    {
        double dist = StrategyGeometryUtil.Distance(a, b);
        if (dist <= Tol.Chain)
        {
            return true;
        }

        // Dịch nhẹ 2 đầu mút 0.02 mm vào phía trong đoạn cắt để tránh trùng biên đúng tọa độ khi ClipOpen
        Point2D aTest = NudgeToward(a, aInteriorRef, 0.02);
        Point2D bTest = NudgeToward(b, bInteriorRef, 0.02);
        double testDist = StrategyGeometryUtil.Distance(aTest, bTest);
        if (testDist <= Tol.Chain)
        {
            return true;
        }

        var clipped = _kernel.ClipOpen([[aTest, bTest]], r0);
        if (clipped.Count != 1 || clipped[0].Count < 2)
        {
            return false;
        }

        double clippedLen = StrategyGeometryUtil.Distance(clipped[0][0], clipped[0][^1]);
        return Math.Abs(clippedLen - testDist) <= 0.05;
    }

    private bool IsLinkInsideRegion(Point2D a, Point2D b, IReadOnlyList<Region> r0)
    {
        double dist = StrategyGeometryUtil.Distance(a, b);
        if (dist <= Tol.Chain)
        {
            return true;
        }

        var clipped = _kernel.ClipOpen([[a, b]], r0);
        if (clipped.Count != 1 || clipped[0].Count < 2)
        {
            return false;
        }

        double clippedLen = StrategyGeometryUtil.Distance(clipped[0][0], clipped[0][^1]);
        return Math.Abs(clippedLen - dist) <= 0.05;
    }

    private static Point2D NudgeToward(Point2D p, Point2D target, double amount)
    {
        double d = StrategyGeometryUtil.Distance(p, target);
        if (d <= Tol.Eps)
        {
            return p;
        }

        double step = Math.Min(amount, d * 0.25);
        return new Point2D(
            p.X + (target.X - p.X) * (step / d),
            p.Y + (target.Y - p.Y) * (step / d));
    }

    /// <summary>
    /// Nếu 2 điểm đầu mút cùng nằm trên một đường biên của R0 (biên ngoài hoặc biên đảo),
    /// trả về đường đi ngắn hơn bám dọc theo biên đó để nối mượt không cắt lẹm vào đảo.
    /// </summary>
    private static List<Point2D>? TryBuildBoundaryLink(
        Point2D a,
        Point2D b,
        IReadOnlyList<Region> r0,
        double maxAllowedLength)
    {
        foreach (var reg in r0)
        {
            var loops = new List<Contour>(1 + reg.Islands.Count) { reg.Outer };
            loops.AddRange(reg.Islands);

            foreach (var loop in loops)
            {
                var pts = StrategyGeometryUtil.FlattenContour(loop, 0.02);
                if (pts.Count < 3)
                {
                    continue;
                }

                if (!TryProjectOnClosedPolylineEdges(pts, a, out int edgeA, out double distA) || distA > 0.1)
                {
                    continue;
                }

                if (!TryProjectOnClosedPolylineEdges(pts, b, out int edgeB, out double distB) || distB > 0.1)
                {
                    continue;
                }

                if (edgeA == edgeB)
                {
                    double direct = StrategyGeometryUtil.Distance(a, b);
                    return direct <= maxAllowedLength ? [b] : null;
                }

                var fwd = TracePolylineEdges(pts, edgeA, edgeB, forward: true, a, b, out double lenFwd);
                var bwd = TracePolylineEdges(pts, edgeA, edgeB, forward: false, a, b, out double lenBwd);

                if (lenFwd <= lenBwd && lenFwd <= maxAllowedLength)
                {
                    return fwd;
                }

                if (lenBwd < lenFwd && lenBwd <= maxAllowedLength)
                {
                    return bwd;
                }
            }
        }

        return null;
    }

    private static bool TryProjectOnClosedPolylineEdges(
        List<Point2D> pts,
        Point2D query,
        out int nearestEdgeIdx,
        out double minDist)
    {
        nearestEdgeIdx = -1;
        minDist = double.PositiveInfinity;
        int n = pts.Count;
        for (int i = 0; i < n; i++)
        {
            var p0 = pts[i];
            var p1 = pts[(i + 1) % n];
            double d = PointToSegmentDistance(query, p0, p1);
            if (d < minDist)
            {
                minDist = d;
                nearestEdgeIdx = i;
            }
        }

        return nearestEdgeIdx >= 0;
    }

    private static double PointToSegmentDistance(Point2D p, Point2D a, Point2D b)
    {
        double vx = b.X - a.X;
        double vy = b.Y - a.Y;
        double lenSq = vx * vx + vy * vy;
        if (lenSq <= Tol.Eps)
        {
            return StrategyGeometryUtil.Distance(p, a);
        }

        double t = Math.Clamp(((p.X - a.X) * vx + (p.Y - a.Y) * vy) / lenSq, 0.0, 1.0);
        return StrategyGeometryUtil.Distance(p, new Point2D(a.X + t * vx, a.Y + t * vy));
    }

    private static List<Point2D> TracePolylineEdges(
        List<Point2D> pts,
        int edgeA,
        int edgeB,
        bool forward,
        Point2D startExact,
        Point2D endExact,
        out double length)
    {
        var path = new List<Point2D>();
        int n = pts.Count;
        // Cạnh edgeA nối pts[edgeA] -> pts[(edgeA+1)%n]
        int curVert = forward ? (edgeA + 1) % n : edgeA;
        int stopVert = forward ? (edgeB + 1) % n : edgeB;
        Point2D prev = startExact;
        length = 0.0;

        int guard = 0;
        while (curVert != stopVert && guard++ <= n)
        {
            var pt = pts[curVert];
            if (StrategyGeometryUtil.Distance(prev, pt) > Tol.Chain)
            {
                length += StrategyGeometryUtil.Distance(prev, pt);
                path.Add(pt);
                prev = pt;
            }

            if (forward && curVert == edgeB)
            {
                break;
            }

            if (!forward && curVert == (edgeB + 1) % n)
            {
                break;
            }

            curVert = forward ? (curVert + 1) % n : (curVert - 1 + n) % n;
        }

        length += StrategyGeometryUtil.Distance(prev, endExact);
        path.Add(endExact);
        return path;
    }

    private static void EmitRampEntry(
        List<PathItem> items,
        Point2D a,
        Point2D b,
        double startZ,
        double targetZ,
        double rampAngleDeg,
        double feedXY,
        double feedZ)
    {
        double dz = startZ - targetZ;
        if (dz <= Tol.Eps)
        {
            items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, targetZ), null, feedZ));
            return;
        }

        double segLen = StrategyGeometryUtil.Distance(a, b);
        double tanRamp = Math.Tan(rampAngleDeg * Math.PI / 180.0);
        double maxDropPerRun = Math.Max(0.05, segLen * tanRamp);
        double rampFeed = Math.Min(feedXY, Math.Max(feedZ, feedXY * 0.5));

        items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, startZ), null, feedZ));

        if (segLen <= Tol.Chain)
        {
            items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, targetZ), null, feedZ));
            return;
        }

        double curZ = startZ;
        bool goingToB = true;
        int guard = 0;

        while (curZ > targetZ + Tol.Eps && guard++ < 200)
        {
            double drop = Math.Min(curZ - targetZ, maxDropPerRun);
            double nextZ = Math.Max(targetZ, curZ - drop);
            double frac = Math.Clamp(drop / maxDropPerRun, 0.05, 1.0);

            Point2D from = goingToB ? a : b;
            Point2D to = goingToB ? b : a;
            Point2D dest = frac < 0.999
                ? new Point2D(from.X + (to.X - from.X) * frac, from.Y + (to.Y - from.Y) * frac)
                : to;

            items.Add(new Move(MoveType.Linear, new Point3D(dest.X, dest.Y, nextZ), null, rampFeed));
            curZ = nextZ;
            goingToB = !goingToB;
        }

        // Đưa về đầu đoạn A ở targetZ để cắt trọn đoạn A -> B sạch đáy
        if (items[^1] is Move m && StrategyGeometryUtil.Distance(new Point2D(m.End.X, m.End.Y), a) > Tol.Chain)
        {
            items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, targetZ), null, feedXY));
        }
    }

    private void EmitBoundaryCleanup(
        List<PathItem> items,
        IReadOnlyList<Region> regions,
        double z,
        double rPlane,
        double feedXY,
        double feedZ,
        CutDirection dir,
        ref Point2D curXY,
        ref bool hasCurrentPos)
    {
        // Phay thuận thành hốc: Outer đi CCW, Island đi CW (Conventional thì đảo)
        bool outerCcw = dir == CutDirection.Climb;
        bool islandCcw = !outerCcw;

        foreach (var reg in regions)
        {
            EmitClosedContourLoop(items, StrategyGeometryUtil.EnsureOrientation(reg.Outer, outerCcw),
                regions, z, rPlane, feedXY, feedZ, ref curXY, ref hasCurrentPos);

            foreach (var island in reg.Islands)
            {
                EmitClosedContourLoop(items, StrategyGeometryUtil.EnsureOrientation(island, islandCcw),
                    regions, z, rPlane, feedXY, feedZ, ref curXY, ref hasCurrentPos);
            }
        }
    }

    private void EmitClosedContourLoop(
        List<PathItem> items,
        Contour loop,
        IReadOnlyList<Region> safeRegions,
        double z,
        double rPlane,
        double feedXY,
        double feedZ,
        ref Point2D curXY,
        ref bool hasCurrentPos)
    {
        if (loop.Segments.Count == 0)
        {
            return;
        }

        Point2D startPt = loop.Segments[0].Start;
        if (hasCurrentPos && IsLinkInsideRegion(curXY, startPt, safeRegions))
        {
            if (StrategyGeometryUtil.Distance(curXY, startPt) > Tol.Eps)
            {
                items.Add(new Move(MoveType.Linear, new Point3D(startPt.X, startPt.Y, z), null, feedXY));
            }
        }
        else
        {
            if (hasCurrentPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(curXY.X, curXY.Y, rPlane)));
            }

            items.Add(new Move(MoveType.Rapid, new Point3D(startPt.X, startPt.Y, rPlane)));
            items.Add(new Move(MoveType.Linear, new Point3D(startPt.X, startPt.Y, z), null, feedZ));
        }

        foreach (var seg in loop.Segments)
        {
            if (seg.Kind == SegmentKind.Line)
            {
                items.Add(new Move(MoveType.Linear, new Point3D(seg.End.X, seg.End.Y, z), null, feedXY));
            }
            else
            {
                var moveType = seg.Ccw ? MoveType.ArcCCW : MoveType.ArcCW;
                items.Add(new Move(moveType, new Point3D(seg.End.X, seg.End.Y, z), seg.Center, feedXY));
            }
        }

        curXY = loop.Segments[^1].End;
        hasCurrentPos = true;
    }

    private static List<double> BuildZLevels(double roughDepth, double finalDepth, double stepDown)
    {
        var levels = new List<double>();
        if (roughDepth > Tol.Eps)
        {
            int n = Math.Max(1, (int)Math.Ceiling(roughDepth / stepDown));
            for (int i = 1; i <= n; i++)
            {
                levels.Add(-(roughDepth * i / n));
            }
        }

        if (levels.Count == 0 || Math.Abs(levels[^1] + finalDepth) > Tol.Eps)
        {
            levels.Add(-finalDepth);
        }

        return levels;
    }

    private static List<Contour> SelectClosedContours(IReadOnlyList<Contour> all, IReadOnlyList<string> ids)
    {
        IEnumerable<Contour> query = all.Where(c => c.IsClosed);
        if (ids.Count > 0)
        {
            var set = new HashSet<string>(ids, StringComparer.Ordinal);
            query = query.Where(c => set.Contains(c.Id));
        }

        return query.ToList();
    }

    private static StrategyResult EmptyResult(StrategyInput input, List<Issue> issues) =>
        new(
            new Toolpath(input.Op.Id, input.Op.SetupId, input.Tool.Number, input.Op.Cut.Rpm, true,
                new Point3D(0, 0, input.Machine.SafeZ), []),
            issues);
}
