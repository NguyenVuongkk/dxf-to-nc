using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Chiến lược phay biên dạng (Contour — T07):
/// - Hỗ trợ Inside / Outside (±(Rdao + StockXY)) và On (tâm dao).
/// - Phay thuận M03: Outside đi CW, Inside đi CCW (Conventional đảo ngược).
/// - Vào/ra dao cung tiếp tuyến LeadRadius phía vật liệu bỏ đi tại trung điểm cạnh thẳng dài nhất; tự giảm bán kính hoặc hạ đứng + Warning nếu va chạm.
/// - Nhiều lớp Z, cắt lố đáy OvercutZ (THR), cầu giữ (Tabs) trên cạnh thẳng, vòng cắt tinh FinishPass.
/// - Rapid luôn ở Z ≥ RetractZ; hạ Z bằng G01 FeedZ.
/// </summary>
public sealed class ContourStrategy : IToolpathStrategy
{
    private readonly IGeometryKernel _kernel;

    public ContourStrategy(IGeometryKernel kernel)
    {
        _kernel = kernel ?? throw new ArgumentNullException(nameof(kernel));
    }

    public OpKind Kind => OpKind.Contour;

    public StrategyResult Generate(StrategyInput input)
    {
        var issues = new List<Issue>();
        var op = input.Op;
        var tool = input.Tool;
        var cut = op.Cut;

        if (op.Params is not ContourParams cp)
        {
            issues.Add(new Issue(Severity.Error, "CONTOUR_INVALID_PARAMS",
                $"Nguyên công '{op.Name}' không chứa tham số ContourParams hợp lệ.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        if (tool.Diameter <= Tol.Eps || cut.Depth <= Tol.Eps)
        {
            issues.Add(new Issue(Severity.Error, "CONTOUR_INVALID_INPUT",
                $"Đường kính dao ({tool.Diameter}) và độ sâu ({cut.Depth}) phải dương.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var idSet = op.GeometryIds.Count > 0
            ? new HashSet<string>(op.GeometryIds, StringComparer.Ordinal)
            : null;

        var selectedContours = input.Geometry
            .Where(c => idSet is null || idSet.Contains(c.Id))
            .ToList();

        var selectedCircles = input.Circles
            .Where(c => idSet is null || idSet.Contains(c.Id))
            .ToList();

        // Chuyển CircleFeature sang Contour kín (tách 2 nửa cung) để xử lý thống nhất
        foreach (var cir in selectedCircles)
        {
            var pR = new Point2D(cir.Center.X + cir.Radius, cir.Center.Y);
            var pL = new Point2D(cir.Center.X - cir.Radius, cir.Center.Y);
            selectedContours.Add(new Contour(
                cir.Id,
                [
                    new Segment(SegmentKind.Arc, pR, pL, cir.Center, Ccw: true),
                    new Segment(SegmentKind.Arc, pL, pR, cir.Center, Ccw: true),
                ],
                IsClosed: true,
                cir.Layer));
        }

        if (selectedContours.Count == 0)
        {
            issues.Add(new Issue(Severity.Warning, "CONTOUR_NO_GEOMETRY",
                $"Không có biên dạng nào cho nguyên công Contour '{op.Name}'.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        double toolRadius = tool.Diameter * 0.5;
        double rPlane = cut.RetractZ > Tol.Eps ? cut.RetractZ : 5.0;
        double clearanceZ = Math.Max(cut.ClearanceZ > Tol.Eps ? cut.ClearanceZ : input.Machine.SafeZ, rPlane + 1.0);
        double feedXY = cut.FeedXY > Tol.Eps ? cut.FeedXY : 800.0;
        double feedZ = cut.FeedZ > Tol.Eps ? cut.FeedZ : 300.0;

        // Các lớp Z: chia đều Depth, lớp cuối = -(Depth + OvercutZ)
        double stepDown = cut.StepDown > Tol.Eps ? cut.StepDown : cut.Depth;
        int passCount = Math.Max(1, (int)Math.Ceiling(cut.Depth / stepDown));
        var zLevels = new List<double>(passCount);
        for (int i = 1; i <= passCount; i++)
        {
            double z = i == passCount
                ? -(cut.Depth + Math.Max(0.0, cp.OvercutZ))
                : -(cut.Depth * i / passCount);
            zLevels.Add(z);
        }

        double tabTopZ = -(Math.Max(0.0, cut.Depth - Math.Max(0.0, cp.TabHeight)));

        var items = new List<PathItem>();
        Point3D? firstStart = null;

        // Xử lý từng contour (kín hoặc hở)
        var closedContours = selectedContours.Where(c => c.IsClosed).ToList();
        var openContours = selectedContours.Where(c => !c.IsClosed).ToList();

        // 1. Contour kín
        if (closedContours.Count > 0)
        {
            // Tập các vòng cắt cho lượt chính (StockXY) và lượt tinh (FinishPass -> StockXY=0)
            var roughLoops = BuildOffsetLoops(closedContours, cp.Side, toolRadius, Math.Max(0.0, cut.StockXY), issues, op.Id);
            bool wantCcw = ResolveWantCcw(cp.Side, cut.Dir);

            // Vùng hợp lệ bên trong cho kiểm tra va chạm lead-in (khi Inside)
            IReadOnlyList<Region>? safeInsideRegions = cp.Side == ContourSide.Inside
                ? _kernel.Offset(_kernel.BuildRegions(closedContours), -(toolRadius + Math.Max(0.0, cut.StockXY)))
                : null;

            foreach (var rawLoop in roughLoops)
            {
                var loop = GeometryOps.EnsureOrientation(rawLoop, wantCcw);
                EmitClosedLoopAllPasses(
                    items,
                    loop,
                    zLevels,
                    cp,
                    toolRadius,
                    cut.Dir,
                    tabTopZ,
                    rPlane,
                    clearanceZ,
                    feedXY,
                    feedZ,
                    safeInsideRegions,
                    issues,
                    ref firstStart);
            }

            if (cp.FinishPass && cut.StockXY > Tol.Eps && cp.Side != ContourSide.On)
            {
                var finishLoops = BuildOffsetLoops(closedContours, cp.Side, toolRadius, 0.0, issues, op.Id);
                var finishZ = new List<double> { zLevels[^1] };
                foreach (var rawLoop in finishLoops)
                {
                    var loop = GeometryOps.EnsureOrientation(rawLoop, wantCcw);
                    EmitClosedLoopAllPasses(
                        items,
                        loop,
                        finishZ,
                        cp,
                        toolRadius,
                        cut.Dir,
                        tabTopZ,
                        rPlane,
                        clearanceZ,
                        feedXY,
                        feedZ,
                        safeInsideRegions: null,
                        issues,
                        ref firstStart);
                }
            }
        }

        // 2. Contour hở: không lead nếu đầu mút nằm ngoài vật liệu
        foreach (var open in openContours)
        {
            if (open.Segments.Count == 0)
            {
                continue;
            }

            var p0 = open.Segments[0].Start;
            firstStart ??= new Point3D(p0.X, p0.Y, clearanceZ);

            foreach (double z in zLevels)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(p0.X, p0.Y, clearanceZ)));
                items.Add(new Move(MoveType.Rapid, new Point3D(p0.X, p0.Y, rPlane)));
                items.Add(new Move(MoveType.Linear, new Point3D(p0.X, p0.Y, z), null, feedZ));

                foreach (var seg in open.Segments)
                {
                    EmitSegmentMove(items, seg, z, feedXY);
                }

                var lastPt = open.Segments[^1].End;
                items.Add(new Move(MoveType.Rapid, new Point3D(lastPt.X, lastPt.Y, rPlane)));
            }
        }

        var path = new Toolpath(
            op.Id,
            op.SetupId,
            tool.Number,
            cut.Rpm,
            Coolant: true,
            firstStart ?? new Point3D(0, 0, clearanceZ),
            items);
        return new StrategyResult(path, issues);
    }

    private List<Contour> BuildOffsetLoops(
        List<Contour> closedContours,
        ContourSide side,
        double toolRadius,
        double stockXY,
        List<Issue> issues,
        string opId)
    {
        if (side == ContourSide.On)
        {
            return closedContours;
        }

        double delta = side == ContourSide.Outside
            ? +(toolRadius + stockXY)
            : -(toolRadius + stockXY);

        var loops = new List<Contour>();
        foreach (var c in closedContours)
        {
            // Kiểm tra trường hợp hình tròn thuần (2 nửa cung cùng tâm) -> tính giải tích chính xác tuyệt đối không làm phẳng
            if (TryGetExactCircle(c, out var center, out double r))
            {
                double newR = r + delta;
                if (newR <= Tol.Chain)
                {
                    issues.Add(new Issue(Severity.Warning, "CONTOUR_OFFSET_EMPTY",
                        $"Đường tròn '{c.Id}' (R={r:0.###}) quá nhỏ so với bù dao {delta:0.###} mm.",
                        At: center, SourceId: c.Id));
                    continue;
                }

                var pR = new Point2D(center.X + newR, center.Y);
                var pL = new Point2D(center.X - newR, center.Y);
                loops.Add(new Contour(
                    c.Id,
                    [
                        new Segment(SegmentKind.Arc, pR, pL, center, Ccw: true),
                        new Segment(SegmentKind.Arc, pL, pR, center, Ccw: true),
                    ],
                    IsClosed: true,
                    c.Layer));
                continue;
            }

            // Kiểm tra contour gồm toàn Line + Arc bo góc thuần túy (ví dụ chữ nhật bo R5) -> offset giải tích nếu được để khớp cung chính xác tuyệt đối
            if (TryAnalyticalRoundedPolygonOffset(c, delta, out var exactOffset))
            {
                loops.Add(exactOffset);
                continue;
            }

            var regs = _kernel.BuildRegions([c]);
            var offsetRegs = _kernel.Offset(regs, delta);
            if (offsetRegs.Count == 0)
            {
                issues.Add(new Issue(Severity.Warning, "CONTOUR_OFFSET_EMPTY",
                    $"Biên dạng '{c.Id}' rỗng sau khi bù dao {delta:0.###} mm.", SourceId: opId));
                continue;
            }

            foreach (var reg in offsetRegs)
            {
                loops.Add(reg.Outer);
            }
        }

        return loops;
    }

    private void EmitClosedLoopAllPasses(
        List<PathItem> items,
        Contour orientedLoop,
        List<double> zLevels,
        ContourParams cp,
        double toolRadius,
        CutDirection dir,
        double tabTopZ,
        double rPlane,
        double clearanceZ,
        double feedXY,
        double feedZ,
        IReadOnlyList<Region>? safeInsideRegions,
        List<Issue> issues,
        ref Point3D? firstStart)
    {
        if (orientedLoop.Segments.Count == 0)
        {
            return;
        }

        // Tìm cạnh thẳng dài nhất (ưu tiên cạnh Y nhỏ nhất khi bằng nhau) và tách tại trung điểm
        var (orderedSegs, entryPt, entryTangent, hasStraightEntry) = SplitAtLongestStraightMidpoint(orientedLoop);

        // Tính cung vào/ra dao tiếp tuyến phía vật liệu bỏ đi
        // Với Climb: waste luôn nằm bên TRÁI vector tiếp tuyến (PerpLeft) và cung lead là ArcCCW (G03)
        // Với Conventional: waste nằm bên PHẢI (PerpRight) và cung lead là ArcCW (G02)
        bool leadCcw = dir == CutDirection.Climb;
        Point2D wasteNormal = leadCcw ? GeometryOps.PerpLeft(entryTangent) : GeometryOps.PerpRight(entryTangent);

        double actualLeadR = 0.0;
        if (cp.LeadRadius > Tol.Eps && hasStraightEntry)
        {
            actualLeadR = ResolveSafeLeadRadius(
                entryPt, entryTangent, wasteNormal, cp.LeadRadius, toolRadius, safeInsideRegions, issues, orientedLoop.Id);
        }

        Point2D leadCenter = actualLeadR > Tol.Eps
            ? GeometryOps.Add(entryPt, GeometryOps.Scale(wasteNormal, actualLeadR))
            : entryPt;
        Point2D leadInStart = actualLeadR > Tol.Eps
            ? GeometryOps.Sub(leadCenter, GeometryOps.Scale(entryTangent, actualLeadR))
            : entryPt;
        Point2D leadOutEnd = actualLeadR > Tol.Eps
            ? GeometryOps.Add(leadCenter, GeometryOps.Scale(entryTangent, actualLeadR))
            : entryPt;

        MoveType leadArcType = leadCcw ? MoveType.ArcCCW : MoveType.ArcCW;

        // Xác định vị trí cầu giữ (Tabs) trên các đoạn thẳng đủ dài
        var tabSegments = ComputeTabSegmentIndices(orderedSegs, cp.TabCount, cp.TabWidth);

        firstStart ??= new Point3D(leadInStart.X, leadInStart.Y, clearanceZ);

        // Tiếp cận ban đầu: Rapid tới điểm vào ở ClearanceZ -> Rapid xuống RetractZ
        items.Add(new Move(MoveType.Rapid, new Point3D(leadInStart.X, leadInStart.Y, clearanceZ)));
        items.Add(new Move(MoveType.Rapid, new Point3D(leadInStart.X, leadInStart.Y, rPlane)));

        for (int pIdx = 0; pIdx < zLevels.Count; pIdx++)
        {
            double z = zLevels[pIdx];
            bool applyTabs = cp.TabCount > 0 && cp.TabWidth > Tol.Eps && cp.TabHeight > Tol.Eps && z < tabTopZ - Tol.Eps;

            if (pIdx > 0 && actualLeadR > Tol.Eps)
            {
                // Chuyển lớp không nhấc dao: về điểm leadInStart rồi hạ Z xuống lớp mới
                items.Add(new Move(MoveType.Linear, new Point3D(leadInStart.X, leadInStart.Y, zLevels[pIdx - 1]), null, feedXY));
            }

            // Hạ dao tuyến tính G01 FeedZ
            items.Add(new Move(MoveType.Linear, new Point3D(leadInStart.X, leadInStart.Y, z), null, feedZ));

            // Vào dao cung tiếp tuyến (Lead-in)
            if (actualLeadR > Tol.Eps)
            {
                items.Add(new Move(leadArcType, new Point3D(entryPt.X, entryPt.Y, z), leadCenter, feedXY));
            }

            // Chạy hết vòng biên dạng
            for (int sIdx = 0; sIdx < orderedSegs.Count; sIdx++)
            {
                var seg = orderedSegs[sIdx];
                if (applyTabs && tabSegments.Contains(sIdx) && seg.Kind == SegmentKind.Line)
                {
                    EmitLineWithTab(items, seg, z, tabTopZ, cp.TabWidth, feedXY, feedZ);
                }
                else
                {
                    EmitSegmentMove(items, seg, z, feedXY);
                }
            }

            // Ra dao cung tiếp tuyến (Lead-out)
            if (actualLeadR > Tol.Eps)
            {
                items.Add(new Move(leadArcType, new Point3D(leadOutEnd.X, leadOutEnd.Y, z), leadCenter, feedXY));
            }
        }

        // Nhấc dao kết thúc lên RetractZ (mọi Rapid đều ở Z >= RetractZ)
        items.Add(new Move(MoveType.Rapid, new Point3D(leadOutEnd.X, leadOutEnd.Y, rPlane)));
    }

    private double ResolveSafeLeadRadius(
        Point2D entryPt,
        Point2D tangent,
        Point2D wasteNormal,
        double requestedR,
        double toolRadius,
        IReadOnlyList<Region>? safeInsideRegions,
        List<Issue> issues,
        string contourId)
    {
        if (safeInsideRegions is null || safeInsideRegions.Count == 0)
        {
            return requestedR;
        }

        double[] candidates = [requestedR, requestedR * 0.75, Math.Max(0.5 * toolRadius, 0.5)];
        foreach (double r in candidates.Distinct().Where(v => v >= 0.5 * toolRadius - Tol.Eps))
        {
            var c = GeometryOps.Add(entryPt, GeometryOps.Scale(wasteNormal, r));
            var pIn = GeometryOps.Sub(c, GeometryOps.Scale(tangent, r));
            var pOut = GeometryOps.Add(c, GeometryOps.Scale(tangent, r));
            var midIn = GeometryOps.Add(c, GeometryOps.Scale(GeometryOps.Normalize(GeometryOps.Sub(wasteNormal, tangent)), -r * 0.7071));

            if (IsSegmentInside(pIn, entryPt, safeInsideRegions) &&
                IsSegmentInside(entryPt, pOut, safeInsideRegions) &&
                IsSegmentInside(pIn, midIn, safeInsideRegions))
            {
                return r;
            }
        }

        issues.Add(new Issue(Severity.Warning, "LEAD_COLLISION_FALLBACK",
            $"Cung vào dao R{requestedR:0.##} tại biên dạng '{contourId}' có nguy cơ va chạm; đã chuyển sang hạ dao đứng tại điểm an toàn.",
            At: entryPt, SourceId: contourId));
        return 0.0;
    }

    private bool IsSegmentInside(Point2D a, Point2D b, IReadOnlyList<Region> regions)
    {
        double dist = GeometryOps.Distance(a, b);
        if (dist <= Tol.Chain)
        {
            return true;
        }

        var clipped = _kernel.ClipOpen([[a, b]], regions);
        if (clipped.Count != 1 || clipped[0].Count < 2)
        {
            return false;
        }

        return Math.Abs(GeometryOps.Distance(clipped[0][0], clipped[0][^1]) - dist) <= 0.05;
    }

    private static (List<Segment> Ordered, Point2D EntryPt, Point2D Tangent, bool HasStraight) SplitAtLongestStraightMidpoint(Contour loop)
    {
        var segs = loop.Segments;
        int bestIdx = -1;
        double bestLen = -1;
        double bestMidY = double.PositiveInfinity;

        for (int i = 0; i < segs.Count; i++)
        {
            if (segs[i].Kind != SegmentKind.Line)
            {
                continue;
            }

            double len = GeometryOps.SegmentLength(segs[i]);
            double midY = 0.5 * (segs[i].Start.Y + segs[i].End.Y);
            if (len > bestLen + 1e-4 || (Math.Abs(len - bestLen) <= 1e-4 && midY < bestMidY))
            {
                bestLen = len;
                bestMidY = midY;
                bestIdx = i;
            }
        }

        if (bestIdx < 0)
        {
            // Không có cạnh thẳng (ví dụ hình tròn thuần) -> bắt đầu tại điểm đầu segment 0
            return (segs.ToList(), segs[0].Start, GeometryOps.TangentAt(segs[0], 0.0), false);
        }

        var splitSeg = segs[bestIdx];
        var mid = new Point2D(0.5 * (splitSeg.Start.X + splitSeg.End.X), 0.5 * (splitSeg.Start.Y + splitSeg.End.Y));
        var secondHalf = new Segment(SegmentKind.Line, mid, splitSeg.End);
        var firstHalf = new Segment(SegmentKind.Line, splitSeg.Start, mid);

        var ordered = new List<Segment>(segs.Count + 1) { secondHalf };
        for (int offset = 1; offset < segs.Count; offset++)
        {
            ordered.Add(segs[(bestIdx + offset) % segs.Count]);
        }

        ordered.Add(firstHalf);
        var tangent = GeometryOps.TangentAt(splitSeg, 0.5);
        return (ordered, mid, tangent, true);
    }

    private static HashSet<int> ComputeTabSegmentIndices(List<Segment> segs, int tabCount, double tabWidth)
    {
        var result = new HashSet<int>();
        if (tabCount <= 0 || tabWidth <= Tol.Eps)
        {
            return result;
        }

        var eligible = new List<int>();
        for (int i = 0; i < segs.Count; i++)
        {
            if (segs[i].Kind == SegmentKind.Line && GeometryOps.SegmentLength(segs[i]) >= tabWidth + 2.0)
            {
                eligible.Add(i);
            }
        }

        if (eligible.Count == 0)
        {
            return result;
        }

        int count = Math.Min(tabCount, eligible.Count);
        for (int k = 0; k < count; k++)
        {
            int idx = eligible[(k * eligible.Count) / count];
            result.Add(idx);
        }

        return result;
    }

    private static void EmitLineWithTab(
        List<PathItem> items,
        Segment seg,
        double cutZ,
        double tabTopZ,
        double tabWidth,
        double feedXY,
        double feedZ)
    {
        double len = GeometryOps.SegmentLength(seg);
        var dir = GeometryOps.Normalize(GeometryOps.Sub(seg.End, seg.Start));
        double halfTab = Math.Min(tabWidth * 0.5, len * 0.4);
        double midDist = len * 0.5;

        var pBefore = GeometryOps.Add(seg.Start, GeometryOps.Scale(dir, midDist - halfTab));
        var pAfter = GeometryOps.Add(seg.Start, GeometryOps.Scale(dir, midDist + halfTab));

        items.Add(new Move(MoveType.Linear, new Point3D(pBefore.X, pBefore.Y, cutZ), null, feedXY));
        items.Add(new Move(MoveType.Linear, new Point3D(pBefore.X, pBefore.Y, tabTopZ), null, feedXY));
        items.Add(new Move(MoveType.Linear, new Point3D(pAfter.X, pAfter.Y, tabTopZ), null, feedXY));
        items.Add(new Move(MoveType.Linear, new Point3D(pAfter.X, pAfter.Y, cutZ), null, feedZ));
        items.Add(new Move(MoveType.Linear, new Point3D(seg.End.X, seg.End.Y, cutZ), null, feedXY));
    }

    private static void EmitSegmentMove(List<PathItem> items, Segment seg, double z, double feedXY)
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

    private static bool ResolveWantCcw(ContourSide side, CutDirection dir) => side switch
    {
        // Phay thuận M03: Outside = CW (false), Inside = CCW (true)
        ContourSide.Outside => dir == CutDirection.Conventional,
        ContourSide.Inside => dir == CutDirection.Climb,
        _ => dir == CutDirection.Climb,
    };

    private static bool TryGetExactCircle(Contour c, out Point2D center, out double radius)
    {
        center = default;
        radius = 0;
        if (!c.IsClosed || c.Segments.Count < 2 || c.Segments.Any(s => s.Kind != SegmentKind.Arc))
        {
            return false;
        }

        center = c.Segments[0].Center;
        radius = GeometryOps.ArcRadius(c.Segments[0]);
        foreach (var s in c.Segments)
        {
            if (GeometryOps.Distance(s.Center, center) > 1e-4 || Math.Abs(GeometryOps.ArcRadius(s) - radius) > 1e-4)
            {
                return false;
            }
        }

        return radius > Tol.Eps;
    }

    /// <summary>
    /// Offset giải tích chính xác cho biên dạng lồi có tiếp tuyến liên tục (G1 — ví dụ chữ nhật bo góc R5),
    /// giữ nguyên chính xác tâm và bán kính cung R_mới = R + delta mà không bị sai số làm phẳng đa giác.
    /// </summary>
    private static bool TryAnalyticalRoundedPolygonOffset(Contour c, double delta, out Contour result)
    {
        result = c;
        if (!c.IsClosed || c.Segments.Count < 4)
        {
            return false;
        }

        var ccw = GeometryOps.EnsureOrientation(c, wantCcw: true);
        int n = ccw.Segments.Count;

        // Kiểm tra tất cả các điểm nối đều trơn tiếp tuyến (G1) và chỉ có Line + Arc CCW
        for (int i = 0; i < n; i++)
        {
            var s1 = ccw.Segments[i];
            var s2 = ccw.Segments[(i + 1) % n];
            if (s1.Kind == SegmentKind.Arc && !s1.Ccw)
            {
                return false;
            }

            var t1 = GeometryOps.TangentAt(s1, 1.0);
            var t2 = GeometryOps.TangentAt(s2, 0.0);
            if (GeometryOps.Dot(t1, t2) < 0.9999)
            {
                return false;
            }
        }

        // Với contour CCW, pháp tuyến hướng RA NGOÀI là PerpRight(tangent)
        var outSegs = new List<Segment>(n);
        foreach (var s in ccw.Segments)
        {
            if (s.Kind == SegmentKind.Line)
            {
                var outNormal = GeometryOps.PerpRight(GeometryOps.TangentAt(s, 0.5));
                var shift = GeometryOps.Scale(outNormal, delta);
                outSegs.Add(new Segment(SegmentKind.Line, GeometryOps.Add(s.Start, shift), GeometryOps.Add(s.End, shift)));
            }
            else
            {
                double oldR = GeometryOps.ArcRadius(s);
                double newR = oldR + delta;
                if (newR <= Tol.Chain)
                {
                    return false;
                }

                var dStart = GeometryOps.Normalize(GeometryOps.Sub(s.Start, s.Center));
                var dEnd = GeometryOps.Normalize(GeometryOps.Sub(s.End, s.Center));
                var ns = GeometryOps.Add(s.Center, GeometryOps.Scale(dStart, newR));
                var ne = GeometryOps.Add(s.Center, GeometryOps.Scale(dEnd, newR));
                outSegs.Add(new Segment(SegmentKind.Arc, ns, ne, s.Center, Ccw: true));
            }
        }

        result = ccw with { Segments = outSegs };
        return true;
    }

    private static StrategyResult EmptyResult(StrategyInput input, List<Issue> issues) =>
        new(
            new Toolpath(input.Op.Id, input.Op.SetupId, input.Tool.Number, input.Op.Cut.Rpm, true,
                new Point3D(0, 0, input.Machine.SafeZ), []),
            issues);
}
