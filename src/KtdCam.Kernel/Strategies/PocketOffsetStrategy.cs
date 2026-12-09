using System.Globalization;
using System.Text;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Chiến lược phay hốc offset đồng tâm có đảo (T08):
/// - R0 = Offset(region, −(Rdao + StockXY)), lặp Rk = Offset(R_{k-1}, −stepover) tới rỗng.
/// - Xây cây lồng nhau nhiều nhánh (chữ U tách 2 cây), xuất từ trong ra ngoài (dễ thoát phoi).
/// - Nối vòng k → k-1 bằng G01 nếu đoạn nối nằm hoàn toàn trong R0 (ClipOpen), ngược lại nhấc tới RetractZ.
/// - Vào dao: Helix (r ≤ 0.9·R vùng trong cùng, bước xuống ≤ tan(RampAngle)·2πr) → Ramp → Plunge (+ Warning).
/// - Kiểm tra vật liệu sót (> 0.5% → Warning "REST_MATERIAL") và góc trong < Rdao.
/// - FinishWall: vòng cuối StockXY = 0 phay thuận; StockZ để lớp tinh đáy riêng.
/// </summary>
public sealed class PocketOffsetStrategy : IToolpathStrategy
{
    private readonly IGeometryKernel _kernel;

    public PocketOffsetStrategy(IGeometryKernel kernel)
    {
        _kernel = kernel ?? throw new ArgumentNullException(nameof(kernel));
    }

    public OpKind Kind => OpKind.PocketOffset;

    private sealed class OffsetNode
    {
        public int Level { get; init; }
        public required Region Region { get; init; }
        public List<OffsetNode> Children { get; } = [];
    }

    public StrategyResult Generate(StrategyInput input)
    {
        var issues = new List<Issue>();
        var op = input.Op;
        var tool = input.Tool;
        var cut = op.Cut;

        if (op.Params is not PocketParams pp)
        {
            issues.Add(new Issue(Severity.Error, "POCKET_INVALID_PARAMS",
                $"Nguyên công '{op.Name}' không chứa tham số PocketParams hợp lệ.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        if (tool.Diameter <= Tol.Eps || cut.Depth <= Tol.Eps)
        {
            issues.Add(new Issue(Severity.Error, "POCKET_INVALID_INPUT",
                $"Đường kính dao ({tool.Diameter}) và độ sâu ({cut.Depth}) phải dương.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var selected = SelectClosedContours(input.Geometry, op.GeometryIds);
        if (selected.Count == 0)
        {
            issues.Add(new Issue(Severity.Error, "POCKET_NO_GEOMETRY",
                $"Không có biên dạng kín nào cho nguyên công phay hốc '{op.Name}'.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        double toolRadius = tool.Diameter * 0.5;

        // Cảnh báo góc trong < bán kính dao
        foreach (var c in selected)
        {
            double minCornerR = GeometryOps.MinInternalCornerRadius(c);
            if (minCornerR < toolRadius - 0.01)
            {
                issues.Add(new Issue(Severity.Warning, "CORNER_SMALLER_THAN_TOOL",
                    $"Biên dạng '{c.Id}' có góc trong R={minCornerR:0.##} < bán kính dao R={toolRadius:0.##} mm; góc sẽ bị chừa lại bán kính dao.",
                    At: c.Segments.Count > 0 ? c.Segments[0].Start : null,
                    SourceId: c.Id));
            }
        }

        var regions = _kernel.BuildRegions(selected);
        double roughDelta = -(toolRadius + Math.Max(0.0, cut.StockXY));
        var r0 = _kernel.Offset(regions, roughDelta);

        if (r0.Count == 0)
        {
            issues.Add(new Issue(Severity.Warning, "POCKET_TOOL_TOO_LARGE",
                $"Dao Ø{tool.Diameter:0.##} quá lớn so với hốc '{op.Name}' (vùng R0 rỗng sau khi bù bán kính dao).",
                SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        // Kiểm tra vật liệu sót (Area(region - swept) > 0.5% * Area(region))
        CheckRestMaterial(regions, r0, toolRadius, cut.StockXY, issues, op.Id);

        double stepoverPct = pp.StepoverPct > 1.0 && pp.StepoverPct <= 95.0 ? pp.StepoverPct : 50.0;
        double stepover = tool.Diameter * (stepoverPct / 100.0);

        // Sinh các tầng offset đồng tâm R0, R1, ..., Rk cho tới rỗng
        var levels = new List<IReadOnlyList<Region>> { r0 };
        var currentLevel = r0;
        for (int k = 1; k < 400; k++)
        {
            var next = _kernel.Offset(currentLevel, -stepover);
            if (next.Count == 0)
            {
                break;
            }

            levels.Add(next);
            currentLevel = next;
        }

        // Xây cây lồng nhau các nhánh vùng
        var roots = BuildContainmentForest(levels);

        // Chuẩn bị các lớp Z (thô tới -(Depth - StockZ), thêm lớp tinh đáy ở -Depth nếu có StockZ)
        double roughDepth = Math.Max(0.0, cut.Depth - Math.Max(0.0, cut.StockZ));
        double stepDown = cut.StepDown > Tol.Eps ? cut.StepDown : cut.Depth;
        var zLevels = BuildZLevels(roughDepth, cut.Depth, stepDown);

        double rPlane = cut.RetractZ > Tol.Eps ? cut.RetractZ : 2.0;
        double clearanceZ = Math.Max(cut.ClearanceZ > Tol.Eps ? cut.ClearanceZ : input.Machine.SafeZ, rPlane + 1.0);
        double feedXY = cut.FeedXY > Tol.Eps ? cut.FeedXY : 800.0;
        double feedZ = cut.FeedZ > Tol.Eps ? cut.FeedZ : 300.0;
        double rampAngleDeg = pp.RampAngleDeg > 0.5 && pp.RampAngleDeg < 45.0 ? pp.RampAngleDeg : 3.0;

        bool outerCcw = cut.Dir == CutDirection.Climb;
        bool islandCcw = !outerCcw;

        var items = new List<PathItem>
        {
            new PathComment($"POCKET OFFSET T{tool.Number} D{tool.Diameter:0.##} LEVELS={levels.Count}"),
        };

        Point3D? firstStart = null;
        double prevLayerZ = 0.0;

        foreach (double z in zLevels)
        {
            Point2D curXY = default;
            bool hasPos = false;

            foreach (var root in roots)
            {
                EmitBranchInsideOut(
                    root,
                    r0,
                    pp,
                    toolRadius,
                    z,
                    prevLayerZ,
                    rPlane,
                    clearanceZ,
                    rampAngleDeg,
                    feedXY,
                    feedZ,
                    outerCcw,
                    islandCcw,
                    items,
                    issues,
                    op.Id,
                    ref curXY,
                    ref hasPos,
                    ref firstStart);
            }

            if (hasPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(curXY.X, curXY.Y, rPlane)));
            }

            prevLayerZ = z;
        }

        // Vòng tinh thành (FinishWall) với StockXY = 0 ở độ sâu cuối
        if (pp.FinishWall && cut.StockXY > Tol.Eps)
        {
            var rFinish = _kernel.Offset(regions, -toolRadius);
            Point2D cur = default;
            bool hasPos = false;
            foreach (var reg in rFinish)
            {
                EmitSingleContourWithSafeApproach(
                    GeometryOps.EnsureOrientation(reg.Outer, outerCcw),
                    rFinish, -cut.Depth, rPlane, clearanceZ, feedXY, feedZ, items, ref cur, ref hasPos, ref firstStart);
                foreach (var isl in reg.Islands)
                {
                    EmitSingleContourWithSafeApproach(
                        GeometryOps.EnsureOrientation(isl, islandCcw),
                        rFinish, -cut.Depth, rPlane, clearanceZ, feedXY, feedZ, items, ref cur, ref hasPos, ref firstStart);
                }
            }

            if (hasPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(cur.X, cur.Y, clearanceZ)));
            }
        }
        else if (items.Count > 0 && items[^1] is Move lastMove)
        {
            items.Add(new Move(MoveType.Rapid, new Point3D(lastMove.End.X, lastMove.End.Y, clearanceZ)));
        }

        var path = new Toolpath(
            op.Id, op.SetupId, tool.Number, cut.Rpm, Coolant: true,
            firstStart ?? new Point3D(0, 0, clearanceZ), items);
        return new StrategyResult(path, issues);
    }

    /// <summary>
    /// Xuất ảnh SVG trực quan đường chạy dao và biên dạng hốc phục vụ kiểm tra trực quan (T08).
    /// </summary>
    public static string ExportSvg(Toolpath path, IReadOnlyList<Contour> geometry, int width = 800, int height = 600)
    {
        double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;

        foreach (var c in geometry)
        {
            var bb = GeometryOps.ContourBBox(c);
            if (!bb.IsValid) continue;
            minX = Math.Min(minX, bb.MinX);
            minY = Math.Min(minY, bb.MinY);
            maxX = Math.Max(maxX, bb.MaxX);
            maxY = Math.Max(maxY, bb.MaxY);
        }

        if (!double.IsFinite(minX))
        {
            minX = 0; minY = 0; maxX = 100; maxY = 100;
        }

        double pad = 10.0;
        minX -= pad; minY -= pad; maxX += pad; maxY += pad;
        double spanX = Math.Max(1.0, maxX - minX);
        double spanY = Math.Max(1.0, maxY - minY);
        double scale = Math.Min(width / spanX, height / spanY);

        string Map(double x, double y) =>
            string.Format(CultureInfo.InvariantCulture, "{0:0.##},{1:0.##}", (x - minX) * scale, (maxY - y) * scale);

        var sb = new StringBuilder();
        sb.AppendLine(FormattableString.Invariant(
            $"<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{width}\" height=\"{height}\" viewBox=\"0 0 {width} {height}\" style=\"background:#111\">"));

        // Vẽ hình học gốc (trắng/xám)
        foreach (var c in geometry)
        {
            var pts = GeometryOps.Flatten(c, 0.1);
            if (pts.Count < 2) continue;
            sb.Append("<polyline fill=\"none\" stroke=\"#999\" stroke-width=\"1.2\" points=\"");
            foreach (var p in pts) sb.Append(Map(p.X, p.Y)).Append(' ');
            if (c.IsClosed) sb.Append(Map(pts[0].X, pts[0].Y));
            sb.AppendLine("\" />");
        }

        // Vẽ đường chạy dao (cắt xanh lá, rapid vàng đứt)
        Point3D cur = path.Start;
        foreach (var item in path.Items)
        {
            if (item is not Move m) continue;
            string stroke = m.Type == MoveType.Rapid ? "#FFD54F\" stroke-dasharray=\"4,3" : "#4CAF50";
            sb.AppendLine(FormattableString.Invariant(
                $"<line x1=\"{(cur.X - minX) * scale:0.##}\" y1=\"{(maxY - cur.Y) * scale:0.##}\" x2=\"{(m.End.X - minX) * scale:0.##}\" y2=\"{(maxY - m.End.Y) * scale:0.##}\" stroke=\"{stroke}\" stroke-width=\"1\" />"));
            cur = m.End;
        }

        sb.AppendLine("</svg>");
        return sb.ToString();
    }

    private void EmitBranchInsideOut(
        OffsetNode node,
        IReadOnlyList<Region> r0,
        PocketParams pp,
        double toolRadius,
        double z,
        double prevLayerZ,
        double rPlane,
        double clearanceZ,
        double rampAngleDeg,
        double feedXY,
        double feedZ,
        bool outerCcw,
        bool islandCcw,
        List<PathItem> items,
        List<Issue> issues,
        string opId,
        ref Point2D curXY,
        ref bool hasPos,
        ref Point3D? firstStart)
    {
        if (node.Children.Count == 0)
        {
            // Nút lá (vòng trong cùng của nhánh): thực hiện vào dao an toàn (Helix -> Ramp -> Plunge) rồi cắt vòng lá
            var loop = GeometryOps.EnsureOrientation(node.Region.Outer, outerCcw);
            EmitLeafEntryAndLoop(
                node.Region, loop, r0, pp, toolRadius, z, prevLayerZ, rPlane, clearanceZ,
                rampAngleDeg, feedXY, feedZ, items, issues, opId, ref curXY, ref hasPos, ref firstStart);
        }
        else
        {
            // Đệ quy cắt hết các nhánh con bên trong trước (từ trong ra ngoài)
            foreach (var child in node.Children)
            {
                EmitBranchInsideOut(
                    child, r0, pp, toolRadius, z, prevLayerZ, rPlane, clearanceZ, rampAngleDeg,
                    feedXY, feedZ, outerCcw, islandCcw, items, issues, opId, ref curXY, ref hasPos, ref firstStart);
            }

            // Nối sang vòng cha hiện tại nếu đoạn nối nằm hoàn toàn trong R0, ngược lại nhấc tới RetractZ
            var parentLoop = GeometryOps.EnsureOrientation(node.Region.Outer, outerCcw);
            EmitParentLoopWithLink(
                parentLoop, r0, z, prevLayerZ, rPlane, clearanceZ, rampAngleDeg, feedXY, feedZ,
                items, ref curXY, ref hasPos, ref firstStart);
        }

        // Cắt các vòng bao đảo ở mức này (nếu có)
        foreach (var island in node.Region.Islands)
        {
            var islLoop = GeometryOps.EnsureOrientation(island, islandCcw);
            EmitParentLoopWithLink(
                islLoop, r0, z, prevLayerZ, rPlane, clearanceZ, rampAngleDeg, feedXY, feedZ,
                items, ref curXY, ref hasPos, ref firstStart);
        }
    }

    private void EmitLeafEntryAndLoop(
        Region leafRegion,
        Contour loop,
        IReadOnlyList<Region> r0,
        PocketParams pp,
        double toolRadius,
        double z,
        double prevLayerZ,
        double rPlane,
        double clearanceZ,
        double rampAngleDeg,
        double feedXY,
        double feedZ,
        List<PathItem> items,
        List<Issue> issues,
        string opId,
        ref Point2D curXY,
        ref bool hasPos,
        ref Point3D? firstStart)
    {
        if (loop.Segments.Count == 0)
        {
            return;
        }

        double entryTopZ = Math.Min(rPlane, prevLayerZ + 0.5);
        var bb = GeometryOps.ContourBBox(loop);
        double minHalfSpan = 0.5 * Math.Min(bb.Width, bb.Height);

        // 1. Ưu tiên vào dao xoắn ốc Helix nếu vùng đủ rộng và không bị đảo cản
        if (pp.Entry == EntryMode.Helix && TryComputeSafeHelixCenter(leafRegion, r0, pp, toolRadius, minHalfSpan, out var hCenter, out double hRadius))
        {
            if (hasPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(curXY.X, curXY.Y, rPlane)));
            }

            firstStart ??= new Point3D(hCenter.X, hCenter.Y, clearanceZ);
            items.Add(new Move(MoveType.Rapid, new Point3D(hCenter.X, hCenter.Y, hasPos ? rPlane : clearanceZ)));
            if (!hasPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(hCenter.X, hCenter.Y, rPlane)));
            }

            items.Add(new Move(MoveType.Linear, new Point3D(hCenter.X, hCenter.Y, entryTopZ), null, feedZ));
            items.Add(new Move(MoveType.Linear, new Point3D(hCenter.X + hRadius, hCenter.Y, entryTopZ), null, feedXY));

            double tanRamp = Math.Tan(rampAngleDeg * Math.PI / 180.0);
            double maxPitch = Math.Max(0.1, tanRamp * 2.0 * Math.PI * hRadius);
            double drop = Math.Max(0.0, entryTopZ - z);
            int revs = Math.Max(1, (int)Math.Ceiling(drop / maxPitch));
            double zPerRev = drop / revs;
            double cz = entryTopZ;

            for (int rev = 0; rev < revs; rev++)
            {
                double zMid = Math.Max(z, cz - zPerRev * 0.5);
                double zEnd = rev == revs - 1 ? z : Math.Max(z, cz - zPerRev);
                items.Add(new Move(MoveType.ArcCCW, new Point3D(hCenter.X - hRadius, hCenter.Y, zMid), hCenter, feedXY));
                items.Add(new Move(MoveType.ArcCCW, new Point3D(hCenter.X + hRadius, hCenter.Y, zEnd), hCenter, feedXY));
                cz = zEnd;
            }

            // Vòng phẳng đáy xoắn ốc
            items.Add(new Move(MoveType.ArcCCW, new Point3D(hCenter.X - hRadius, hCenter.Y, z), hCenter, feedXY));
            items.Add(new Move(MoveType.ArcCCW, new Point3D(hCenter.X + hRadius, hCenter.Y, z), hCenter, feedXY));

            curXY = new Point2D(hCenter.X + hRadius, hCenter.Y);
            hasPos = true;

            // Nối từ xoắn ốc ra vòng lá (nằm trong cùng vùng lá nên an toàn)
            var rotated = RotateLoopToNearestStart(loop, curXY);
            items.Add(new Move(MoveType.Linear, new Point3D(rotated.Segments[0].Start.X, rotated.Segments[0].Start.Y, z), null, feedXY));
            EmitLoopSegments(items, rotated, z, feedXY);
            curXY = rotated.Segments[^1].End;
            return;
        }

        // 2. Fallback sang Ramp dọc theo cạnh thẳng dài nhất của vòng lá
        if (pp.Entry != EntryMode.Plunge && TryFindLongestLineSegment(loop, out int lineIdx, out double lineLen) && lineLen >= 0.5)
        {
            var rotated = RotateLoopToIndex(loop, lineIdx);
            var seg = rotated.Segments[0];

            if (hasPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(curXY.X, curXY.Y, rPlane)));
            }

            firstStart ??= new Point3D(seg.Start.X, seg.Start.Y, clearanceZ);
            items.Add(new Move(MoveType.Rapid, new Point3D(seg.Start.X, seg.Start.Y, hasPos ? rPlane : clearanceZ)));
            if (!hasPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(seg.Start.X, seg.Start.Y, rPlane)));
            }

            EmitRampAlongSegment(items, seg.Start, seg.End, entryTopZ, z, rampAngleDeg, feedXY, feedZ);
            EmitLoopSegments(items, rotated, z, feedXY);
            curXY = rotated.Segments[^1].End;
            hasPos = true;
            return;
        }

        // 3. Fallback cuối cùng: Plunge đứng + ghi Warning
        issues.Add(new Issue(Severity.Warning, "POCKET_PLUNGE_FALLBACK",
            $"Nhánh hốc nhỏ không đủ chỗ vào dao Helix/Ramp; chuyển sang hạ dao đứng Plunge tại ({loop.Segments[0].Start.X:0.##}, {loop.Segments[0].Start.Y:0.##}).",
            At: loop.Segments[0].Start, SourceId: opId));

        EmitSingleContourWithSafeApproach(loop, r0, z, rPlane, clearanceZ, feedXY, feedZ, items, ref curXY, ref hasPos, ref firstStart);
    }

    private void EmitParentLoopWithLink(
        Contour loop,
        IReadOnlyList<Region> r0,
        double z,
        double prevLayerZ,
        double rPlane,
        double clearanceZ,
        double rampAngleDeg,
        double feedXY,
        double feedZ,
        List<PathItem> items,
        ref Point2D curXY,
        ref bool hasPos,
        ref Point3D? firstStart)
    {
        if (loop.Segments.Count == 0)
        {
            return;
        }

        var rotated = hasPos ? RotateLoopToNearestStart(loop, curXY) : loop;
        var targetStart = rotated.Segments[0].Start;

        if (hasPos && IsDirectLinkSafe(curXY, targetStart, r0))
        {
            // Nối trực tiếp ở cao độ cắt Z không cần nhấc dao
            if (GeometryOps.Distance(curXY, targetStart) > Tol.Eps)
            {
                items.Add(new Move(MoveType.Linear, new Point3D(targetStart.X, targetStart.Y, z), null, feedXY));
            }
        }
        else
        {
            // Đoạn nối đi qua đảo hoặc ngoài vùng R0 -> bắt buộc nhấc lên RetractZ
            if (hasPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(curXY.X, curXY.Y, rPlane)));
            }

            firstStart ??= new Point3D(targetStart.X, targetStart.Y, clearanceZ);
            items.Add(new Move(MoveType.Rapid, new Point3D(targetStart.X, targetStart.Y, hasPos ? rPlane : clearanceZ)));
            if (!hasPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(targetStart.X, targetStart.Y, rPlane)));
            }

            double entryTopZ = Math.Min(rPlane, prevLayerZ + 0.5);
            if (rotated.Segments[0].Kind == SegmentKind.Line && GeometryOps.SegmentLength(rotated.Segments[0]) >= 0.5)
            {
                EmitRampAlongSegment(items, rotated.Segments[0].Start, rotated.Segments[0].End, entryTopZ, z, rampAngleDeg, feedXY, feedZ);
            }
            else
            {
                items.Add(new Move(MoveType.Linear, new Point3D(targetStart.X, targetStart.Y, z), null, feedZ));
            }
        }

        EmitLoopSegments(items, rotated, z, feedXY);
        curXY = rotated.Segments[^1].End;
        hasPos = true;
    }

    private void EmitSingleContourWithSafeApproach(
        Contour loop,
        IReadOnlyList<Region> safeRegions,
        double z,
        double rPlane,
        double clearanceZ,
        double feedXY,
        double feedZ,
        List<PathItem> items,
        ref Point2D curXY,
        ref bool hasPos,
        ref Point3D? firstStart)
    {
        if (loop.Segments.Count == 0)
        {
            return;
        }

        var rotated = hasPos ? RotateLoopToNearestStart(loop, curXY) : loop;
        var target = rotated.Segments[0].Start;

        if (hasPos && IsDirectLinkSafe(curXY, target, safeRegions))
        {
            if (GeometryOps.Distance(curXY, target) > Tol.Eps)
            {
                items.Add(new Move(MoveType.Linear, new Point3D(target.X, target.Y, z), null, feedXY));
            }
        }
        else
        {
            if (hasPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(curXY.X, curXY.Y, rPlane)));
            }

            firstStart ??= new Point3D(target.X, target.Y, clearanceZ);
            items.Add(new Move(MoveType.Rapid, new Point3D(target.X, target.Y, hasPos ? rPlane : clearanceZ)));
            if (!hasPos)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(target.X, target.Y, rPlane)));
            }

            items.Add(new Move(MoveType.Linear, new Point3D(target.X, target.Y, z), null, feedZ));
        }

        EmitLoopSegments(items, rotated, z, feedXY);
        curXY = rotated.Segments[^1].End;
        hasPos = true;
    }

    private bool TryComputeSafeHelixCenter(
        Region leaf,
        IReadOnlyList<Region> r0,
        PocketParams pp,
        double toolRadius,
        double minHalfSpan,
        out Point2D center,
        out double radius)
    {
        center = default;
        radius = 0;

        double maxR = 0.9 * minHalfSpan;
        double desiredR = pp.HelixRadius > Tol.Eps ? Math.Min(pp.HelixRadius, maxR) : Math.Min(toolRadius * 0.45, maxR);
        if (desiredR < Math.Max(0.15, toolRadius * 0.1))
        {
            return false;
        }

        // Thử tâm bbox của vùng lá (hoặc điểm giữa đường chéo nếu vùng không lồi)
        var bb = GeometryOps.ContourBBox(leaf.Outer);
        var cand = bb.Center;

        // Kiểm tra cả hình tròn xoắn ốc (8 điểm trên chu vi) đều nằm gọn trong r0
        for (int i = 0; i < 8; i++)
        {
            double a = i * Math.PI * 0.25;
            var p1 = new Point2D(cand.X + desiredR * Math.Cos(a), cand.Y + desiredR * Math.Sin(a));
            var p2 = new Point2D(cand.X + desiredR * Math.Cos(a + Math.PI * 0.25), cand.Y + desiredR * Math.Sin(a + Math.PI * 0.25));
            if (!IsDirectLinkSafe(p1, p2, r0))
            {
                return false;
            }
        }

        center = cand;
        radius = desiredR;
        return true;
    }

    private bool IsDirectLinkSafe(Point2D a, Point2D b, IReadOnlyList<Region> inside)
    {
        double dist = GeometryOps.Distance(a, b);
        if (dist <= Tol.Chain)
        {
            return true;
        }

        // Thu nhỏ nhẹ 2 đầu 0.01 mm tránh lỗi biên trùng tuyệt đối
        double shrink = Math.Min(0.01, dist * 0.1);
        var dir = GeometryOps.Normalize(GeometryOps.Sub(b, a));
        var aIn = GeometryOps.Add(a, GeometryOps.Scale(dir, shrink));
        var bIn = GeometryOps.Sub(b, GeometryOps.Scale(dir, shrink));
        double expected = GeometryOps.Distance(aIn, bIn);

        var clipped = _kernel.ClipOpen([[aIn, bIn]], inside);
        if (clipped.Count != 1 || clipped[0].Count < 2)
        {
            return false;
        }

        double actual = GeometryOps.Distance(clipped[0][0], clipped[0][^1]);
        return Math.Abs(actual - expected) <= 0.05;
    }

    private void CheckRestMaterial(
        IReadOnlyList<Region> targetRegions,
        IReadOnlyList<Region> r0,
        double toolRadius,
        double stockXY,
        List<Issue> issues,
        string opId)
    {
        double targetArea = _kernel.Area(targetRegions);
        if (targetArea <= Tol.Eps)
        {
            return;
        }

        // Vùng quét thực tế của dao là R0 nở ra +R_tool (hoặc +R_tool + StockXY cho vùng thô)
        var swept = _kernel.Offset(r0, toolRadius + Math.Max(0.0, stockXY));
        var rest = _kernel.Boolean(BoolOp.Difference, targetRegions, swept);
        double restArea = _kernel.Area(rest);

        if (restArea > 0.005 * targetArea)
        {
            Point2D? at = rest.Count > 0 && rest[0].Outer.Segments.Count > 0
                ? rest[0].Outer.Segments[0].Start
                : null;
            double pct = (restArea / targetArea) * 100.0;
            issues.Add(new Issue(
                Severity.Warning,
                "REST_MATERIAL",
                $"Phát hiện vật liệu sót {restArea:0.##} mm² ({pct:0.##}% > 0.5%) tại hốc '{opId}'; cân nhắc dùng dao nhỏ hơn hoặc chạy vét góc.",
                At: at,
                SourceId: opId));
        }
    }

    private List<OffsetNode> BuildContainmentForest(List<IReadOnlyList<Region>> levels)
    {
        var nodesByLevel = new List<List<OffsetNode>>(levels.Count);
        for (int k = 0; k < levels.Count; k++)
        {
            var list = new List<OffsetNode>(levels[k].Count);
            foreach (var reg in levels[k])
            {
                list.Add(new OffsetNode { Level = k, Region = reg });
            }

            nodesByLevel.Add(list);
        }

        for (int k = 1; k < nodesByLevel.Count; k++)
        {
            var parents = nodesByLevel[k - 1];
            foreach (var child in nodesByLevel[k])
            {
                Point2D sample = child.Region.Outer.Segments.Count > 0
                    ? child.Region.Outer.Segments[0].Start
                    : GeometryOps.ContourBBox(child.Region.Outer).Center;

                OffsetNode? bestParent = null;
                foreach (var p in parents)
                {
                    if (IsPointInRegion(sample, p.Region))
                    {
                        bestParent = p;
                        break;
                    }
                }

                // Fallback: chọn cha có tâm bbox gần nhất
                bestParent ??= parents
                    .OrderBy(p => GeometryOps.Distance(GeometryOps.ContourBBox(p.Region.Outer).Center, sample))
                    .First();

                bestParent.Children.Add(child);
            }
        }

        return nodesByLevel[0];
    }

    private static bool IsPointInRegion(Point2D pt, Region reg)
    {
        var outerPts = GeometryOps.Flatten(reg.Outer, 0.1);
        if (!PointInPolygon(pt, outerPts))
        {
            return false;
        }

        foreach (var isl in reg.Islands)
        {
            if (PointInPolygon(pt, GeometryOps.Flatten(isl, 0.1)))
            {
                return false;
            }
        }

        return true;
    }

    private static bool PointInPolygon(Point2D pt, List<Point2D> poly)
    {
        if (poly.Count < 3) return false;
        bool inside = false;
        for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
        {
            var a = poly[j];
            var b = poly[i];
            if (((a.Y > pt.Y) != (b.Y > pt.Y)) &&
                (pt.X < (b.X - a.X) * (pt.Y - a.Y) / (b.Y - a.Y) + a.X))
            {
                inside = !inside;
            }
        }

        return inside;
    }

    private static void EmitRampAlongSegment(
        List<PathItem> items,
        Point2D a,
        Point2D b,
        double startZ,
        double targetZ,
        double rampAngleDeg,
        double feedXY,
        double feedZ)
    {
        items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, startZ), null, feedZ));
        double len = GeometryOps.Distance(a, b);
        if (len <= Tol.Chain || startZ <= targetZ + Tol.Eps)
        {
            items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, targetZ), null, feedZ));
            return;
        }

        double maxDrop = Math.Max(0.05, len * Math.Tan(rampAngleDeg * Math.PI / 180.0));
        double rampFeed = Math.Min(feedXY, Math.Max(feedZ, feedXY * 0.5));
        double cz = startZ;
        bool toB = true;
        int guard = 0;

        while (cz > targetZ + Tol.Eps && guard++ < 200)
        {
            double drop = Math.Min(cz - targetZ, maxDrop);
            double nextZ = Math.Max(targetZ, cz - drop);
            double frac = Math.Clamp(drop / maxDrop, 0.05, 1.0);
            Point2D from = toB ? a : b;
            Point2D to = toB ? b : a;
            Point2D dest = frac < 0.999
                ? new Point2D(from.X + (to.X - from.X) * frac, from.Y + (to.Y - from.Y) * frac)
                : to;

            items.Add(new Move(MoveType.Linear, new Point3D(dest.X, dest.Y, nextZ), null, rampFeed));
            cz = nextZ;
            toB = !toB;
        }

        if (items[^1] is Move m && GeometryOps.Distance(new Point2D(m.End.X, m.End.Y), a) > Tol.Chain)
        {
            items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, targetZ), null, feedXY));
        }
    }

    private static void EmitLoopSegments(List<PathItem> items, Contour loop, double z, double feedXY)
    {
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
    }

    private static Contour RotateLoopToNearestStart(Contour loop, Point2D query)
    {
        int bestIdx = 0;
        double bestDist = double.PositiveInfinity;
        for (int i = 0; i < loop.Segments.Count; i++)
        {
            double d = GeometryOps.Distance(loop.Segments[i].Start, query);
            if (d < bestDist)
            {
                bestDist = d;
                bestIdx = i;
            }
        }

        return RotateLoopToIndex(loop, bestIdx);
    }

    private static Contour RotateLoopToIndex(Contour loop, int startIdx)
    {
        if (startIdx == 0 || loop.Segments.Count == 0)
        {
            return loop;
        }

        var rotated = new List<Segment>(loop.Segments.Count);
        for (int i = 0; i < loop.Segments.Count; i++)
        {
            rotated.Add(loop.Segments[(startIdx + i) % loop.Segments.Count]);
        }

        return loop with { Segments = rotated };
    }

    private static bool TryFindLongestLineSegment(Contour loop, out int bestIdx, out double bestLen)
    {
        bestIdx = -1;
        bestLen = 0;
        for (int i = 0; i < loop.Segments.Count; i++)
        {
            if (loop.Segments[i].Kind == SegmentKind.Line)
            {
                double len = GeometryOps.SegmentLength(loop.Segments[i]);
                if (len > bestLen)
                {
                    bestLen = len;
                    bestIdx = i;
                }
            }
        }

        return bestIdx >= 0;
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
        IEnumerable<Contour> q = all.Where(c => c.IsClosed);
        if (ids.Count > 0)
        {
            var set = new HashSet<string>(ids, StringComparer.Ordinal);
            q = q.Where(c => set.Contains(c.Id));
        }

        return q.ToList();
    }

    private static StrategyResult EmptyResult(StrategyInput input, List<Issue> issues) =>
        new(
            new Toolpath(input.Op.Id, input.Op.SetupId, input.Tool.Number, input.Op.Cut.Rpm, true,
                new Point3D(0, 0, input.Machine.SafeZ), []),
            issues);
}
