using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Chiến lược vát mép (Chamfer) cho lỗ tròn và biên dạng (layer -C{n}) theo góc dao vát (mặc định 90°),
/// tính chiều sâu Z = −(Size + TipOffset) và bù bán kính tâm dao chính xác (T12).
/// </summary>
public sealed class ChamferStrategy : IToolpathStrategy
{
    private readonly IGeometryKernel _kernel;
    private readonly IToolpathStrategy? _contourStrategy;

    public ChamferStrategy(IGeometryKernel kernel, IToolpathStrategy? contourStrategy = null)
    {
        _kernel = kernel ?? throw new ArgumentNullException(nameof(kernel));
        _contourStrategy = contourStrategy;
    }

    public OpKind Kind => OpKind.Chamfer;

    public StrategyResult Generate(StrategyInput input)
    {
        var issues = new List<Issue>();
        var op = input.Op;
        var tool = input.Tool;
        var cut = op.Cut;

        if (op.Params is not ChamferParams cp)
        {
            issues.Add(new Issue(Severity.Error, "CHAMFER_INVALID_PARAMS",
                $"Nguyên công '{op.Name}' không chứa tham số ChamferParams hợp lệ.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        if (cp.Size <= Tol.Eps)
        {
            issues.Add(new Issue(Severity.Error, "CHAMFER_INVALID_SIZE",
                $"Kích thước vát mép C={cp.Size:0.###} mm phải dương.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        if (cp.TipOffset < 0)
        {
            issues.Add(new Issue(Severity.Error, "CHAMFER_INVALID_TIP_OFFSET",
                $"Độ bù mũi dao TipOffset ({cp.TipOffset:0.###} mm) không được âm.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        double tipAngleDeg = tool.TipAngleDeg > 1.0 && tool.TipAngleDeg < 179.0 ? tool.TipAngleDeg : 90.0;
        double halfRad = (tipAngleDeg * 0.5) * Math.PI / 180.0;
        double tanHalf = Math.Tan(halfRad);

        // Chiều sâu mũi dao: Z = -(Size + TipOffset)
        double chamferDepth = cp.Size + cp.TipOffset;
        double cutZ = -chamferDepth;

        // Bán kính phần nón cắt tại mặt trên Z=0 (cộng bán kính mũi phẳng nếu có)
        double tipFlatRadius = Math.Max(0.0, tool.CornerRadius);
        double coneRadiusAtTop = tipFlatRadius + chamferDepth * tanHalf;
        double toolMaxRadius = tool.Diameter * 0.5;

        if (coneRadiusAtTop > toolMaxRadius + Tol.Chain)
        {
            issues.Add(new Issue(Severity.Error, "CHAMFER_TOOL_DIAMETER_INSUFFICIENT",
                $"Dao vát Ø{tool.Diameter:0.##} góc {tipAngleDeg:0.#}° không đủ đường kính cho vát C{cp.Size:0.##} với TipOffset {cp.TipOffset:0.##} (cần R ≥ {coneRadiusAtTop:0.###} mm).",
                SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        // Khoảng dịch tâm dao tính từ mép biên dạng gốc (về phía vật liệu bỏ đi)
        // Ví dụ: lỗ Ø5 (R=2.5), C0.5, dao 90° nhọn, TipOffset=0.3 -> Z=-0.8, coneRadiusAtTop=0.8 -> edgeOffset = 0.8 - 0.5 = 0.3 -> R_center = 2.5 - 0.3 = 2.2
        double edgeOffset = coneRadiusAtTop - cp.Size;

        double rPlane = cut.RetractZ > Tol.Eps ? cut.RetractZ : 2.0;
        double clearanceZ = Math.Max(cut.ClearanceZ > Tol.Eps ? cut.ClearanceZ : input.Machine.SafeZ, rPlane + 1.0);
        double feedXY = cut.FeedXY > Tol.Eps ? cut.FeedXY : 600.0;
        double feedZ = cut.FeedZ > Tol.Eps ? cut.FeedZ : feedXY * 0.4;

        var idSet = op.GeometryIds.Count > 0
            ? new HashSet<string>(op.GeometryIds, StringComparer.Ordinal)
            : null;

        var targetCircles = input.Circles
            .Where(c => idSet is null || idSet.Contains(c.Id))
            .ToList();

        var targetContours = input.Geometry
            .Where(c => c.IsClosed && (idSet is null || idSet.Contains(c.Id)))
            .ToList();

        if (targetCircles.Count == 0 && targetContours.Count == 0)
        {
            issues.Add(new Issue(Severity.Warning, "CHAMFER_NO_GEOMETRY",
                $"Không có lỗ hoặc biên dạng nào cho nguyên công vát mép '{op.Name}'.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var items = new List<PathItem>
        {
            new PathComment($"CHAMFER C{cp.Size:0.##} Z{cutZ:0.###} T{tool.Number} D{tool.Diameter:0.##}"),
        };

        Point3D start = new(0, 0, clearanceZ);
        bool hasStart = false;

        // 1. Vát mép các lỗ tròn
        if (targetCircles.Count > 0)
        {
            var orderedIdx = HoleOrdering.OptimizeIndices(targetCircles.Select(c => c.Center).ToList());
            MoveType holeArcType = cut.Dir == CutDirection.Climb ? MoveType.ArcCCW : MoveType.ArcCW;

            foreach (int idx in orderedIdx)
            {
                var hole = targetCircles[idx];
                double centerRadius = hole.Radius - edgeOffset;

                // Kiểm tra lỗ có quá nhỏ so với mũi dao vát không
                if (centerRadius <= Tol.Chain || hole.Radius <= tipFlatRadius + cp.TipOffset * tanHalf)
                {
                    issues.Add(new Issue(Severity.Error, "CHAMFER_HOLE_TOO_SMALL",
                        $"Lỗ Ø{hole.Radius * 2:0.##} ({hole.Id}) quá nhỏ so với đầu dao vát Ø{tool.Diameter:0.##} (TipOffset={cp.TipOffset:0.##}); không thể vát C{cp.Size:0.##}.",
                        At: hole.Center, SourceId: hole.Id));
                    continue;
                }

                if (!hasStart)
                {
                    start = new Point3D(hole.Center.X, hole.Center.Y, clearanceZ);
                    hasStart = true;
                }

                double xStart = hole.Center.X + centerRadius;
                double xOpp = hole.Center.X - centerRadius;

                items.Add(new Move(MoveType.Rapid, new Point3D(hole.Center.X, hole.Center.Y, clearanceZ)));
                items.Add(new Move(MoveType.Rapid, new Point3D(hole.Center.X, hole.Center.Y, rPlane)));
                items.Add(new Move(MoveType.Linear, new Point3D(hole.Center.X, hole.Center.Y, cutZ), null, feedZ));
                items.Add(new Move(MoveType.Linear, new Point3D(xStart, hole.Center.Y, cutZ), null, feedXY));

                // Tách vòng tròn 360° thành 2 nửa cung 180° (đúng quy ước hợp đồng)
                items.Add(new Move(holeArcType, new Point3D(xOpp, hole.Center.Y, cutZ), hole.Center, feedXY));
                items.Add(new Move(holeArcType, new Point3D(xStart, hole.Center.Y, cutZ), hole.Center, feedXY));

                items.Add(new Move(MoveType.Linear, new Point3D(hole.Center.X, hole.Center.Y, cutZ), null, feedXY));
                items.Add(new Move(MoveType.Rapid, new Point3D(hole.Center.X, hole.Center.Y, clearanceZ)));
            }
        }

        // 2. Vát mép các biên dạng kín (hốc hoặc bao ngoài 91)
        foreach (var contour in targetContours)
        {
            bool isOutside = string.Equals(contour.Layer, "91", StringComparison.OrdinalIgnoreCase);
            double offsetDelta = isOutside ? edgeOffset : -edgeOffset;

            var regions = _kernel.BuildRegions([contour]);
            var offsetRegions = _kernel.Offset(regions, offsetDelta);

            if (offsetRegions.Count == 0)
            {
                issues.Add(new Issue(Severity.Error, "CHAMFER_CONTOUR_TOO_SMALL",
                    $"Biên dạng '{contour.Id}' trên layer '{contour.Layer}' quá nhỏ để vát mép C{cp.Size:0.##} với dao T{tool.Number}.",
                    SourceId: contour.Id));
                continue;
            }

            if (_contourStrategy is not null)
            {
                // Khi đã có T07 (ContourStrategy), có thể ủy quyền sinh đường chạy tâm dao trực tiếp (ContourSide.On)
                var onContours = offsetRegions.Select(r => r.Outer).ToList();
                var delegatedOp = op with
                {
                    Kind = OpKind.Contour,
                    GeometryIds = onContours.Select(c => c.Id).ToList(),
                    Cut = cut with { Depth = chamferDepth, StepDown = chamferDepth, StockXY = 0, StockZ = 0 },
                    Params = new ContourParams(ContourSide.On, LeadRadius: 0, OvercutZ: 0, TabCount: 0, TabWidth: 0, TabHeight: 0, FinishPass: false),
                };
                var delegated = _contourStrategy.Generate(input with { Op = delegatedOp, Geometry = onContours, Circles = [] });
                issues.AddRange(delegated.Issues);
                items.AddRange(delegated.Path.Items);
                if (!hasStart)
                {
                    start = delegated.Path.Start;
                    hasStart = true;
                }

                continue;
            }

            // Sinh trực tiếp đường chạy vát mép phay thuận (Outside CW, Inside CCW)
            bool wantCcw = isOutside
                ? cut.Dir == CutDirection.Conventional
                : cut.Dir == CutDirection.Climb;

            foreach (var reg in offsetRegions)
            {
                var loop = StrategyGeometryUtil.EnsureOrientation(reg.Outer, wantCcw);
                if (loop.Segments.Count == 0)
                {
                    continue;
                }

                var pt0 = loop.Segments[0].Start;
                if (!hasStart)
                {
                    start = new Point3D(pt0.X, pt0.Y, clearanceZ);
                    hasStart = true;
                }

                items.Add(new Move(MoveType.Rapid, new Point3D(pt0.X, pt0.Y, clearanceZ)));
                items.Add(new Move(MoveType.Rapid, new Point3D(pt0.X, pt0.Y, rPlane)));
                items.Add(new Move(MoveType.Linear, new Point3D(pt0.X, pt0.Y, cutZ), null, feedZ));

                foreach (var seg in loop.Segments)
                {
                    if (seg.Kind == SegmentKind.Line)
                    {
                        items.Add(new Move(MoveType.Linear, new Point3D(seg.End.X, seg.End.Y, cutZ), null, feedXY));
                    }
                    else
                    {
                        var moveType = seg.Ccw ? MoveType.ArcCCW : MoveType.ArcCW;
                        items.Add(new Move(moveType, new Point3D(seg.End.X, seg.End.Y, cutZ), seg.Center, feedXY));
                    }
                }

                items.Add(new Move(MoveType.Rapid, new Point3D(pt0.X, pt0.Y, clearanceZ)));
            }
        }

        var path = new Toolpath(op.Id, op.SetupId, tool.Number, cut.Rpm, Coolant: true, start, items);
        return new StrategyResult(path, issues);
    }

    private static StrategyResult EmptyResult(StrategyInput input, List<Issue> issues) =>
        new(
            new Toolpath(input.Op.Id, input.Op.SetupId, input.Tool.Number, input.Op.Cut.Rpm, true,
                new Point3D(0, 0, input.Machine.SafeZ), []),
            issues);
}
