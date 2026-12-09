using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Chiến lược phay khỏa mặt (Facing): hỗ trợ 1 chiều (OneWay) hoặc 2 chiều zigzag,
/// vượt biên ≥ 0.5×Ødao mỗi phía, nhiều lớp Z tới −FaceAllowance (T11).
/// </summary>
public sealed class FacingStrategy : IToolpathStrategy
{
    public OpKind Kind => OpKind.Facing;

    public StrategyResult Generate(StrategyInput input)
    {
        var issues = new List<Issue>();
        var op = input.Op;
        var tool = input.Tool;
        var cut = op.Cut;

        if (op.Params is not FacingParams fp)
        {
            issues.Add(new Issue(Severity.Error, "FACING_INVALID_PARAMS",
                $"Nguyên công '{op.Name}' không chứa tham số FacingParams hợp lệ.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        if (tool.Diameter <= Tol.Eps)
        {
            issues.Add(new Issue(Severity.Error, "FACING_INVALID_TOOL",
                $"Đường kính dao khỏa mặt T{tool.Number} phải dương.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        double totalDepth = cut.Depth > Tol.Eps ? cut.Depth : input.Setup.FaceAllowance;
        if (totalDepth <= Tol.Eps)
        {
            issues.Add(new Issue(Severity.Warning, "FACING_ZERO_DEPTH",
                $"Lượng dư khỏa mặt bằng 0 mm cho nguyên công '{op.Name}'; bỏ qua sinh đường chạy dao.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var targets = SelectContours(input.Geometry, op.GeometryIds);
        if (targets.Count == 0)
        {
            issues.Add(new Issue(Severity.Error, "FACING_NO_GEOMETRY",
                $"Không có biên dạng (layer 91) để xác định vùng khỏa mặt cho nguyên công '{op.Name}'.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        double stepoverPct = fp.StepoverPct > 1.0 && fp.StepoverPct <= 100.0 ? fp.StepoverPct : 70.0;
        double stepover = tool.Diameter * (stepoverPct / 100.0);
        double toolRadius = tool.Diameter * 0.5;
        double margin = Math.Max(0.0, fp.Margin);

        // Xoay các đỉnh biên dạng về hệ (u, v) theo AngleDeg để tính bao hình chính xác
        double rad = fp.AngleDeg * Math.PI / 180.0;
        double cosNeg = Math.Cos(-rad);
        double sinNeg = Math.Sin(-rad);
        double cosPos = Math.Cos(rad);
        double sinPos = Math.Sin(rad);

        double uMin = double.PositiveInfinity, uMax = double.NegativeInfinity;
        double vMin = double.PositiveInfinity, vMax = double.NegativeInfinity;

        foreach (var c in targets)
        {
            foreach (var p in StrategyGeometryUtil.FlattenContour(c, 0.05))
            {
                var uv = StrategyGeometryUtil.Rotate(p, cosNeg, sinNeg);
                if (uv.X < uMin) uMin = uv.X;
                if (uv.X > uMax) uMax = uv.X;
                if (uv.Y < vMin) vMin = uv.Y;
                if (uv.Y > vMax) vMax = uv.Y;
            }
        }

        // Mở rộng theo Margin (vùng phôi cần khỏa)
        uMin -= margin;
        uMax += margin;
        vMin -= margin;
        vMax += margin;

        // Vượt biên tối thiểu 0.5 * D mỗi phía dọc hướng chạy dao u
        double overhangU = toolRadius + 2.0;
        double uStart = uMin - overhangU;
        double uEnd = uMax + overhangU;

        // Số hàng phủ toàn bộ [vMin, vMax]: ceil((H + D) / stepover)
        double spanV = Math.Max(0.0, vMax - vMin);
        int rowCount = Math.Max(1, (int)Math.Ceiling((spanV + tool.Diameter) / stepover));
        double totalCoveredV = spanV + tool.Diameter;
        double actualStepV = totalCoveredV / rowCount;
        double firstV = (vMin - toolRadius) + actualStepV * 0.5;

        double stepDown = cut.StepDown > Tol.Eps ? cut.StepDown : totalDepth;
        int zPasses = Math.Max(1, (int)Math.Ceiling(totalDepth / stepDown));
        double rPlane = cut.RetractZ > Tol.Eps ? cut.RetractZ : 2.0;
        double clearanceZ = Math.Max(cut.ClearanceZ > Tol.Eps ? cut.ClearanceZ : input.Machine.SafeZ, rPlane + 1.0);
        double feedXY = cut.FeedXY > Tol.Eps ? cut.FeedXY : 1000.0;
        double feedZ = cut.FeedZ > Tol.Eps ? cut.FeedZ : feedXY * 0.3;

        var items = new List<PathItem>
        {
            new PathComment($"FACING T{tool.Number} D{tool.Diameter:0.##} ROWS={rowCount} PASSES={zPasses}"),
        };

        var p0 = StrategyGeometryUtil.Rotate(new Point2D(uStart, firstV), cosPos, sinPos);
        var start = new Point3D(p0.X, p0.Y, clearanceZ);

        for (int pass = 1; pass <= zPasses; pass++)
        {
            double z = pass == zPasses ? -totalDepth : -(totalDepth * pass / zPasses);

            for (int row = 0; row < rowCount; row++)
            {
                double v = firstV + row * actualStepV;
                bool forward = fp.OneWay || (row % 2 == 0);
                double uA = forward ? uStart : uEnd;
                double uB = forward ? uEnd : uStart;

                var ptA = StrategyGeometryUtil.Rotate(new Point2D(uA, v), cosPos, sinPos);
                var ptB = StrategyGeometryUtil.Rotate(new Point2D(uB, v), cosPos, sinPos);

                if (row == 0)
                {
                    items.Add(new Move(MoveType.Rapid, new Point3D(ptA.X, ptA.Y, clearanceZ)));
                    items.Add(new Move(MoveType.Rapid, new Point3D(ptA.X, ptA.Y, rPlane)));
                    items.Add(new Move(MoveType.Linear, new Point3D(ptA.X, ptA.Y, z), null, feedZ));
                }
                else if (fp.OneWay)
                {
                    // Chạy 1 chiều: nhấc lên RetractZ, về đầu hàng tiếp theo, rồi hạ dao
                    var prevEnd = items[^1] is Move m ? m.End : new Point3D(ptA.X, ptA.Y, z);
                    items.Add(new Move(MoveType.Rapid, new Point3D(prevEnd.X, prevEnd.Y, rPlane)));
                    items.Add(new Move(MoveType.Rapid, new Point3D(ptA.X, ptA.Y, rPlane)));
                    items.Add(new Move(MoveType.Linear, new Point3D(ptA.X, ptA.Y, z), null, feedZ));
                }
                else
                {
                    // Zig-zag 2 chiều: dịch ngang ngoài phôi (nhờ overhangU > R) sang hàng kế tiếp
                    items.Add(new Move(MoveType.Linear, new Point3D(ptA.X, ptA.Y, z), null, feedXY));
                }

                items.Add(new Move(MoveType.Linear, new Point3D(ptB.X, ptB.Y, z), null, feedXY));
            }

            // Nhấc dao sau mỗi lớp Z
            if (items[^1] is Move lastMove)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(lastMove.End.X, lastMove.End.Y, clearanceZ)));
            }
        }

        var path = new Toolpath(op.Id, op.SetupId, tool.Number, cut.Rpm, Coolant: true, start, items);
        return new StrategyResult(path, issues);
    }

    private static List<Contour> SelectContours(IReadOnlyList<Contour> all, IReadOnlyList<string> ids)
    {
        if (ids.Count > 0)
        {
            var set = new HashSet<string>(ids, StringComparer.Ordinal);
            return all.Where(c => set.Contains(c.Id)).ToList();
        }

        var outline91 = all.Where(c => string.Equals(c.Layer, "91", StringComparison.OrdinalIgnoreCase)).ToList();
        return outline91.Count > 0 ? outline91 : all.ToList();
    }

    private static StrategyResult EmptyResult(StrategyInput input, List<Issue> issues) =>
        new(
            new Toolpath(input.Op.Id, input.Op.SetupId, input.Tool.Number, input.Op.Cut.Rpm, true,
                new Point3D(0, 0, input.Machine.SafeZ), []),
            issues);
}
