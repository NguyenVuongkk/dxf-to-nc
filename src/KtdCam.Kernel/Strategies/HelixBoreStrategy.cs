using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Chiến lược phay lỗ xoắn ốc (Helix Bore) phay thuận CCW, vòng cuối phẳng 360° (tách 2 nửa cung),
/// hỗ trợ bán tinh + tinh cho lỗ định vị (T10).
/// </summary>
public sealed class HelixBoreStrategy : IToolpathStrategy
{
    public OpKind Kind => OpKind.HelixBore;

    public StrategyResult Generate(StrategyInput input)
    {
        var issues = new List<Issue>();
        var op = input.Op;
        var tool = input.Tool;
        var cut = op.Cut;
        var drillParams = op.Params as DrillParams;

        if (cut.Depth <= Tol.Eps)
        {
            issues.Add(new Issue(Severity.Error, "HELIX_INVALID_DEPTH",
                $"Độ sâu phay lỗ xoắn ({cut.Depth:0.###} mm) phải dương.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var selectedCircles = DrillStrategy.FilterCircles(input.Circles, op.GeometryIds, drillParams);
        if (selectedCircles.Count == 0)
        {
            issues.Add(new Issue(Severity.Warning, "HELIX_NO_HOLES",
                $"Không có lỗ nào cho nguyên công phay xoắn '{op.Name}'.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var rawCenters = selectedCircles.Select(c => c.Center).ToList();
        var orderedIdx = HoleOrdering.OptimizeIndices(rawCenters, new Point2D(0, 0));

        double rPlane = cut.RetractZ > Tol.Eps ? cut.RetractZ : 2.0;
        double clearanceZ = Math.Max(cut.ClearanceZ > Tol.Eps ? cut.ClearanceZ : input.Machine.SafeZ, rPlane + 1.0);
        double zBottom = -cut.Depth;
        double pitch = cut.StepDown > Tol.Eps ? cut.StepDown : Math.Min(1.0, tool.Diameter * 0.25);
        double feedXY = cut.FeedXY > Tol.Eps ? cut.FeedXY : 600.0;
        double feedZ = cut.FeedZ > Tol.Eps ? cut.FeedZ : feedXY * 0.5;
        MoveType arcType = cut.Dir == CutDirection.Climb ? MoveType.ArcCCW : MoveType.ArcCW;

        var items = new List<PathItem>
        {
            new PathComment($"HELIX BORE T{tool.Number} D{tool.Diameter:0.##}"),
        };

        var firstCenter = selectedCircles[orderedIdx[0]].Center;
        var start = new Point3D(firstCenter.X, firstCenter.Y, clearanceZ);

        foreach (int idx in orderedIdx)
        {
            var hole = selectedCircles[idx];
            double holeDia = hole.Radius * 2.0;

            if (tool.Diameter >= holeDia - Tol.Chain)
            {
                issues.Add(new Issue(Severity.Error, "HELIX_TOOL_TOO_LARGE",
                    $"Dao Ø{tool.Diameter:0.##} lớn hơn hoặc bằng lỗ Ø{holeDia:0.##} ({hole.Id}); không thể phay xoắn.",
                    At: hole.Center, SourceId: hole.Id));
                continue;
            }

            if (tool.Diameter >= 0.8 * holeDia)
            {
                issues.Add(new Issue(Severity.Warning, "HELIX_TOOL_RATIO",
                    $"Dao Ø{tool.Diameter:0.##} ≥ 80% đường kính lỗ Ø{holeDia:0.##} ({hole.Id}); thoát phoi kém, nên chọn dao nhỏ hơn.",
                    At: hole.Center, SourceId: hole.Id));
            }

            double finalRadius = (holeDia - tool.Diameter) * 0.5;
            bool isLocatingHole = IsLocatingPinLayer(hole.Layer);
            double finishAllowance = cut.StockXY > Tol.Eps ? cut.StockXY : (isLocatingHole ? 0.05 : 0.0);

            if (finishAllowance > Tol.Eps && finalRadius - finishAllowance > 0.05)
            {
                // Lượt bán tinh
                EmitSingleHelixHole(items, hole.Center, finalRadius - finishAllowance, zBottom, rPlane, clearanceZ, pitch, feedXY, feedZ, arcType);
                // Lượt tinh thành lỗ định vị
                EmitSingleHelixHole(items, hole.Center, finalRadius, zBottom, rPlane, clearanceZ, pitch, feedXY, feedZ, arcType);
            }
            else
            {
                EmitSingleHelixHole(items, hole.Center, finalRadius, zBottom, rPlane, clearanceZ, pitch, feedXY, feedZ, arcType);
            }
        }

        // Kết thúc tại ClearanceZ
        var lastCenter = selectedCircles[orderedIdx[^1]].Center;
        items.Add(new Move(MoveType.Rapid, new Point3D(lastCenter.X, lastCenter.Y, clearanceZ)));

        var path = new Toolpath(op.Id, op.SetupId, tool.Number, cut.Rpm, Coolant: true, start, items);
        return new StrategyResult(path, issues);
    }

    private static void EmitSingleHelixHole(
        List<PathItem> items,
        Point2D center,
        double orbitRadius,
        double zBottom,
        double rPlane,
        double clearanceZ,
        double pitch,
        double feedXY,
        double feedZ,
        MoveType arcType)
    {
        double startX = center.X + orbitRadius;
        double oppX = center.X - orbitRadius;

        // 1. Rapid tới tâm lỗ ở ClearanceZ, rồi hạ nhanh xuống RPlane
        items.Add(new Move(MoveType.Rapid, new Point3D(center.X, center.Y, clearanceZ)));
        items.Add(new Move(MoveType.Rapid, new Point3D(center.X, center.Y, rPlane)));

        // 2. Hạ cắt tới Z=0 và vào bán kính quỹ đạo
        items.Add(new Move(MoveType.Linear, new Point3D(center.X, center.Y, 0.0), null, feedZ));
        items.Add(new Move(MoveType.Linear, new Point3D(startX, center.Y, 0.0), null, feedXY));

        // 3. Xoắn ốc xuống zBottom, mỗi vòng chia 2 nửa cung 180° (không bao giờ vượt zBottom)
        double totalDepth = -zBottom;
        int fullRevs = Math.Max(1, (int)Math.Ceiling(totalDepth / pitch));
        double zPerRev = totalDepth / fullRevs;
        double currentZ = 0.0;

        for (int rev = 0; rev < fullRevs; rev++)
        {
            double zMid = Math.Max(zBottom, currentZ - zPerRev * 0.5);
            double zEnd = rev == fullRevs - 1 ? zBottom : Math.Max(zBottom, currentZ - zPerRev);

            items.Add(new Move(arcType, new Point3D(oppX, center.Y, zMid), center, feedXY));
            items.Add(new Move(arcType, new Point3D(startX, center.Y, zEnd), center, feedXY));
            currentZ = zEnd;
        }

        // 4. Vòng phẳng 360° ở đáy zBottom (tách 2 nửa cung 180°)
        items.Add(new Move(arcType, new Point3D(oppX, center.Y, zBottom), center, feedXY));
        items.Add(new Move(arcType, new Point3D(startX, center.Y, zBottom), center, feedXY));

        // 5. Thoát vào tâm lỗ và rút dao lên RetractZ
        items.Add(new Move(MoveType.Linear, new Point3D(center.X, center.Y, zBottom), null, feedXY));
        items.Add(new Move(MoveType.Rapid, new Point3D(center.X, center.Y, rPlane)));
    }

    private static bool IsLocatingPinLayer(string layer) =>
        layer.Contains("định vị", StringComparison.OrdinalIgnoreCase) ||
        layer.Contains("dinh vi", StringComparison.OrdinalIgnoreCase) ||
        layer.Contains("Ø3.4", StringComparison.OrdinalIgnoreCase) ||
        layer.Contains("Ø3.2", StringComparison.OrdinalIgnoreCase) ||
        layer.Contains("PIN", StringComparison.OrdinalIgnoreCase);

    private static StrategyResult EmptyResult(StrategyInput input, List<Issue> issues) =>
        new(
            new Toolpath(input.Op.Id, input.Op.SetupId, input.Tool.Number, input.Op.Cut.Rpm, true,
                new Point3D(0, 0, input.Machine.SafeZ), []),
            issues);
}
