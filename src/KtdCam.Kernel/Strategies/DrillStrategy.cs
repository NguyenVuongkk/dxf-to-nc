using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Chiến lược khoan chu trình chuẩn Fanuc (G81/G82/G83/G73) có bù mũi khoan lỗ thủng và sắp thứ tự lỗ tối ưu (T10).
/// </summary>
public sealed class DrillStrategy : IToolpathStrategy
{
    public OpKind Kind => OpKind.Drill;

    public StrategyResult Generate(StrategyInput input)
    {
        var issues = new List<Issue>();
        var op = input.Op;
        var tool = input.Tool;
        var cut = op.Cut;

        if (op.Params is not DrillParams drillParams)
        {
            issues.Add(new Issue(Severity.Error, "DRILL_INVALID_PARAMS",
                $"Nguyên công '{op.Name}' không chứa tham số DrillParams hợp lệ.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        if (cut.Depth <= Tol.Eps)
        {
            issues.Add(new Issue(Severity.Error, "DRILL_INVALID_DEPTH",
                $"Độ sâu khoan ({cut.Depth:0.###} mm) của nguyên công '{op.Name}' phải dương.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        if ((drillParams.Cycle == DrillCycleType.G83 || drillParams.Cycle == DrillCycleType.G73) && drillParams.Peck <= Tol.Eps)
        {
            issues.Add(new Issue(Severity.Error, "DRILL_INVALID_PECK",
                $"Chu trình khoan nhấp {drillParams.Cycle} yêu cầu chiều sâu nhấp Peck > 0 mm.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var selectedCircles = FilterCircles(input.Circles, op.GeometryIds, drillParams);
        if (selectedCircles.Count == 0)
        {
            issues.Add(new Issue(Severity.Warning, "DRILL_NO_HOLES",
                $"Không có lỗ nào phù hợp trong khoảng đường kính [{drillParams.MinDia:0.##}, {drillParams.MaxDia:0.##}] mm cho nguyên công '{op.Name}'.",
                SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var rawCenters = selectedCircles.Select(c => c.Center).ToList();
        var orderedIndices = HoleOrdering.OptimizeIndices(rawCenters, new Point2D(0, 0));
        var orderedCenters = orderedIndices.Select(idx => rawCenters[idx]).ToList();

        // Kiểm tra lỗ thủng -> cộng bù mũi khoan 0.3 * D * cot(TipAngle/2)
        bool isThrough = selectedCircles.Any(c => c.Layer.StartsWith("THR", StringComparison.OrdinalIgnoreCase)) ||
            (input.Setup.StockThickness > Tol.Eps && cut.Depth >= input.Setup.StockThickness - Tol.Chain);

        double tipExtra = 0.0;
        if (isThrough)
        {
            double tipAngleDeg = tool.TipAngleDeg > 1.0 && tool.TipAngleDeg < 179.0 ? tool.TipAngleDeg : 118.0;
            double halfRad = (tipAngleDeg * 0.5) * Math.PI / 180.0;
            double cotHalf = 1.0 / Math.Tan(halfRad);
            tipExtra = 0.3 * tool.Diameter * cotHalf;
        }

        double zBottom = -(cut.Depth + tipExtra);
        double rPlane = cut.RetractZ > Tol.Eps ? cut.RetractZ : 2.0;
        double initialZ = Math.Max(cut.ClearanceZ > Tol.Eps ? cut.ClearanceZ : input.Machine.SafeZ, rPlane + 1.0);
        double feed = cut.FeedZ > Tol.Eps ? cut.FeedZ : cut.FeedXY;

        if (feed <= Tol.Eps)
        {
            issues.Add(new Issue(Severity.Error, "DRILL_INVALID_FEED",
                $"Bước tiến khoan của nguyên công '{op.Name}' phải dương.", SourceId: op.Id));
            return EmptyResult(input, issues);
        }

        var items = new List<PathItem>
        {
            new PathComment($"DRILL {drillParams.Cycle} T{tool.Number} D{tool.Diameter:0.##} ({orderedCenters.Count} HOLES)"),
            new Move(MoveType.Rapid, new Point3D(orderedCenters[0].X, orderedCenters[0].Y, initialZ)),
            new DrillCycle(
                Type: drillParams.Cycle,
                Holes: orderedCenters,
                ZBottom: zBottom,
                RPlane: rPlane,
                InitialZ: initialZ,
                Peck: drillParams.Peck,
                DwellSec: drillParams.Cycle == DrillCycleType.G82 ? Math.Max(0, drillParams.DwellSec) : 0,
                Feed: feed),
        };

        var start = new Point3D(orderedCenters[0].X, orderedCenters[0].Y, initialZ);
        var path = new Toolpath(op.Id, op.SetupId, tool.Number, cut.Rpm, Coolant: true, start, items);
        return new StrategyResult(path, issues);
    }

    internal static List<CircleFeature> FilterCircles(
        IReadOnlyList<CircleFeature> circles,
        IReadOnlyList<string> geometryIds,
        DrillParams? drillParams)
    {
        HashSet<string>? idFilter = geometryIds.Count > 0
            ? new HashSet<string>(geometryIds, StringComparer.Ordinal)
            : null;

        var result = new List<CircleFeature>();
        foreach (var cir in circles)
        {
            if (idFilter is not null && !idFilter.Contains(cir.Id))
            {
                continue;
            }

            double dia = cir.Radius * 2.0;
            if (drillParams is not null && drillParams.MaxDia > Tol.Eps)
            {
                if (dia < drillParams.MinDia - Tol.Chain || dia > drillParams.MaxDia + Tol.Chain)
                {
                    continue;
                }
            }

            result.Add(cir);
        }

        return result;
    }

    private static StrategyResult EmptyResult(StrategyInput input, List<Issue> issues) =>
        new(
            new Toolpath(input.Op.Id, input.Op.SetupId, input.Tool.Number, input.Op.Cut.Rpm, true,
                new Point3D(0, 0, input.Machine.SafeZ), []),
            issues);
}
