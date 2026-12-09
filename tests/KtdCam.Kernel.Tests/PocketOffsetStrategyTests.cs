using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel.Strategies;
using Xunit;

namespace KtdCam.Kernel.Tests;

public sealed class PocketOffsetStrategyTests
{
    private static MachineConfig Machine() => new(12000, 5000, 24000, 15000, 800, 50, 3, true, 5000, true);
    private static Setup DefaultSetup() => new("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5.0, 0.2);

    [Fact]
    public void Acceptance_Pocket100x60_IslandD20_ToolD6_50Pct_Depth3_Step15_TwoLayers_ClearsIsland_AndExportsSvg()
    {
        var outer = GeometryOps.FilletPoly(new Contour(
            "OUT",
            [
                new(SegmentKind.Line, new Point2D(0, 0), new Point2D(100, 0)),
                new(SegmentKind.Line, new Point2D(100, 0), new Point2D(100, 60)),
                new(SegmentKind.Line, new Point2D(100, 60), new Point2D(0, 60)),
                new(SegmentKind.Line, new Point2D(0, 60), new Point2D(0, 0)),
            ],
            IsClosed: true, "F3.0"), 3.0);

        var islandCenter = new Point2D(50, 30);
        var island = new Contour(
            "ISL",
            [
                new(SegmentKind.Arc, new Point2D(60, 30), new Point2D(40, 30), islandCenter, Ccw: false),
                new(SegmentKind.Arc, new Point2D(40, 30), new Point2D(60, 30), islandCenter, Ccw: false),
            ],
            IsClosed: true, "F3.0");

        var kernel = new Clipper2Kernel();
        var strategy = new PocketOffsetStrategy(kernel);
        var tool = new Tool(3, "Flat EM D6", ToolType.FlatEndMill, 6.0, 3, 18.0);
        var cut = new CutParams(Depth: 3.0, StepDown: 1.5, StockXY: 0, StockZ: 0, FeedXY: 1000, FeedZ: 300, Rpm: 10000, ClearanceZ: 50, RetractZ: 2, CutDirection.Climb);
        var op = new Operation("OP_PO1", "Hốc offset có đảo", OpKind.PocketOffset, "S1", 3, [], cut,
            new PocketParams(StepoverPct: 50.0, ZigAngleDeg: 0, Entry: EntryMode.Helix, RampAngleDeg: 3.0, HelixRadius: 2.0, FinishWall: false));

        var res = strategy.Generate(new StrategyInput(op, tool, DefaultSetup(), [outer, island], [], Machine()));

        Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);
        // Vì hốc đã bo góc R3 == Rdao nên không còn vật liệu sót > 0.5%
        Assert.DoesNotContain(res.Issues, i => i.Code == "REST_MATERIAL");

        var moves = res.Path.Items.OfType<Move>().ToList();
        var cutZValues = moves.Where(m => m.Type != MoveType.Rapid && m.End.Z < -0.5)
            .Select(m => Math.Round(m.End.Z, 2))
            .Distinct()
            .ToList();
        Assert.Contains(-1.5, cutZValues);
        Assert.Contains(-3.0, cutZValues);

        // Kiểm tra biên ngoài cùng của tâm dao nằm trong [3, 97] × [3, 57] (94×54)
        var cutMoves = moves.Where(m => m.Type != MoveType.Rapid && Math.Abs(m.End.Z + 3.0) < 1e-4).ToList();
        Assert.InRange(cutMoves.Min(m => m.End.X), 3.0 - 0.05, 3.0 + 0.05);
        Assert.InRange(cutMoves.Max(m => m.End.X), 97.0 - 0.05, 97.0 + 0.05);
        Assert.InRange(cutMoves.Min(m => m.End.Y), 3.0 - 0.05, 3.0 + 0.05);
        Assert.InRange(cutMoves.Max(m => m.End.Y), 57.0 - 0.05, 57.0 + 0.05);

        // Không có đoạn cắt nào đi qua đảo Ø26 (R >= 13 từ (50, 30))
        for (int i = 1; i < moves.Count; i++)
        {
            var prev = moves[i - 1];
            var cur = moves[i];
            if (cur.Type == MoveType.Linear && cur.End.Z < -1e-4 && prev.End.Z < -1e-4)
            {
                double dist = GeometryOps.PointToSegmentDistance(
                    islandCenter,
                    new Point2D(prev.End.X, prev.End.Y),
                    new Point2D(cur.End.X, cur.End.Y));
                Assert.True(dist >= 13.0 - 0.06, $"Đoạn nối cắt qua đảo Ø26: d = {dist:0.###}");
            }
        }

        string svg = PocketOffsetStrategy.ExportSvg(res.Path, [outer, island]);
        Assert.Contains("<svg", svg);
        Assert.Contains("</svg>", svg);
    }

    [Fact]
    public void Acceptance_UShapePocket_SplitsBranches_NoG01CrossingWall_AndUsesHelixEntry()
    {
        // Chữ U có 2 nhánh rộng 20 mm (> 1.2 * 6 = 7.2) nối nhau qua cầu hẹp 4 mm -> R0 tách thành 2 nhánh độc lập
        var uShape = new Contour(
            "U_POCKET",
            [
                new(SegmentKind.Line, new Point2D(0, 0), new Point2D(60, 0)),
                new(SegmentKind.Line, new Point2D(60, 0), new Point2D(60, 40)),
                new(SegmentKind.Line, new Point2D(60, 40), new Point2D(40, 40)),
                new(SegmentKind.Line, new Point2D(40, 40), new Point2D(40, 4)),
                new(SegmentKind.Line, new Point2D(40, 4), new Point2D(20, 4)),
                new(SegmentKind.Line, new Point2D(20, 4), new Point2D(20, 40)),
                new(SegmentKind.Line, new Point2D(20, 40), new Point2D(0, 40)),
                new(SegmentKind.Line, new Point2D(0, 40), new Point2D(0, 0)),
            ],
            IsClosed: true, "F1.5");

        var strategy = new PocketOffsetStrategy(new Clipper2Kernel());
        var tool = new Tool(3, "Flat EM D6", ToolType.FlatEndMill, 6.0, 3, 18.0);
        var cut = new CutParams(1.5, 1.5, 0, 0, 1000, 300, 10000, 50, 2, CutDirection.Climb);
        var op = new Operation("OP_U", "Hốc chữ U", OpKind.PocketOffset, "S1", 3, [], cut,
            new PocketParams(50.0, 0, EntryMode.Helix, 3.0, 2.0, false));

        var res = strategy.Generate(new StrategyInput(op, tool, DefaultSetup(), [uShape], [], Machine()));
        var moves = res.Path.Items.OfType<Move>().ToList();

        // Không có G01 nào băng qua vùng thành giữa (x từ 20 đến 40, y > 6) ở Z < 0
        for (int i = 1; i < moves.Count; i++)
        {
            var prev = moves[i - 1];
            var cur = moves[i];
            if (cur.Type == MoveType.Linear && cur.End.Z < -1e-4 && prev.End.Z < -1e-4)
            {
                bool crossesGap = (prev.End.X < 20 && cur.End.X > 40) || (prev.End.X > 40 && cur.End.X < 20);
                Assert.False(crossesGap, $"G01 cắt ngang thành chữ U từ X={prev.End.X:0.##} sang X={cur.End.X:0.##}");
            }
        }

        // Phải có vào dao xoắn ốc (cung ArcCCW có Z giảm dần) trong các nhánh rộng
        Assert.Contains(moves, m => m.Type == MoveType.ArcCCW && m.End.Z < 0);
    }
}
