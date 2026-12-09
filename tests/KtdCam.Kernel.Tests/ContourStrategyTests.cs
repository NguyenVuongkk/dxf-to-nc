using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel.Strategies;
using Xunit;

namespace KtdCam.Kernel.Tests;

public sealed class ContourStrategyTests
{
    private static MachineConfig Machine() => new(12000, 5000, 24000, 15000, 800, 50, 3, true, 5000, true);
    private static Setup DefaultSetup() => new("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5.0, 0.2);

    [Fact]
    public void Acceptance_Rect0_0To40_20_R5_Outside_D6_Climb_LeadR3_MatchesExactMoveSequence()
    {
        var rect = GeometryOps.FilletPoly(new Contour(
            "R5",
            [
                new(SegmentKind.Line, new Point2D(0, 0), new Point2D(40, 0)),
                new(SegmentKind.Line, new Point2D(40, 0), new Point2D(40, 20)),
                new(SegmentKind.Line, new Point2D(40, 20), new Point2D(0, 20)),
                new(SegmentKind.Line, new Point2D(0, 20), new Point2D(0, 0)),
            ],
            IsClosed: true, "91"), 5.0);

        var strategy = new ContourStrategy(new Clipper2Kernel());
        var tool = new Tool(1, "Flat EM D6", ToolType.FlatEndMill, 6.0, 3, 18.0);
        var cut = new CutParams(2.0, 2.0, 0, 0, 800, 300, 8000, 50, 5, CutDirection.Climb);
        var op = new Operation("OP_C1", "Contour R5", OpKind.Contour, "S1", 1, ["R5"], cut,
            new ContourParams(ContourSide.Outside, LeadRadius: 3.0, OvercutZ: 0, TabCount: 0, TabWidth: 0, TabHeight: 0, FinishPass: false));

        var res = strategy.Generate(new StrategyInput(op, tool, DefaultSetup(), [rect], [], Machine()));
        Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);

        var moves = res.Path.Items.OfType<Move>().ToList();
        Assert.Equal(15, moves.Count);

        // Kiểm tra từng điểm khớp chính xác chuỗi T07:
        // G00 X23 Y-6 Z50 / Z5 / G01 Z-2 F300 / G03 X20 Y-3 (C 20,-6) F800 / G01 X5 / G02 X-3 Y5 (C 5,5) / ...
        Assert.Equal(new Point3D(23, -6, 50), Round3(moves[0].End));
        Assert.Equal(new Point3D(23, -6, 5), Round3(moves[1].End));
        Assert.Equal(MoveType.Linear, moves[2].Type);
        Assert.Equal(new Point3D(23, -6, -2), Round3(moves[2].End));
        Assert.Equal(MoveType.ArcCCW, moves[3].Type);
        Assert.Equal(new Point3D(20, -3, -2), Round3(moves[3].End));
        Assert.Equal(new Point2D(20, -6), Round2(moves[3].Center!.Value));
        Assert.Equal(new Point3D(5, -3, -2), Round3(moves[4].End));
        Assert.Equal(MoveType.ArcCW, moves[5].Type);
        Assert.Equal(new Point3D(-3, 5, -2), Round3(moves[5].End));
        Assert.Equal(new Point3D(-3, 15, -2), Round3(moves[6].End));
        Assert.Equal(new Point3D(5, 23, -2), Round3(moves[7].End));
        Assert.Equal(new Point3D(35, 23, -2), Round3(moves[8].End));
        Assert.Equal(new Point3D(43, 15, -2), Round3(moves[9].End));
        Assert.Equal(new Point3D(43, 5, -2), Round3(moves[10].End));
        Assert.Equal(new Point3D(35, -3, -2), Round3(moves[11].End));
        Assert.Equal(new Point3D(20, -3, -2), Round3(moves[12].End));
        Assert.Equal(MoveType.ArcCCW, moves[13].Type);
        Assert.Equal(new Point3D(17, -6, -2), Round3(moves[13].End));
        Assert.Equal(MoveType.Rapid, moves[14].Type);
        Assert.Equal(5.0, moves[14].End.Z, precision: 6);
    }

    [Fact]
    public void Acceptance_InsideCircleD20_ToolD6_YieldsCenterRadius7Ccw_AndThrOvercutZMinus53()
    {
        var strategy = new ContourStrategy(new Clipper2Kernel());
        var tool = new Tool(3, "Flat EM D6", ToolType.FlatEndMill, 6.0, 3, 18.0);
        var cut = new CutParams(Depth: 5.0, StepDown: 2.5, StockXY: 0, StockZ: 0, FeedXY: 800, FeedZ: 300, Rpm: 8000, ClearanceZ: 50, RetractZ: 5, CutDirection.Climb);
        var op = new Operation("OP_THR", "Cắt lỗ Ø20 thủng", OpKind.Contour, "S1", 3, ["C20"], cut,
            new ContourParams(ContourSide.Inside, LeadRadius: 0, OvercutZ: 0.3, TabCount: 0, TabWidth: 0, TabHeight: 0, FinishPass: false));
        var hole = new CircleFeature("C20", new Point2D(50, 50), Radius: 10.0, Layer: "THR");

        var res = strategy.Generate(new StrategyInput(op, tool, DefaultSetup(), [], [hole], Machine()));

        var arcs = res.Path.Items.OfType<Move>().Where(m => m.Type is MoveType.ArcCCW or MoveType.ArcCW).ToList();
        Assert.NotEmpty(arcs);
        Assert.All(arcs, a =>
        {
            Assert.Equal(MoveType.ArcCCW, a.Type); // Inside Climb = CCW
            double r = double.Hypot(a.End.X - 50.0, a.End.Y - 50.0);
            Assert.Equal(7.0, r, precision: 5); // R10 - R3 = R7
        });

        // Lớp cuối cùng THR T=5 + OvercutZ 0.3 = -5.3
        Assert.Equal(-5.3, arcs.Min(a => a.End.Z), precision: 6);
    }

    private static Point3D Round3(Point3D p) => new(Math.Round(p.X, 3), Math.Round(p.Y, 3), Math.Round(p.Z, 3));
    private static Point2D Round2(Point2D p) => new(Math.Round(p.X, 3), Math.Round(p.Y, 3));
}
