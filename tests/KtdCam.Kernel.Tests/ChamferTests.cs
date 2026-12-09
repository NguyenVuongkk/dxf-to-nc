using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel.Strategies;
using Xunit;

namespace KtdCam.Kernel.Tests;

public sealed class ChamferTests
{
    private static MachineConfig Machine() => new(12000, 5000, 24000, 15000, 800, 50, 3, true, 5000, true);
    private static Setup DefaultSetup() => new("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5.0, 0.2);

    [Fact]
    public void Acceptance_HoleD5_C05_Chamfer90DegD6_TipOffset03_YieldsZMinus08_AndCenterRadius22()
    {
        var strategy = new ChamferStrategy(new Clipper2Kernel());
        var tool = new Tool(13, "Chamfer D6 90deg", ToolType.ChamferMill, 6.0, 2, 12.0, CornerRadius: 0.0, TipAngleDeg: 90.0);
        var cut = new CutParams(0.5, 0.5, 0, 0, 600, 250, 8000, 50, 2, CutDirection.Climb);
        var op = new Operation("OP_CH1", "Vát C0.5", OpKind.Chamfer, "S1", 13, ["H1"], cut,
            new ChamferParams(Size: 0.5, TipOffset: 0.3));
        var holes = new List<CircleFeature>
        {
            new("H1", new Point2D(40, 25), Radius: 2.5, Layer: "THR-C0.5"), // Ø5
        };

        var res = strategy.Generate(new StrategyInput(op, tool, DefaultSetup(), [], holes, Machine()));

        Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);
        var arcs = res.Path.Items.OfType<Move>()
            .Where(m => m.Type is MoveType.ArcCCW or MoveType.ArcCW)
            .ToList();

        Assert.Equal(2, arcs.Count); // 2 nửa cung 180°
        Assert.All(arcs, a =>
        {
            Assert.Equal(MoveType.ArcCCW, a.Type); // Phay thuận lỗ trong
            Assert.Equal(-0.8, a.End.Z, precision: 6); // -(0.5 + 0.3) = -0.8
            double r = double.Hypot(a.End.X - 40.0, a.End.Y - 25.0);
            Assert.Equal(2.2, r, precision: 6); // 2.5 + 0.5 - 0.8 = 2.2
        });
    }

    [Fact]
    public void Chamfer_HoleSmallerThanToolTipEngagement_EmitsError()
    {
        var strategy = new ChamferStrategy(new Clipper2Kernel());
        var tool = new Tool(13, "Chamfer D6 90deg", ToolType.ChamferMill, 6.0, 2, 12.0, CornerRadius: 0.5, TipAngleDeg: 90.0);
        var cut = new CutParams(0.5, 0.5, 0, 0, 600, 250, 8000, 50, 2, CutDirection.Climb);
        var op = new Operation("OP_CH_SMALL", "Vát lỗ quá nhỏ", OpKind.Chamfer, "S1", 13, ["H_TINY"], cut,
            new ChamferParams(Size: 0.5, TipOffset: 0.5));
        var holes = new List<CircleFeature>
        {
            new("H_TINY", new Point2D(10, 10), Radius: 0.6, Layer: "THR-C0.5"),
        };

        var res = strategy.Generate(new StrategyInput(op, tool, DefaultSetup(), [], holes, Machine()));

        Assert.Contains(res.Issues, i => i.Severity == Severity.Error && i.Code == "CHAMFER_HOLE_TOO_SMALL");
    }

    [Fact]
    public void Chamfer_ClosedPocketContour_OffsetsInwardByEdgeOffsetAtCutZ()
    {
        var strategy = new ChamferStrategy(new Clipper2Kernel());
        var tool = new Tool(13, "Chamfer D6 90deg", ToolType.ChamferMill, 6.0, 2, 12.0, CornerRadius: 0.0, TipAngleDeg: 90.0);
        var cut = new CutParams(0.5, 0.5, 0, 0, 600, 250, 8000, 50, 2, CutDirection.Climb);
        var op = new Operation("OP_CH_RECT", "Vát hốc", OpKind.Chamfer, "S1", 13, ["P1"], cut,
            new ChamferParams(Size: 0.5, TipOffset: 0.3));
        var pocket = new Contour(
            "P1",
            [
                new(SegmentKind.Line, new Point2D(0, 0), new Point2D(30, 0)),
                new(SegmentKind.Line, new Point2D(30, 0), new Point2D(30, 20)),
                new(SegmentKind.Line, new Point2D(30, 20), new Point2D(0, 20)),
                new(SegmentKind.Line, new Point2D(0, 20), new Point2D(0, 0)),
            ],
            IsClosed: true,
            "F1.0-C0.5");

        var res = strategy.Generate(new StrategyInput(op, tool, DefaultSetup(), [pocket], [], Machine()));

        Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);
        var cutMoves = res.Path.Items.OfType<Move>().Where(m => m.Type == MoveType.Linear && Math.Abs(m.End.Z + 0.8) < 1e-6).ToList();
        Assert.NotEmpty(cutMoves);

        // Co vào trong 0.3 mm -> X trong [0.3, 29.7], Y trong [0.3, 19.7]
        Assert.Equal(0.3, cutMoves.Min(m => m.End.X), precision: 3);
        Assert.Equal(29.7, cutMoves.Max(m => m.End.X), precision: 3);
        Assert.Equal(0.3, cutMoves.Min(m => m.End.Y), precision: 3);
        Assert.Equal(19.7, cutMoves.Max(m => m.End.Y), precision: 3);
    }
}
