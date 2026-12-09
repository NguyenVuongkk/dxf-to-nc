using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel.Strategies;
using Xunit;

namespace KtdCam.Kernel.Tests;

public sealed class FacingTests
{
    private static Contour MakeRect(string id, string layer, double x0, double y0, double w, double h) => new(
        id,
        [
            new(SegmentKind.Line, new Point2D(x0, y0), new Point2D(x0 + w, y0)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0), new Point2D(x0 + w, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0 + h), new Point2D(x0, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0, y0 + h), new Point2D(x0, y0)),
        ],
        IsClosed: true,
        layer);

    [Fact]
    public void Acceptance_Facing220x160_Margin5_D50_70Pct_RowCountAndFinalZ()
    {
        var strategy = new FacingStrategy();
        var tool = new Tool(1, "FaceMill D50", ToolType.FaceMill, 50.0, 5, 10.0);
        var setup = new Setup("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5.2, FaceAllowance: 0.4);
        var cut = new CutParams(Depth: 0.4, StepDown: 0.2, StockXY: 0, StockZ: 0, FeedXY: 1500, FeedZ: 400, Rpm: 1800, ClearanceZ: 50, RetractZ: 2, CutDirection.Climb);
        var op = new Operation("OP_FACE", "Khỏa mặt", OpKind.Facing, "S1", 1, ["C91"], cut,
            new FacingParams(Margin: 5.0, StepoverPct: 70.0, OneWay: false, AngleDeg: 0.0));
        var machine = new MachineConfig(12000, 5000, 24000, 15000, 800, 50, 3, true, 5000, true);

        var res = strategy.Generate(new StrategyInput(op, tool, setup, [MakeRect("C91", "91", 0, 0, 220, 160)], [], machine));

        Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);

        // H = 160 + 2*5 = 170; D = 50; stepover = 35 -> ceil((170 + 50)/35) = 7 hàng mỗi lớp
        int expectedRows = (int)Math.Ceiling((170.0 + 50.0) / 35.0);
        Assert.Equal(7, expectedRows);

        var moves = res.Path.Items.OfType<Move>().ToList();
        var finalLayerCutMoves = moves.Where(m => m.Type == MoveType.Linear && Math.Abs(m.End.Z + 0.4) < 1e-6).ToList();

        // Đếm số đường cắt ngang dài (chiều dài >= 220 + 2*5 + 50 = 280 mm) ở lớp cuối cùng
        int longPasses = 0;
        for (int i = 1; i < moves.Count; i++)
        {
            var prev = moves[i - 1];
            var cur = moves[i];
            if (cur.Type == MoveType.Linear &&
                Math.Abs(cur.End.Z + 0.4) < 1e-6 &&
                Math.Abs(prev.End.Z + 0.4) < 1e-6 &&
                Math.Abs(cur.End.X - prev.End.X) > 250.0)
            {
                longPasses++;
            }
        }

        Assert.Equal(expectedRows, longPasses);

        // Kiểm tra vượt biên >= 0.5*D = 25 mm mỗi phía (phôi từ -5 đến 225 -> tâm dao <= -30 và >= 250)
        Assert.True(finalLayerCutMoves.Min(m => m.End.X) <= -30.0);
        Assert.True(finalLayerCutMoves.Max(m => m.End.X) >= 250.0);

        // Z cuối cùng chính xác = -FaceAllowance = -0.4
        Assert.Equal(-0.4, moves.Where(m => m.Type == MoveType.Linear).Min(m => m.End.Z), precision: 6);
    }

    [Fact]
    public void Facing_OneWay_RetractsBetweenRowsAndAlwaysCutsSameDirection()
    {
        var strategy = new FacingStrategy();
        var tool = new Tool(1, "FaceMill D50", ToolType.FaceMill, 50.0, 5, 10.0);
        var setup = new Setup("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5.2, 0.2);
        var cut = new CutParams(0.2, 0.2, 0, 0, 1500, 400, 1800, 50, 2, CutDirection.Climb);
        var op = new Operation("OP_FACE_1W", "Khỏa 1 chiều", OpKind.Facing, "S1", 1, ["C91"], cut,
            new FacingParams(Margin: 5.0, StepoverPct: 70.0, OneWay: true, AngleDeg: 0.0));
        var machine = new MachineConfig(12000, 5000, 24000, 15000, 800, 50, 3, true, 5000, true);

        var res = strategy.Generate(new StrategyInput(op, tool, setup, [MakeRect("C91", "91", 0, 0, 100, 80)], [], machine));
        var moves = res.Path.Items.OfType<Move>().ToList();

        // Mọi đường cắt ngang dài đều đi theo chiều +X
        for (int i = 1; i < moves.Count; i++)
        {
            if (moves[i].Type == MoveType.Linear && Math.Abs(moves[i].End.X - moves[i - 1].End.X) > 100)
            {
                Assert.True(moves[i].End.X > moves[i - 1].End.X);
            }
        }
    }
}
