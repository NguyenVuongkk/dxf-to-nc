using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel.Strategies;
using Xunit;

namespace KtdCam.Kernel.Tests;

public sealed class PocketZigzagTests
{
    private static Contour MakeRect(string id, double x0, double y0, double w, double h) => new(
        id,
        [
            new(SegmentKind.Line, new Point2D(x0, y0), new Point2D(x0 + w, y0)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0), new Point2D(x0 + w, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0 + h), new Point2D(x0, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0, y0 + h), new Point2D(x0, y0)),
        ],
        IsClosed: true,
        "F1.5");

    private static Contour MakeCircleContour(string id, Point2D center, double radius, int n = 64)
    {
        var segs = new List<Segment>(n);
        for (int i = 0; i < n; i++)
        {
            double a0 = -2.0 * Math.PI * i / n;
            double a1 = -2.0 * Math.PI * (i + 1) / n;
            segs.Add(new Segment(
                SegmentKind.Line,
                new Point2D(center.X + radius * Math.Cos(a0), center.Y + radius * Math.Sin(a0)),
                new Point2D(center.X + radius * Math.Cos(a1), center.Y + radius * Math.Sin(a1))));
        }

        return new Contour(id, segs, IsClosed: true, "F1.5");
    }

    private static double SegmentToPointDistance(Point2D a, Point2D b, Point2D p)
    {
        double vx = b.X - a.X;
        double vy = b.Y - a.Y;
        double lenSq = vx * vx + vy * vy;
        if (lenSq <= 1e-12) return double.Hypot(p.X - a.X, p.Y - a.Y);
        double t = Math.Clamp(((p.X - a.X) * vx + (p.Y - a.Y) * vy) / lenSq, 0, 1);
        return double.Hypot(p.X - (a.X + t * vx), p.Y - (a.Y + t * vy));
    }

    [Fact]
    public void Acceptance_Pocket100x60_IslandD20_ToolD6_50Pct_Angle0_SplitsRows_ClearsD26_RetractsAtMost4()
    {
        var kernel = new Clipper2Kernel();
        var strategy = new PocketZigzagStrategy(kernel);

        var outer = MakeRect("OUTER", 0, 0, 100, 60);
        var islandCenter = new Point2D(50, 30);
        var island = MakeCircleContour("ISLAND", islandCenter, radius: 10.0); // Ø20

        var tool = new Tool(3, "Flat EM D6", ToolType.FlatEndMill, 6.0, 3, 18.0);
        var setup = new Setup("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5.0, 0.2);
        var cut = new CutParams(Depth: 1.5, StepDown: 1.5, StockXY: 0, StockZ: 0, FeedXY: 1000, FeedZ: 300, Rpm: 10000, ClearanceZ: 50, RetractZ: 2, CutDirection.Climb);
        var op = new Operation("OP_ZZ", "Hốc ZigZag", OpKind.PocketZigzag, "S1", 3, [], cut,
            new PocketParams(StepoverPct: 50.0, ZigAngleDeg: 0.0, Entry: EntryMode.Ramp, RampAngleDeg: 3.0, HelixRadius: 0, FinishWall: false));
        var machine = new MachineConfig(12000, 5000, 24000, 15000, 800, 50, 3, true, 5000, true);

        var res = strategy.Generate(new StrategyInput(op, tool, setup, [outer, island], [], machine));

        Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);
        var moves = res.Path.Items.OfType<Move>().ToList();
        Assert.NotEmpty(moves);

        // 1. Không có đoạn cắt (Z < 0) nào xâm phạm vùng cấm đảo Ø26 (R = 13.0)
        for (int i = 1; i < moves.Count; i++)
        {
            var prev = moves[i - 1];
            var cur = moves[i];
            if (cur.Type == MoveType.Linear && cur.End.Z < -1e-6 && prev.End.Z < -1e-6)
            {
                double dist = SegmentToPointDistance(
                    new Point2D(prev.End.X, prev.End.Y),
                    new Point2D(cur.End.X, cur.End.Y),
                    islandCenter);
                Assert.True(dist >= 13.0 - 0.05, $"Đoạn cắt đi qua đảo Ø26: khoảng cách tâm = {dist:0.###} mm");
            }
        }

        // 2. Các hàng đi ngang qua vùng đảo (y gần 30) phải bị tách thành 2 đoạn trái/phải
        var rowY30Segments = new List<(double xMin, double xMax)>();
        for (int i = 1; i < moves.Count; i++)
        {
            var prev = moves[i - 1];
            var cur = moves[i];
            if (cur.Type == MoveType.Linear &&
                Math.Abs(cur.End.Z + 1.5) < 1e-5 &&
                Math.Abs(prev.End.Z + 1.5) < 1e-5 &&
                Math.Abs(cur.End.Y - prev.End.Y) < 0.05 &&
                Math.Abs(cur.End.Y - 30.0) < 2.0 &&
                Math.Abs(cur.End.X - prev.End.X) > 10.0)
            {
                rowY30Segments.Add((Math.Min(prev.End.X, cur.End.X), Math.Max(prev.End.X, cur.End.X)));
            }
        }

        Assert.Contains(rowY30Segments, s => s.xMax <= 37.2); // nhánh trái (<= 50 - 13)
        Assert.Contains(rowY30Segments, s => s.xMin >= 62.8); // nhánh phải (>= 50 + 13)

        // 3. Đếm số lần nhấc dao (chuyển từ Z < 0 lên Rapid Z > 0) <= 4 mỗi lớp
        int retractCount = 0;
        for (int i = 1; i < moves.Count; i++)
        {
            if (moves[i].Type == MoveType.Rapid && moves[i].End.Z > 0 && moves[i - 1].End.Z < 0)
            {
                retractCount++;
            }
        }

        Assert.True(retractCount <= 4, $"Số lần nhấc dao mỗi lớp là {retractCount} (> 4)");
    }
}
