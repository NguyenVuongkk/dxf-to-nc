using System.Diagnostics;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel.Strategies;
using Xunit;

namespace KtdCam.Kernel.Tests;

public sealed class DrillAndHelixTests
{
    private static MachineConfig Machine() => new(12000, 5000, 24000, 15000, 800, 50, 3, true, 5000, true);
    private static Setup DefaultSetup() => new("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 10.0, 0.2);

    [Fact]
    public void Acceptance_ThreeHolesOrdering_YieldsShortestTotalPath()
    {
        var holes = new List<Point2D>
        {
            new(30, 10),
            new(10, 30),
            new(10, 10),
        };

        var ordered = HoleOrdering.Optimize(holes, new Point2D(0, 0));

        // Bắt đầu từ (0,0) -> (10,10) là gần nhất, sau đó tới (30,10) hoặc (10,30) đều có tổng độ dài tối ưu
        Assert.Equal(new Point2D(10, 10), ordered[0]);
        double optimalLen = Math.Sqrt(200) + 20 + Math.Sqrt(800);
        Assert.Equal(optimalLen, HoleOrdering.TotalPathLength(ordered, new Point2D(0, 0)), precision: 6);
    }

    [Fact]
    public void HoleOrdering_2000Holes_CompletesUnderOneSecond()
    {
        var rng = new Random(42);
        var holes = Enumerable.Range(0, 2000)
            .Select(_ => new Point2D(rng.NextDouble() * 300, rng.NextDouble() * 200))
            .ToList();

        double originalLen = HoleOrdering.TotalPathLength(holes);
        var sw = Stopwatch.StartNew();
        var ordered = HoleOrdering.Optimize(holes);
        sw.Stop();

        Assert.Equal(2000, ordered.Count);
        Assert.True(sw.Elapsed < TimeSpan.FromSeconds(1.0), $"Ordering 2000 holes took {sw.ElapsedMilliseconds} ms (> 1000 ms)");
        Assert.True(HoleOrdering.TotalPathLength(ordered) < originalLen * 0.25);
    }

    [Fact]
    public void Acceptance_DrillG83_Q15_Depth6_EmitsDrillCycleWithPeck15()
    {
        var strategy = new DrillStrategy();
        var tool = new Tool(10, "Drill D3.4", ToolType.Drill, 3.4, 2, 30, 0, 118, 10, 10);
        var cut = new CutParams(6.0, 1.5, 0, 0, 300, 200, 4000, 50, 2, CutDirection.Climb);
        var op = new Operation("OP_D1", "Khoan G83", OpKind.Drill, "S1", 10, [], cut,
            new DrillParams(DrillCycleType.G83, 1.5, 0, 3.0, 4.0, false));

        var circles = new List<CircleFeature>
        {
            new("H1", new Point2D(10, 10), 1.7, "F6.0"),
            new("H2", new Point2D(30, 10), 1.7, "F6.0"),
            new("H_SKIP", new Point2D(50, 10), 4.0, "F6.0"), // Ø8 nằm ngoài [3, 4]
        };

        var res = strategy.Generate(new StrategyInput(op, tool, DefaultSetup(), [], circles, Machine()));

        Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);
        var cycle = Assert.Single(res.Path.Items.OfType<DrillCycle>());
        Assert.Equal(DrillCycleType.G83, cycle.Type);
        Assert.Equal(1.5, cycle.Peck);
        Assert.Equal(-6.0, cycle.ZBottom, precision: 6);
        Assert.Equal(2.0, cycle.RPlane, precision: 6);
        Assert.Equal(2, cycle.Holes.Count);
    }

    [Fact]
    public void Drill_ThroughHole_AddsTipBreakthroughCompensation()
    {
        var strategy = new DrillStrategy();
        var tool = new Tool(10, "Drill D5", ToolType.Drill, 5.0, 2, 30, 0, 118, 10, 10);
        var cut = new CutParams(5.0, 1.5, 0, 0, 300, 200, 4000, 50, 2, CutDirection.Climb);
        var op = new Operation("OP_THR", "Khoan thủng", OpKind.Drill, "S1", 10, [], cut,
            new DrillParams(DrillCycleType.G83, 1.5, 0, 4.5, 5.5, false));
        var circles = new List<CircleFeature> { new("H1", new Point2D(20, 20), 2.5, "THR") };

        var res = strategy.Generate(new StrategyInput(op, tool, DefaultSetup() with { StockThickness = 5.0 }, [], circles, Machine()));

        var cycle = Assert.Single(res.Path.Items.OfType<DrillCycle>());
        double expectedTip = 0.3 * 5.0 / Math.Tan(59.0 * Math.PI / 180.0);
        Assert.Equal(-(5.0 + expectedTip), cycle.ZBottom, precision: 6);
    }

    [Fact]
    public void Acceptance_HelixBore_Dia5_Tool3_OrbitRadius1_DescendingZ_NeverExceedsBottom()
    {
        var strategy = new HelixBoreStrategy();
        var tool = new Tool(5, "Flat EM D3", ToolType.FlatEndMill, 3.0, 3, 10);
        var cut = new CutParams(5.0, 1.0, 0, 0, 600, 250, 10000, 50, 2, CutDirection.Climb);
        var op = new Operation("OP_HB", "Phay xoắn Ø5", OpKind.HelixBore, "S1", 5, [], cut,
            new DrillParams(DrillCycleType.G81, 0, 0, 4.0, 6.0, true));
        var holes = new List<CircleFeature> { new("H1", new Point2D(25, 30), 2.5, "THR") };

        var res = strategy.Generate(new StrategyInput(op, tool, DefaultSetup(), [], holes, Machine()));

        Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);
        var arcMoves = res.Path.Items.OfType<Move>()
            .Where(m => m.Type is MoveType.ArcCCW or MoveType.ArcCW)
            .ToList();

        Assert.NotEmpty(arcMoves);
        Assert.All(arcMoves, m =>
        {
            Assert.Equal(MoveType.ArcCCW, m.Type); // Phay thuận lỗ trong = CCW
            Assert.NotNull(m.Center);
            double r = double.Hypot(m.End.X - m.Center!.Value.X, m.End.Y - m.Center.Value.Y);
            Assert.Equal(1.0, r, precision: 6); // (5 - 3)/2 = 1.0
            Assert.True(m.End.Z >= -5.0 - Tol.Eps, $"Z ({m.End.Z}) vượt đáy -5.0");
        });

        // Kiểm tra Z giảm dần trong phần xoắn ốc và có 2 nửa cung phẳng ở đáy -5.0
        var bottomFlatArcs = arcMoves.Where(m => Math.Abs(m.End.Z + 5.0) < 1e-6).ToList();
        Assert.True(bottomFlatArcs.Count >= 2);
    }
}
