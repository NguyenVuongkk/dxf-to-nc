using Clipper2Lib;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using Xunit;

namespace KtdCam.Kernel.Tests;

public sealed class Clipper2KernelTests
{
    private static Contour MakeRect(string id, double x0, double y0, double w, double h, string layer = "F1") => new(
        id,
        [
            new(SegmentKind.Line, new Point2D(x0, y0), new Point2D(x0 + w, y0)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0), new Point2D(x0 + w, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0 + h), new Point2D(x0, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0, y0 + h), new Point2D(x0, y0)),
        ],
        IsClosed: true,
        layer);

    private static Contour MakeCircle(string id, Point2D center, double r, string layer = "F1") => new(
        id,
        [
            new(SegmentKind.Arc, new Point2D(center.X + r, center.Y), new Point2D(center.X - r, center.Y), center, Ccw: true),
            new(SegmentKind.Arc, new Point2D(center.X - r, center.Y), new Point2D(center.X + r, center.Y), center, Ccw: true),
        ],
        IsClosed: true,
        layer);

    [Fact]
    public void Acceptance1_Rect100x60_OffsetMinus3_AreaEquals5076()
    {
        var kernel = new Clipper2Kernel();
        var regions = kernel.BuildRegions([MakeRect("R", 0, 0, 100, 60)]);
        var shrunk = kernel.Offset(regions, -3.0);

        Assert.Single(shrunk);
        double area = kernel.Area(shrunk);
        Assert.InRange(area, 5076.0 - 0.05, 5076.0 + 0.05);
    }

    [Fact]
    public void Acceptance2_Square10_OffsetPlus3_RoundedAreaEquals256MinusCorners()
    {
        var kernel = new Clipper2Kernel();
        var regions = kernel.BuildRegions([MakeRect("S", 0, 0, 10, 10)]);
        var expanded = kernel.Offset(regions, +3.0);

        Assert.Single(expanded);
        double expected = 256.0 - (4.0 - Math.PI) * 9.0;
        double area = kernel.Area(expanded);
        Assert.InRange(area, expected - 0.05, expected + 0.05);
        // Phải khớp lại được 4 cung tròn bo góc R3
        Assert.True(expanded[0].Outer.Segments.Count(s => s.Kind == SegmentKind.Arc) >= 4);
    }

    [Fact]
    public void Acceptance3_Rect100x60WithIslandD20_OffsetMinus3_IslandBecomesD26()
    {
        var kernel = new Clipper2Kernel();
        var regions = kernel.BuildRegions([
            MakeRect("OUT", 0, 0, 100, 60),
            MakeCircle("ISL", new Point2D(50, 30), 10.0),
        ]);

        var shrunk = kernel.Offset(regions, -3.0);

        var reg = Assert.Single(shrunk);
        var isl = Assert.Single(reg.Islands);
        var bb = GeometryOps.ContourBBox(isl);
        Assert.InRange(bb.Width, 26.0 - 0.05, 26.0 + 0.05);
        Assert.InRange(bb.Height, 26.0 - 0.05, 26.0 + 0.05);
    }

    [Fact]
    public void Acceptance4_UShapeShrunkMinus3_SplitsInto2Regions()
    {
        // Chữ U có cầu nối dưới rộng 4 mm -> co vào -3 mm sẽ cắt đứt cầu nối và tách thành 2 nhánh trái/phải
        var uShape = new Contour(
            "U",
            [
                new(SegmentKind.Line, new Point2D(0, 0), new Point2D(50, 0)),
                new(SegmentKind.Line, new Point2D(50, 0), new Point2D(50, 40)),
                new(SegmentKind.Line, new Point2D(50, 40), new Point2D(35, 40)),
                new(SegmentKind.Line, new Point2D(35, 40), new Point2D(35, 4)),
                new(SegmentKind.Line, new Point2D(35, 4), new Point2D(15, 4)),
                new(SegmentKind.Line, new Point2D(15, 4), new Point2D(15, 40)),
                new(SegmentKind.Line, new Point2D(15, 40), new Point2D(0, 40)),
                new(SegmentKind.Line, new Point2D(0, 40), new Point2D(0, 0)),
            ],
            IsClosed: true,
            "F1");

        var kernel = new Clipper2Kernel();
        var regions = kernel.BuildRegions([uShape]);
        var shrunk = kernel.Offset(regions, -3.0);

        Assert.Equal(2, shrunk.Count);
    }

    [Fact]
    public void Acceptance5_ClipOpen_LineY30Across100x60WithIslandD20_Produces0To40And60To100()
    {
        var kernel = new Clipper2Kernel();
        var regions = kernel.BuildRegions([
            MakeRect("OUT", 0, 0, 100, 60),
            MakeCircle("ISL", new Point2D(50, 30), 10.0),
        ]);

        var clipped = kernel.ClipOpen([[new Point2D(-10, 30), new Point2D(110, 30)]], regions);

        Assert.Equal(2, clipped.Count);
        var spans = clipped
            .Select(seg => (MinX: Math.Min(seg[0].X, seg[^1].X), MaxX: Math.Max(seg[0].X, seg[^1].X)))
            .OrderBy(s => s.MinX)
            .ToList();

        Assert.InRange(spans[0].MinX, -0.01, 0.01);
        Assert.InRange(spans[0].MaxX, 40.0 - 0.02, 40.0 + 0.02);
        Assert.InRange(spans[1].MinX, 60.0 - 0.02, 60.0 + 0.02);
        Assert.InRange(spans[1].MaxX, 100.0 - 0.01, 100.0 + 0.01);
    }

    [Fact]
    public void Acceptance6_Clipper2Issue1122_AreaGuard_ProtectsDifferenceAndRecoversExactArea()
    {
        // Tái hiện trực tiếp ca Clipper2 #1122 (đa giác 5 đỉnh trừ tam giác) với NonZero -> kích hoạt guard
        var subject = new Paths64
        {
            new Path64
            {
                new Point64(25000, 15000),
                new Point64(15000, 15000),
                new Point64(15000, 25000),
                new Point64(25000, 25000),
                new Point64(25000, 20000),
            },
        };
        var clip = new Paths64
        {
            new Path64
            {
                new Point64(18000, 18000),
                new Point64(22000, 18000),
                new Point64(20000, 22000),
            },
        };

        var kernel = new Clipper2Kernel();
        var issues = new List<Issue>();
        var res = kernel.ExecuteRawDifferenceWithGuard(subject, clip, FillRule.NonZero, issues);

        // Diện tích kỳ vọng = 10000*10000 - 0.5*4000*4000 = 100_000_000 - 8_000_000 = 92_000_000
        double area = Math.Abs(Clipper.Area(res));
        Assert.InRange(area, 92_000_000 - 10, 92_000_000 + 10);

        // Đồng thời kiểm tra Boolean Difference trên API chuẩn Region
        var regA = kernel.BuildRegions([MakeRect("A", 0, 0, 100, 60)]);
        var regB = kernel.BuildRegions([MakeRect("B", 20, 10, 30, 20)]);
        var diff = kernel.Boolean(BoolOp.Difference, regA, regB);
        Assert.InRange(kernel.Area(diff), 6000.0 - 600.0 - 0.05, 6000.0 - 600.0 + 0.05);
    }
}
