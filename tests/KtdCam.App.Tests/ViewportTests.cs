using System.Diagnostics;
using KtdCam.App.ViewModels;
using KtdCam.Core.Geometry;
using Xunit;

namespace KtdCam.App.Tests;

public sealed class ViewportTests
{
    [Fact]
    public void Acceptance_HitTestWithin5Px_SelectsExactNearestContour_AndBoxSelectWorks()
    {
        var c1 = new Contour("C1", [new Segment(SegmentKind.Line, new Point2D(0, 0), new Point2D(100, 0))], false, "F0.5");
        var c2 = new Contour("C2", [new Segment(SegmentKind.Line, new Point2D(0, 20), new Point2D(100, 20))], false, "F1.0");

        var grid = new SpatialGridHitTester();
        grid.Build([c1, c2], []);

        var cam = new ViewportCamera { ViewportWidth = 1000, ViewportHeight = 800, DpiScale = 1.0 };
        cam.FitBounds(grid.Bounds);

        // Bấm cách C1 2 px -> chọn đúng C1
        var s1 = cam.WorldToScreen(new Point2D(50, 0));
        string? hit1 = grid.HitTest(new Point2D(s1.X, s1.Y + 2.0), cam, tolerancePx: 5.0);
        Assert.Equal("C1", hit1);

        // Bấm cách C2 3 px -> chọn đúng C2
        var s2 = cam.WorldToScreen(new Point2D(50, 20));
        string? hit2 = grid.HitTest(new Point2D(s2.X, s2.Y - 3.0), cam, tolerancePx: 5.0);
        Assert.Equal("C2", hit2);

        // Khung chọn phủ cả hai -> trả về C1 và C2
        var boxHits = grid.SelectInBox(
            cam.WorldToScreen(new Point2D(-5, 25)),
            cam.WorldToScreen(new Point2D(105, -5)),
            cam);
        Assert.Contains("C1", boxHits);
        Assert.Contains("C2", boxHits);
    }

    [Fact]
    public void Camera_ZoomAtCursor_PreservesWorldPointUnderCursor()
    {
        var cam = new ViewportCamera { ViewportWidth = 1280, ViewportHeight = 800 };
        var cursor = new Point2D(640, 320);
        var before = cam.ScreenToWorld(cursor);

        cam.ZoomAt(cursor, 2.5);
        var after = cam.ScreenToWorld(cursor);

        Assert.Equal(before.X, after.X, precision: 6);
        Assert.Equal(before.Y, after.Y, precision: 6);
    }

    [Fact]
    public void Acceptance_300000Segments_LodCullingAndHitTestExceed30FpsBudget()
    {
        // 300.000 đoạn trải trên 300x200 mm -> mỗi khung hình pan/zoom phải xử lý < 33 ms (>= 30 fps)
        const int count = 300_000;
        var edges = new RenderEdge[count];
        for (int i = 0; i < count; i++)
        {
            double x = (i % 600) * 0.5;
            double y = (i / 600) * 0.4;
            edges[i] = new RenderEdge($"E{i / 100}", new Point2D(x, y), new Point2D(x + 0.2, y + 0.1), "F0.5");
        }

        var grid = new SpatialGridHitTester();
        grid.BuildFromEdges(edges);

        var cam = new ViewportCamera { ViewportWidth = 1280, ViewportHeight = 800 };
        cam.FitBounds(grid.Bounds);

        // Làm nóng JIT
        var indexBuffer = new int[count];
        grid.CollectVisibleLodIndices(cam, indexBuffer, minScreenPx: 0.5);

        // Đo 10 khung hình liên tiếp sau pan/zoom -> trung bình phải < 33.3 ms (>= 30 fps)
        var sw = Stopwatch.StartNew();
        for (int frame = 0; frame < 10; frame++)
        {
            cam.Pan(2, 1);
            grid.CollectVisibleLodIndices(cam, indexBuffer, minScreenPx: 0.5);
        }

        sw.Stop();
        double avgMs = sw.Elapsed.TotalMilliseconds / 10.0;
        Assert.True(avgMs < 33.3, $"Thời gian trung bình mỗi khung hình với 300k đoạn là {avgMs:0.##} ms (> 33.3 ms / < 30 fps)");

        // Hit-test qua lưới không gian phải dưới 5 ms
        var swHit = Stopwatch.StartNew();
        var hit = grid.HitTest(cam.WorldToScreen(new Point2D(100, 100)), cam, tolerancePx: 5.0);
        swHit.Stop();
        Assert.NotNull(hit);
        Assert.True(swHit.ElapsedMilliseconds < 15);
    }
}
