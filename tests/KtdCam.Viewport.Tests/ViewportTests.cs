using System.Diagnostics;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Viewport;
using SkiaSharp;
using Xunit;
using Xunit.Abstractions;

namespace KtdCam.Viewport.Tests;

public class ViewportTests(ITestOutputHelper output)
{
    private static Contour Rect(string id, string layer, double x0, double y0, double x1, double y1) => new(id, new[]
    {
        SegmentOps.Line(new(x0, y0), new(x1, y0)), SegmentOps.Line(new(x1, y0), new(x1, y1)),
        SegmentOps.Line(new(x1, y1), new(x0, y1)), SegmentOps.Line(new(x0, y1), new(x0, y0)),
    }, true, layer);

    private static Contour Polygon(string id, double cx, double cy, double r, int n) => new(id,
        Enumerable.Range(0, n).Select(i =>
        {
            double a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
            return SegmentOps.Line(new(cx + r * Math.Cos(a0), cy + r * Math.Sin(a0)), new(cx + r * Math.Cos(a1), cy + r * Math.Sin(a1)));
        }).ToList(), true, "F0.5");

    [Fact]
    public void ZoomQuanhConTro_GiuDiemWorld()
    {
        var v = new ViewTransform(); v.Resize(800, 600); v.Fit(new(0, 0), new(100, 60));
        var cursor = new Point2D(300, 200);
        var before = v.ToWorld(cursor);
        v.ZoomAt(cursor, 2.5);
        var after = v.ToWorld(cursor);
        Assert.Equal(before.X, after.X, 9); Assert.Equal(before.Y, after.Y, 9);
        var back = v.ToScreen(v.ToWorld(new Point2D(10, 20)));
        Assert.Equal(10, back.X, 9); Assert.Equal(20, back.Y, 9);
    }

    [Fact]
    public void Fit_VuaKhungVaYLat()
    {
        var v = new ViewTransform(); v.Resize(1000, 500); v.Fit(new(0, 0), new(200, 100), 20);
        var a = v.ToScreen(new Point2D(0, 0)); var b = v.ToScreen(new Point2D(200, 100));
        Assert.True(a.X >= 20 - 1e-6 && b.X <= 980 + 1e-6 && b.Y >= 20 - 1e-6 && a.Y <= 480 + 1e-6);
        Assert.True(b.Y < a.Y);   // Y world hướng lên
    }

    [Fact]
    public void Pan_DoiOffset()
    {
        var v = new ViewTransform(); v.Resize(800, 600); v.Fit(new(0, 0), new(100, 100));
        var p0 = v.ToScreen(new Point2D(10, 10)); v.PanBy(15, -7);
        var p1 = v.ToScreen(new Point2D(10, 10));
        Assert.Equal(15, p1.X - p0.X, 9); Assert.Equal(-7, p1.Y - p0.Y, 9);
    }

    private static (Scene, ViewTransform, SelectionController) Sample()
    {
        var scene = SceneBuilder.Build(new[] { Rect("o", "91", 0, 0, 100, 60), Rect("a", "F0.5", 10, 10, 30, 30), Rect("b", "F0.5", 40, 10, 60, 30) },
            new[] { new CircleFeature("c", new(80, 30), 3, "THR") }, Array.Empty<Toolpath>());
        var v = new ViewTransform(); v.Resize(1000, 600); v.Fit(scene.Min, scene.Max);
        return (scene, v, new SelectionController(new SpatialGrid(scene)));
    }

    private static int IdOf(Scene s, string id) => s.Entities.ToList().FindIndex(e => e.Id == id);

    [Fact]
    public void HitTest_ChonDungContourGanNhat_Va5px()
    {
        var (scene, v, sel) = Sample();
        var onA = v.ToScreen(new Point2D(20, 10));               // trên cạnh dưới contour a
        Assert.Equal(IdOf(scene, "a"), sel.Pick(v, new Point2D(onA.X + 3, onA.Y + 2)));   // lệch ~3.6 px
        Assert.Equal(-1, sel.Pick(v, new Point2D(onA.X, onA.Y - 40)));                    // xa > 5 px (trong lòng hốc)
        var onB = v.ToScreen(new Point2D(50, 30));
        Assert.Equal(IdOf(scene, "b"), sel.Pick(v, onB));
        Assert.Equal(IdOf(scene, "c"), sel.Pick(v, v.ToScreen(new Point2D(83, 30))));     // lỗ tròn
    }

    [Fact]
    public void Chon_Don_Ctrl_Va_Khung()
    {
        var (scene, v, sel) = Sample();
        sel.Click(v, v.ToScreen(new Point2D(20, 10)), false);
        Assert.Equal(new[] { IdOf(scene, "a") }, sel.Selected.ToArray());
        sel.Click(v, v.ToScreen(new Point2D(50, 30)), true);
        Assert.Equal(2, sel.Selected.Count);
        sel.Click(v, v.ToScreen(new Point2D(50, 30)), true);       // Ctrl lần nữa → bỏ chọn
        Assert.Single(sel.Selected);
        sel.Click(v, v.ToScreen(new Point2D(50, 50)), false);      // bấm trống → bỏ hết
        Assert.Empty(sel.Selected);
        sel.Box(v, v.ToScreen(new Point2D(5, 5)), v.ToScreen(new Point2D(65, 35)), false);
        Assert.Contains(IdOf(scene, "a"), sel.Selected); Assert.Contains(IdOf(scene, "b"), sel.Selected);
        Assert.DoesNotContain(IdOf(scene, "c"), sel.Selected);
    }

    [Fact]
    public void DuongDao_KhongChonDuoc_NhungVeDuoc()
    {
        var tp = new Toolpath("OP1", "S1", 1, 8000, true, new Point3D(0, 0, 50), new PathItem[]
        {
            new Move(MoveType.Rapid, new Point3D(20, 20, 50)), new Move(MoveType.Linear, new Point3D(40, 20, -1), null, 300),
            new Move(MoveType.ArcCCW, new Point3D(40, 40, -1), new Point2D(40, 30), 800),
        });
        var scene = SceneBuilder.Build(Array.Empty<Contour>(), Array.Empty<CircleFeature>(), new[] { tp });
        Assert.Contains(scene.Entities, e => e.Kind == EntityKind.Cut && e.Count > 3);
        Assert.Contains(scene.Entities, e => e.Kind == EntityKind.Rapid && e.Count == 1);
        var grid = new SpatialGrid(scene);
        Assert.Equal(-1, grid.Nearest(new Point2D(30, 20), 5, out _));
    }

    [Fact]
    public void Painter_VeRaAnh_VaCachePicture()
    {
        var (scene, v, sel) = Sample();
        using var painter = new ScenePainter(scene) { ToolPosition = new Point2D(20, 20) };
        using var bmp = new SKBitmap(1000, 600);
        using var canvas = new SKCanvas(bmp);
        painter.Paint(canvas, v, sel.Selected);
        Assert.Equal(1, painter.RecordCount);
        v.PanBy(10, 5); painter.Paint(canvas, v, sel.Selected);      // pan nhỏ: dùng lại picture
        Assert.Equal(1, painter.RecordCount);
        v.ZoomAt(new Point2D(500, 300), 3); painter.Paint(canvas, v, sel.Selected);
        Assert.Equal(2, painter.RecordCount);
        // có pixel khác nền
        Assert.Contains(bmp.Pixels, c => c != new SKColor(24, 26, 30));
    }

    [Fact]
    public void LOD_BoDoanNganHon05px()
    {
        var segs = SceneBuilder.Build(new[] { Polygon("p", 0, 0, 1, 6000) }, Array.Empty<CircleFeature>(), Array.Empty<Toolpath>());
        var v = new ViewTransform(); v.Resize(800, 600); v.Fit(segs.Min, segs.Max);       // chu vi ≈ 6.28 mm * ~250 px/mm → đoạn 0.5 px
        using var p = new ScenePainter(segs);
        using var bmp = new SKBitmap(800, 600); using var c = new SKCanvas(bmp);
        p.Paint(c, v);
        Assert.True(p.LastDrawnSegments < 6000, $"vẽ {p.LastDrawnSegments}");
    }

    [Fact]
    public void Benchmark_300000Doan()
    {
        const int contours = 3000, per = 100;                    // 300.000 đoạn
        var rnd = new Random(7);
        var cs = Enumerable.Range(0, contours).Select(i => Polygon($"c{i}", rnd.NextDouble() * 1000, rnd.NextDouble() * 600, 2 + rnd.NextDouble() * 6, per)).ToList();
        var sw = Stopwatch.StartNew();
        var scene = SceneBuilder.Build(cs, Array.Empty<CircleFeature>(), Array.Empty<Toolpath>());
        double tBuild = sw.Elapsed.TotalMilliseconds; sw.Restart();
        var grid = new SpatialGrid(scene);
        double tGrid = sw.Elapsed.TotalMilliseconds;
        Assert.True(scene.Segs.Count >= 300_000);

        var v = new ViewTransform(); v.Resize(1920, 1080); v.Fit(scene.Min, scene.Max);
        var sel = new SelectionController(grid);
        sw.Restart();
        for (int i = 0; i < 200; i++) sel.Pick(v, new Point2D(rnd.NextDouble() * 1920, rnd.NextDouble() * 1080));
        double tHit = sw.Elapsed.TotalMilliseconds / 200;

        using var painter = new ScenePainter(scene);
        using var bmp = new SKBitmap(1920, 1080); using var canvas = new SKCanvas(bmp);
        sw.Restart(); painter.Paint(canvas, v); double tFirst = sw.Elapsed.TotalMilliseconds;
        sw.Restart();
        for (int i = 0; i < 30; i++) { v.PanBy(2, 1); painter.Paint(canvas, v); }
        double tPan = sw.Elapsed.TotalMilliseconds / 30;
        sw.Restart();
        for (int i = 0; i < 10; i++) { v.ZoomAt(new Point2D(960, 540), i % 2 == 0 ? 1.5 : 1 / 1.5); painter.Paint(canvas, v); }
        double tZoom = sw.Elapsed.TotalMilliseconds / 10;
        output.WriteLine($"dựng cảnh {tBuild:0} ms | lưới {tGrid:0} ms | hit-test {tHit:0.00} ms | khung đầu {tFirst:0} ms | pan {tPan:0.0} ms/khung ({1000 / tPan:0} fps) | zoom (ghi lại) {tZoom:0} ms | ghi lại {painter.RecordCount} lần");
        Assert.True(tHit < 5, $"hit-test {tHit} ms");
        Assert.True(tPan < 200, $"pan {tPan} ms");
    }
}
