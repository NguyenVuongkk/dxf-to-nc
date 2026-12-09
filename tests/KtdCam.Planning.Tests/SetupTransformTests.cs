using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Planning;
using Xunit;

namespace KtdCam.Planning.Tests;

public class SetupTransformTests
{
    private static readonly SetupTransform T = new();
    private static readonly PartFrame Frame = new(new Point2D(0, 0), new Point2D(220, 160), new Point2D(10, 10), new Point2D(210, 150));

    private static Setup S(FlipAxis flip, OriginMode o = OriginMode.LowerLeftOf91) =>
        new("S", "S", flip == FlipAxis.None ? "G54" : "G55", flip, o, 5, 0);

    private static Contour RoundedRect() => Fillet.FilletPoly(new Contour("r", new[]
    {
        SegmentOps.Line(new(0, 0), new(220, 0)), SegmentOps.Line(new(220, 0), new(220, 160)),
        SegmentOps.Line(new(220, 160), new(0, 160)), SegmentOps.Line(new(0, 160), new(0, 0)),
    }, true, "91"), 5);

    [Fact]
    public void Setup1_DichGocDuoiTrai()
    {
        var f = new PartFrame(new(-720, 110), new(-500, 270), null, null);
        var p = T.ToSetup(new Point2D(-710, 130), S(FlipAxis.None), f);
        Assert.Equal(10, p.X, 9); Assert.Equal(20, p.Y, 9);
    }

    [Fact]
    public void LatX_Diem10_20_ThanhDiem10_140()
    {
        var p = T.ToSetup(new Point2D(10, 20), S(FlipAxis.AboutX), Frame);
        Assert.Equal(10, p.X, 9);
        Assert.Equal(140, p.Y, 9);
    }

    [Fact]
    public void LatY_Diem10_20_ThanhDiem210_20()
    {
        var p = T.ToSetup(new Point2D(10, 20), S(FlipAxis.AboutY), Frame);
        Assert.Equal(210, p.X, 9);
        Assert.Equal(20, p.Y, 9);
    }

    [Fact]
    public void Lat_GocTheoTamVaLoDinhVi()
    {
        var c = T.ToSetup(new Point2D(110, 80), S(FlipAxis.AboutX, OriginMode.CenterOf91), Frame);
        Assert.Equal(0, c.X, 9); Assert.Equal(0, c.Y, 9);
        // PinA (10,10) sau lật X thành (10,-10) và là gốc
        var pin = T.ToSetup(new Point2D(10, 10), S(FlipAxis.AboutX, OriginMode.LocatingPin), Frame);
        Assert.Equal(0, pin.X, 9); Assert.Equal(0, pin.Y, 9);
        // PinB (210,150) → cách PinA (200, -140) trên mặt lật X
        var pb = T.ToSetup(new Point2D(210, 150), S(FlipAxis.AboutX, OriginMode.LocatingPin), Frame);
        Assert.Equal(200, pb.X, 9); Assert.Equal(-140, pb.Y, 9);
    }

    [Fact]
    public void LocatingPin_ThieuPinA_NemLoi()
    {
        var f = new PartFrame(new(0, 0), new(10, 10), null, null);
        Assert.Throws<InvalidOperationException>(() => T.ToSetup(new Point2D(1, 1), S(FlipAxis.None, OriginMode.LocatingPin), f));
    }

    [Fact]
    public void CungMoCCW_SauLat_ThanhCW()
    {
        var open = new Contour("o", new[] { SegmentOps.Arc(new(10, 0), new(0, 10), new(0, 0), true) }, false, "L");
        var r = T.ToSetup(open, S(FlipAxis.AboutX), Frame);
        Assert.False(r.Segments[0].Ccw);
        Assert.Equal(10, r.Segments[0].Start.X, 9);
        Assert.Equal(160, r.Segments[0].Center.Y, 9);   // y' = 160 − y
    }

    [Fact]
    public void ContourKinCCW_SauLat_VanCCW_VaCungLoiVanCCW()
    {
        var part = RoundedRect();
        Assert.True(ContourOps.IsCcw(part));
        foreach (var flip in new[] { FlipAxis.AboutX, FlipAxis.AboutY })
        {
            var r = T.ToSetup(part, S(flip), Frame);
            Assert.True(ContourOps.IsCcw(r), $"{flip}");
            Assert.Equal(ContourOps.Area(part), ContourOps.Area(r), 6);
            Assert.All(r.Segments.Where(s => s.Kind == SegmentKind.Arc), a => Assert.True(a.Ccw));
            // liên tục: đoạn k kết thúc đúng chỗ đoạn k+1 bắt đầu
            for (int i = 0; i < r.Segments.Count; i++)
                Assert.InRange(GeoMath.Dist(r.Segments[i].End, r.Segments[(i + 1) % r.Segments.Count].Start), 0, 1e-9);
            var (mn, mx) = ContourOps.BBox(r);
            Assert.Equal(0, mn.X, 9); Assert.Equal(0, mn.Y, 9); Assert.Equal(220, mx.X, 9); Assert.Equal(160, mx.Y, 9);
        }
    }

    [Fact]
    public void KhuHoi_ToSetupRoiToPart_DongNhat()
    {
        foreach (var flip in new[] { FlipAxis.None, FlipAxis.AboutX, FlipAxis.AboutY })
            foreach (var om in new[] { OriginMode.LowerLeftOf91, OriginMode.CenterOf91, OriginMode.LocatingPin })
            {
                var s = S(flip, om);
                var p = new Point2D(37.123, 91.456);
                var back = T.ToPart(T.ToSetup(p, s, Frame), s, Frame);
                Assert.InRange(GeoMath.Dist(p, back), 0, 1e-9);
            }
    }

    [Fact]
    public void LoTron_DoiXungTam()
    {
        var c = new CircleFeature("c", new Point2D(10, 20), 1.7, "THR");
        var r = T.ToSetup(c, S(FlipAxis.AboutX), Frame);
        Assert.Equal(10, r.Center.X, 9); Assert.Equal(140, r.Center.Y, 9); Assert.Equal(1.7, r.Radius, 9);
    }
}
