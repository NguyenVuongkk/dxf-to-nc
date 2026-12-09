using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using Xunit;

namespace KtdCam.Planning.Tests;

public sealed class SetupTransformTests
{
    [Fact]
    public void Acceptance_Point10_20_On220x160_LowerLeft_FlipAboutX_Becomes10_140()
    {
        var tx = new SetupTransform();
        var frame = new PartFrame(new Point2D(0, 0), new Point2D(220, 160), new Point2D(10, 10), new Point2D(210, 10));
        var setup2 = new Setup("S2", "MẶT SAU", "G55", FlipAxis.AboutX, OriginMode.LowerLeftOf91, 5.0, 0.2);

        var res = tx.ToSetupPoint(new Point2D(10, 20), setup2, frame);
        Assert.Equal(10.0, res.X, precision: 9);
        Assert.Equal(140.0, res.Y, precision: 9);
    }

    [Fact]
    public void Acceptance_SingleArcCcwBecomesCw_ClosedContourCcwStaysCcw_AndInverseIsIdentity()
    {
        var tx = new SetupTransform();
        var frame = new PartFrame(new Point2D(-720, 110), new Point2D(-500, 270), new Point2D(-710, 120), new Point2D(-510, 120));
        var setup2 = new Setup("S2", "MẶT SAU", "G55", FlipAxis.AboutX, OriginMode.LowerLeftOf91, 5.0, 0.2);

        // 1. Cung đơn mở: CCW -> CW sau mirror
        var openArc = new Contour("OPEN_ARC",
            [new Segment(SegmentKind.Arc, new Point2D(-700, 130), new Point2D(-690, 140), new Point2D(-700, 140), Ccw: true)],
            IsClosed: false, "B1.0");
        var mirroredArc = tx.ToSetup(openArc, setup2, frame);
        Assert.False(mirroredArc.Segments[0].Ccw);

        // 2. Contour kín CCW: sau mirror vẫn giữ CCW (nhờ đảo thứ tự đoạn) để chiến lược phay thuận tính đúng
        var pocket = GeometryOps.FilletPoly(new Contour(
            "POCKET",
            [
                new(SegmentKind.Line, new Point2D(-700, 130), new Point2D(-650, 130)),
                new(SegmentKind.Line, new Point2D(-650, 130), new Point2D(-650, 180)),
                new(SegmentKind.Line, new Point2D(-650, 180), new Point2D(-700, 180)),
                new(SegmentKind.Line, new Point2D(-700, 180), new Point2D(-700, 130)),
            ],
            IsClosed: true, "B1.0"), 3.0);

        Assert.True(GeometryOps.IsCcw(pocket));
        var setupPocket = tx.ToSetup(pocket, setup2, frame);
        Assert.True(GeometryOps.IsCcw(setupPocket));
        Assert.Equal(GeometryOps.SignedArea(pocket), GeometryOps.SignedArea(setupPocket), precision: 6);

        // 3. Khứ hồi ToSetup ∘ Inverse = đồng nhất (<= 1e-9)
        var roundTrip = tx.Inverse(setupPocket, setup2, frame);
        Assert.Equal(pocket.Segments.Count, roundTrip.Segments.Count);
        for (int i = 0; i < pocket.Segments.Count; i++)
        {
            Assert.True(GeometryOps.Distance(pocket.Segments[i].Start, roundTrip.Segments[i].Start) <= 1e-9);
            Assert.True(GeometryOps.Distance(pocket.Segments[i].End, roundTrip.Segments[i].End) <= 1e-9);
            Assert.Equal(pocket.Segments[i].Ccw, roundTrip.Segments[i].Ccw);
        }

        // 4. Sơ đồ ASCII cho người vận hành
        string diagram = SetupTransform.BuildOperatorFlipDiagram(setup2, frame);
        Assert.Contains("G55", diagram);
        Assert.Contains("220 x 160", diagram);
    }

    [Fact]
    public void LocatingPinOrigin_PlacesPinAAtZeroZero_OnBothSetups()
    {
        var tx = new SetupTransform();
        var pinA = new Point2D(-710, 120);
        var frame = new PartFrame(new Point2D(-720, 110), new Point2D(-500, 270), pinA, new Point2D(-510, 120));
        var s1 = new Setup("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, OriginMode.LocatingPin, 5.0, 0.2);
        var s2 = new Setup("S2", "MẶT SAU", "G55", FlipAxis.AboutY, OriginMode.LocatingPin, 5.0, 0.2);

        var p1 = tx.ToSetupPoint(pinA, s1, frame);
        var p2 = tx.ToSetupPoint(pinA, s2, frame);

        Assert.Equal(0.0, p1.X, precision: 9);
        Assert.Equal(0.0, p1.Y, precision: 9);
        Assert.Equal(0.0, p2.X, precision: 9);
        Assert.Equal(0.0, p2.Y, precision: 9);
    }
}
