using KtdCam.Core.Geometry;
using Xunit;

namespace KtdCam.Core.Tests;

public sealed class GeometryAndArcFitTests
{
    [Fact]
    public void Acceptance1_ArcR10_0To90_FlattenTol0002_RefitsToExactOneArc()
    {
        var originalArc = new Segment(SegmentKind.Arc, new Point2D(10, 0), new Point2D(0, 10), new Point2D(0, 0), Ccw: true);
        var contour = new Contour("ARC90", [originalArc], IsClosed: false, "F1");

        var pts = GeometryOps.Flatten(contour, Tol.Flatten);
        Assert.True(pts.Count > 10);

        var refitted = ArcFitter.FitArcs(pts, Tol.ArcFit);

        var arc = Assert.Single(refitted.Segments);
        Assert.Equal(SegmentKind.Arc, arc.Kind);
        Assert.True(arc.Ccw);
        double r = GeometryOps.ArcRadius(arc);
        Assert.True(Math.Abs(r - 10.0) < 0.001, $"|ΔR| = {Math.Abs(r - 10.0)}");
        Assert.True(GeometryOps.Distance(arc.Center, new Point2D(0, 0)) < 0.001);
    }

    [Fact]
    public void Acceptance2_RoundedRect100x60_R3_FlattenAndRefit_Produces4LinesAnd4Arcs()
    {
        var rect = new Contour(
            "RECT",
            [
                new(SegmentKind.Line, new Point2D(0, 0), new Point2D(100, 0)),
                new(SegmentKind.Line, new Point2D(100, 0), new Point2D(100, 60)),
                new(SegmentKind.Line, new Point2D(100, 60), new Point2D(0, 60)),
                new(SegmentKind.Line, new Point2D(0, 60), new Point2D(0, 0)),
            ],
            IsClosed: true,
            "F1");

        var filleted = GeometryOps.FilletPoly(rect, 3.0);
        Assert.Equal(4, filleted.Segments.Count(s => s.Kind == SegmentKind.Line));
        Assert.Equal(4, filleted.Segments.Count(s => s.Kind == SegmentKind.Arc));

        var pts = GeometryOps.Flatten(filleted, Tol.Flatten);
        var refitted = ArcFitter.FitArcs(pts, Tol.ArcFit, isClosed: true);

        Assert.True(refitted.IsClosed);
        Assert.Equal(4, refitted.Segments.Count(s => s.Kind == SegmentKind.Line));
        Assert.Equal(4, refitted.Segments.Count(s => s.Kind == SegmentKind.Arc));
        Assert.All(refitted.Segments.Where(s => s.Kind == SegmentKind.Arc),
            a => Assert.InRange(GeometryOps.ArcRadius(a), 3.0 - 0.01, 3.0 + 0.01));
    }

    [Fact]
    public void Acceptance3_Bulge1Between0_0And10_0_ProducesSemicircleCenter5_0Ccw()
    {
        var segs = GeometryOps.BulgeToSegments(new Point2D(0, 0), new Point2D(10, 0), bulge: 1.0);
        var arc = Assert.Single(segs);

        Assert.Equal(SegmentKind.Arc, arc.Kind);
        Assert.True(arc.Ccw);
        Assert.Equal(5.0, arc.Center.X, precision: 6);
        Assert.Equal(0.0, arc.Center.Y, precision: 6);
        Assert.Equal(5.0, GeometryOps.ArcRadius(arc), precision: 6);
        Assert.Equal(1.0, GeometryOps.SegmentToBulge(arc), precision: 6);
    }

    [Fact]
    public void Acceptance4_MirrorAboutX_FlipsCcwAndPreservesAbsoluteArea()
    {
        var rect = new Contour(
            "R",
            [
                new(SegmentKind.Line, new Point2D(0, 0), new Point2D(40, 0)),
                new(SegmentKind.Line, new Point2D(40, 0), new Point2D(40, 20)),
                new(SegmentKind.Line, new Point2D(40, 20), new Point2D(0, 20)),
                new(SegmentKind.Line, new Point2D(0, 20), new Point2D(0, 0)),
            ],
            IsClosed: true,
            "F1");
        var filleted = GeometryOps.FilletPoly(rect, 4.0);
        double origArea = GeometryOps.SignedArea(filleted);

        // Kiểm tra diện tích có cung chính xác: 40*20 - (4 - pi)*4^2
        double expectedArea = 800.0 - (4.0 - Math.PI) * 16.0;
        Assert.Equal(expectedArea, origArea, precision: 5);

        var mirrored = GeometryOps.MirrorAboutX(filleted);
        double mirroredArea = GeometryOps.SignedArea(mirrored);

        Assert.Equal(Math.Abs(origArea), Math.Abs(mirroredArea), precision: 5);
        Assert.True(origArea > 0 && mirroredArea < 0);
        Assert.All(mirrored.Segments.Where(s => s.Kind == SegmentKind.Arc), a => Assert.False(a.Ccw));
    }

    [Fact]
    public void Acceptance5_10000NoisyPointsOnCircle_KasaFitRadiusErrorBelow0002()
    {
        var rng = new Random(12345);
        var trueCenter = new Point2D(123.456, -78.901);
        const double trueR = 25.0;
        var pts = new Point2D[10_000];

        for (int i = 0; i < pts.Length; i++)
        {
            double ang = rng.NextDouble() * 2.0 * Math.PI;
            double noise = (rng.NextDouble() * 2.0 - 1.0) * 0.001;
            double r = trueR + noise;
            pts[i] = new Point2D(trueCenter.X + r * Math.Cos(ang), trueCenter.Y + r * Math.Sin(ang));
        }

        var fit = ArcFitter.FitCircleKasa(pts);
        Assert.NotNull(fit);
        Assert.True(Math.Abs(fit!.Radius - trueR) < 0.002, $"ΔR = {Math.Abs(fit.Radius - trueR)}");
        Assert.True(GeometryOps.Distance(fit.Center, trueCenter) < 0.002);
    }

    [Fact]
    public void MinInternalCornerRadius_DetectsFilletedAndSharpCorners()
    {
        var sharpRect = new Contour(
            "SHARP",
            [
                new(SegmentKind.Line, new Point2D(0, 0), new Point2D(30, 0)),
                new(SegmentKind.Line, new Point2D(30, 0), new Point2D(30, 20)),
                new(SegmentKind.Line, new Point2D(30, 20), new Point2D(0, 20)),
                new(SegmentKind.Line, new Point2D(0, 20), new Point2D(0, 0)),
            ],
            IsClosed: true,
            "F0.5");

        Assert.Equal(0.0, GeometryOps.MinInternalCornerRadius(sharpRect), precision: 6);

        var r1Rect = GeometryOps.FilletPoly(sharpRect, 1.0);
        Assert.Equal(1.0, GeometryOps.MinInternalCornerRadius(r1Rect), precision: 4);
    }
}
