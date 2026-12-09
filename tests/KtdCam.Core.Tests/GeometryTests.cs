using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using Xunit;
using Xunit.Abstractions;

namespace KtdCam.Core.Tests;

public class GeometryTests(ITestOutputHelper output)
{
    private static Contour Rect(double w, double h, double ox = 0, double oy = 0) => new("rect",
        new[]
        {
            SegmentOps.Line(new(ox, oy), new(ox + w, oy)),
            SegmentOps.Line(new(ox + w, oy), new(ox + w, oy + h)),
            SegmentOps.Line(new(ox + w, oy + h), new(ox, oy + h)),
            SegmentOps.Line(new(ox, oy + h), new(ox, oy)),
        }, true, "L");

    // (3) bulge
    [Fact]
    public void Bulge1_GiuaHaiDiem_LaNuaCungTamGiua()
    {
        var s = SegmentOps.FromBulge(new(0, 0), new(10, 0), 1.0);
        Assert.Equal(SegmentKind.Arc, s.Kind);
        Assert.True(s.Ccw);
        Assert.Equal(5, s.Center.X, 9);
        Assert.Equal(0, s.Center.Y, 9);
        Assert.Equal(Math.PI, SegmentOps.Sweep(s), 9);
        Assert.Equal(1.0, SegmentOps.ToBulge(s), 9);
    }

    [Fact]
    public void BulgeAm_LaCungCW_VaKhuHoiBulge()
    {
        var s = SegmentOps.FromBulge(new(0, 0), new(10, 0), -0.5);
        Assert.False(s.Ccw);
        Assert.Equal(-0.5, SegmentOps.ToBulge(s), 9);
        Assert.Equal(SegmentKind.Line, SegmentOps.FromBulge(new(0, 0), new(1, 1), 0).Kind);
    }

    [Fact]
    public void Segment_DoDai_BBox_Tiep_Tuyen()
    {
        var arc = SegmentOps.Arc(new(10, 0), new(0, 10), new(0, 0), true);
        Assert.Equal(10 * Math.PI / 2, SegmentOps.Length(arc), 9);
        var (mn, mx) = SegmentOps.BBox(arc);
        Assert.Equal(0, mn.X, 9); Assert.Equal(10, mx.X, 9); Assert.Equal(10, mx.Y, 9);
        var t = SegmentOps.TangentAt(arc, 0);
        Assert.Equal(0, t.X, 9); Assert.Equal(1, t.Y, 9);
        var mid = SegmentOps.PointAt(arc, 0.5);
        Assert.Equal(10 * Math.Cos(Math.PI / 4), mid.X, 9);
    }

    [Fact]
    public void DienTichCoDau_ChuNhat_VaCungTron()
    {
        var r = Rect(100, 60);
        Assert.Equal(6000, ContourOps.SignedArea(r), 9);
        Assert.True(ContourOps.IsCcw(r));
        Assert.Equal(-6000, ContourOps.SignedArea(ContourOps.Reverse(r)), 9);

        // nửa trên hình tròn R10: cung CCW (10,0)->(-10,0) + đoạn thẳng đáy
        var half = new Contour("h", new[]
        {
            SegmentOps.Arc(new(10, 0), new(-10, 0), new(0, 0), true),
            SegmentOps.Line(new(-10, 0), new(10, 0)),
        }, true, "L");
        Assert.Equal(Math.PI * 100 / 2, ContourOps.SignedArea(half), 9);
    }

    // (4) mirror
    [Fact]
    public void MirrorQuaX_DaoCcw_GiuDienTichTuyetDoi()
    {
        var r = Fillet.FilletPoly(Rect(100, 60), 3);
        var m = ContourOps.Mirror(r, FlipAxis.AboutX);
        foreach (var (a, b) in r.Segments.Zip(m.Segments))
        {
            if (a.Kind == SegmentKind.Arc) Assert.NotEqual(a.Ccw, b.Ccw);
            Assert.Equal(-a.Start.Y, b.Start.Y, 9);
        }
        Assert.Equal(Math.Abs(ContourOps.SignedArea(r)), Math.Abs(ContourOps.SignedArea(m)), 9);
        Assert.True(ContourOps.SignedArea(m) < 0);
    }

    [Fact]
    public void Transform_KhuHoiNghich_DongNhat()
    {
        var r = Fillet.FilletPoly(Rect(100, 60), 3);
        var m = Affine2D.Translate(7, -3).After(Affine2D.RotateDeg(33)).After(Affine2D.MirrorAboutY);
        var back = ContourOps.Transform(ContourOps.Transform(r, m), m.Invert());
        foreach (var (a, b) in r.Segments.Zip(back.Segments))
        {
            Assert.Equal(a.Start.X, b.Start.X, 9); Assert.Equal(a.End.Y, b.End.Y, 9);
            Assert.Equal(a.Ccw, b.Ccw);
        }
    }

    [Fact]
    public void Flatten_SoDoanTheoCongThuc()
    {
        var arc = new Contour("a", new[] { SegmentOps.Arc(new(10, 0), new(0, 10), new(0, 0), true) }, false, "L");
        var pts = ContourOps.Flatten(arc, 0.002);
        int expect = (int)Math.Ceiling(Math.PI / 2 / (2 * Math.Acos(1 - 0.002 / 10)));
        Assert.Equal(expect + 1, pts.Count);
        foreach (var p in pts) Assert.InRange(Math.Sqrt(p.X * p.X + p.Y * p.Y), 10 - 1e-9, 10 + 1e-9);
    }

    // (1) cung R10 0→90°
    [Fact]
    public void KhopCung_CungR10_RaDungMotCung()
    {
        var arc = new Contour("a", new[] { SegmentOps.Arc(new(10, 0), new(0, 10), new(0, 0), true) }, false, "L");
        var pts = ContourOps.Flatten(arc, Tol.Flatten);
        var fit = ArcFitting.FitArcs(pts, Tol.ArcFit);
        var seg = Assert.Single(fit.Segments);
        Assert.Equal(SegmentKind.Arc, seg.Kind);
        Assert.True(seg.Ccw);
        Assert.InRange(Math.Abs(SegmentOps.Radius(seg) - 10), 0, 0.001);
        Assert.InRange(GeoMath.Dist(seg.Center, new Point2D(0, 0)), 0, 0.001);
        output.WriteLine($"[R10 90°] điểm={pts.Count} → đoạn sau khớp={fit.Segments.Count}");
    }

    // (2) chữ nhật 100×60 bo R3
    [Fact]
    public void KhopCung_ChuNhatBoR3_BonLineBonArc()
    {
        var rr = Fillet.FilletPoly(Rect(100, 60), 3);
        Assert.Equal(8, rr.Segments.Count);
        var pts = ContourOps.Flatten(rr, Tol.Flatten);
        var fit = ArcFitting.FitArcs(pts, Tol.ArcFit);
        Assert.True(fit.IsClosed);
        Assert.Equal(4, fit.Segments.Count(s => s.Kind == SegmentKind.Line));
        Assert.Equal(4, fit.Segments.Count(s => s.Kind == SegmentKind.Arc));
        foreach (var a in fit.Segments.Where(s => s.Kind == SegmentKind.Arc))
            Assert.InRange(Math.Abs(SegmentOps.Radius(a) - 3), 0, 0.001);
        Assert.InRange(Math.Abs(ContourOps.Area(fit) - ContourOps.Area(rr)), 0, 0.05);
        output.WriteLine($"[100x60 R3] điểm={pts.Count} (≈{pts.Count - 1} đoạn thẳng nhỏ) → sau khớp={fit.Segments.Count} (4 Line + 4 Arc)");
    }

    // (5) 10.000 điểm trên đường tròn nhiễu 0.001
    [Fact]
    public void KhopDuongTron_MuoiNganDiemNhieu_SaiRDuoi0_002()
    {
        var rnd = new Random(12345);
        const double R = 25, cx = -720, cy = 110;
        var pts = new List<Point2D>();
        for (int i = 0; i < 10000; i++)
        {
            double a = GeoMath.TwoPi * i / 10000;
            double rr = R + (rnd.NextDouble() * 2 - 1) * 0.001;
            pts.Add(new Point2D(cx + rr * Math.Cos(a), cy + rr * Math.Sin(a)));
        }
        var f = ArcFitting.FitCircle(pts);
        Assert.True(f.Ok);
        Assert.InRange(Math.Abs(f.Radius - R), 0, 0.002);
        Assert.InRange(GeoMath.Dist(f.Center, new Point2D(cx, cy)), 0, 0.002);

        pts.Add(pts[0]);
        var fit = ArcFitting.FitArcs(pts, Tol.ArcFit);
        Assert.All(fit.Segments, s => { Assert.Equal(SegmentKind.Arc, s.Kind); Assert.InRange(Math.Abs(SegmentOps.Radius(s) - R), 0, 0.01); });
        output.WriteLine($"[Ø50 nhiễu] 10001 điểm → {fit.Segments.Count} cung");
    }

    [Fact]
    public void KhopCung_DuongThang_VaTronKhongNhamGoc()
    {
        var line = Enumerable.Range(0, 200).Select(i => new Point2D(i * 0.5, 0)).ToList();
        var fl = ArcFitting.FitArcs(line);
        Assert.Single(fl.Segments);
        Assert.Equal(SegmentKind.Line, fl.Segments[0].Kind);

        // chữ L nhiều điểm: không được thành cung
        var l = new List<Point2D>();
        for (int i = 0; i <= 20; i++) l.Add(new(i, 0));
        for (int i = 1; i <= 20; i++) l.Add(new(20, i));
        var f = ArcFitting.FitArcs(l);
        Assert.Equal(2, f.Segments.Count);
        Assert.All(f.Segments, s => Assert.Equal(SegmentKind.Line, s.Kind));
    }

    [Fact]
    public void KhopCung_KhongSinhCungVuotMaxRadius()
    {
        // cung R=8000 (>5000) → Line
        var arc = new Contour("a", new[] { SegmentOps.Arc(new(8000, 0), new(8000 * Math.Cos(0.01), 8000 * Math.Sin(0.01)), new(0, 0), true) }, false, "L");
        var pts = ContourOps.Flatten(arc, Tol.Flatten);
        var fit = ArcFitting.FitArcs(pts, Tol.ArcFit, 5000);
        Assert.All(fit.Segments, s => Assert.Equal(SegmentKind.Line, s.Kind));
    }

    [Fact]
    public void KhopCung_HinhTronKin_TachCungKhongVuot180()
    {
        var c = new List<Point2D>();
        for (int i = 0; i <= 400; i++) c.Add(new(10 * Math.Cos(GeoMath.TwoPi * i / 400), 10 * Math.Sin(GeoMath.TwoPi * i / 400)));
        var fit = ArcFitting.FitArcs(c);
        Assert.True(fit.IsClosed);
        Assert.All(fit.Segments, s => { Assert.Equal(SegmentKind.Arc, s.Kind); Assert.True(Math.Abs(SegmentOps.Sweep(s)) <= Math.PI + 1e-6); });
        Assert.True(fit.Segments.Count <= 3);
        Assert.Equal(Math.PI * 100, ContourOps.Area(fit), 1);
    }

    [Fact]
    public void Biarc_BaoDuongCong_TiepTuyenLienTuc()
    {
        // cung tròn R10, 100° → biarc với tiếp tuyến đúng phải nằm trên đường tròn
        double a1 = GeoMath.ToRad(100);
        var p0 = new Point2D(10, 0); var p1 = new Point2D(10 * Math.Cos(a1), 10 * Math.Sin(a1));
        var t0 = new Point2D(0, 1); var t1 = new Point2D(-Math.Sin(a1), Math.Cos(a1));
        var segs = ArcFitting.Biarc(p0, t0, p1, t1);
        Assert.NotNull(segs);
        Assert.Equal(2, segs!.Count);
        Assert.InRange(GeoMath.Dist(segs[0].End, segs[1].Start), 0, 1e-9);
        var tj0 = SegmentOps.TangentAt(segs[0], 1); var tj1 = SegmentOps.TangentAt(segs[1], 0);
        Assert.InRange(GeoMath.Dist(tj0, tj1), 0, 1e-6);
    }

    [Fact]
    public void KhopCung_Elip_BiarcGiamSoDoan()
    {
        // elip 30×20 làm phẳng mịn → khớp cung phải giảm mạnh số đoạn và sai lệch ≤ tol
        var pts = new List<Point2D>();
        for (int i = 0; i <= 720; i++)
        {
            double t = GeoMath.TwoPi * i / 720;
            pts.Add(new(30 * Math.Cos(t), 20 * Math.Sin(t)));
        }
        var fit = ArcFitting.FitArcs(pts, Tol.ArcFit);
        Assert.True(fit.Segments.Count < 60, $"số đoạn = {fit.Segments.Count}");
        double worst = 0;
        foreach (var p in pts) worst = Math.Max(worst, fit.Segments.Min(s => ArcFitting.DistanceToSegment(p, s)));
        Assert.InRange(worst, 0, Tol.ArcFit + 1e-6);
        output.WriteLine($"[Elip 30x20] 721 điểm → {fit.Segments.Count} đoạn, sai lệch lớn nhất = {worst:F5}");
    }

    [Fact]
    public void FilletPoly_RectR3_DienTichVaCung()
    {
        var f = Fillet.FilletPoly(Rect(100, 60), 3);
        Assert.Equal(6000 - (4 - Math.PI) * 9, ContourOps.Area(f), 6);
        Assert.Equal(4, f.Segments.Count(s => s.Kind == SegmentKind.Arc));
        Assert.All(f.Segments.Where(s => s.Kind == SegmentKind.Arc), a => Assert.Equal(3, SegmentOps.Radius(a), 9));
        Assert.True(f.IsClosed);
        Assert.InRange(GeoMath.Dist(f.Segments[0].Start, f.Segments[^1].End), 0, 1e-9);
    }

    [Fact]
    public void FilletPoly_CanhNganTuGiamBanKinh()
    {
        var f = Fillet.FilletPoly(Rect(4, 100), 3); // cạnh 4 → tiếp tuyến tối đa 2
        Assert.All(f.Segments.Where(s => s.Kind == SegmentKind.Arc), a => Assert.True(SegmentOps.Radius(a) <= 2 + 1e-9));
    }

    [Fact]
    public void MinInternalCornerRadius_Cases()
    {
        Assert.Equal(double.PositiveInfinity, Fillet.MinInternalCornerRadius(Rect(100, 60)));
        Assert.Equal(double.PositiveInfinity, Fillet.MinInternalCornerRadius(Fillet.FilletPoly(Rect(100, 60), 3)));

        // chữ L (CCW) có 1 góc lõm sắc
        var l = new Contour("L", new[]
        {
            SegmentOps.Line(new(0, 0), new(20, 0)), SegmentOps.Line(new(20, 0), new(20, 10)),
            SegmentOps.Line(new(20, 10), new(10, 10)), SegmentOps.Line(new(10, 10), new(10, 20)),
            SegmentOps.Line(new(10, 20), new(0, 20)), SegmentOps.Line(new(0, 20), new(0, 0)),
        }, true, "L");
        Assert.Equal(0, Fillet.MinInternalCornerRadius(l));
        // bo toàn bộ R2 → góc lõm có bán kính 2
        Assert.Equal(2, Fillet.MinInternalCornerRadius(Fillet.FilletPoly(l, 2)), 9);
    }
}
