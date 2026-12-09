using KtdCam.Core.Geometry;
using Xunit;

namespace KtdCam.Core.Tests;

/// <summary>T02 – G1 trên đường cong tự do, cung rất nhỏ và cung gần MaxArcRadius.</summary>
public class ArcFittingRobustnessTests
{
    private static List<Point2D> Sample(Func<double, Point2D> f, int n)
    {
        var l = new List<Point2D>(n + 1);
        for (int i = 0; i <= n; i++) l.Add(f((double)i / n));
        return l;
    }

    private static double MaxDev(IReadOnlyList<Point2D> pts, Contour c) =>
        pts.Max(p => c.Segments.Min(s => ArcFitting.DistanceToSegment(p, s)));

    private static double MaxTangentJump(Contour c)
    {
        double worst = 0;
        for (int i = 0; i + 1 < c.Segments.Count; i++)
        {
            var a = SegmentOps.TangentAt(c.Segments[i], 1);
            var b = SegmentOps.TangentAt(c.Segments[i + 1], 0);
            worst = Math.Max(worst, Math.Abs(Math.Atan2(GeoMath.Cross(a, b), GeoMath.Dot(a, b))));
        }
        return worst;
    }

    [Fact]
    public void DuongCongTuDo_Sin_KhopTrongDungSai_VaMuotG1()
    {
        // y = 6·sin(x/9), x ∈ [0, 60]: uốn lồi/lõm xen kẽ, không phải cung tròn
        var pts = Sample(t => new Point2D(60 * t, 6 * Math.Sin(60 * t / 9)), 600);
        var c = ArcFitting.FitArcs(pts, Tol.ArcFit);
        Assert.False(c.IsClosed);
        Assert.True(c.Segments.Count < 60, $"{c.Segments.Count} đoạn");
        Assert.InRange(MaxDev(pts, c), 0, Tol.ArcFit * 1.05);
        // liên tục vị trí
        for (int i = 0; i + 1 < c.Segments.Count; i++)
            Assert.InRange(GeoMath.Dist(c.Segments[i].End, c.Segments[i + 1].Start), 0, 1e-9);
        // không còn điểm nối gãy tiếp tuyến > 1° trên đường cong trơn (không có góc thật nào)
        Assert.InRange(MaxTangentJump(c), 0, 1.0 * Math.PI / 180);   // giới hạn do chính dung sai 0.005 trên cung ~5 mm gây ra (đo được < 0.7°)
    }

    [Fact]
    public void Elip_30x20_G1_VaLechNhoHonDungSai()
    {
        var pts = Sample(t => new Point2D(30 * Math.Cos(2 * Math.PI * t), 20 * Math.Sin(2 * Math.PI * t)), 720);
        var c = ArcFitting.FitArcs(pts, Tol.ArcFit);
        Assert.True(c.IsClosed);
        Assert.InRange(MaxDev(pts, c), 0, Tol.ArcFit * 1.05);
        Assert.InRange(MaxTangentJump(c), 0, 1.0 * Math.PI / 180);   // giới hạn do chính dung sai 0.005 trên cung ~5 mm gây ra (đo được < 0.7°)
    }

    [Fact]
    public void GocThat_KhongBiLamTron()
    {
        // chữ L bo cứng: đường cong + góc vuông thật phải giữ lại góc 90°
        var pts = new List<Point2D> { new(0, 0), new(20, 0) };
        for (int i = 1; i <= 90; i++) pts.Add(new Point2D(20 + 5 * Math.Sin(i * Math.PI / 180), 5 - 5 * Math.Cos(i * Math.PI / 180)));
        pts.Add(new Point2D(25, 30));
        var c = ArcFitting.FitArcs(pts, Tol.ArcFit);
        Assert.InRange(MaxDev(pts, c), 0, Tol.ArcFit * 1.05);
        Assert.Contains(c.Segments, s => s.Kind == SegmentKind.Arc && Math.Abs(SegmentOps.Radius(s) - 5) < 0.01);
    }

    [Theory]
    [InlineData(0.05)]
    [InlineData(0.2)]
    [InlineData(0.5)]
    public void CungRatNho_VanLaCung_DungBanKinh(double r)
    {
        // cung 120° bán kính rất nhỏ, ít điểm: không được suy biến thành NaN, bán kính sai > 1%
        var pts = Sample(t => new Point2D(r * Math.Cos(t * 2 * Math.PI / 3), r * Math.Sin(t * 2 * Math.PI / 3)), 12);
        var c = ArcFitting.FitArcs(pts, Tol.ArcFit);
        Assert.All(c.Segments, s =>
        {
            Assert.False(double.IsNaN(s.Start.X + s.End.X + s.Start.Y + s.End.Y));
            if (s.Kind == SegmentKind.Arc) Assert.False(double.IsNaN(s.Center.X + s.Center.Y));
        });
        Assert.InRange(MaxDev(pts, c), 0, Tol.ArcFit * 1.05);
        Assert.InRange(GeoMath.Dist(pts[0], c.Segments[0].Start), 0, 1e-9);
        Assert.InRange(GeoMath.Dist(pts[^1], c.Segments[^1].End), 0, 1e-9);
        if (r >= 0.5) { var a = Assert.Single(c.Segments); Assert.Equal(SegmentKind.Arc, a.Kind); Assert.Equal(r, SegmentOps.Radius(a), 3); }
    }

    [Theory]
    [InlineData(4000.0, 120.0)]
    [InlineData(4900.0, 150.0)]
    [InlineData(4990.0, 200.0)]
    public void CungGanMaxRadius_KhopLaiBanKinhDung_HoacDoanThang(double r, double chordLen)
    {
        double sw = chordLen / r;                   // rad
        var pts = Sample(t => new Point2D(r * Math.Sin(t * sw), r - r * Math.Cos(t * sw)), 400);
        var c = ArcFitting.FitArcs(pts, Tol.ArcFit, ArcFitting.DefaultMaxRadius);
        Assert.InRange(MaxDev(pts, c), 0, Tol.ArcFit * 1.05);
        Assert.All(c.Segments, s =>
        {
            Assert.True(!double.IsNaN(s.End.X) && !double.IsNaN(s.End.Y));
            if (s.Kind == SegmentKind.Arc) Assert.InRange(SegmentOps.Radius(s), 0, ArcFitting.DefaultMaxRadius);
        });
        // sag của cung = L²/(8R); chỉ khi sag > tol mới đòi hỏi cung
        double sag = chordLen * chordLen / (8 * r);
        if (sag > 2 * Tol.ArcFit)
            Assert.Contains(c.Segments, s => s.Kind == SegmentKind.Arc && Math.Abs(SegmentOps.Radius(s) - r) / r < 0.05);
    }

    [Fact]
    public void VuotMaxRadius_KhongTaoCung()
    {
        double r = 8000, sw = 0.03;
        var pts = Sample(t => new Point2D(r * Math.Sin(t * sw), r - r * Math.Cos(t * sw)), 200);
        var c = ArcFitting.FitArcs(pts, Tol.ArcFit, ArcFitting.DefaultMaxRadius);
        Assert.All(c.Segments, s => { if (s.Kind == SegmentKind.Arc) Assert.True(SegmentOps.Radius(s) <= ArcFitting.DefaultMaxRadius); });
        Assert.InRange(MaxDev(pts, c), 0, Tol.ArcFit * 1.05);
    }
}
