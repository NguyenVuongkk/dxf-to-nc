using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Planning;
using Xunit;

namespace KtdCam.Planning.Tests;

/// <summary>T13 – audit toàn bộ tổ hợp Flip × Origin với lỗ định vị KHÔNG đối xứng và biên dạng có cung lồi + cung lõm.</summary>
public class SetupTransformAuditTests
{
    private static readonly SetupTransform T = new();
    // PinA/PinB lệch tâm: PinA=(12,41), PinB=(203,9) trên phôi 220x160
    private static readonly PartFrame Frame = new(new Point2D(0, 0), new Point2D(220, 160), new Point2D(12, 41), new Point2D(203, 9));

    private static Setup S(FlipAxis f, OriginMode o) => new("S", "S", "G55", f, o, 5, 0);

    /// <summary>Outer CCW: cạnh dưới thẳng, bo lồi R10 góc phải-dưới, khoét lõm cung R20 trên cạnh trên, góc trái vuông.</summary>
    private static Contour Outer()
    {
        var segs = new List<Segment>
        {
            SegmentOps.Line(new(0, 0), new(210, 0)),
            SegmentOps.Arc(new(210, 0), new(220, 10), new(210, 10), true),                    // lồi (CCW trong biên CCW)
            SegmentOps.Line(new(220, 10), new(220, 160)),
            SegmentOps.Line(new(220, 160), new(130, 160)),
            SegmentOps.Arc(new(130, 160), new(90, 160), new(110, 160), false),                // lõm: cung CW trong biên CCW, tâm trên cạnh
            SegmentOps.Line(new(90, 160), new(0, 160)),
            SegmentOps.Line(new(0, 160), new(0, 0)),
        };
        return new Contour("outer", segs, true, "91");
    }

    private static Contour Island() => new("isl", new[]
    {
        SegmentOps.Line(new(40, 40), new(40, 70)),
        SegmentOps.Arc(new(40, 70), new(60, 70), new(50, 70), false),
        SegmentOps.Line(new(60, 70), new(60, 40)),
        SegmentOps.Line(new(60, 40), new(40, 40)),
    }, true, "ISL");

    public static IEnumerable<object[]> Combos()
    {
        foreach (var f in new[] { FlipAxis.None, FlipAxis.AboutX, FlipAxis.AboutY })
            foreach (var o in new[] { OriginMode.LowerLeftOf91, OriginMode.CenterOf91, OriginMode.LocatingPin })
                yield return new object[] { f, o };
    }

    [Theory]
    [MemberData(nameof(Combos))]
    public void MoiToHop_BaoToanDienTich_Chieu_VaDiemTrenCung(FlipAxis f, OriginMode o)
    {
        var s = S(f, o);
        var m = T.GetAffine(s, Frame);
        foreach (var c in new[] { Outer(), Island() })
        {
            var r = T.ToSetup(c, s, Frame);
            Assert.Equal(c.Segments.Count, r.Segments.Count);
            Assert.Equal(ContourOps.IsCcw(c), ContourOps.IsCcw(r));
            Assert.Equal(ContourOps.Area(c), ContourOps.Area(r), 6);
            Assert.Equal(ContourOps.Length(c), ContourOps.Length(r), 6);
            // liên tục
            for (int i = 0; i < r.Segments.Count; i++)
                Assert.InRange(GeoMath.Dist(r.Segments[i].End, r.Segments[(i + 1) % r.Segments.Count].Start), 0, 1e-9);
            // mỗi điểm trên biên gốc phải có ảnh nằm TRÊN biên mới (kể cả giữa cung); bán kính cung giữ nguyên
            foreach (var seg in c.Segments)
                for (int k = 0; k <= 8; k++)
                {
                    var q = m.Apply(SegmentOps.PointAt(seg, k / 8.0));
                    Assert.InRange(ContourOps.Nearest(r, q).Dist, 0, 1e-7);
                }
            Assert.Equal(c.Segments.Where(x => x.Kind == SegmentKind.Arc).Select(SegmentOps.Radius).OrderBy(v => v),
                         r.Segments.Where(x => x.Kind == SegmentKind.Arc).Select(SegmentOps.Radius).OrderBy(v => v));
        }
    }

    [Theory]
    [MemberData(nameof(Combos))]
    public void CungLoiVaLom_GiuDungLoai_SauLat(FlipAxis f, OriginMode o)
    {
        var s = S(f, o);
        var r = T.ToSetup(Outer(), s, Frame);
        var arcs = r.Segments.Where(x => x.Kind == SegmentKind.Arc).ToList();
        Assert.Equal(2, arcs.Count);
        // biên ngoài CCW: cung lồi = CCW, cung lõm = CW — bất biến dưới mọi phép lật (phép đối xứng + đảo thứ tự)
        var convex = arcs.Single(a => Math.Abs(SegmentOps.Radius(a) - 10) < 1e-9);
        var concave = arcs.Single(a => Math.Abs(SegmentOps.Radius(a) - 20) < 1e-9);
        Assert.True(convex.Ccw);
        Assert.False(concave.Ccw);
    }

    [Theory]
    [MemberData(nameof(Combos))]
    public void LoDinhVi_KhongDoiXung_VeDungGocHoacKhoangCachDung(FlipAxis f, OriginMode o)
    {
        var s = S(f, o);
        var a = T.ToSetup(Frame.PinA!.Value, s, Frame);
        var b = T.ToSetup(Frame.PinB!.Value, s, Frame);
        double dx = f == FlipAxis.AboutY ? -(203 - 12) : 203 - 12;
        double dy = f == FlipAxis.AboutX ? -(9 - 41) : 9 - 41;
        Assert.Equal(dx, b.X - a.X, 9);
        Assert.Equal(dy, b.Y - a.Y, 9);
        if (o == OriginMode.LocatingPin) { Assert.Equal(0, a.X, 9); Assert.Equal(0, a.Y, 9); }
        // khoảng cách 2 lỗ không đổi
        Assert.Equal(Math.Sqrt(191.0 * 191 + 32 * 32), GeoMath.Dist(a, b), 9);
    }

    [Theory]
    [MemberData(nameof(Combos))]
    public void ToPart_NghichDao_ChinhXac_VaKhungKhongAm(FlipAxis f, OriginMode o)
    {
        var s = S(f, o);
        foreach (var p in new[] { new Point2D(0, 0), new Point2D(220, 160), new Point2D(12, 41), new Point2D(111.111, 3.333) })
            Assert.InRange(GeoMath.Dist(p, T.ToPart(T.ToSetup(p, s, Frame), s, Frame)), 0, 1e-9);
        if (o == OriginMode.LowerLeftOf91)
        {
            var (mn, mx) = ContourOps.BBox(T.ToSetup(Outer(), s, Frame));
            Assert.Equal(0, mn.X, 9); Assert.Equal(0, mn.Y, 9); Assert.Equal(220, mx.X, 9); Assert.Equal(160, mx.Y, 9);
        }
    }
}
