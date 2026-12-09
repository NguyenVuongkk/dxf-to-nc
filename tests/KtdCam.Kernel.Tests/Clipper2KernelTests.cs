using Clipper2Lib;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Kernel;
using Xunit;

namespace KtdCam.Kernel.Tests;

public class Clipper2KernelTests
{
    private static Contour Poly(string id, params (double X, double Y)[] p)
    {
        var segs = new List<Segment>();
        for (int i = 0; i < p.Length; i++)
        {
            var a = p[i]; var b = p[(i + 1) % p.Length];
            segs.Add(SegmentOps.Line(new(a.X, a.Y), new(b.X, b.Y)));
        }
        return new Contour(id, segs, true, "L");
    }

    private static Contour Rect(string id, double x0, double y0, double x1, double y1) =>
        Poly(id, (x0, y0), (x1, y0), (x1, y1), (x0, y1));

    private static Contour Circle(string id, double cx, double cy, double r) => new(id, new[]
    {
        SegmentOps.Arc(new(cx + r, cy), new(cx - r, cy), new(cx, cy), true),
        SegmentOps.Arc(new(cx - r, cy), new(cx + r, cy), new(cx, cy), true),
    }, true, "L");

    private static readonly Clipper2Kernel K = new();

    private static IReadOnlyList<Region> PlateWithIsland() =>
        K.BuildRegions(new[] { Rect("o", 0, 0, 100, 60), Circle("i", 50, 30, 10) });

    [Fact]
    public void BuildRegions_DaoLongTrongBienNgoai()
    {
        var rs = PlateWithIsland();
        var r = Assert.Single(rs);
        Assert.True(ContourOps.IsCcw(r.Outer));
        var isl = Assert.Single(r.Islands);
        Assert.False(ContourOps.IsCcw(isl));
        Assert.Equal(6000 - Math.PI * 100, K.Area(rs), 1);
    }

    // (1)
    [Fact]
    public void Offset_ChuNhatCoVao3_Dien_Tich_5076()
    {
        var rs = K.BuildRegions(new[] { Rect("o", 0, 0, 100, 60) });
        var o = K.Offset(rs, -3);
        Assert.Single(o);
        Assert.Equal(94 * 54, K.Area(o), 1);
        var (mn, mx) = ContourOps.BBox(o[0].Outer);
        Assert.Equal(3, mn.X, 3); Assert.Equal(97, mx.X, 3); Assert.Equal(57, mx.Y, 3);
        Assert.All(o[0].Outer.Segments, s => Assert.Equal(SegmentKind.Line, s.Kind)); // góc vuông giữ vuông
    }

    // (2)
    [Fact]
    public void Offset_VuongRa3_BoGocR3()
    {
        var rs = K.BuildRegions(new[] { Rect("o", 0, 0, 10, 10) });
        var o = K.Offset(rs, 3);
        Assert.Single(o);
        Assert.Equal(256 - (4 - Math.PI) * 9, K.Area(o), 1);
        var arcs = o[0].Outer.Segments.Where(s => s.Kind == SegmentKind.Arc).ToList();
        Assert.Equal(4, arcs.Count);
        Assert.All(arcs, a => Assert.InRange(Math.Abs(SegmentOps.Radius(a) - 3), 0, 0.01));
    }

    // (3)
    [Fact]
    public void Offset_TamCoDao_Dao_DuongKinh26()
    {
        var o = K.Offset(PlateWithIsland(), -3);
        var r = Assert.Single(o);
        var isl = Assert.Single(r.Islands);
        var (mn, mx) = ContourOps.BBox(isl);
        Assert.Equal(26, mx.X - mn.X, 2);
        Assert.Equal(26, mx.Y - mn.Y, 2);
        Assert.Equal(94 * 54 - Math.PI * 169, K.Area(o), 0);
        Assert.All(isl.Segments, s => Assert.Equal(SegmentKind.Arc, s.Kind));
    }

    // (4)
    [Fact]
    public void Offset_ChuU_CoDenKhiTach_HaiRegion()
    {
        var u = Poly("u", (0, 0), (60, 0), (60, 40), (40, 40), (40, 10), (20, 10), (20, 40), (0, 40));
        var rs = K.BuildRegions(new[] { u });
        Assert.Single(K.Offset(rs, -3));
        var o = K.Offset(rs, -6);
        Assert.Equal(2, o.Count);
        // mỗi chân: hình chữ nhật 8×28 cộng phần cong quanh góc lõm (đỉnh trong của chữ U) → hơi lớn hơn 224
        Assert.All(o, r => Assert.InRange(K.Area(new[] { r }), 224, 228));
        Assert.Empty(K.Offset(rs, -11));
    }

    // (5)
    [Fact]
    public void ClipOpen_DuongThangQuaDao_HaiDoan()
    {
        var line = new List<Point2D> { new(-10, 30), new(110, 30) };
        var res = K.ClipOpen(new[] { line }, PlateWithIsland());
        Assert.Equal(2, res.Count);
        var segs = res.Select(p => (Min: p.Min(q => q.X), Max: p.Max(q => q.X))).OrderBy(s => s.Min).ToList();
        Assert.Equal(0, segs[0].Min, 3); Assert.Equal(40, segs[0].Max, 3);
        Assert.Equal(60, segs[1].Min, 3); Assert.Equal(100, segs[1].Max, 3);
    }

    [Fact]
    public void Boolean_GiaoHopTru_DienTichDung()
    {
        var a = K.BuildRegions(new[] { Rect("a", 0, 0, 10, 10) });
        var b = K.BuildRegions(new[] { Rect("b", 5, 5, 15, 15) });
        Assert.Equal(175, K.Area(K.Boolean(BoolOp.Union, a, b)), 3);
        Assert.Equal(25, K.Area(K.Boolean(BoolOp.Intersection, a, b)), 3);
        Assert.Equal(75, K.Area(K.Boolean(BoolOp.Difference, a, b)), 3);
        Assert.Equal(150, K.Area(K.Boolean(BoolOp.Xor, a, b)), 3);
    }

    [Fact]
    public void Boolean_TruTamGiac_CoLoKhiBBenTrong()
    {
        var a = K.BuildRegions(new[] { Rect("a", 0, 0, 100, 60) });
        var b = K.BuildRegions(new[] { Circle("b", 50, 30, 10) });
        var d = K.Boolean(BoolOp.Difference, a, b);
        var r = Assert.Single(d);
        Assert.Single(r.Islands);
    }

    // (6) tái hiện ca #1122: Difference trả về thiếu diện tích → guard phải bắt và tính lại
    private sealed class BuggyKernel : Clipper2Kernel
    {
        private bool _fired;

        protected override PolyTree64 Execute(ClipType type, Paths64 subject, Paths64 clip, FillRule rule)
        {
            if (!_fired && type == ClipType.Difference && clip.Count > 0 && subject.Count > 0 && subject[0].Count == 4 && Clipper.Area(subject[0]) > 0)
            {
                _fired = true;
                // giả lập lỗi: chỉ trả ~20% diện tích (mất gần 80% như issue #1122)
                var bad = new Paths64 { Clipper.MakePath(new long[] { 0, 0, 200000, 0, 200000, 100000, 0, 100000 }) };
                var c = new Clipper64();
                c.AddSubject(bad);
                var tree = new PolyTree64();
                c.Execute(ClipType.Union, FillRule.EvenOdd, tree);
                return tree;
            }
            return base.Execute(type, subject, clip, rule);
        }
    }

    [Fact]
    public void AreaGuard_BatLoiDifference_VaTinhLai()
    {
        var k = new BuggyKernel();
        var a = k.BuildRegions(new[] { Rect("a", 0, 0, 100, 60) });
        var b = k.BuildRegions(new[] { Rect("b", 60, -10, 120, 70) });
        var res = k.BooleanChecked(BoolOp.Difference, a, b);
        Assert.Equal(60 * 60, k.Area(res.Regions), 2);
        var issue = Assert.Single(res.Issues);
        Assert.Equal("CLIPPER_AREA_GUARD", issue.Code);
        Assert.Equal(Severity.Warning, issue.Severity);
    }

    [Fact]
    public void AreaGuardOk_CongThuc()
    {
        Assert.True(Clipper2Kernel.AreaGuardOk(135_974_247, 0, 135_974_247));
        Assert.False(Clipper2Kernel.AreaGuardOk(135_974_247, 0, 29_655_090.5));
    }

    [Fact]
    public void Offset_ToaDoLechLon_VanChinhXac()
    {
        // DXF KTD thật có gốc lệch (-720, 110)
        var rs = K.BuildRegions(new[] { Rect("o", -720, 110, -500, 270) });
        var o = K.Offset(rs, -3);
        Assert.Equal(214 * 154, K.Area(o), 1);
    }
}
