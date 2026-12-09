using Clipper2Lib;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Kernel;
using Xunit;

namespace KtdCam.Kernel.Tests;

/// <summary>T06 – kernel stateless/thread-safe, ca #1122 lặp lại nhiều lần, contour lồng nhau nhiều tầng.</summary>
public class Clipper2StatelessTests
{
    private static Contour Rect(string id, double x0, double y0, double x1, double y1) => new(id, new[]
    {
        SegmentOps.Line(new(x0, y0), new(x1, y0)), SegmentOps.Line(new(x1, y0), new(x1, y1)),
        SegmentOps.Line(new(x1, y1), new(x0, y1)), SegmentOps.Line(new(x0, y1), new(x0, y0)),
    }, true, "L");

    /// <summary>Luôn giả lập lỗi #1122 cho phép trừ chữ nhật (không còn cờ _fired), để thử đa luồng.</summary>
    private sealed class AlwaysBuggy : Clipper2Kernel
    {
        public AlwaysBuggy() { }
        public AlwaysBuggy(Action<Issue> sink) : base(sink) { }

        protected override PolyTree64 Execute(ClipType type, Paths64 subject, Paths64 clip, FillRule rule)
        {
            double area = subject.Count > 0 && subject[0].Count == 4 ? Clipper.Area(subject[0]) : 0;
            if (type == ClipType.Difference && clip.Count > 0 && area > 1e11 && area < 1e13)
            {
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
    public void Singleton_DaLuong_MoiPhepToanTraDungIssueCuaMinh()
    {
        var k = new AlwaysBuggy();
        var a = k.BuildRegions(new[] { Rect("a", 0, 0, 100, 60) });
        var b = k.BuildRegions(new[] { Rect("b", 60, -10, 120, 70) });
        var results = new BooleanResult[64];
        Parallel.For(0, results.Length, i => results[i] = k.BooleanChecked(BoolOp.Difference, a, b));
        Assert.All(results, r =>
        {
            Assert.Equal(3600, k.Area(r.Regions), 2);
            Assert.Equal("CLIPPER_AREA_GUARD", Assert.Single(r.Issues).Code);
        });
        // phép không lỗi sau đó không bị rò Issue của phép trước
        var ok = new Clipper2Kernel().BooleanChecked(BoolOp.Difference, a, b);
        Assert.Empty(ok.Issues);
    }

    [Fact]
    public void IssueSink_NhanCanhBaoCuaBooleanThuong()
    {
        var got = new List<Issue>();
        var k = new AlwaysBuggy(got.Add);
        var a = k.BuildRegions(new[] { Rect("a", 0, 0, 100, 60) });
        var b = k.BuildRegions(new[] { Rect("b", 60, -10, 120, 70) });
        var d = k.Boolean(BoolOp.Difference, a, b);
        Assert.Equal(3600, k.Area(d), 2);
        Assert.Equal("CLIPPER_AREA_GUARD", Assert.Single(got).Code);
    }

    [Fact]
    public void BaTangLongNhau_DaoRoiLaiVatLieu()
    {
        var k = new Clipper2Kernel();
        // 100x100 ⊃ 60x60 (lỗ) ⊃ 30x30 (vật liệu) ⊃ 10x10 (lỗ)
        var rs = k.BuildRegions(new[] { Rect("a", 0, 0, 100, 100), Rect("b", 20, 20, 80, 80), Rect("c", 35, 35, 65, 65), Rect("d", 45, 45, 55, 55) });
        Assert.Equal(2, rs.Count);
        Assert.Equal(10000 - 3600 + 900 - 100, k.Area(rs), 3);
        var big = rs.Single(r => ContourOps.Area(r.Outer) > 5000);
        Assert.Single(big.Islands);
        var inner = rs.Single(r => ContourOps.Area(r.Outer) < 1000);
        Assert.Single(inner.Islands);
    }

    [Fact]
    public void DifferenceNhieuLan_CaDaoLong_BaoToanDienTich()
    {
        var k = new Clipper2Kernel();
        var plate = k.BuildRegions(new[] { Rect("a", 0, 0, 100, 100), Rect("b", 20, 20, 80, 80) });          // khung 6400
        var cut = k.BuildRegions(new[] { Rect("x", 10, 40, 90, 60) });                                      // băng ngang 80x20 cắt qua khung
        var d = k.BooleanChecked(BoolOp.Difference, plate, cut);
        Assert.Empty(d.Issues);
        // băng cắt qua khung: phần trong khung = (10..20)+(80..90) × 20 = 2*10*20 = 400 ; phần ở lỗ không tính
        Assert.Equal(6400 - 400, k.Area(d.Regions), 3);
        // Difference rồi Union lại với băng giao → trả về đủ khung
        var inter = k.Boolean(BoolOp.Intersection, plate, cut);
        var back = k.Boolean(BoolOp.Union, d.Regions, inter);
        Assert.Equal(6400, k.Area(back), 3);
    }

    [Fact]
    public void Ca1122_LapNhieuLan_KhongBaoGioSaiDienTich()
    {
        var k = new Clipper2Kernel();
        var rnd = new Random(1122);
        for (int n = 0; n < 40; n++)
        {
            double w = 60 + rnd.Next(80), h = 40 + rnd.Next(60);
            var a = k.BuildRegions(new[] { Rect("a", 0, 0, w, h) });
            double cx = rnd.NextDouble() * w, cy = rnd.NextDouble() * h;
            var b = k.BuildRegions(new[] { Rect("b", cx - 7, cy - 7, cx + 7, cy + 7) });
            var d = k.BooleanChecked(BoolOp.Difference, a, b);
            var i = k.BooleanChecked(BoolOp.Intersection, a, b);
            Assert.Equal(k.Area(a) - k.Area(i.Regions), k.Area(d.Regions), 2);
        }
    }
}
