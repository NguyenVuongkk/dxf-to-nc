using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel.Strategies;
using Xunit;

namespace KtdCam.Kernel.Tests;

/// <summary>T08 – tâm xoắn ốc bằng đường tròn nội tiếp, vật liệu sót giữa các đảo, cảnh báo chiều dài lưỡi cắt.</summary>
public class PocketOffsetT08Tests
{
    private static readonly Clipper2Kernel K = new();

    private static Contour Rect(string id, double x0, double y0, double x1, double y1) => new(id, new[]
    {
        SegmentOps.Line(new(x0, y0), new(x1, y0)), SegmentOps.Line(new(x1, y0), new(x1, y1)),
        SegmentOps.Line(new(x1, y1), new(x0, y1)), SegmentOps.Line(new(x0, y1), new(x0, y0)),
    }, true, "91");

    private static Contour Circle(string id, double cx, double cy, double r) => new(id, new[]
    {
        SegmentOps.Arc(new(cx + r, cy), new(cx - r, cy), new(cx, cy), true),
        SegmentOps.Arc(new(cx - r, cy), new(cx + r, cy), new(cx, cy), true),
    }, true, "91");

    private static Region EccentricRing() => K.Boolean(BoolOp.Difference,
        K.BuildRegions(new[] { Circle("big", 0, 0, 30) }), K.BuildRegions(new[] { Circle("small", 6, 0, 22) })).Single();

    private static bool InRegion(IReadOnlyList<Region> rs, Point2D p) =>
        rs.Any(v => ContourOps.Contains(v.Outer, p) && !v.Islands.Any(i => ContourOps.Contains(i, p)));

    private static StrategyResult Run(IReadOnlyList<Contour> geo, double depth = 3, double stepPct = 50, double flute = 20)
    {
        var tool = new Tool(1, "EM6", ToolType.FlatEndMill, 6, 3, flute);
        var cut = new CutParams(depth, 1.5, 0, 0, 800, 300, 8000, 50, 5, CutDirection.Climb);
        var op = new Operation("OP1", "Pocket", OpKind.PocketOffset, "S1", 1, geo.Select(g => g.Id).ToList(), cut,
            new PocketParams(stepPct, 0, EntryMode.Helix, 3, 2.5, false));
        var setup = new Setup("S1", "S", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5, 0);
        var m = new MachineConfig(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);
        return new PocketOffsetStrategy(K).Generate(new StrategyInput(op, tool, setup, geo, Array.Empty<CircleFeature>(), m));
    }

    [Fact]
    public void DuongTronNoiTiep_VongLech_TamNamTrongVung_BanKinh7()
    {
        var cres = EccentricRing();
        var (c, r) = InscribedCircle.Find(cres, 0.005);
        // lý thuyết: tâm (−23, 0), r = 7
        Assert.Equal(7, r, 1);
        Assert.Equal(-23, c.X, 1);
        Assert.InRange(c.Y, -0.6, 0.6);          // đỉnh của r(y) rất phẳng: sai số vị trí lớn hơn sai số bán kính
        Assert.True(ContourOps.Contains(cres.Outer, c));
        Assert.DoesNotContain(cres.Islands, i => ContourOps.Contains(i, c));
    }

    [Fact]
    public void ChuL_TrongTamNamTrongVung_TrongTamRoiRaNgoai()
    {
        // chữ U ôm: trọng tâm (đa giác) rơi vào lõm ngoài vùng, nhưng tâm nội tiếp phải ở trong
        var u = new Contour("u", new[]
        {
            SegmentOps.Line(new(0, 0), new(60, 0)), SegmentOps.Line(new(60, 0), new(60, 50)), SegmentOps.Line(new(60, 50), new(48, 50)),
            SegmentOps.Line(new(48, 50), new(48, 12)), SegmentOps.Line(new(48, 12), new(12, 12)), SegmentOps.Line(new(12, 12), new(12, 50)),
            SegmentOps.Line(new(12, 50), new(0, 50)), SegmentOps.Line(new(0, 50), new(0, 0)),
        }, true, "91");
        var reg = K.BuildRegions(new[] { u }).Single();
        var (c, r) = InscribedCircle.Find(reg);
        Assert.True(ContourOps.Contains(reg.Outer, c));
        // góc trong (12,12) lồi vào vùng: đường tròn chạm 2 cạnh ngoài + đỉnh lồi có r = 12·√2/(1+√2) ≈ 7.03 (lớn hơn r = 6 của chân 12 mm)
        Assert.Equal(12 * Math.Sqrt(2) / (1 + Math.Sqrt(2)), r, 1);
    }

    [Fact]
    public void XoanOc_TrongVongLechTam_MoiDiemXoanNamTrongVungTamDao()
    {
        var cres = EccentricRing();
        var r = Run(new[] { cres.Outer }.Concat(cres.Islands).ToArray());
        Assert.DoesNotContain(r.Issues, i => i.Severity == Severity.Error);
        var valid = K.Offset(new[] { cres }, -3 + 0.02);
        Assert.True(K.Area(valid) > 0);
        var helix = r.Path.Items.OfType<Move>().Where(m => m.Type is MoveType.ArcCCW or MoveType.ArcCW && m.End.Z < 0 && m.End.Z > -3).ToList();
        Assert.NotEmpty(helix);
        Assert.All(helix, m => Assert.True(InRegion(valid, new Point2D(m.End.X, m.End.Y)), $"điểm xoắn ({m.End.X:0.###},{m.End.Y:0.###}) ngoài vùng"));
        Assert.DoesNotContain(r.Issues, i => i.Code == "PLUNGE_ENTRY");
    }

    [Fact]
    public void LuoiLiemThat_TrongTamNamNgoaiVung_NhungTamNoiTiepVaXoanOcThiNamTrong()
    {
        // lưỡi liềm: hình tròn R30 trừ hình tròn R22 tâm (14,0) → 2 sừng nhọn, vùng rỗng ở phía phải
        var cres = K.Boolean(BoolOp.Difference, K.BuildRegions(new[] { Circle("big", 0, 0, 30) }), K.BuildRegions(new[] { Circle("small", 14, 0, 22) })).Single();
        Assert.Empty(cres.Islands);
        var centroid = ContourOps.Flatten(cres.Outer, 0.01);
        double cx = centroid.Average(p => p.X);
        Assert.False(ContourOps.Contains(cres.Outer, new Point2D(cx, 0)) && cx > 0, "trọng tâm đỉnh rơi vào vùng rỗng của lưỡi liềm");
        var (c, r) = InscribedCircle.Find(cres);
        Assert.True(ContourOps.Contains(cres.Outer, c));
        Assert.True(r > 3);
        var res = Run(new[] { cres.Outer });
        Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);
        var valid = K.Offset(new[] { cres }, -3 + 0.02);
        var helix = res.Path.Items.OfType<Move>().Where(m => m.Type is MoveType.ArcCCW or MoveType.ArcCW && m.End.Z < 0 && m.End.Z > -3);
        Assert.All(helix, m => Assert.True(InRegion(valid, new Point2D(m.End.X, m.End.Y))));
    }

    [Fact]
    public void KhoangHepGiuaHaiDao_BuocNgangQuaLon_ThiBaoVatLieuSot_BuocDungThiKhong()
    {
        var geo = new[] { Rect("o", 0, 0, 100, 60), Rect("i1", 20, 15, 40, 45), Rect("i2", 60, 15, 80, 45) };
        var ok = Run(geo, stepPct: 50);
        Assert.DoesNotContain(ok.Issues, i => i.Code == "REST_MATERIAL");
        var bad = Run(geo, stepPct: 160);                 // bước 9.6 mm > Ø6: để lại dải sót giữa các vòng
        Assert.Contains(bad.Issues, i => i.Code == "REST_MATERIAL");
    }

    [Fact]
    public void SauHonChieuDaiLuoiCat_CanhBao()
    {
        var geo = new[] { Rect("o", 0, 0, 60, 40) };
        Assert.Contains(Run(geo, depth: 25, flute: 20).Issues, i => i.Code == "DEPTH_OVER_FLUTE" && i.Severity == Severity.Warning);
        Assert.DoesNotContain(Run(geo, depth: 3, flute: 20).Issues, i => i.Code == "DEPTH_OVER_FLUTE");
    }
}
