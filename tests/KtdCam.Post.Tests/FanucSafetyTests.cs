using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Post;
using Xunit;

namespace KtdCam.Post.Tests;

/// <summary>T15 – audit an toàn máy: modal sau G80, đổi dao lần 2, bù bán kính dao, bộ kiểm tra G-code.</summary>
public class FanucSafetyTests
{
    private static readonly MachineConfig M = new(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);
    private static readonly Setup S1 = new("S1", "MAT TRUOC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5, 0);
    private static readonly ToolLibrary Tools = new(new[]
    {
        new Tool(1, "EM6", ToolType.FlatEndMill, 6, 3, 20),
        new Tool(2, "D3", ToolType.Drill, 3, 2, 15),
        new Tool(3, "EM3", ToolType.FlatEndMill, 3, 2, 10, H: 13, D: 23),
    });
    private static readonly PostOptions Opt = new(1, "T", true, false, 3, ".nc");
    private static readonly PostOptions OptComp = Opt with { UseCutterComp = true };

    private static CamJob Job(params Operation[] ops) => new(new JobInput("x.dxf", 1, "A6061", 5, 5, OriginMode.LowerLeftOf91, FlipAxis.None),
        new PartFrame(default, default, null, null), new[] { S1 }, ops, Array.Empty<Contour>(), Array.Empty<CircleFeature>(), Array.Empty<Issue>());

    private static Move Rap(double x, double y, double z) => new(MoveType.Rapid, new Point3D(x, y, z));
    private static Move Lin(double x, double y, double z, double f) => new(MoveType.Linear, new Point3D(x, y, z), null, f);
    private static string[] Lines(string t) => t.Split("\r\n", StringSplitOptions.RemoveEmptyEntries);

    private static Toolpath Drill(string id, int tool, DrillCycleType t, double peck) => new(id, "S1", tool, 6000, false, new Point3D(10, 10, 50), new PathItem[]
    {
        Rap(10, 10, 50),
        new DrillCycle(t, new[] { new Point2D(10, 10), new Point2D(20, 10) }, -6, 2, 5, peck, 0.5, 120),
        Rap(10, 10, 50),
    });

    private static Toolpath Cut(string id, int tool, double x, double y) => new(id, "S1", tool, 8000, true, new Point3D(x, y, 50), new PathItem[]
    {
        Rap(x, y, 50), Rap(x, y, 5), Lin(x, y, -2, 300), Lin(x + 10, y, -2, 800), Rap(x + 10, y, 5),
    });

    [Fact]
    public void SauG80_KhoiKeTiepCoG00TuongMinh()
    {
        var o = new FanucPost().Post(Job(), S1, new[] { Drill("D1", 2, DrillCycleType.G81, 0), Cut("C1", 2, 30, 30) }, Tools, M, Opt);
        var l = Lines(o.Text);
        int g80 = Array.IndexOf(l, "G80", 6);     // bỏ G80 trong dòng khởi tạo
        Assert.True(g80 > 0);
        Assert.StartsWith("G00 ", l[g80 + 1]);
        Assert.DoesNotContain(o.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void DoiDaoLan2_LuonXuatDuKhoiAnToan_KeCaKhiXYKhongDoi()
    {
        var o = new FanucPost().Post(Job(), S1, new[] { Cut("C1", 1, 30, 30), Cut("C2", 3, 30, 30) }, Tools, M, Opt);
        var l = Lines(o.Text);
        int t2 = Array.IndexOf(l, "T03 M06");
        Assert.True(t2 > 0);
        Assert.Equal("G00 G90 G54 X30. Y30.", l[t2 + 1]);
        Assert.Equal("S8000 M03", l[t2 + 2]);
        Assert.Equal("G43 H13 Z50. M08", l[t2 + 3]);       // Tool.H = 13 được dùng
        Assert.Equal("G90", l[t2 - 1]);          // sau G91 G28 Z0.
        Assert.Equal("G91 G28 Z0.", l[t2 - 2]);
        Assert.DoesNotContain(o.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void PeckBang0_G83DoiSangG81_KhongXuatQ0()
    {
        var o = new FanucPost().Post(Job(), S1, new[] { Drill("D1", 2, DrillCycleType.G83, 0) }, Tools, M, Opt);
        Assert.DoesNotContain("G83", o.Text);
        Assert.DoesNotContain("Q0.", o.Text);
        Assert.Contains("G98 G81 X10. Y10. Z-6. R2. F120.", o.Text);
        Assert.Contains(o.Issues, i => i.Code == "POST_PECK_ZERO");
    }

    [Fact]
    public void G83_PeckDuong_XuatQ()
    {
        var o = new FanucPost().Post(Job(), S1, new[] { Drill("D1", 2, DrillCycleType.G83, 1.5) }, Tools, M, Opt);
        Assert.Contains("G98 G83 X10. Y10. Z-6. R2. Q1.5 F120.", o.Text);
        Assert.DoesNotContain(o.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void FeedKhoanVuotMaxFeed_BiKep()
    {
        var m = M with { MaxFeed = 100 };
        var o = new FanucPost().Post(Job(), S1, new[] { Drill("D1", 2, DrillCycleType.G81, 0) }, Tools, m, Opt);
        Assert.Contains("F100.", o.Text);
        Assert.DoesNotContain("F120.", o.Text);
        Assert.DoesNotContain(o.Issues, i => i.Code == "FEED_OVER");
    }

    [Fact]
    public void RpmVuotMax_BiKep_VaKhongAlarmValidator()
    {
        var m = M with { MaxRpm = 6000 };
        var o = new FanucPost().Post(Job(), S1, new[] { Cut("C1", 1, 5, 5) }, Tools, m, Opt);
        Assert.Contains("S6000 M03", o.Text);
        Assert.Contains(o.Issues, i => i.Code == "RPM_CLAMPED");
        Assert.DoesNotContain(o.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void CungGanNuaVong_DungIJ_KhongDungR()
    {
        var m = M with { ArcsAsIJ = false };
        var p = new Toolpath("C", "S1", 1, 8000, false, new Point3D(0, 0, 50), new PathItem[]
        {
            Rap(0, 0, 50), Rap(0, 0, 5), Lin(0, 0, -1, 300),
            new Move(MoveType.ArcCCW, new Point3D(10, 0, -1), new Point2D(5, 0), 800),
        });
        var o = new FanucPost().Post(Job(), S1, new[] { p }, Tools, m, Opt);
        Assert.Contains("G03 X10. Y0. I5. J0. F800.", o.Text);
        Assert.DoesNotContain(o.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void Coolant_BatTatTheoTungNguyenCong_CungDao()
    {
        var a = Cut("C1", 1, 5, 5);
        var b = Cut("C2", 1, 40, 5) with { Coolant = false };
        var o = new FanucPost().Post(Job(), S1, new[] { a, b }, Tools, M, Opt);
        var l = Lines(o.Text);
        Assert.Equal(1, l.Count(x => x.EndsWith("M08")));
        int i9 = Array.FindIndex(l, 8, x => x == "M09");
        Assert.True(i9 > 0 && i9 < l.Length - 6, "M09 giữa chương trình khi nguyên công sau tắt nước");
    }

    // ---------------------------------------------------------------- bù bán kính dao

    private static Operation ContourOp(CutDirection dir, ContourSide side) => new("OP1", "Contour", OpKind.Contour, "S1", 1, new[] { "g" },
        new CutParams(2, 2, 0, 0, 800, 300, 8000, 50, 5, dir), new ContourParams(side, 3, 0.3, 0, 0, 0, false));

    private static Toolpath CompSample() => new("OP1", "S1", 1, 8000, true, new Point3D(23, -6, 50), new PathItem[]
    {
        Rap(23, -6, 50), Rap(23, -6, 5), Lin(23, -6, -2, 300),
        new Move(MoveType.ArcCCW, new Point3D(20, -3, -2), new Point2D(20, -6), 800),
        Lin(5, -3, -2, 800), Lin(5, 20, -2, 800), Lin(20, 20, -2, 800),
        new Move(MoveType.ArcCCW, new Point3D(17, -6, -2), new Point2D(20, -6), 800),
        Rap(17, -6, 5),
    });

    [Theory]
    [InlineData(CutDirection.Climb, "G41")]
    [InlineData(CutDirection.Conventional, "G42")]
    public void BuBanKinhDao_G41G42_BatTrenG01_HuyG40TruocNhacDao(CutDirection dir, string g)
    {
        var o = new FanucPost().Post(Job(ContourOp(dir, ContourSide.Outside)), S1, new[] { CompSample() }, Tools, M, OptComp);
        var l = Lines(o.Text);
        int on = Array.FindIndex(l, x => x.StartsWith("G01 " + g + " "));
        Assert.True(on > 0);
        Assert.Equal($"G01 {g} X5. D01", l[on]);
        Assert.StartsWith("G03", l[on - 1]);                 // cung vào dao nằm TRƯỚC khối bật bù
        int off = Array.IndexOf(l, "G40", 6);
        Assert.True(off > on);
        Assert.StartsWith("G00 Z5.", l[off + 1]);            // G40 ngay trước khi nhấc dao
        Assert.Contains(o.Issues, i => i.Code == "COMP_WEAR_ONLY");
        Assert.DoesNotContain(o.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void KhongBatBuKhiUseCutterCompTat_HoacSideOn()
    {
        var o1 = new FanucPost().Post(Job(ContourOp(CutDirection.Climb, ContourSide.Outside)), S1, new[] { CompSample() }, Tools, M, Opt);
        Assert.DoesNotContain("G41", o1.Text);
        var o2 = new FanucPost().Post(Job(ContourOp(CutDirection.Climb, ContourSide.On)), S1, new[] { CompSample() }, Tools, M, OptComp);
        Assert.DoesNotContain("G41", o2.Text);
    }

    // ---------------------------------------------------------------- FanucValidator

    private static string Prog(params string[] body) =>
        string.Join("\r\n", new[] { "%", "O0001", "G21", "G17 G40 G49 G80 G90 G94" }.Concat(body).Concat(new[] { "G90", "M30", "%" })) + "\r\n";

    private static IReadOnlyList<Issue> V(string g, FanucValidator? v = null) => (v ?? new FanucValidator()).Validate(g, M);

    [Fact]
    public void Validator_FVuotMaxFeed()
    {
        var r = V(Prog("T01 M06", "G00 G90 G54 X0. Y0.", "G43 H01 Z50.", "G01 Z-1. F3500."));
        Assert.Contains(r, i => i.Code == "FEED_OVER");
    }

    [Fact]
    public void Validator_TH_KhongKhop_VaKhopTheoBanDo()
    {
        var bad = Prog("T01 M06", "G00 G90 G54 X0. Y0.", "G43 H02 Z50.");
        Assert.Contains(V(bad), i => i.Code == "T_H_MISMATCH");
        var good = Prog("T03 M06", "G00 G90 G54 X0. Y0.", "G43 H13 Z50.");
        Assert.Contains(V(good), i => i.Code == "T_H_MISMATCH");                               // không bản đồ: H phải = T
        Assert.DoesNotContain(V(good, new FanucValidator(new Dictionary<int, int> { [3] = 13 })), i => i.Code == "T_H_MISMATCH");
    }

    [Fact]
    public void Validator_G00TrongG91_NhungG91G28ThiHopLe()
    {
        var ok = Prog("G91 G28 Z0.", "G28 Y0.", "G90");
        Assert.DoesNotContain(V(ok), i => i.Code == "G00_IN_G91");
        var bad = Prog("G91", "G00 X10. Y5.", "G90");
        Assert.Contains(V(bad), i => i.Code == "G00_IN_G91");
    }

    [Theory]
    [InlineData("G98 G83 X10. Y10. Z-6. R2. Q0. F100.")]
    [InlineData("G98 G73 X10. Y10. Z-6. R2. F100.")]
    [InlineData("G98 G83 X10. Y10. Z-6. R2. Q-1. F100.")]
    public void Validator_G83G73_QPhaiDuong(string line)
    {
        var r = V(Prog("T02 M06", "G00 G90 G54 X0. Y0.", "G43 H02 Z50.", line, "G80", "G00 Z50."));
        Assert.Contains(r, i => i.Code == "DRILL_Q_INVALID");
    }

    [Fact]
    public void Validator_G83_QDuong_HopLe()
    {
        var r = V(Prog("T02 M06", "G00 G90 G54 X0. Y0.", "G43 H02 Z50.", "G98 G83 X10. Y10. Z-6. R2. Q1.5 F100.", "X20.", "G80", "G00 Z50."));
        Assert.DoesNotContain(r, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void Validator_ChuTrinhR_PhaiCaoHonZ()
    {
        var r = V(Prog("T02 M06", "G00 G90 G54 X0. Y0.", "G43 H02 Z50.", "G98 G81 X10. Y10. Z-6. R-7. F100.", "G80", "G00 Z50."));
        Assert.Contains(r, i => i.Code == "CYCLE_R_BELOW_Z");
    }

    [Fact]
    public void Validator_SauG80_KhongCoG00TuongMinh_LaLoi()
    {
        var r = V(Prog("T02 M06", "G00 G90 G54 X0. Y0.", "G43 H02 Z50.", "G98 G81 X10. Y10. Z-6. R2. F100.", "G80", "Z50."));
        Assert.Contains(r, i => i.Code == "MODAL_AFTER_G80");
    }

    [Fact]
    public void Validator_PS0020_BanKinhDauCuoiLech()
    {
        var ok = Prog("T01 M06", "G00 G90 G54 X0. Y0.", "G43 H01 Z50.", "G01 Z-1. F300.", "G03 X10. Y0. I5. J0. F800.");
        Assert.DoesNotContain(V(ok), i => i.Code == "ARC_RADIUS_MISMATCH");
        var bad = Prog("T01 M06", "G00 G90 G54 X0. Y0.", "G43 H01 Z50.", "G01 Z-1. F300.", "G03 X10.003 Y0. I5. J0. F800.");
        Assert.Contains(V(bad), i => i.Code == "ARC_RADIUS_MISMATCH");
        var edge = Prog("T01 M06", "G00 G90 G54 X0. Y0.", "G43 H01 Z50.", "G01 Z-1. F300.", "G03 X10.002 Y0. I5. J0. F800.");
        Assert.DoesNotContain(V(edge), i => i.Code == "ARC_RADIUS_MISMATCH");
    }

    [Fact]
    public void Validator_CungDuongTron360_VoiR_LaLoi()
    {
        var r = V(Prog("T01 M06", "G00 G90 G54 X0. Y0.", "G43 H01 Z50.", "G01 Z-1. F300.", "G02 R5. F800."));
        Assert.Contains(r, i => i.Code == "ARC_360_WITH_R");
        var r2 = V(Prog("T01 M06", "G00 G90 G54 X0. Y0.", "G43 H01 Z50.", "G01 Z-1. F300.", "G02 X0. Y0. R5. F800."));
        Assert.Contains(r2, i => i.Code == "ARC_360_WITH_R");
    }

    [Fact]
    public void Validator_BuBanKinh_ThieuD_TrenCung_VaKhongHuyCuoiChuongTrinh()
    {
        var noD = V(Prog("T01 M06", "G00 G90 G54 X0. Y0.", "G43 H01 Z50.", "G01 Z-1. F300.", "G01 G41 X5. F800."));
        Assert.Contains(noD, i => i.Code == "COMP_NO_D");
        var onArc = V(Prog("T01 M06", "G00 G90 G54 X0. Y0.", "G43 H01 Z50.", "G01 Z-1. F300.", "G03 G41 X10. Y0. I5. J0. D01 F800."));
        Assert.Contains(onArc, i => i.Code == "COMP_ON_ARC");
        var noCancel = V(Prog("T01 M06", "G00 G90 G54 X0. Y0.", "G43 H01 Z50.", "G01 Z-1. F300.", "G01 G41 X5. D01 F800."));
        Assert.Contains(noCancel, i => i.Code == "COMP_ACTIVE_AT_END");
    }
}
