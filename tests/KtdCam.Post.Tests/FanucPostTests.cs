using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Post;
using Xunit;

namespace KtdCam.Post.Tests;

public class FanucPostTests
{
    private static readonly MachineConfig M = new(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);
    private static readonly Setup S1 = new("S1", "MAT TRUOC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5, 0);
    private static readonly ToolLibrary Tools = new(new[]
    {
        new Tool(1, "EM6", ToolType.FlatEndMill, 6, 3, 20),
        new Tool(2, "D3", ToolType.Drill, 3, 2, 15),
    });
    private static readonly PostOptions Opt = new(1, "KTD 220x160x5 MAT TRUOC", true, false, 3, ".nc");

    private static CamJob Job() => new(new JobInput("x.dxf", 1, "A6061", 5, 5, OriginMode.LowerLeftOf91, FlipAxis.None),
        new PartFrame(default, default, null, null), new[] { S1 }, Array.Empty<Operation>(), Array.Empty<Contour>(), Array.Empty<CircleFeature>(), Array.Empty<Issue>());

    private static Move Rap(double x, double y, double z) => new(MoveType.Rapid, new Point3D(x, y, z));
    private static Move Lin(double x, double y, double z, double f) => new(MoveType.Linear, new Point3D(x, y, z), null, f);
    private static Move Arc(bool ccw, double x, double y, double z, double cx, double cy, double f) =>
        new(ccw ? MoveType.ArcCCW : MoveType.ArcCW, new Point3D(x, y, z), new Point2D(cx, cy), f);

    private static PostOutput Run(IReadOnlyList<Toolpath> paths, MachineConfig? m = null, PostOptions? o = null) =>
        new FanucPost().Post(Job(), S1, paths, Tools, m ?? M, o ?? Opt);

    private static string[] Lines(string t) => t.Split("\r\n", StringSplitOptions.RemoveEmptyEntries);

    // chuỗi Move giống hệt đầu ra ContourStrategy của T07 (chữ nhật 40x20 R5, Outside, D6, Climb, sâu 2, lead R3)
    private static Toolpath ContourSample() => new("OP1", "S1", 1, 8000, true, new Point3D(23, -6, 50), new PathItem[]
    {
        Rap(23, -6, 50), Rap(23, -6, 5), Lin(23, -6, -2, 300),
        Arc(true, 20, -3, -2, 20, -6, 800), Lin(5, -3, -2, 800),
        Arc(false, -3, 5, -2, 5, 5, 800), Lin(-3, 15, -2, 800),
        Arc(false, 5, 23, -2, 5, 15, 800), Lin(35, 23, -2, 800),
        Arc(false, 43, 15, -2, 35, 15, 800), Lin(43, 5, -2, 800),
        Arc(false, 35, -3, -2, 35, 5, 800), Lin(20, -3, -2, 800),
        Arc(true, 17, -6, -2, 20, -6, 800), Rap(17, -6, 5),
    });

    private static readonly string Golden = string.Join("\r\n", new[]
    {
        "%",
        "O0001 (KTD 220X160X5 MAT TRUOC)",
        "(T1 D6. FLAT EM)",
        "G21",
        "G17 G40 G49 G80 G90 G94",
        "T01 M06",
        "G00 G90 G54 X23. Y-6.",
        "S8000 M03",
        "G43 H01 Z50. M08",
        "Z5.",
        "G01 Z-2. F300.",
        "G03 X20. Y-3. I-3. J0. F800.",
        "G01 X5.",
        "G02 X-3. Y5. I0. J8.",
        "G01 Y15.",
        "G02 X5. Y23. I8. J0.",
        "G01 X35.",
        "G02 X43. Y15. I0. J-8.",
        "G01 Y5.",
        "G02 X35. Y-3. I-8. J0.",
        "G01 X20.",
        "G03 X17. Y-6. I0. J-3.",
        "G00 Z5.",
        "G00 Z50.",
        "M09",
        "M05",
        "G91 G28 Z0.",
        "G28 Y0.",
        "G90",
        "M30",
        "%",
    }) + "\r\n";

    [Fact]
    public void Golden_ContourT07_KhopTungKyTu()
    {
        var o = Run(new[] { ContourSample() });
        Assert.Equal(Golden, o.Text);
        Assert.DoesNotContain(o.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void DinhDangSo_DauChamVaBoSo0Thua()
    {
        Assert.Equal("10.", GcodeFormat.Num(10));
        Assert.Equal("12.5", GcodeFormat.Num(12.5));
        Assert.Equal("-0.002", GcodeFormat.Num(-0.002));
        Assert.Equal("0.", GcodeFormat.Num(-0.0004));
        Assert.Equal("0.", GcodeFormat.Num(0));
        Assert.Equal("1.235", GcodeFormat.Num(1.23456));
        Assert.Equal("-12.", GcodeFormat.Num(-12.0001));
        Assert.Equal("100.", GcodeFormat.Num(99.9996));
    }

    [Fact]
    public void ChuThich_BoDauTiengViet_VaNgoac()
    {
        Assert.Equal("MAT TRUOC", GcodeFormat.Comment("Mặt trước"));
        Assert.Equal("DAO D6", GcodeFormat.Comment("đao (D6)"));
        Assert.Equal("KTD 220X160X5", GcodeFormat.Comment("KTD 220x160x5"));
        Assert.DoesNotContain(GcodeFormat.Comment("a(b)c«»"), "(");
    }

    [Fact]
    public void FileDung_CRLF_ASCII_VaPhanCuoi()
    {
        var o = Run(new[] { ContourSample() });
        Assert.All(o.Text, ch => Assert.True(ch < 128));
        Assert.EndsWith("M30\r\n%\r\n", o.Text);
        Assert.DoesNotContain("\n", o.Text.Replace("\r\n", ""));
        Assert.DoesNotContain(Lines(o.Text), l => l.Contains("-0."));
    }

    [Fact]
    public void Cung270_ChedoR_RAm_VaCung360_DungIJ()
    {
        var m = M with { ArcsAsIJ = false };
        // 270° CCW: từ (10,0) tâm (0,0) tới (0,-10)
        var tp = new Toolpath("OP", "S1", 1, 8000, false, new Point3D(10, 0, 50), new PathItem[]
        {
            Rap(10, 0, 50), Rap(10, 0, 5), Lin(10, 0, -1, 300),
            Arc(true, 0, -10, -1, 0, 0, 500),          // 270° → R âm
            Arc(true, 10, 0, -1, 0, 0, 500),           // 90° → R dương
            Arc(true, 10, 0, -1, 0, 0, 500),           // 360° (đầu ≡ cuối) → I J
        });
        var o = Run(new[] { tp }, m);
        var l = Lines(o.Text);
        Assert.Contains("G03 X0. Y-10. R-10.", l.First(x => x.StartsWith("G03 X0. Y-10.")));
        Assert.Contains(l, x => x.StartsWith("G03 X10. Y0. R10."));
        Assert.Contains(l, x => x.Contains("G03 X10. Y0. I-10. J0."));
        Assert.DoesNotContain(o.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void BanKinhLech001_TachThanhG01_VaBaoCanhBao()
    {
        // tâm lệch 0.01: bán kính đầu 10.000 vs cuối ~10.0095 sau làm tròn
        var tp = new Toolpath("OP", "S1", 1, 8000, false, new Point3D(10, 0, 50), new PathItem[]
        {
            Rap(10, 0, 50), Rap(10, 0, 5), Lin(10, 0, -1, 300),
            Arc(true, 0, 10.01, -1, 0, 0, 500),
        });
        var o = Run(new[] { tp });
        Assert.Contains(o.Issues, i => i.Code == "POST_ARC_TO_LINES");
        Assert.DoesNotContain(Lines(o.Text), l => l.StartsWith("G03"));
        Assert.True(Lines(o.Text).Count(l => l.StartsWith("G01") || l.StartsWith("X") || l.StartsWith("Y")) > 10);
        Assert.DoesNotContain(o.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void XoanOc_G03CoZ_VaThoatKhongVuotDay()
    {
        var tp = new Toolpath("OP", "S1", 2, 8000, false, new Point3D(1, 0, 50), new PathItem[]
        {
            Rap(1, 0, 50), Rap(1, 0, 5), Lin(1, 0, 0, 300),
            Arc(true, -1, 0, -0.5, 0, 0, 400), Arc(true, 1, 0, -1, 0, 0, 400),
        });
        var o = Run(new[] { tp });
        var l = Lines(o.Text);
        Assert.Contains(l, x => x.StartsWith("G03 X-1. Y0. Z-0.5 I-1. J0."));
        Assert.Contains(l, x => x.StartsWith("G03 X1. Y0. Z-1. I1. J0."));
    }

    [Fact]
    public void Khoan_G83_HaiLo_VaG80()
    {
        var tp = new Toolpath("OP", "S1", 2, 6000, true, new Point3D(10, 10, 50), new PathItem[]
        {
            Rap(10, 10, 50),
            new DrillCycle(DrillCycleType.G83, new[] { new Point2D(10, 10), new Point2D(30, 10) }, -6, 2, 5, 1.5, 0, 120),
        });
        var o = Run(new[] { tp });
        var l = Lines(o.Text);
        int i = Array.IndexOf(l, "G98 G83 X10. Y10. Z-6. R2. Q1.5 F120.");
        Assert.True(i > 0, string.Join("\n", l));
        Assert.Equal("X30. Y10.", l[i + 1]);
        Assert.Equal("G80", l[i + 2]);
        Assert.Contains("T02 M06", l);
        Assert.Contains("G43 H02 Z50. M08", l);
        Assert.DoesNotContain(o.Issues, x => x.Severity == Severity.Error);
    }

    [Fact]
    public void DoiDao_ChenKhoiAnToan_G43SauM06()
    {
        var a = new Toolpath("A", "S1", 1, 8000, true, new Point3D(0, 0, 50), new PathItem[] { Rap(0, 0, 50), Rap(0, 0, 5), Lin(0, 0, -1, 300), Lin(10, 0, -1, 600), Rap(10, 0, 5) });
        var b = new Toolpath("B", "S1", 2, 6000, true, new Point3D(5, 5, 50), new PathItem[] { Rap(5, 5, 50), Rap(5, 5, 5), Lin(5, 5, -1, 200), Lin(15, 5, -1, 400), Rap(15, 5, 5) });
        var o = Run(new[] { a, b });
        var l = Lines(o.Text);
        int k = Array.IndexOf(l, "T02 M06");
        Assert.True(k > 4);
        Assert.Equal(new[] { "M09", "M05", "G91 G28 Z0.", "G90" }, l[(k - 4)..k]);
        Assert.Equal("G00 G90 G54 X5. Y5.", l[k + 1]);
        Assert.Equal("S6000 M03", l[k + 2]);
        Assert.Equal("G43 H02 Z50. M08", l[k + 3]);
        Assert.DoesNotContain(o.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void Rapid_ZLenTruoc_RoiMoiChayXY()
    {
        var a = new Toolpath("A", "S1", 1, 8000, false, new Point3D(0, 0, 50), new PathItem[] { Rap(0, 0, 50), Rap(0, 0, 5), Lin(0, 0, -1, 300), Rap(0, 0, 5), Rap(20, 20, 50), Rap(20, 20, 5) });
        var o = Run(new[] { a });
        var l = Lines(o.Text);
        int k = Array.FindIndex(l, x => x == "Z50.");
        Assert.True(k > 0);
        Assert.StartsWith("X20. Y20.", l[k + 1]);
    }

    // ---------------- validator ----------------

    [Fact]
    public void Validator_ThieuDauCham_Loi()
    {
        var v = new FanucValidator();
        var issues = v.Validate("%\r\nO0001\r\nG21\r\nT01 M06\r\nG43 H01 Z50.\r\nG01 X10 F500.\r\nM30\r\n%\r\n", M);
        Assert.Contains(issues, i => i.Code == "NO_DECIMAL_POINT");
    }

    [Fact]
    public void Validator_CungBanKinhLech001_Loi()
    {
        var v = new FanucValidator();
        string g = "%\r\nO0001\r\nG21 G90\r\nT01 M06\r\nG43 H01 Z50.\r\nG00 X10. Y0.\r\nG01 Z-1. F500.\r\nG03 X0. Y10.01 I-10. J0.\r\nG90\r\nM30\r\n%\r\n";
        var issues = v.Validate(g, M);
        Assert.Contains(issues, i => i.Code == "ARC_RADIUS_MISMATCH");
    }

    [Fact]
    public void Validator_RVoiCung360_Loi()
    {
        var v = new FanucValidator();
        string g = "%\r\nG21 G90\r\nT01 M06\r\nG43 H01 Z50.\r\nG00 X10. Y0.\r\nG01 Z-1. F500.\r\nG02 X10. Y0. R10.\r\nG90\r\nM30\r\n%\r\n";
        Assert.Contains(v.Validate(g, M), i => i.Code == "ARC_360_WITH_R");
    }

    [Fact]
    public void Validator_CacLoiAnToanKhac()
    {
        var v = new FanucValidator();
        // không G43 sau M06; rapid xuống Z âm; chưa có F; S quá lớn; ký tự Unicode; thiếu G90 trước M30
        string g = "%\r\nG21 G90\r\nT01 M06\r\nS99999 M03\r\nG01 X5. Y5.\r\nG00 Z-5.\r\n(Mặt trước)\r\nG91\r\nM30\r\n%\r\n";
        var codes = v.Validate(g, M).Select(i => i.Code).ToHashSet();
        Assert.Contains("RPM_OVER", codes);
        Assert.Contains("NO_G43_AFTER_M06", codes);
        Assert.Contains("NO_FEED", codes);
        Assert.Contains("RAPID_BELOW_Z0", codes);
        Assert.Contains("NON_ASCII", codes);
        Assert.Contains("NO_G90_BEFORE_M30", codes);
    }

    [Fact]
    public void Validator_ChuongTrinhSach_KhongLoi()
    {
        var issues = new FanucValidator().Validate(Golden, M);
        Assert.Empty(issues);
    }
}
