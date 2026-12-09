using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using Xunit;

namespace KtdCam.Post.Tests;

public sealed class FanucPostAndValidatorTests
{
    private static MachineConfig DefaultMachine(bool arcsAsIJ = true) => new(
        MaxRpm: 12000, MaxFeed: 5000, RapidXY: 24000, RapidZ: 15000,
        AccelMmS2: 800, SafeZ: 50.0, Decimals: 3, ArcsAsIJ: arcsAsIJ,
        MaxArcRadius: 5000.0, ToolChangeNeedsZHome: true);

    private static CamJob EmptyJob() => new(
        new JobInput("part.dxf", 1, "A6061", 5.0, 5.0, OriginMode.LowerLeftOf91, FlipAxis.None),
        new PartFrame(new Point2D(0, 0), new Point2D(40, 20), null, null),
        [], [], [], [], []);

    [Fact]
    public void Acceptance_T07ContourGoldenBody_MatchesCharacterForCharacter()
    {
        // Chuỗi Move chuẩn theo đúng ví dụ T07: chữ nhật (0,0)-(40,20) bo R5, Outside, dao Ø6, Climb, sâu 2, Lead R3
        var tp = new Toolpath(
            "OP_CONTOUR", "S1", 1, 8000, true,
            new Point3D(23, -6, 50),
            [
                new Move(MoveType.Rapid, new Point3D(23, -6, 50)),
                new Move(MoveType.Rapid, new Point3D(23, -6, 5)),
                new Move(MoveType.Linear, new Point3D(23, -6, -2), null, 300),
                new Move(MoveType.ArcCCW, new Point3D(20, -3, -2), new Point2D(20, -6), 800),
                new Move(MoveType.Linear, new Point3D(5, -3, -2), null, 800),
                new Move(MoveType.ArcCW, new Point3D(-3, 5, -2), new Point2D(5, 5), 800),
                new Move(MoveType.Linear, new Point3D(-3, 15, -2), null, 800),
                new Move(MoveType.ArcCW, new Point3D(5, 23, -2), new Point2D(5, 15), 800),
                new Move(MoveType.Linear, new Point3D(35, 23, -2), null, 800),
                new Move(MoveType.ArcCW, new Point3D(43, 15, -2), new Point2D(35, 15), 800),
                new Move(MoveType.Linear, new Point3D(43, 5, -2), null, 800),
                new Move(MoveType.ArcCW, new Point3D(35, -3, -2), new Point2D(35, 5), 800),
                new Move(MoveType.Linear, new Point3D(20, -3, -2), null, 800),
                new Move(MoveType.ArcCCW, new Point3D(17, -6, -2), new Point2D(20, -6), 800),
                new Move(MoveType.Rapid, new Point3D(17, -6, 5)),
            ]);

        var post = new FanucPost();
        var body = post.PostBodyOnly(tp, DefaultMachine(), new PostOptions(1, "KTD", true, false, 3, ".nc"));

        string expected = string.Join("\r\n",
            "G00 X23. Y-6. Z50.",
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
            "G00 Z5.") + "\r\n";

        Assert.Equal(expected, body);

        // Kiểm tra toàn bộ chương trình đầy đủ qua FanucValidator = 0 lỗi
        var tools = new ToolLibrary("T", [new Tool(1, "FLAT EM", ToolType.FlatEndMill, 6, 3, 18, 0, 0, 1, 1)]);
        var setup = new Setup("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5.0, 0.2);
        var full = post.Post(EmptyJob(), setup, [tp], tools, DefaultMachine(), new PostOptions(1, "KTD 220x160x5 MẶT TRƯỚC", true, false, 3, ".nc"));

        Assert.DoesNotContain(full.Issues, i => i.Severity == Severity.Error);
        Assert.Contains("O0001 (KTD 220X160X5 MAT TRUOC)", full.Text);
        Assert.Contains("G90\r\nM30\r\n%", full.Text);

        var validator = new FanucValidator();
        var valIssues = validator.Validate(full.Text, DefaultMachine());
        Assert.Empty(valIssues);
    }

    [Fact]
    public void Acceptance_Arc270DegWithRModeUsesNegativeR_AndFull360ForcesIJ()
    {
        var post = new FanucPost();
        var mR = DefaultMachine(arcsAsIJ: false);

        // Cung 270° CCW từ (10, 0) tới (0, -10) tâm (0, 0) -> R âm (-10.)
        var tp270 = new Toolpath("OP1", "S1", 1, 8000, true, new Point3D(10, 0, -1),
        [
            new Move(MoveType.Linear, new Point3D(10, 0, -1), null, 600),
            new Move(MoveType.ArcCCW, new Point3D(0, -10, -1), new Point2D(0, 0), 600),
        ]);
        string body270 = post.PostBodyOnly(tp270, mR, new PostOptions(1, "ARC270", true, false, 3, ".nc"));
        Assert.Contains("G03 X0. Y-10. R-10.", body270);

        // Vòng tròn đủ 360° -> bắt buộc dùng I J ngay cả khi cấu hình chế độ R
        var tp360 = new Toolpath("OP2", "S1", 1, 8000, true, new Point3D(10, 0, -1),
        [
            new Move(MoveType.Linear, new Point3D(10, 0, -1), null, 600),
            new Move(MoveType.ArcCCW, new Point3D(10, 0, -1), new Point2D(0, 0), 600),
        ]);
        string body360 = post.PostBodyOnly(tp360, mR, new PostOptions(1, "ARC360", true, false, 3, ".nc"));
        Assert.Contains("I-10. J0.", body360);
        Assert.DoesNotContain("R10.", body360);
    }

    [Fact]
    public void Acceptance_ValidatorDetectsPS0020RadiusMismatch_MissingDecimal_AndMissingG43()
    {
        var validator = new FanucValidator();
        string badGcode = string.Join("\r\n",
            "%",
            "O0001 (BAD)",
            "G21 G17 G40 G49 G80 G90",
            "T01 M06",
            "G00 G54 X10 Y0.",          // X10 thiếu dấu chấm!
            "S8000 M03",
            "G01 Z-1. F300.",            // thiếu G43 sau M06!
            "G03 X0. Y10.01 I-10. J0.",  // R_start = 10.000, R_end = 10.010 -> lệch 0.01 > 0.002 (PS0020!)
            "G91 G28 Z0.",
            "M30",                       // thiếu G90 trước M30!
            "%");

        var issues = validator.Validate(badGcode, DefaultMachine());

        Assert.Contains(issues, i => i.Code == "GCODE_MISSING_DECIMAL");
        Assert.Contains(issues, i => i.Code == "GCODE_MISSING_G43");
        Assert.Contains(issues, i => i.Code == "GCODE_PS0020_RADIUS");
        Assert.Contains(issues, i => i.Code == "GCODE_NO_G90_BEFORE_M30");
    }
}
