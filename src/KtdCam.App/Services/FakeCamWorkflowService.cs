using System.IO;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.App.Services;

/// <summary>
/// Dịch vụ giả lập (Fake) cho T17: tạo sẵn cây 2 gá (MẶT TRƯỚC G54 + MẶT SAU G55) với đầy đủ loại nguyên công và cảnh báo mẫu.
/// </summary>
public sealed class FakeCamWorkflowService : ICamWorkflowService
{
    private readonly int _simulatedDelayMs;

    public FakeCamWorkflowService(int simulatedDelayMs = 80)
    {
        _simulatedDelayMs = Math.Max(0, simulatedDelayMs);
    }

    public async Task<WorkflowAutoPlanResult> AutoProgramAsync(
        JobInput input,
        ToolLibrary tools,
        CancellationToken ct)
    {
        if (_simulatedDelayMs > 0)
        {
            await Task.Delay(_simulatedDelayMs, ct).ConfigureAwait(false);
        }

        ct.ThrowIfCancellationRequested();

        double thickness = input.PartThickness > 0 ? input.PartThickness : 5.0;
        var frame = new PartFrame(
            new Point2D(0, 0),
            new Point2D(220, 160),
            new Point2D(10, 10),
            new Point2D(210, 10));

        var s1 = new Setup("S1", "MẶT TRƯỚC (G54)", "G54", FlipAxis.None, input.Origin, thickness + 0.4, 0.2);
        var s2 = new Setup("S2", "MẶT SAU (G55)", "G55", input.Flip == FlipAxis.None ? FlipAxis.AboutX : input.Flip, input.Origin, thickness + 0.2, 0.2);

        var cutFace = new CutParams(0.2, 0.2, 0, 0, 1800, 400, 2000, 50, 2, CutDirection.Climb);
        var cutPocket = new CutParams(0.5, 0.5, 0.1, 0.03, 1200, 300, 10000, 50, 2, CutDirection.Climb);
        var cutDrill = new CutParams(thickness, 1.5, 0, 0, 300, 200, 4000, 50, 2, CutDirection.Climb);
        var cutChamfer = new CutParams(0.5, 0.5, 0, 0, 600, 250, 8000, 50, 2, CutDirection.Climb);
        var cutOutline = new CutParams(thickness, 1.5, 0, 0, 1000, 300, 9000, 50, 2, CutDirection.Climb);

        var ops = new List<Operation>
        {
            new("OP_S1_FACE", "Khỏa mặt trước", OpKind.Facing, s1.Id, 1, ["C91"], cutFace,
                new FacingParams(5.0, 70.0, false, 0.0)),
            new("OP_S1_F05", "Phay hốc F0.5", OpKind.PocketOffset, s1.Id, 3, ["C_F05"], cutPocket,
                new PocketParams(50.0, 0.0, EntryMode.Helix, 3.0, 2.0, true)),
            new("OP_S1_DRILL", "Khoan lỗ định vị Ø3.4", OpKind.Drill, s1.Id, 10, ["H1", "H2"], cutDrill,
                new DrillParams(DrillCycleType.G83, 1.5, 0.0, 3.3, 3.5, true)),
            new("OP_S1_CHAMFER", "Vát mép C0.5 mặt trước", OpKind.Chamfer, s1.Id, 13, ["H1", "H2"], cutChamfer,
                new ChamferParams(0.5, 0.3)),
            new("OP_S1_91", "Cắt biên dạng 91 (có cầu giữ)", OpKind.Contour, s1.Id, 3, ["C91"], cutOutline,
                new ContourParams(ContourSide.Outside, 3.0, 0.3, 4, 4.0, 0.5, true)),
            new("OP_S2_FACE", "Khỏa mặt sau", OpKind.Facing, s2.Id, 1, ["C91"], cutFace,
                new FacingParams(5.0, 70.0, false, 0.0)),
            new("OP_S2_B30", "Phay bậc B3.0", OpKind.PocketZigzag, s2.Id, 3, ["C_B30"], cutPocket with { Depth = 3.0, StepDown = 1.5 },
                new PocketParams(50.0, 0.0, EntryMode.Ramp, 3.0, 0.0, true)),
        };

        var contours = new List<Contour>
        {
            new("C91",
            [
                new(SegmentKind.Line, new Point2D(0, 0), new Point2D(220, 0)),
                new(SegmentKind.Line, new Point2D(220, 0), new Point2D(220, 160)),
                new(SegmentKind.Line, new Point2D(220, 160), new Point2D(0, 160)),
                new(SegmentKind.Line, new Point2D(0, 160), new Point2D(0, 0)),
            ], true, "91"),
            new("C_F05",
            [
                new(SegmentKind.Line, new Point2D(40, 40), new Point2D(120, 40)),
                new(SegmentKind.Line, new Point2D(120, 40), new Point2D(120, 100)),
                new(SegmentKind.Line, new Point2D(120, 100), new Point2D(40, 100)),
                new(SegmentKind.Line, new Point2D(40, 100), new Point2D(40, 40)),
            ], true, "F0.5"),
        };

        var circles = new List<CircleFeature>
        {
            new("H1", new Point2D(10, 10), 1.7, "Ø3.4"),
            new("H2", new Point2D(210, 10), 1.7, "Ø3.4"),
        };

        var issues = new List<Issue>
        {
            new(Severity.Info, "DEMO_MODE",
                "Đang chạy dữ liệu giả lập (T17) cho 2 gá MẶT TRƯỚC (G54) và MẶT SAU (G55).",
                At: new Point2D(110, 80)),
            new(Severity.Warning, "ODD_DEPTH",
                "Cảnh báo mẫu: kiểm tra dung sai hốc FPC tại (80, 70).",
                At: new Point2D(80, 70), SourceId: "C_F05"),
        };

        var job = new CamJob(input, frame, [s1, s2], ops, contours, circles, issues);

        // Đường chạy dao mẫu đơn giản phục vụ ước tính thời gian backplot
        var samplePaths = new List<Toolpath>
        {
            new("OP_S1_F05", s1.Id, 3, 10000, true, new Point3D(40, 40, 50),
            [
                new Move(MoveType.Rapid, new Point3D(40, 40, 2)),
                new Move(MoveType.Linear, new Point3D(40, 40, -0.5), null, 300),
                new Move(MoveType.Linear, new Point3D(120, 40, -0.5), null, 1200),
                new Move(MoveType.Linear, new Point3D(120, 100, -0.5), null, 1200),
                new Move(MoveType.Linear, new Point3D(40, 100, -0.5), null, 1200),
                new Move(MoveType.Linear, new Point3D(40, 40, -0.5), null, 1200),
                new Move(MoveType.Rapid, new Point3D(40, 40, 50)),
            ]),
        };

        return new WorkflowAutoPlanResult(job, samplePaths);
    }

    public async Task<WorkflowExportResult> ExportGcodeAsync(
        CamJob job,
        IReadOnlyList<Toolpath> toolpaths,
        ToolLibrary tools,
        MachineConfig machine,
        string outputDirectory,
        CancellationToken ct)
    {
        if (_simulatedDelayMs > 0)
        {
            await Task.Delay(_simulatedDelayMs, ct).ConfigureAwait(false);
        }

        ct.ThrowIfCancellationRequested();

        if (job.Issues.Any(i => i.Severity == Severity.Error))
        {
            return new WorkflowExportResult(false, [],
            [
                new Issue(Severity.Error, "EXPORT_BLOCKED_BY_ERRORS",
                    "Không thể xuất G-code khi vẫn còn lỗi nghiêm trọng (Error) trong danh sách cảnh báo."),
            ]);
        }

        var files = new List<string>
        {
            Path.Combine(outputDirectory, "O0001_G54_MAT_TRUOC.nc"),
            Path.Combine(outputDirectory, "O0002_G55_MAT_SAU.nc"),
        };

        return new WorkflowExportResult(true, files,
        [
            new Issue(Severity.Info, "EXPORT_DEMO_OK",
                $"Đã mô phỏng xuất {files.Count} chương trình G-code (O0001 G54, O0002 G55) vào '{outputDirectory}'."),
        ]);
    }
}
