using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Tooling;
using Xunit;

namespace KtdCam.Rules.Tests;

public sealed class KtdAutoPlannerTests
{
    private static Contour MakeRect(string id, string layer, double x0, double y0, double w, double h, double filletR = 0)
    {
        var rect = new Contour(
            id,
            [
                new(SegmentKind.Line, new Point2D(x0, y0), new Point2D(x0 + w, y0)),
                new(SegmentKind.Line, new Point2D(x0 + w, y0), new Point2D(x0 + w, y0 + h)),
                new(SegmentKind.Line, new Point2D(x0 + w, y0 + h), new Point2D(x0, y0 + h)),
                new(SegmentKind.Line, new Point2D(x0, y0 + h), new Point2D(x0, y0)),
            ],
            IsClosed: true,
            layer);
        return filletR > 0 ? GeometryOps.FilletPoly(rect, filletR) : rect;
    }

    [Fact]
    public void Acceptance_KtdRules_PicksD2ForR1Pocket_HandlesB30OpenStep_WarnsOddDepth_AndAddsDualChamferForThrC05()
    {
        var outline91 = MakeRect("C91", "91", 0, 0, 220, 160);
        // 1. Hốc F0.5 30x20 bo R1 -> PocketOffset S1 sâu 0.5, phải chọn dao Ø2 khi bảng có Ø2/Ø3/Ø6
        var pocketF05 = MakeRect("P_F05", "F0.5", 20, 20, 30, 20, filletR: 1.0);
        // 2. Ray hở B3.0 thò ngoài 91 4mm mỗi đầu (BẪY 2) -> Pocket "OPEN_STEP" S2
        var openRailB30 = new Contour(
            "RAIL_B30",
            [new Segment(SegmentKind.Line, new Point2D(-4, 150), new Point2D(224, 150))],
            IsClosed: false,
            "B3.0");
        // 3. Độ sâu lẻ bất thường F0.682 -> Warning "ODD_DEPTH"
        var oddPocket = MakeRect("P_ODD", "F0.682", 80, 20, 30, 20, filletR: 2.0);
        // 4. Lỗ THR-C0.5 Ø5 (bảng dao không có mũi khoan Ø5) -> HelixBore + 2 Chamfer (S1 và S2)
        var thrHole = new CircleFeature("H_THR", new Point2D(150, 80), Radius: 2.5, Layer: "THR-C0.5");

        var dxf = new DxfImportResult(
            Contours: [outline91, pocketF05, openRailB30, oddPocket],
            Circles: [thrHole],
            Texts: ["220x160x5.0"],
            Issues: [],
            DxfVersion: "AC1027",
            InsUnits: 4);

        var tools = new ToolLibrary("Test", [
            new Tool(1, "Face D50", ToolType.FaceMill, 50.0, 5, 10),
            new Tool(2, "EM D6", ToolType.FlatEndMill, 6.0, 3, 18),
            new Tool(3, "EM D3", ToolType.FlatEndMill, 3.0, 3, 10),
            new Tool(4, "EM D2", ToolType.FlatEndMill, 2.0, 2, 6),
            new Tool(13, "Chamfer D6 90", ToolType.ChamferMill, 6.0, 2, 12, 0, 90),
        ]);

        // PartThickness = 0 -> tự đọc "5.0" từ Text "220x160x5.0"
        var input = new JobInput("test.dxf", 1, "A6061", PartThickness: 0, StockMarginXY: 5, OriginMode.LowerLeftOf91, FlipAxis.AboutX);
        var planner = new KtdAutoPlanner();
        var job = planner.Plan(dxf, input, tools, RuleSet.CreateDefault());

        // Phải có 2 setup G54 + G55
        Assert.Equal(2, job.Setups.Count);
        Assert.Equal("G54", job.Setups[0].Wcs);
        Assert.Equal("G55", job.Setups[1].Wcs);

        // 1. F0.5 R1 -> PocketOffset S1, sâu 0.5, dao Ø2 (T4)
        var opF05 = Assert.Single(job.Operations, o => o.GeometryIds.Contains("P_F05") && o.Kind == OpKind.PocketOffset);
        Assert.Equal("S1", opF05.SetupId);
        Assert.Equal(0.5, opF05.Cut.Depth, precision: 6);
        Assert.Equal(4, opF05.ToolNumber); // Ø2

        // 2. B3.0 ray hở -> 1 Pocket "OPEN_STEP" S2
        var opB30 = Assert.Single(job.Operations, o => o.Name.Contains("OPEN_STEP") && o.SetupId == "S2");
        Assert.Equal(3.0, opB30.Cut.Depth, precision: 6);

        // 3. F0.682 -> Issue Warning "ODD_DEPTH"
        Assert.Contains(job.Issues, i => i.Severity == Severity.Warning && i.Code == "ODD_DEPTH");

        // 4. THR-C0.5 Ø5 -> HelixBore + 2 Chamfer (S1 và S2)
        Assert.Single(job.Operations, o => o.GeometryIds.Contains("H_THR") && o.Kind == OpKind.HelixBore);
        var thrChamfers = job.Operations.Where(o => o.GeometryIds.Contains("H_THR") && o.Kind == OpKind.Chamfer).ToList();
        Assert.Equal(2, thrChamfers.Count);
        Assert.Contains(thrChamfers, o => o.SetupId == "S1");
        Assert.Contains(thrChamfers, o => o.SetupId == "S2");
    }
}
