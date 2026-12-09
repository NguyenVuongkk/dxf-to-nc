using KtdCam.App.Services;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Post;
using KtdCam.Sim;
using KtdCam.Tooling;
using netDxf;
using netDxf.Entities;
using netDxf.Header;
using netDxf.Tables;
using netDxf.Units;
using Xunit;

namespace KtdCam.App.Tests;

public sealed class EndToEndIntegrationTests
{
    private static void BuildTwoSidedKtdDxf(string dxfPath)
    {
        var doc = new DxfDocument(DxfVersion.AutoCad2013);
        doc.DrawingVariables.InsUnits = DrawingUnits.Millimeters;

        const double ox = -720.0;
        const double oy = 110.0;

        var l91 = new Layer("91");
        var lF05 = new Layer("F0.5");
        var lB30 = new Layer("B3.0");
        var lPin = new Layer("Ø3.4");
        var lThrC = new Layer("THR-C0.5");
        var lCn = new Layer("刻字");

        // Đường bao 91 220x160 tại (-720, 110)
        doc.Entities.Add(new Line(new Vector2(ox, oy), new Vector2(ox + 220, oy)) { Layer = l91 });
        doc.Entities.Add(new Line(new Vector2(ox + 220, oy), new Vector2(ox + 220, oy + 160)) { Layer = l91 });
        doc.Entities.Add(new Line(new Vector2(ox + 220, oy + 160), new Vector2(ox, oy + 160)) { Layer = l91 });
        doc.Entities.Add(new Line(new Vector2(ox, oy + 160), new Vector2(ox, oy)) { Layer = l91 });

        // Hốc mặt trước F0.5 60x40 bo R3
        var f05 = GeometryOps.FilletPoly(new Contour("F",
        [
            new(SegmentKind.Line, new Point2D(ox + 30, oy + 30), new Point2D(ox + 90, oy + 30)),
            new(SegmentKind.Line, new Point2D(ox + 90, oy + 30), new Point2D(ox + 90, oy + 70)),
            new(SegmentKind.Line, new Point2D(ox + 90, oy + 70), new Point2D(ox + 30, oy + 70)),
            new(SegmentKind.Line, new Point2D(ox + 30, oy + 70), new Point2D(ox + 30, oy + 30)),
        ], true, "F0.5"), 3.0);

        foreach (var s in f05.Segments)
        {
            if (s.Kind == SegmentKind.Line)
            {
                doc.Entities.Add(new Line(new Vector2(s.Start.X, s.Start.Y), new Vector2(s.End.X, s.End.Y)) { Layer = lF05 });
            }
            else
            {
                double r = GeometryOps.ArcRadius(s);
                double a0 = Math.Atan2(s.Start.Y - s.Center.Y, s.Start.X - s.Center.X) * 180.0 / Math.PI;
                double a1 = Math.Atan2(s.End.Y - s.Center.Y, s.End.X - s.Center.X) * 180.0 / Math.PI;
                doc.Entities.Add(new Arc(new Vector2(s.Center.X, s.Center.Y), r, a0, a1) { Layer = lF05 });
            }
        }

        // Bậc hở mặt sau B3.0 thò ngoài 91 4mm (BẪY 2)
        doc.Entities.Add(new Line(new Vector2(ox - 4, oy + 145), new Vector2(ox + 224, oy + 145)) { Layer = lB30 });

        // Lỗ định vị Ø3.4 và lỗ THR-C0.5 Ø5
        doc.Entities.Add(new Circle(new Vector2(ox + 12, oy + 12), 1.7) { Layer = lPin });
        doc.Entities.Add(new Circle(new Vector2(ox + 208, oy + 12), 1.7) { Layer = lPin });
        doc.Entities.Add(new Circle(new Vector2(ox + 150, oy + 80), 2.5) { Layer = lThrC });

        // 5 đoạn chú giải ngoài 91 (BẪY 1)
        for (int i = 0; i < 5; i++)
        {
            doc.Entities.Add(new Line(new Vector2(ox + 250, oy + i * 10), new Vector2(ox + 270, oy + i * 10)) { Layer = lF05 });
        }

        // Text kích thước phôi
        doc.Entities.Add(new Text("220x160x5.0", new Vector2(ox + 250, oy - 20), 5.0) { Layer = lCn });

        doc.Save(dxfPath);
    }

    [Fact]
    public async Task Acceptance_T20_EndToEndPipeline_ProducesTwoValidNcFilesPassingFanucValidatorZeroErrors()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"ktdcam_e2e_{Guid.NewGuid():N}");
        string outDir = Path.Combine(tempDir, "nc");
        Directory.CreateDirectory(tempDir);

        try
        {
            string dxfPath = Path.Combine(tempDir, "ktd_part.dxf");
            BuildTwoSidedKtdDxf(dxfPath);

            var tools = DefaultToolingData.CreateDefaultToolLibrary();
            var machine = DefaultToolingData.CreateDefaultMachineConfig();
            var pipeline = CamPipelineService.CreateDefault(machine);

            var input = new JobInput(dxfPath, Quantity: 5, MaterialId: "A6061", PartThickness: 0, StockMarginXY: 5, OriginMode.LowerLeftOf91, FlipAxis.AboutX);
            var planRes = await pipeline.AutoProgramAsync(input, tools, CancellationToken.None);

            Assert.DoesNotContain(planRes.Job.Issues, i => i.Severity == Severity.Error);
            Assert.Equal(2, planRes.Job.Setups.Count);
            Assert.True(planRes.Toolpaths.Count >= 6);

            // Kiểm tra ước tính thời gian qua Simulator (T16)
            var sim = new Simulator();
            double cycleSec = sim.TotalTimeSec(planRes.Toolpaths, machine);
            Assert.True(cycleSec > 10.0);

            // Xuất 2 file .nc: O0001_G54.nc và O0002_G55.nc
            var exportRes = await pipeline.ExportGcodeAsync(planRes.Job, planRes.Toolpaths, tools, machine, outDir, CancellationToken.None);
            Assert.True(exportRes.Succeeded, string.Join(" | ", exportRes.Issues.Select(i => i.MessageVi)));
            Assert.Equal(2, exportRes.OutputFiles.Count);

            var validator = new FanucValidator();
            string nc1 = File.ReadAllText(exportRes.OutputFiles[0]);
            string nc2 = File.ReadAllText(exportRes.OutputFiles[1]);

            Assert.Contains("O0001", nc1);
            Assert.Contains("G54", nc1);
            Assert.Contains("O0002", nc2);
            Assert.Contains("G55", nc2);

            Assert.DoesNotContain(validator.Validate(nc1, machine), i => i.Severity == Severity.Error);
            Assert.DoesNotContain(validator.Validate(nc2, machine), i => i.Severity == Severity.Error);

            // Kiểm tra chặn xuất khi Job có Severity.Error
            var brokenJob = planRes.Job with
            {
                Issues = [.. planRes.Job.Issues, new Issue(Severity.Error, "FAKE_ERR", "Lỗi thử nghiệm chặn xuất")],
            };
            var blocked = await pipeline.ExportGcodeAsync(brokenJob, planRes.Toolpaths, tools, machine, outDir, CancellationToken.None);
            Assert.False(blocked.Succeeded);
            Assert.Contains(blocked.Issues, i => i.Code == "EXPORT_BLOCKED_BY_ERRORS");
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }
}
