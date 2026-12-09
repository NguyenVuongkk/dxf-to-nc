using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Pipeline;
using KtdCam.Tooling;
using Microsoft.Extensions.DependencyInjection;
using netDxf;
using netDxf.Entities;
using netDxf.Header;
using netDxf.Tables;
using netDxf.Units;
using Xunit;

namespace KtdCam.Golden.Tests;

/// <summary>
/// Kiểm thử tích hợp toàn luồng hợp nhất (T01–T21):
/// NetDxfImporter (T03 + T02 ArcFitting) → KtdAutoPlanner (T04) → SetupTransform (T13) →
/// 7 chiến lược (T06–T12) → Linker (T14) → FanucPost + FanucValidator (T15) → Simulator (T16) → Đo kiểm kích thước ±0.01 mm (T21).
/// </summary>
public sealed class UnifiedEndToEndGoldenTests
{
    [Fact]
    public void GoldenComparer_IgnoresDateComments_AndDetectsRealCodeDiff()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"ktdcam_golden_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        try
        {
            string goldenPath = Path.Combine(tempDir, "O0001.nc");
            File.WriteAllText(goldenPath, "%\r\nO0001 (KTD)\r\n(DATE: 2026-12-01)\r\nG21\r\nG00 X10. Y20.\r\nM30\r\n%");

            var ok = GoldenFileComparer.CompareOrUpdate(goldenPath, "%\r\nO0001 (KTD)\r\n(DATE: 2026-12-09)\r\nG21\r\nG00 X10. Y20.\r\nM30\r\n%");
            Assert.True(ok.IsMatch, ok.DiffSummary);

            var diff = GoldenFileComparer.CompareOrUpdate(goldenPath, "%\r\nO0001 (KTD)\r\n(DATE: 2026-12-09)\r\nG21\r\nG00 X10.5 Y20.\r\nM30\r\n%");
            Assert.False(diff.IsMatch);
            Assert.Contains("X10.5", diff.DiffSummary);
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void UnifiedPipeline_FullTwoSidedKtdDxf_ProducesValidG54AndG55_AndMatchesPocketDimensionsWithin001mm()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"ktdcam_unified_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        string dxfPath = Path.Combine(tempDir, "ktd_unified.dxf");

        try
        {
            var doc = new DxfDocument(DxfVersion.AutoCad2013);
            doc.DrawingVariables.InsUnits = DrawingUnits.Millimeters;

            var l91 = new Layer("91");
            var lF05 = new Layer("F0.5");
            var lF0682 = new Layer("F0.682");
            var lB15 = new Layer("B1.5");
            var lThrC = new Layer("THR-C0.5");
            var lPin = new Layer("Ø3.4");
            var lCn = new Layer("刻字");

            // Đường bao 91 220x160 tại (-720, 110)
            const double ox = -720, oy = 110;
            AddRect(doc, l91, ox, oy, 220, 160);

            // Hốc mặt trước F0.5 chính xác 40x30 bo R3 tại (ox+30, oy+30)
            AddFilletedRect(doc, lF05, ox + 30, oy + 30, 40, 30, 3.0);

            // Hốc độ sâu lẻ bất thường F0.682 -> cảnh báo ODD_DEPTH
            AddFilletedRect(doc, lF0682, ox + 100, oy + 30, 30, 20, 2.0);

            // Hốc mặt sau B1.5
            AddFilletedRect(doc, lB15, ox + 40, oy + 90, 50, 30, 3.0);

            // Lỗ định vị Ø3.4 và lỗ THR-C0.5 Ø5
            doc.Entities.Add(new Circle(new Vector2(ox + 12, oy + 12), 1.7) { Layer = lPin });
            doc.Entities.Add(new Circle(new Vector2(ox + 208, oy + 12), 1.7) { Layer = lPin });
            doc.Entities.Add(new Circle(new Vector2(ox + 160, oy + 80), 2.5) { Layer = lThrC });

            // 4 đoạn chú giải ngoài 91 (bị lọc ở T03)
            for (int i = 0; i < 4; i++)
            {
                doc.Entities.Add(new Line(new Vector2(ox + 250, oy + i * 10), new Vector2(ox + 270, oy + i * 10)) { Layer = lF05 });
            }

            doc.Entities.Add(new Text("220x160x5.0", new Vector2(ox + 250, oy - 20), 5.0) { Layer = lCn });
            doc.Save(dxfPath);

            // Khởi tạo toàn bộ DI container hợp nhất (Claude + Gemini)
            using var sp = new ServiceCollection().AddKtdCam().BuildServiceProvider();
            var pipeline = sp.GetRequiredService<CamPipeline>();
            var store = sp.GetRequiredService<IProjectStore>();
            var sim = sp.GetRequiredService<ISimulator>();
            var importer = sp.GetRequiredService<IDxfImporter>();
            var tools = DefaultToolingData.CreateDefaultToolLibrary();
            var machine = DefaultToolingData.CreateDefaultMachineConfig();

            var session = new CamSession(pipeline, store, sim, tools, machine, importer);
            var res = session.OpenDxf(dxfPath, new JobInput(dxfPath, 5, "A6061", 0, 5, OriginMode.LowerLeftOf91, FlipAxis.AboutX), RuleSet.Default);

            // Kiểm tra không có lỗi nào chặn xuất G-code
            var errors = res.Issues.Where(i => i.Severity == Severity.Error).ToList();
            Assert.True(errors.Count == 0, "Các lỗi phát sinh: " + string.Join(" | ", errors.Select(e => $"{e.Code}: {e.MessageVi}")));
            Assert.True(res.CanExport);

            // Đủ 2 chương trình G54 (Mặt trước) và G55 (Mặt sau)
            Assert.Equal(2, res.Programs.Count);
            Assert.Contains("G54", res.Programs[0].Text);
            Assert.Contains("G55", res.Programs[1].Text);

            // Kiểm tra lọc chú giải T03 + cảnh báo độ sâu lẻ T04 + thời gian ước tính T16
            Assert.Equal(4, res.Issues.Count(i => i.Code == "LEGEND_FILTERED"));
            Assert.Contains(res.Issues, i => i.Code == "ODD_DEPTH");
            Assert.NotNull(res.EstimatedSeconds);
            Assert.True(res.EstimatedSeconds!.Value > 5.0);

            // Đo kiểm kích thước hốc F0.5 từ toolpath (offset ngược +R dao) so với DXF 40x30 trong ±0.01 mm
            var opF05 = session.Job!.Operations.First(o => o.Kind == OpKind.PocketOffset && Math.Abs(o.Cut.Depth - 0.5) < 1e-4);
            var tpF05 = res.Toolpaths.First(p => p.OperationId == opF05.Id);
            var toolF05 = tools.Find(opF05.ToolNumber)!;
            var measured = ToolpathDimensionVerifier.MeasureMachinedInternalBounds(tpF05, toolF05.Diameter);

            Assert.InRange(measured.Width, 40.0 - 0.01, 40.0 + 0.01);
            Assert.InRange(measured.Height, 30.0 - 0.01, 30.0 + 0.01);
            Assert.InRange(measured.MinZ, -0.5 - 0.001, -0.5 + 0.001);
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }

    private static void AddRect(DxfDocument doc, Layer layer, double x0, double y0, double w, double h)
    {
        doc.Entities.Add(new Line(new Vector2(x0, y0), new Vector2(x0 + w, y0)) { Layer = layer });
        doc.Entities.Add(new Line(new Vector2(x0 + w, y0), new Vector2(x0 + w, y0 + h)) { Layer = layer });
        doc.Entities.Add(new Line(new Vector2(x0 + w, y0 + h), new Vector2(x0, y0 + h)) { Layer = layer });
        doc.Entities.Add(new Line(new Vector2(x0, y0 + h), new Vector2(x0, y0)) { Layer = layer });
    }

    private static void AddFilletedRect(DxfDocument doc, Layer layer, double x0, double y0, double w, double h, double r)
    {
        var rect = new Contour("R",
        [
            new(SegmentKind.Line, new Point2D(x0, y0), new Point2D(x0 + w, y0)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0), new Point2D(x0 + w, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0 + h), new Point2D(x0, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0, y0 + h), new Point2D(x0, y0)),
        ], true, layer.Name);
        var c = Fillet.FilletPoly(rect, r);

        foreach (var s in c.Segments)
        {
            if (s.Kind == SegmentKind.Line)
            {
                doc.Entities.Add(new Line(new Vector2(s.Start.X, s.Start.Y), new Vector2(s.End.X, s.End.Y)) { Layer = layer });
            }
            else
            {
                double rad = SegmentOps.Radius(s);
                double a0 = Math.Atan2(s.Start.Y - s.Center.Y, s.Start.X - s.Center.X) * 180.0 / Math.PI;
                double a1 = Math.Atan2(s.End.Y - s.Center.Y, s.End.X - s.Center.X) * 180.0 / Math.PI;
                doc.Entities.Add(new Arc(new Vector2(s.Center.X, s.Center.Y), rad, a0, a1) { Layer = layer });
            }
        }
    }
}
