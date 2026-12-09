using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Dxf;
using KtdCam.Kernel;
using KtdCam.Kernel.Strategies;
using KtdCam.Planning;
using KtdCam.Post;
using KtdCam.Rules;
using KtdCam.Tooling;
using netDxf;
using netDxf.Entities;
using netDxf.Header;
using netDxf.Tables;
using netDxf.Units;
using Xunit;

namespace KtdCam.Golden.Tests;

/// <summary>
/// Bộ kiểm thử Golden-file và đo kiểm kích thước toàn luồng T21:
/// - Kiểm chứng toàn bộ quy tắc thực tế KTD: ray B3.0 hở nhận đúng OPEN_STEP, chú giải ngoài 91 bị lọc,
///   F0.682 phát cảnh báo ODD_DEPTH, 2 setup G54/G55 đạt 0 lỗi FanucValidator.
/// - Đo kiểm lại kích thước hốc F0.5 từ toolpath (offset ngược +R dao) so với DXF trong sai số ±0.01 mm.
/// </summary>
public sealed class GoldenHarnessTests
{
    [Fact]
    public void GoldenComparer_IgnoresDateAndTimeComments_AndDetectsRealCodeDiff()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"ktdcam_golden_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        try
        {
            string goldenPath = Path.Combine(tempDir, "O0001.nc");
            string goldenContent = "%\r\nO0001 (KTD SAMPLE)\r\n(DATE: 2026-12-01 08:00:00)\r\nG21\r\nG00 X10. Y20.\r\nM30\r\n%";
            File.WriteAllText(goldenPath, goldenContent);

            string sameLogicNewDate = "%\r\nO0001 (KTD SAMPLE)\r\n(DATE: 2026-12-09 22:30:00)\r\nG21\r\nG00 X10. Y20.\r\nM30\r\n%";
            var ok = GoldenFileComparer.CompareOrUpdate(goldenPath, sameLogicNewDate);
            Assert.True(ok.IsMatch, ok.DiffSummary);

            string changedCoord = "%\r\nO0001 (KTD SAMPLE)\r\n(DATE: 2026-12-09 22:30:00)\r\nG21\r\nG00 X10.5 Y20.\r\nM30\r\n%";
            var diff = GoldenFileComparer.CompareOrUpdate(goldenPath, changedCoord);
            Assert.False(diff.IsMatch);
            Assert.Contains("X10.5", diff.DiffSummary);
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void Acceptance_T21_FullKtdWorkflow_OpenStepB30_LegendFiltered_OddDepthF0682_DualG54G55_AndDimensionCheckWithin001mm()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"ktdcam_t21_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        string dxfPath = Path.Combine(tempDir, "ktd_golden_sample.dxf");

        try
        {
            // Sinh DXF mẫu đại diện đầy đủ các bẫy KTD thật
            var doc = new DxfDocument(DxfVersion.AutoCad2013);
            doc.DrawingVariables.InsUnits = DrawingUnits.Millimeters;

            var l91 = new Layer("91");
            var lF05 = new Layer("F0.5");
            var lF0682 = new Layer("F0.682");
            var lB30 = new Layer("B3.0");
            var lThrC = new Layer("THR-C0.5");
            var lCn = new Layer("刻字");

            // Đường bao 91: 220x160 tại (0, 0)
            AddRect(doc, l91, 0, 0, 220, 160);
            // Hốc F0.5 chính xác 40x30 bo R3 tại (30, 30) -> (70, 60)
            AddFilletedRect(doc, lF05, 30, 30, 40, 30, 3.0);
            // Hốc độ sâu lẻ bất thường F0.682
            AddFilletedRect(doc, lF0682, 100, 30, 30, 20, 2.0);
            // Ray B3.0 hở 2 đầu thò ra ngoài 91 4mm
            doc.Entities.Add(new Line(new Vector2(-4, 145), new Vector2(224, 145)) { Layer = lB30 });
            // Lỗ THR-C0.5 Ø5 tại (160, 80)
            doc.Entities.Add(new Circle(new Vector2(160, 80), 2.5) { Layer = lThrC });
            // 3 đoạn chú giải nằm ngoài 91
            for (int i = 0; i < 3; i++)
            {
                doc.Entities.Add(new Line(new Vector2(250, i * 10), new Vector2(270, i * 10)) { Layer = lF05 });
            }

            doc.Entities.Add(new Text("220x160x5.0", new Vector2(250, -20), 5.0) { Layer = lCn });
            doc.Save(dxfPath);

            // Chạy toàn luồng: Import -> Plan -> Transform -> Strategies -> Linker -> FanucPost -> FanucValidator
            var machine = DefaultToolingData.CreateDefaultMachineConfig();
            var tools = DefaultToolingData.CreateDefaultToolLibrary();
            var importer = new NetDxfImporter((pts, tol, layer) => ArcFitter.FitArcs(pts, tol, machine.MaxArcRadius, false, layer));
            var dxf = importer.Import(dxfPath, NetDxfImporter.CreateDefaultOptions());

            Assert.Equal(3, dxf.Issues.Count(i => i.Code == "LEGEND_FILTERED"));

            var planner = new KtdAutoPlanner(DefaultToolingData.CreateDefaultMaterialTable(), machine);
            var job = planner.Plan(dxf, new JobInput(dxfPath, 1, "A6061", 0, 5, OriginMode.LowerLeftOf91, FlipAxis.AboutX), tools, RuleSet.CreateDefault());

            Assert.Contains(job.Issues, i => i.Severity == Severity.Warning && i.Code == "ODD_DEPTH");
            Assert.Contains(job.Operations, o => o.Name.Contains("OPEN_STEP") && o.SetupId == "S2");
            Assert.Equal(2, job.Setups.Count);

            var kernel = new Clipper2Kernel(machine.MaxArcRadius);
            var contour = new ContourStrategy(kernel);
            var strategies = new IToolpathStrategy[]
            {
                new FacingStrategy(),
                contour,
                new PocketOffsetStrategy(kernel),
                new PocketZigzagStrategy(kernel),
                new DrillStrategy(),
                new HelixBoreStrategy(),
                new ChamferStrategy(kernel, contour),
            }.ToDictionary(s => s.Kind);

            var tx = new SetupTransform();
            var linker = new Linker();
            var post = new FanucPost();
            var validator = new FanucValidator();

            Toolpath? pocketF05Path = null;
            Tool? pocketF05Tool = null;

            for (int sIdx = 0; sIdx < job.Setups.Count; sIdx++)
            {
                var setup = job.Setups[sIdx];
                var sContours = job.Geometry.Select(c => tx.ToSetup(c, setup, job.Frame)).ToList();
                var sCircles = job.Circles.Select(c => tx.ToSetup(c, setup, job.Frame)).ToList();
                var sOps = job.Operations.Where(o => o.SetupId == setup.Id && o.Enabled).ToList();

                var rawPaths = new List<Toolpath>();
                foreach (var op in sOps)
                {
                    var tool = tools.FindByNumber(op.ToolNumber)!;
                    var res = strategies[op.Kind].Generate(new StrategyInput(op, tool, setup, sContours, sCircles, machine));
                    Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);
                    rawPaths.Add(res.Path);

                    if (op.Name == "Hốc F0.5")
                    {
                        pocketF05Path = res.Path;
                        pocketF05Tool = tool;
                    }
                }

                var linked = linker.OptimizeWithMetadata(rawPaths, sOps, tools, machine);
                var nc = post.Post(job, setup, linked, tools, machine, new PostOptions(sIdx + 1, $"KTD {setup.Name}", true, false, 3, ".nc"));
                Assert.DoesNotContain(nc.Issues, i => i.Severity == Severity.Error);

                var valErrors = validator.Validate(nc.Text, machine).Where(i => i.Severity == Severity.Error).ToList();
                Assert.Empty(valErrors);
                Assert.Contains(setup.Wcs, nc.Text);
            }

            // Đo kiểm kích thước hốc F0.5 từ toolpath (bù ngược bán kính dao) so với DXF 40x30 trong ±0.01 mm!
            Assert.NotNull(pocketF05Path);
            Assert.NotNull(pocketF05Tool);
            var measured = ToolpathDimensionVerifier.MeasureMachinedInternalBounds(pocketF05Path!, pocketF05Tool!.Diameter);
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
        var c = GeometryOps.FilletPoly(new Contour("R",
        [
            new(SegmentKind.Line, new Point2D(x0, y0), new Point2D(x0 + w, y0)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0), new Point2D(x0 + w, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0 + h), new Point2D(x0, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0, y0 + h), new Point2D(x0, y0)),
        ], true, layer.Name), r);

        foreach (var s in c.Segments)
        {
            if (s.Kind == SegmentKind.Line)
            {
                doc.Entities.Add(new Line(new Vector2(s.Start.X, s.Start.Y), new Vector2(s.End.X, s.End.Y)) { Layer = layer });
            }
            else
            {
                double rad = GeometryOps.ArcRadius(s);
                double a0 = Math.Atan2(s.Start.Y - s.Center.Y, s.Start.X - s.Center.X) * 180.0 / Math.PI;
                double a1 = Math.Atan2(s.End.Y - s.Center.Y, s.End.X - s.Center.X) * 180.0 / Math.PI;
                doc.Entities.Add(new Arc(new Vector2(s.Center.X, s.Center.Y), rad, a0, a1) { Layer = layer });
            }
        }
    }
}
