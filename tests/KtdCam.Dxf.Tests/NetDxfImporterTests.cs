using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using netDxf;
using netDxf.Blocks;
using netDxf.Entities;
using netDxf.Header;
using netDxf.Tables;
using netDxf.Units;
using Xunit;

namespace KtdCam.Dxf.Tests;

public sealed class NetDxfImporterTests
{
    private static DxfDocument CreateMillimeterDoc(DxfVersion version = DxfVersion.AutoCad2013)
    {
        var doc = new DxfDocument(version);
        doc.DrawingVariables.InsUnits = DrawingUnits.Millimeters;
        return doc;
    }

    private static void AddRectangleLines(DxfDocument doc, Layer layer, double x0, double y0, double w, double h)
    {
        var p0 = new Vector2(x0, y0);
        var p1 = new Vector2(x0 + w, y0);
        var p2 = new Vector2(x0 + w, y0 + h);
        var p3 = new Vector2(x0, y0 + h);
        doc.Entities.Add(new Line(p0, p1) { Layer = layer });
        doc.Entities.Add(new Line(p1, p2) { Layer = layer });
        doc.Entities.Add(new Line(p2, p3) { Layer = layer });
        doc.Entities.Add(new Line(p3, p0) { Layer = layer });
    }

    private static void AddRoundedRectLinesAndArcs(DxfDocument doc, Layer layer, double x0, double y0, double w, double h, double r)
    {
        // 4 cạnh thẳng + 4 cung bo góc R
        doc.Entities.Add(new Line(new Vector2(x0 + r, y0), new Vector2(x0 + w - r, y0)) { Layer = layer });
        doc.Entities.Add(new Arc(new Vector2(x0 + w - r, y0 + r), r, 270, 360) { Layer = layer });
        doc.Entities.Add(new Line(new Vector2(x0 + w, y0 + r), new Vector2(x0 + w, y0 + h - r)) { Layer = layer });
        doc.Entities.Add(new Arc(new Vector2(x0 + w - r, y0 + h - r), r, 0, 90) { Layer = layer });
        doc.Entities.Add(new Line(new Vector2(x0 + w - r, y0 + h), new Vector2(x0 + r, y0 + h)) { Layer = layer });
        doc.Entities.Add(new Arc(new Vector2(x0 + r, y0 + h - r), r, 90, 180) { Layer = layer });
        doc.Entities.Add(new Line(new Vector2(x0, y0 + h - r), new Vector2(x0, y0 + r)) { Layer = layer });
        doc.Entities.Add(new Arc(new Vector2(x0 + r, y0 + r), r, 180, 270) { Layer = layer });
    }

    [Fact]
    public void Acceptance_SyntheticKtdDxf_FiltersLegend_ChainsPocket_ReadsBulgeAndCircles()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"ktdcam_dxf_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        string dxfPath = Path.Combine(tempDir, "sample_t03.dxf");

        try
        {
            var doc = CreateMillimeterDoc(DxfVersion.AutoCad2013);
            var layer91 = new Layer("91");
            var layerF05 = new Layer("F0.5");
            var layerF10 = new Layer("F1.0");
            var layerPin = new Layer("Ø3.4");
            var layerCn = new Layer("刻字");
            var layerDim = new Layer("标注");

            const double ox = -720.0;
            const double oy = 110.0;

            // 1. Đường bao 91 kích thước 220x160 đặt tại (-720, 110)
            AddRectangleLines(doc, layer91, ox, oy, 220, 160);

            // 2. Hốc F0.5 kín gồm 4 Line + 4 Arc nằm trong 91
            AddRoundedRectLinesAndArcs(doc, layerF05, ox + 20, oy + 20, 60, 40, 3);

            // 3. 1 Polyline2D (LWPOLYLINE) có bulge (rãnh bo bán nguyệt) trên layer F1.0
            var polyVerts = new[]
            {
                new Polyline2DVertex(ox + 120, oy + 30, 0),
                new Polyline2DVertex(ox + 160, oy + 30, 1.0), // bulge=1 -> nửa đường tròn CCW
                new Polyline2DVertex(ox + 160, oy + 50, 0),
                new Polyline2DVertex(ox + 120, oy + 50, 1.0),
            };
            doc.Entities.Add(new Polyline2D(polyVerts, isClosed: true) { Layer = layerF10 });

            // 4. 3 đường tròn Ø3.4 (R=1.7)
            doc.Entities.Add(new Circle(new Vector2(ox + 10, oy + 10), 1.7) { Layer = layerPin });
            doc.Entities.Add(new Circle(new Vector2(ox + 210, oy + 10), 1.7) { Layer = layerPin });
            doc.Entities.Add(new Circle(new Vector2(ox + 210, oy + 150), 1.7) { Layer = layerPin });

            // 5. 5 đoạn chú giải rời trên layer F0.5 nằm NGOÀI 91 (BẪY 1)
            for (int i = 0; i < 5; i++)
            {
                double ly = oy + i * 15;
                doc.Entities.Add(new Line(new Vector2(ox + 260, ly), new Vector2(ox + 280, ly)) { Layer = layerF05 });
            }

            // 6. Text kích thước phôi trên layer tiếng Trung bị bỏ qua hình học nhưng vẫn thu Text
            doc.Entities.Add(new Text("220x160x5.0", new Vector2(ox + 250, oy - 30), 5.0) { Layer = layerCn });
            doc.Entities.Add(new Line(new Vector2(ox + 5, oy + 5), new Vector2(ox + 50, oy + 5)) { Layer = layerDim });

            doc.Save(dxfPath);

            var importer = new NetDxfImporter();
            var result = importer.Import(dxfPath, NetDxfImporter.CreateDefaultOptions());

            Assert.Equal("AC1027", result.DxfVersion);
            Assert.Equal(4, result.InsUnits);
            Assert.DoesNotContain(result.Issues, i => i.Severity == Severity.Error);

            Assert.Single(result.Contours, c => c.Layer == "91" && c.IsClosed);
            var f05 = Assert.Single(result.Contours, c => c.Layer == "F0.5" && c.IsClosed);
            Assert.Equal(8, f05.Segments.Count);
            Assert.Equal(4, f05.Segments.Count(s => s.Kind == SegmentKind.Line));
            Assert.Equal(4, f05.Segments.Count(s => s.Kind == SegmentKind.Arc));

            var f10 = Assert.Single(result.Contours, c => c.Layer == "F1.0" && c.IsClosed);
            Assert.Equal(2, f10.Segments.Count(s => s.Kind == SegmentKind.Arc));

            Assert.Equal(3, result.Circles.Count);
            Assert.All(result.Circles, c => Assert.Equal(1.7, c.Radius, precision: 6));

            Assert.Equal(5, result.Issues.Count(i => i.Severity == Severity.Info && i.Code == "LEGEND_FILTERED"));
            Assert.Contains("220x160x5.0", result.Texts);
            Assert.DoesNotContain(result.Contours, c => c.Layer == "标注");
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void Chaining_Gap0005Closes_Gap001ReportsOpenChain()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"ktdcam_gap_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        string dxfPath = Path.Combine(tempDir, "gaps.dxf");

        try
        {
            var doc = CreateMillimeterDoc();
            var l91 = new Layer("91");
            var lOk = new Layer("F0.5");
            var lOpen = new Layer("F1.0");

            AddRectangleLines(doc, l91, 0, 0, 100, 100);

            // Hình vuông khe hở 0.005 (<= 0.006) -> nối kín
            doc.Entities.Add(new Line(new Vector2(10, 10), new Vector2(30, 10)) { Layer = lOk });
            doc.Entities.Add(new Line(new Vector2(30, 10.005), new Vector2(30, 30)) { Layer = lOk });
            doc.Entities.Add(new Line(new Vector2(30, 30), new Vector2(10, 30)) { Layer = lOk });
            doc.Entities.Add(new Line(new Vector2(10, 30), new Vector2(10, 10)) { Layer = lOk });

            // Hình vuông khe hở 0.01 (> 0.006) -> chuỗi hở + Issue OPEN_CHAIN
            doc.Entities.Add(new Line(new Vector2(50, 10), new Vector2(70, 10)) { Layer = lOpen });
            doc.Entities.Add(new Line(new Vector2(70, 10), new Vector2(70, 30)) { Layer = lOpen });
            doc.Entities.Add(new Line(new Vector2(70, 30), new Vector2(50, 30)) { Layer = lOpen });
            doc.Entities.Add(new Line(new Vector2(50, 30), new Vector2(50, 10.01)) { Layer = lOpen });

            doc.Save(dxfPath);

            var result = new NetDxfImporter().Import(dxfPath, NetDxfImporter.CreateDefaultOptions());

            Assert.Single(result.Contours, c => c.Layer == "F0.5" && c.IsClosed);
            Assert.Single(result.Contours, c => c.Layer == "F1.0" && !c.IsClosed);
            Assert.Contains(result.Issues, i => i.Severity == Severity.Warning && i.Code == "OPEN_CHAIN");
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void Chaining_TwoHalfArcsWithSameCenter_MergeIntoCircleFeature()
    {
        var segs = new List<Segment>
        {
            new(SegmentKind.Arc, new Point2D(15, 10), new Point2D(5, 10), new Point2D(10, 10), Ccw: true),
            new(SegmentKind.Arc, new Point2D(5, 10), new Point2D(15, 10), new Point2D(10, 10), Ccw: true),
        };

        int ctr = 0, cir = 0;
        var res = SegmentChainer.Chain(segs, "THR", Tol.Chain, ref ctr, ref cir);

        Assert.Empty(res.Contours);
        var circle = Assert.Single(res.MergedCircles);
        Assert.Equal(10.0, circle.Center.X, precision: 6);
        Assert.Equal(10.0, circle.Center.Y, precision: 6);
        Assert.Equal(5.0, circle.Radius, precision: 6);
    }

    [Fact]
    public void NonMillimeterUnits_And_R12Version_ReturnClearVietnameseErrors()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"ktdcam_err_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        try
        {
            // 1. Inch DXF
            string inchPath = Path.Combine(tempDir, "inch.dxf");
            var doc = new DxfDocument(DxfVersion.AutoCad2013);
            doc.DrawingVariables.InsUnits = DrawingUnits.Inches;
            AddRectangleLines(doc, new Layer("91"), 0, 0, 10, 10);
            doc.Save(inchPath);

            var inchResult = new NetDxfImporter().Import(inchPath, NetDxfImporter.CreateDefaultOptions());
            Assert.Equal(1, inchResult.InsUnits);
            Assert.Contains(inchResult.Issues, i => i.Severity == Severity.Error && i.Code == "DXF_INVALID_UNITS");

            // 2. R12 (AC1009) DXF
            string r12Path = Path.Combine(tempDir, "r12.dxf");
            File.WriteAllText(r12Path, "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC\n0\nEOF\n");

            var r12Result = new NetDxfImporter().Import(r12Path, NetDxfImporter.CreateDefaultOptions());
            var err = Assert.Single(r12Result.Issues, i => i.Severity == Severity.Error && i.Code == "DXF_VERSION_UNSUPPORTED");
            Assert.Contains("DXF 2000", err.MessageVi);
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void InsertBlock_ExplodesRecursivelyWithTranslationAndRotation()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"ktdcam_ins_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        string dxfPath = Path.Combine(tempDir, "insert.dxf");

        try
        {
            var doc = CreateMillimeterDoc();
            AddRectangleLines(doc, new Layer("91"), 0, 0, 100, 100);

            var block = new Block("HolePair");
            block.Entities.Add(new Circle(new Vector2(10, 0), 2.5) { Layer = new Layer("THR") });
            doc.Blocks.Add(block);

            // Chèn tại (50, 50) xoay 90° -> tâm (10,0) thành (50, 60)
            var ins = new Insert(block, new Vector2(50, 50)) { Rotation = 90.0 };
            doc.Entities.Add(ins);
            doc.Save(dxfPath);

            var result = new NetDxfImporter().Import(dxfPath, NetDxfImporter.CreateDefaultOptions());
            var cir = Assert.Single(result.Circles);
            Assert.Equal(50.0, cir.Center.X, precision: 4);
            Assert.Equal(60.0, cir.Center.Y, precision: 4);
            Assert.Equal(2.5, cir.Radius, precision: 4);
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }
}
