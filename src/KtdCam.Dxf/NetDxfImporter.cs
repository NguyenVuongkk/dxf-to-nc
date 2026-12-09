using System.Text;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using netDxf;
using netDxf.Entities;
using netDxf.Header;
using netDxf.Units;

namespace KtdCam.Dxf;

/// <summary>
/// Bộ đọc DXF sử dụng netDxf.netstandard 3.0.1 (Polyline2D/Polyline3D), hỗ trợ nối chuỗi,
/// bùng nổ INSERT đệ quy, kiểm tra $INSUNITS = 4 (mm), phiên bản DXF >= AC1015, và lọc vùng theo layer 91.
/// </summary>
public sealed class NetDxfImporter : IDxfImporter
{
    public static readonly IReadOnlySet<string> DefaultIgnoreLayers = new HashSet<string>(StringComparer.OrdinalIgnoreCase)
    {
        "98",
        "84",
        "刻字",
        "标注",
        "khung bv",
        "DEFAULT_2",
        "0",
    };

    private readonly Func<IReadOnlyList<Point2D>, double, string, Contour>? _arcFitter;

    /// <summary>
    /// Khởi tạo bộ đọc DXF. Mặc định dùng ArcFitting.FitArcs (T02) để khớp cung cho Ellipse/Spline.
    /// </summary>
    public NetDxfImporter(Func<IReadOnlyList<Point2D>, double, string, Contour>? arcFitter = null)
    {
        _arcFitter = arcFitter ?? ((pts, tol, layer) =>
            ArcFitting.FitArcs(pts, tol, ArcFitting.DefaultMaxRadius, "fit", layer));
    }

    public static DxfImportOptions CreateDefaultOptions() => new(
        ChainTol: Tol.Chain,
        IgnoreLayers: DefaultIgnoreLayers,
        ClipToOutline91: true);

    public DxfImportResult Import(string path, DxfImportOptions options)
    {
        var issues = new List<Issue>();
        var texts = new List<string>();

        if (string.IsNullOrWhiteSpace(path) || !File.Exists(path))
        {
            issues.Add(new Issue(Severity.Error, "DXF_FILE_NOT_FOUND",
                $"Không tìm thấy tệp DXF: '{path}'.", SourceId: path));
            return new DxfImportResult([], [], [], issues, string.Empty, 0);
        }

        string? detectedHeaderVersion = TryDetectAcadVer(path);
        if (detectedHeaderVersion is not null && IsPreAutoCad2000(detectedHeaderVersion))
        {
            issues.Add(new Issue(Severity.Error, "DXF_VERSION_UNSUPPORTED",
                $"Tệp DXF có phiên bản cũ ({detectedHeaderVersion}, trước AutoCAD 2000 / AC1015). Hãy lưu lại DXF 2000 trở lên.",
                SourceId: path));
            return new DxfImportResult([], [], [], issues, detectedHeaderVersion, 0);
        }

        DxfDocument? doc;
        try
        {
            doc = DxfDocument.Load(path);
        }
        catch (Exception ex) when (ex.GetType().Name.Contains("DxfVersion", StringComparison.OrdinalIgnoreCase))
        {
            issues.Add(new Issue(Severity.Error, "DXF_VERSION_UNSUPPORTED",
                $"Phiên bản DXF không được hỗ trợ ({detectedHeaderVersion ?? "không rõ"}). Hãy lưu lại DXF 2000 trở lên.",
                SourceId: path));
            return new DxfImportResult([], [], [], issues, detectedHeaderVersion ?? string.Empty, 0);
        }
        catch (Exception ex)
        {
            issues.Add(new Issue(Severity.Error, "DXF_LOAD_ERROR",
                $"Không thể đọc tệp DXF '{Path.GetFileName(path)}': {ex.Message}",
                SourceId: path));
            return new DxfImportResult([], [], [], issues, detectedHeaderVersion ?? string.Empty, 0);
        }

        if (doc is null)
        {
            issues.Add(new Issue(Severity.Error, "DXF_LOAD_ERROR",
                $"Không thể đọc tệp DXF '{Path.GetFileName(path)}' (tài liệu rỗng).",
                SourceId: path));
            return new DxfImportResult([], [], [], issues, detectedHeaderVersion ?? string.Empty, 0);
        }

        string dxfVersion = ToAcadVerCode(doc.DrawingVariables.AcadVer);
        int insUnits = (int)doc.DrawingVariables.InsUnits;

        if (doc.DrawingVariables.InsUnits != DrawingUnits.Millimeters)
        {
            issues.Add(new Issue(Severity.Error, "DXF_INVALID_UNITS",
                $"Đơn vị bản vẽ ($INSUNITS={insUnits}, {doc.DrawingVariables.InsUnits}) không phải milimet (4 = mm). Không tự quy đổi; hãy chuyển bản vẽ sang mm trước khi nạp.",
                SourceId: path));
        }

        var ignoreLayers = options.IgnoreLayers ?? DefaultIgnoreLayers;
        double chainTol = options.ChainTol > 0 ? options.ChainTol : Tol.Chain;

        var rawSegmentsByLayer = new Dictionary<string, List<Segment>>(StringComparer.Ordinal);
        var directContours = new List<Contour>();
        var circles = new List<CircleFeature>();
        int contourCounter = 0;
        int circleCounter = 0;

        foreach (var entity in doc.Entities.All)
        {
            ProcessEntity(
                entity,
                DxfGeometryHelper.Transform2D.Identity,
                inheritedLayer: null,
                ignoreLayers,
                rawSegmentsByLayer,
                directContours,
                circles,
                texts,
                issues,
                ref contourCounter,
                ref circleCounter,
                depth: 0);
        }

        var allContours = new List<Contour>(directContours);
        foreach (var (layer, segs) in rawSegmentsByLayer)
        {
            var chained = SegmentChainer.Chain(segs, layer, chainTol, ref contourCounter, ref circleCounter);
            allContours.AddRange(chained.Contours);
            circles.AddRange(chained.MergedCircles);
        }

        IReadOnlyList<Contour> finalContours = allContours;
        IReadOnlyList<CircleFeature> finalCircles = circles;

        if (options.ClipToOutline91)
        {
            (finalContours, finalCircles) = Outline91Filter.Filter(allContours, circles, issues);
        }

        // Báo cảnh báo cho chuỗi hở còn lại sau khi lọc (vẫn giữ IsClosed=false để T04 xử lý BẪY 2)
        foreach (var c in finalContours)
        {
            if (!c.IsClosed)
            {
                var at = c.Segments.Count > 0 ? c.Segments[0].Start : (Point2D?)null;
                issues.Add(new Issue(
                    Severity.Warning,
                    "OPEN_CHAIN",
                    $"Chuỗi nét trên layer '{c.Layer}' không khép kín (khe hở > {chainTol:0.###} mm).",
                    At: at,
                    SourceId: c.Id));
            }
        }

        return new DxfImportResult(finalContours, finalCircles, texts, issues, dxfVersion, insUnits);
    }

    private void ProcessEntity(
        EntityObject entity,
        DxfGeometryHelper.Transform2D xform,
        string? inheritedLayer,
        IReadOnlySet<string> ignoreLayers,
        Dictionary<string, List<Segment>> rawSegmentsByLayer,
        List<Contour> directContours,
        List<CircleFeature> circles,
        List<string> texts,
        List<Issue> issues,
        ref int contourCounter,
        ref int circleCounter,
        int depth)
    {
        if (depth > 32)
        {
            issues.Add(new Issue(Severity.Warning, "DXF_INSERT_DEPTH",
                "Phát hiện lồng block INSERT quá sâu (>32 cấp), đã dừng bùng nổ đệ quy."));
            return;
        }

        string entityLayer = entity.Layer?.Name ?? "0";
        string effectiveLayer = (string.Equals(entityLayer, "0", StringComparison.Ordinal) && inheritedLayer is not null)
            ? inheritedLayer
            : entityLayer;

        // Luôn thu TEXT / MTEXT (kể cả trên layer bị bỏ qua) để T04 tìm kích thước "220x160x5.0"
        if (entity is Text textEntity)
        {
            if (!string.IsNullOrWhiteSpace(textEntity.Value))
            {
                texts.Add(textEntity.Value.Trim());
            }

            return;
        }

        if (entity is MText mtextEntity)
        {
            string plain = mtextEntity.PlainText();
            if (!string.IsNullOrWhiteSpace(plain))
            {
                texts.Add(plain.Trim());
            }

            return;
        }

        // INSERT phải bùng nổ ngay cả khi nằm trên layer 0 (vì các thực thể bên trong có thể ở layer gia công)
        if (entity is Insert insert)
        {
            var localXform = DxfGeometryHelper.Transform2D.FromInsert(
                new Point2D(insert.Position.X, insert.Position.Y),
                insert.Rotation,
                insert.Scale.X,
                insert.Scale.Y);
            var combined = DxfGeometryHelper.Transform2D.Multiply(xform, localXform);

            if (insert.Block is not null)
            {
                foreach (var child in insert.Block.Entities)
                {
                    ProcessEntity(
                        child,
                        combined,
                        effectiveLayer,
                        ignoreLayers,
                        rawSegmentsByLayer,
                        directContours,
                        circles,
                        texts,
                        issues,
                        ref contourCounter,
                        ref circleCounter,
                        depth + 1);
                }
            }

            return;
        }

        if (ignoreLayers.Contains(effectiveLayer))
        {
            return;
        }

        switch (entity)
        {
            case Line line:
            {
                var seg = new Segment(
                    SegmentKind.Line,
                    new Point2D(line.StartPoint.X, line.StartPoint.Y),
                    new Point2D(line.EndPoint.X, line.EndPoint.Y));
                AddTransformedSegments(rawSegmentsByLayer, effectiveLayer, DxfGeometryHelper.TransformSegment(seg, xform));
                break;
            }

            case Arc arc:
            {
                double startRad = arc.StartAngle * Math.PI / 180.0;
                double endRad = arc.EndAngle * Math.PI / 180.0;
                var center = new Point2D(arc.Center.X, arc.Center.Y);
                var start = new Point2D(center.X + arc.Radius * Math.Cos(startRad), center.Y + arc.Radius * Math.Sin(startRad));
                var end = new Point2D(center.X + arc.Radius * Math.Cos(endRad), center.Y + arc.Radius * Math.Sin(endRad));
                var segs = DxfGeometryHelper.CreateArcSegments(start, end, center, ccw: true);
                foreach (var s in segs)
                {
                    AddTransformedSegments(rawSegmentsByLayer, effectiveLayer, DxfGeometryHelper.TransformSegment(s, xform));
                }

                break;
            }

            case Circle circle:
            {
                if (xform.IsUniformScale)
                {
                    var center = xform.Apply(new Point2D(circle.Center.X, circle.Center.Y));
                    double radius = circle.Radius * xform.UniformScaleFactor;
                    if (radius > Tol.Eps)
                    {
                        circleCounter++;
                        circles.Add(new CircleFeature($"CIR_{circleCounter}", center, radius, effectiveLayer));
                    }
                }
                else
                {
                    var poly = circle.ToPolyline2D(72);
                    ProcessPolyline2D(poly, xform, effectiveLayer, rawSegmentsByLayer, directContours, ref contourCounter);
                    issues.Add(new Issue(Severity.Warning, "DXF_APPROX",
                        $"Đường tròn trên layer '{effectiveLayer}' có tỷ lệ scale không đều đã được xấp xỉ đa giác.",
                        At: xform.Apply(new Point2D(circle.Center.X, circle.Center.Y))));
                }

                break;
            }

            case Polyline2D poly2d:
                ProcessPolyline2D(poly2d, xform, effectiveLayer, rawSegmentsByLayer, directContours, ref contourCounter);
                break;

            case Polyline3D poly3d:
                ProcessPolyline3D(poly3d, xform, effectiveLayer, rawSegmentsByLayer, directContours, ref contourCounter);
                break;

            case Ellipse ellipse:
            {
                var pts2d = SampleEllipse(ellipse, xform);
                EmitApproximatedCurve(pts2d, ellipse.IsFullEllipse, effectiveLayer, rawSegmentsByLayer, directContours, issues, ref contourCounter, "Ellipse");
                break;
            }

            case Spline spline:
            {
                var pts2d = SampleSpline(spline, xform);
                EmitApproximatedCurve(pts2d, spline.IsClosed, effectiveLayer, rawSegmentsByLayer, directContours, issues, ref contourCounter, "Spline");
                break;
            }
        }
    }

    private static void ProcessPolyline2D(
        Polyline2D poly,
        DxfGeometryHelper.Transform2D xform,
        string layer,
        Dictionary<string, List<Segment>> rawSegmentsByLayer,
        List<Contour> directContours,
        ref int contourCounter)
    {
        var verts = poly.Vertexes;
        if (verts.Count < 2)
        {
            return;
        }

        var segments = new List<Segment>();
        int edgeCount = poly.IsClosed ? verts.Count : verts.Count - 1;
        for (int i = 0; i < edgeCount; i++)
        {
            var v0 = verts[i];
            var v1 = verts[(i + 1) % verts.Count];
            var p0 = new Point2D(v0.Position.X, v0.Position.Y);
            var p1 = new Point2D(v1.Position.X, v1.Position.Y);

            foreach (var rawSeg in DxfGeometryHelper.FromBulge(p0, p1, v0.Bulge))
            {
                segments.AddRange(DxfGeometryHelper.TransformSegment(rawSeg, xform));
            }
        }

        if (segments.Count == 0)
        {
            return;
        }

        if (poly.IsClosed || DxfGeometryHelper.Distance(segments[0].Start, segments[^1].End) <= Tol.Chain)
        {
            contourCounter++;
            directContours.Add(new Contour($"CTR_{contourCounter}", segments, IsClosed: true, layer));
        }
        else
        {
            AddTransformedSegments(rawSegmentsByLayer, layer, segments);
        }
    }

    private static void ProcessPolyline3D(
        Polyline3D poly,
        DxfGeometryHelper.Transform2D xform,
        string layer,
        Dictionary<string, List<Segment>> rawSegmentsByLayer,
        List<Contour> directContours,
        ref int contourCounter)
    {
        var verts = poly.Vertexes;
        if (verts.Count < 2)
        {
            return;
        }

        var segments = new List<Segment>();
        int edgeCount = poly.IsClosed ? verts.Count : verts.Count - 1;
        for (int i = 0; i < edgeCount; i++)
        {
            var p0 = xform.Apply(new Point2D(verts[i].X, verts[i].Y));
            var p1 = xform.Apply(new Point2D(verts[(i + 1) % verts.Count].X, verts[(i + 1) % verts.Count].Y));
            if (DxfGeometryHelper.Distance(p0, p1) > Tol.Eps)
            {
                segments.Add(new Segment(SegmentKind.Line, p0, p1));
            }
        }

        if (segments.Count == 0)
        {
            return;
        }

        if (poly.IsClosed || DxfGeometryHelper.Distance(segments[0].Start, segments[^1].End) <= Tol.Chain)
        {
            contourCounter++;
            directContours.Add(new Contour($"CTR_{contourCounter}", segments, IsClosed: true, layer));
        }
        else
        {
            AddTransformedSegments(rawSegmentsByLayer, layer, segments);
        }
    }

    private void EmitApproximatedCurve(
        List<Point2D> points,
        bool isClosed,
        string layer,
        Dictionary<string, List<Segment>> rawSegmentsByLayer,
        List<Contour> directContours,
        List<Issue> issues,
        ref int contourCounter,
        string entityKind)
    {
        if (points.Count < 2)
        {
            return;
        }

        issues.Add(new Issue(
            Severity.Warning,
            "DXF_APPROX",
            $"Đối tượng {entityKind} trên layer '{layer}' đã được xấp xỉ thành {points.Count} điểm (dung sai {Tol.ArcFit:0.###} mm).",
            At: points[0]));

        if (_arcFitter is not null)
        {
            var fitted = _arcFitter(points, Tol.ArcFit, layer);
            if (fitted.IsClosed)
            {
                directContours.Add(fitted);
            }
            else
            {
                AddTransformedSegments(rawSegmentsByLayer, layer, fitted.Segments);
            }

            return;
        }

        var segments = new List<Segment>(points.Count);
        for (int i = 0; i < points.Count - 1; i++)
        {
            if (DxfGeometryHelper.Distance(points[i], points[i + 1]) > Tol.Eps)
            {
                segments.Add(new Segment(SegmentKind.Line, points[i], points[i + 1]));
            }
        }

        if (isClosed && DxfGeometryHelper.Distance(points[^1], points[0]) > Tol.Eps)
        {
            segments.Add(new Segment(SegmentKind.Line, points[^1], points[0]));
        }

        if (segments.Count == 0)
        {
            return;
        }

        if (isClosed)
        {
            contourCounter++;
            directContours.Add(new Contour($"CTR_{contourCounter}", segments, IsClosed: true, layer));
        }
        else
        {
            AddTransformedSegments(rawSegmentsByLayer, layer, segments);
        }
    }

    private static List<Point2D> SampleEllipse(Ellipse ellipse, DxfGeometryHelper.Transform2D xform)
    {
        int precision = Math.Clamp((int)Math.Ceiling(Math.Max(ellipse.MajorAxis, ellipse.MinorAxis) * 2.0), 36, 360);
        var verts = ellipse.PolygonalVertexes(precision);
        var pts = new List<Point2D>(verts.Count);
        double rotRad = ellipse.Rotation * Math.PI / 180.0;
        double cos = Math.Cos(rotRad);
        double sin = Math.Sin(rotRad);

        foreach (var v in verts)
        {
            // PolygonalVertexes trả về tọa độ tương đối quanh tâm elip (OCS)
            double x = ellipse.Center.X + v.X * cos - v.Y * sin;
            double y = ellipse.Center.Y + v.X * sin + v.Y * cos;
            pts.Add(xform.Apply(new Point2D(x, y)));
        }

        return pts;
    }

    private static List<Point2D> SampleSpline(Spline spline, DxfGeometryHelper.Transform2D xform)
    {
        int precision = Math.Clamp(spline.ControlPoints.Length * 16, 32, 400);
        var verts = spline.PolygonalVertexes(precision);
        var pts = new List<Point2D>(verts.Count);
        foreach (var v in verts)
        {
            pts.Add(xform.Apply(new Point2D(v.X, v.Y)));
        }

        return pts;
    }

    private static void AddTransformedSegments(
        Dictionary<string, List<Segment>> dict,
        string layer,
        IReadOnlyList<Segment> segs)
    {
        if (segs.Count == 0)
        {
            return;
        }

        if (!dict.TryGetValue(layer, out var list))
        {
            list = new List<Segment>();
            dict[layer] = list;
        }

        list.AddRange(segs);
    }

    private static string? TryDetectAcadVer(string path)
    {
        try
        {
            using var reader = new StreamReader(path, Encoding.UTF8, detectEncodingFromByteOrderMarks: true);
            for (int i = 0; i < 400 && !reader.EndOfStream; i++)
            {
                string? line = reader.ReadLine()?.Trim();
                if (string.Equals(line, "$ACADVER", StringComparison.OrdinalIgnoreCase))
                {
                    // Group code 1 followed by version value (e.g. AC1009, AC1015, AC1027)
                    _ = reader.ReadLine();
                    return reader.ReadLine()?.Trim();
                }
            }
        }
        catch
        {
            // Để netDxf xử lý nếu không đọc được header text (ví dụ binary DXF)
        }

        return null;
    }

    private static bool IsPreAutoCad2000(string acadVer)
    {
        if (acadVer.Length >= 6 &&
            acadVer.StartsWith("AC", StringComparison.OrdinalIgnoreCase) &&
            int.TryParse(acadVer.AsSpan(2, 4), out int code))
        {
            return code < 1015;
        }

        return false;
    }

    private static string ToAcadVerCode(DxfVersion version) => version switch
    {
        DxfVersion.AutoCad2000 => "AC1015",
        DxfVersion.AutoCad2004 => "AC1018",
        DxfVersion.AutoCad2007 => "AC1021",
        DxfVersion.AutoCad2010 => "AC1024",
        DxfVersion.AutoCad2013 => "AC1027",
        DxfVersion.AutoCad2018 => "AC1032",
        _ => version.ToString(),
    };
}
