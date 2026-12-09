using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using netDxf;
using netDxf.Entities;

namespace KtdCam.Dxf;

/// <summary>Đọc file DXF (Line, Arc, Circle, Polyline2D) thành DxfImportResult.</summary>
public sealed class DxfImporter : IDxfImporter
{
    public DxfImportResult Import(string path, DxfImportOptions options)
    {
        var issues = new List<Issue>();
        var doc = DxfDocument.Load(path);
        if (doc == null)
        {
            issues.Add(new Issue(Severity.Error, "DXF_LOAD_FAILED", $"Không đọc được file DXF: {path}"));
            return new DxfImportResult(Array.Empty<Contour>(), Array.Empty<CircleFeature>(), Array.Empty<string>(), issues, "", 0);
        }

        var contours = new List<Contour>();
        var circles = new List<CircleFeature>();
        var texts = new List<string>();
        int cid = 0, cirId = 0;

        bool Ignored(string? layer) =>
            string.IsNullOrWhiteSpace(layer) || options.IgnoreLayers.Contains(layer);

        foreach (var c in doc.Entities.Circles)
        {
            if (Ignored(c.Layer?.Name)) continue;
            circles.Add(new CircleFeature($"C{++cirId}", new Point2D(c.Center.X, c.Center.Y), c.Radius, c.Layer!.Name));
        }

        foreach (var poly in doc.Entities.Polylines2D)
        {
            if (Ignored(poly.Layer?.Name)) continue;
            var segs = PolylineToSegments(poly);
            if (segs.Count > 0)
                contours.Add(new Contour($"G{++cid}", segs, poly.IsClosed, poly.Layer!.Name));
        }

        // Gom Line và Arc rời theo Layer rồi nối chuỗi (chaining)
        var looseByLayer = new Dictionary<string, List<Segment>>(StringComparer.OrdinalIgnoreCase);
        void AddLoose(string layer, Segment s)
        {
            if (!looseByLayer.TryGetValue(layer, out var list))
                looseByLayer[layer] = list = new List<Segment>();
            list.Add(s);
        }

        foreach (var l in doc.Entities.Lines)
        {
            if (Ignored(l.Layer?.Name)) continue;
            var a = new Point2D(l.StartPoint.X, l.StartPoint.Y);
            var b = new Point2D(l.EndPoint.X, l.EndPoint.Y);
            if (a != b) AddLoose(l.Layer!.Name, SegmentOps.Line(a, b));
        }

        foreach (var a in doc.Entities.Arcs)
        {
            if (Ignored(a.Layer?.Name)) continue;
            var center = new Point2D(a.Center.X, a.Center.Y);
            double sRad = a.StartAngle * Math.PI / 180.0;
            double eRad = a.EndAngle * Math.PI / 180.0;
            var p0 = new Point2D(center.X + a.Radius * Math.Cos(sRad), center.Y + a.Radius * Math.Sin(sRad));
            var p1 = new Point2D(center.X + a.Radius * Math.Cos(eRad), center.Y + a.Radius * Math.Sin(eRad));
            if (p0 != p1) AddLoose(a.Layer!.Name, SegmentOps.Arc(p0, p1, center, true));
        }

        foreach (var (layer, segs) in looseByLayer)
        {
            foreach (var chain in ChainSegments(segs, options.ChainTol))
            {
                bool closed = Dist(chain[0].Start, chain[^1].End) <= options.ChainTol;
                contours.Add(new Contour($"G{++cid}", chain, closed, layer));
            }
        }

        foreach (var t in doc.Entities.Texts)
            if (!string.IsNullOrWhiteSpace(t.Value)) texts.Add(t.Value);
        foreach (var mt in doc.Entities.MTexts)
            if (!string.IsNullOrWhiteSpace(mt.Value)) texts.Add(mt.Value);

        string ver = doc.DrawingVariables.AcadVer.ToString();
        int units = (int)doc.DrawingVariables.InsUnits;
        return new DxfImportResult(contours, circles, texts, issues, ver, units);
    }

    private static List<Segment> PolylineToSegments(Polyline2D poly)
    {
        var segs = new List<Segment>();
        var verts = poly.Vertexes;
        if (verts.Count < 2) return segs;
        int count = poly.IsClosed ? verts.Count : verts.Count - 1;
        for (int i = 0; i < count; i++)
        {
            var v0 = verts[i];
            var v1 = verts[(i + 1) % verts.Count];
            var p0 = new Point2D(v0.Position.X, v0.Position.Y);
            var p1 = new Point2D(v1.Position.X, v1.Position.Y);
            if (Dist(p0, p1) < 1e-7) continue;

            if (Math.Abs(v0.Bulge) < 1e-7)
            {
                segs.Add(SegmentOps.Line(p0, p1));
            }
            else
            {
                var (center, ccw) = BulgeToCenter(p0, p1, v0.Bulge);
                segs.Add(SegmentOps.Arc(p0, p1, center, ccw));
            }
        }
        return segs;
    }

    private static (Point2D Center, bool Ccw) BulgeToCenter(Point2D p0, Point2D p1, double bulge)
    {
        double dx = p1.X - p0.X, dy = p1.Y - p0.Y;
        double d = Math.Sqrt(dx * dx + dy * dy);
        double theta = 4.0 * Math.Atan(bulge);
        double r = d / (2.0 * Math.Sin(Math.Abs(theta) / 2.0));
        double h = Math.Sqrt(Math.Max(0, r * r - d * d / 4.0));
        double mx = (p0.X + p1.X) / 2.0, my = (p0.Y + p1.Y) / 2.0;
        double nx = -dy / d, ny = dx / d;
        // bulge > 0 là CCW; nếu |theta| > pi thì tâm nằm phía ngược lại
        double sign = bulge > 0 ? 1.0 : -1.0;
        if (Math.Abs(theta) > Math.PI) sign = -sign;
        return (new Point2D(mx + sign * h * nx, my + sign * h * ny), bulge > 0);
    }

    private static List<List<Segment>> ChainSegments(List<Segment> input, double tol)
    {
        var remaining = new List<Segment>(input);
        var chains = new List<List<Segment>>();
        while (remaining.Count > 0)
        {
            var chain = new List<Segment> { remaining[0] };
            remaining.RemoveAt(0);
            bool extended = true;
            while (extended)
            {
                extended = false;
                var tail = chain[^1].End;
                for (int i = 0; i < remaining.Count; i++)
                {
                    var s = remaining[i];
                    if (Dist(tail, s.Start) <= tol)
                    {
                        chain.Add(s);
                        remaining.RemoveAt(i);
                        extended = true;
                        break;
                    }
                    if (Dist(tail, s.End) <= tol)
                    {
                        chain.Add(Reverse(s));
                        remaining.RemoveAt(i);
                        extended = true;
                        break;
                    }
                }
            }
            chains.Add(chain);
        }
        return chains;
    }

    private static Segment Reverse(Segment s) =>
        s.Kind == SegmentKind.Line
            ? SegmentOps.Line(s.End, s.Start)
            : SegmentOps.Arc(s.End, s.Start, s.Center, !s.Ccw);

    private static double Dist(Point2D a, Point2D b) =>
        Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y));
}
