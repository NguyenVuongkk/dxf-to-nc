using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.Dxf;

/// <summary>
/// Lọc hình học theo đường bao chi tiết layer "91" (loại bỏ chú giải/bảng màu nằm ngoài vùng 91 — BẪY 1).
/// </summary>
internal static class Outline91Filter
{
    public const string OutlineLayer = "91";

    public static (IReadOnlyList<Contour> KeptContours, IReadOnlyList<CircleFeature> KeptCircles) Filter(
        IReadOnlyList<Contour> contours,
        IReadOnlyList<CircleFeature> circles,
        List<Issue> issues)
    {
        var outlines91 = contours
            .Where(c => string.Equals(c.Layer, OutlineLayer, StringComparison.OrdinalIgnoreCase) && c.IsClosed)
            .ToList();

        if (outlines91.Count == 0)
        {
            issues.Add(new Issue(
                Severity.Error,
                "OUTLINE_91_MISSING",
                "Không tìm thấy đường bao kín trên layer '91'. Không thể xác định vùng chi tiết để lọc chú giải."));
            return (contours, circles);
        }

        if (outlines91.Count > 1)
        {
            issues.Add(new Issue(
                Severity.Error,
                "OUTLINE_91_MULTIPLE",
                $"Tìm thấy {outlines91.Count} đường bao kín trên layer '91' (yêu cầu đúng 1 đường bao chi tiết)."));
            return (contours, circles);
        }

        var outline = outlines91[0];
        var outlinePoly = DxfGeometryHelper.FlattenContour(outline, Tol.Flatten);
        var (oMin, oMax) = DxfGeometryHelper.ComputeBBox(outlinePoly);

        var keptContours = new List<Contour>();
        foreach (var c in contours)
        {
            if (ReferenceEquals(c, outline))
            {
                keptContours.Add(c);
                continue;
            }

            if (ContourOverlapsOutline(c, outlinePoly, oMin, oMax))
            {
                keptContours.Add(c);
            }
            else
            {
                var pt = c.Segments.Count > 0 ? c.Segments[0].Start : (Point2D?)null;
                issues.Add(new Issue(
                    Severity.Info,
                    "LEGEND_FILTERED",
                    $"Đã loại bỏ đối tượng ngoài đường bao 91 trên layer '{c.Layer}' (nghi chú giải/bảng màu).",
                    At: pt,
                    SourceId: c.Id));
            }
        }

        var keptCircles = new List<CircleFeature>();
        foreach (var cir in circles)
        {
            if (CircleOverlapsOutline(cir, outlinePoly, oMin, oMax))
            {
                keptCircles.Add(cir);
            }
            else
            {
                issues.Add(new Issue(
                    Severity.Info,
                    "LEGEND_FILTERED",
                    $"Đã loại bỏ đường tròn Ø{cir.Radius * 2:0.##} nằm ngoài đường bao 91 trên layer '{cir.Layer}'.",
                    At: cir.Center,
                    SourceId: cir.Id));
            }
        }

        return (keptContours, keptCircles);
    }

    private static bool ContourOverlapsOutline(
        Contour contour,
        IReadOnlyList<Point2D> outlinePoly,
        Point2D oMin,
        Point2D oMax)
    {
        var pts = DxfGeometryHelper.FlattenContour(contour, Math.Max(Tol.Flatten * 5, 0.05));
        if (pts.Count == 0)
        {
            return false;
        }

        var (cMin, cMax) = DxfGeometryHelper.ComputeBBox(pts);
        if (cMax.X < oMin.X - 1e-3 || cMin.X > oMax.X + 1e-3 ||
            cMax.Y < oMin.Y - 1e-3 || cMin.Y > oMax.Y + 1e-3)
        {
            return false;
        }

        foreach (var p in pts)
        {
            if (DxfGeometryHelper.PointInOrOnPolygon(p, outlinePoly, boundaryTol: 0.02))
            {
                return true;
            }
        }

        // Kiểm tra cắt cạnh biên (trường hợp đoạn chạy xuyên qua vùng 91 nhưng hai đầu thò ra ngoài — BẪY 2)
        for (int i = 0; i < pts.Count - 1; i++)
        {
            for (int j = 0, k = outlinePoly.Count - 1; j < outlinePoly.Count; k = j++)
            {
                if (DxfGeometryHelper.SegmentsIntersect(pts[i], pts[i + 1], outlinePoly[k], outlinePoly[j]))
                {
                    return true;
                }
            }
        }

        return false;
    }

    private static bool CircleOverlapsOutline(
        CircleFeature circle,
        IReadOnlyList<Point2D> outlinePoly,
        Point2D oMin,
        Point2D oMax)
    {
        if (circle.Center.X + circle.Radius < oMin.X - 1e-3 ||
            circle.Center.X - circle.Radius > oMax.X + 1e-3 ||
            circle.Center.Y + circle.Radius < oMin.Y - 1e-3 ||
            circle.Center.Y - circle.Radius > oMax.Y + 1e-3)
        {
            return false;
        }

        if (DxfGeometryHelper.PointInOrOnPolygon(circle.Center, outlinePoly, boundaryTol: circle.Radius + 0.02))
        {
            return true;
        }

        // Kiểm tra tâm đường tròn có cách bất kỳ cạnh biên 91 <= R hay không
        for (int j = 0, k = outlinePoly.Count - 1; j < outlinePoly.Count; k = j++)
        {
            if (DxfGeometryHelper.PointToSegmentDistance(circle.Center, outlinePoly[k], outlinePoly[j]) <= circle.Radius + 0.02)
            {
                return true;
            }
        }

        return false;
    }
}
