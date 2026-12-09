using Clipper2Lib;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.Kernel;

/// <summary>
/// Kernel hình học 2D dựa trên Clipper2 2.0.0 (T06):
/// - Dùng scale 10000 (0.1 µm), JoinType.Round, EndType.Polygon, ArcTolerance = 0.002 mm.
/// - Bắt buộc dùng FillRule.EvenOdd cho dữ liệu đã chuẩn hóa chiều.
/// - Có lớp bảo vệ diện tích chống lỗi Clipper2 #1122 trên phép Difference:
///   kiểm tra |A(a) − A(a∩b) − A(kết quả)| ≤ 1e-6·A(a), sai tự động tính lại bằng Intersection với phần bù và ghi Warning "CLIPPER_AREA_GUARD".
/// - Khớp lại cung tròn (T02 ArcFitter.FitArcs) sau Offset/Boolean.
/// </summary>
public sealed class Clipper2Kernel : IGeometryKernel
{
    public const double Scale = 10000.0;
    private readonly double _maxArcRadius;
    private readonly bool _refitArcs;
    private readonly List<Issue> _lastIssues = [];

    public Clipper2Kernel(double maxArcRadius = 5000.0, bool refitArcs = true)
    {
        _maxArcRadius = maxArcRadius;
        _refitArcs = refitArcs;
    }

    public IReadOnlyList<Issue> LastIssues => _lastIssues;

    public IReadOnlyList<Region> BuildRegions(IReadOnlyList<Contour> closed)
    {
        var paths = new Paths64();
        string layer = closed.FirstOrDefault()?.Layer ?? string.Empty;

        foreach (var c in closed)
        {
            if (!c.IsClosed || c.Segments.Count == 0)
            {
                continue;
            }

            var path = ContourToPath64(c, forceOrientation: null);
            if (path.Count >= 3)
            {
                paths.Add(path);
            }
        }

        if (paths.Count == 0)
        {
            return [];
        }

        var tree = new PolyTree64();
        var clipper = new Clipper64();
        clipper.AddSubject(paths);
        clipper.Execute(ClipType.Union, FillRule.EvenOdd, tree);
        return PolyTreeToRegions(tree, layer);
    }

    public IReadOnlyList<Region> Offset(IReadOnlyList<Region> regions, double delta)
    {
        if (regions.Count == 0)
        {
            return [];
        }

        if (Math.Abs(delta) <= Tol.Eps)
        {
            return regions;
        }

        string layer = regions[0].Outer.Layer;
        var inputPaths = RegionsToPaths64(regions);
        if (inputPaths.Count == 0)
        {
            return [];
        }

        var co = new ClipperOffset(miterLimit: 2.0, arcTolerance: Tol.Flatten * Scale);
        co.AddPaths(inputPaths, JoinType.Round, EndType.Polygon);

        var inflated = new Paths64();
        co.Execute(delta * Scale, inflated);
        if (inflated.Count == 0)
        {
            return [];
        }

        var tree = new PolyTree64();
        var clipper = new Clipper64();
        clipper.AddSubject(inflated);
        clipper.Execute(ClipType.Union, FillRule.EvenOdd, tree);
        return PolyTreeToRegions(tree, layer);
    }

    public IReadOnlyList<Region> Boolean(BoolOp op, IReadOnlyList<Region> a, IReadOnlyList<Region> b)
    {
        _lastIssues.Clear();
        return Boolean(op, a, b, _lastIssues);
    }

    public IReadOnlyList<Region> Boolean(BoolOp op, IReadOnlyList<Region> a, IReadOnlyList<Region> b, List<Issue> issues)
    {
        string layer = a.FirstOrDefault()?.Outer.Layer ?? b.FirstOrDefault()?.Outer.Layer ?? string.Empty;
        var pathsA = RegionsToPaths64(a);
        var pathsB = RegionsToPaths64(b);

        if (op == BoolOp.Difference)
        {
            return ExecuteDifferenceWithGuard(pathsA, pathsB, layer, issues);
        }

        var clipType = op switch
        {
            BoolOp.Union => ClipType.Union,
            BoolOp.Intersection => ClipType.Intersection,
            BoolOp.Xor => ClipType.Xor,
            _ => ClipType.Union,
        };

        var tree = new PolyTree64();
        var clipper = new Clipper64();
        clipper.AddSubject(pathsA);
        if (pathsB.Count > 0)
        {
            clipper.AddClip(pathsB);
        }

        clipper.Execute(clipType, FillRule.EvenOdd, tree);
        return PolyTreeToRegions(tree, layer);
    }

    /// <summary>
    /// Kiểm tra và bảo vệ phép Difference trên Paths64 thô chống lỗi Clipper2 #1122.
    /// Có thể gọi trực tiếp trong test tái hiện ca #1122.
    /// </summary>
    public Paths64 ExecuteRawDifferenceWithGuard(
        Paths64 subject,
        Paths64 clip,
        FillRule initialFillRule,
        List<Issue> issues)
    {
        double areaA = Math.Abs(Clipper.Area(subject));
        if (areaA <= 1e-6 || clip.Count == 0)
        {
            return subject;
        }

        var diff = new Paths64();
        var cDiff = new Clipper64();
        cDiff.AddSubject(subject);
        cDiff.AddClip(clip);
        cDiff.Execute(ClipType.Difference, initialFillRule, diff);

        var inter = new Paths64();
        var cInter = new Clipper64();
        cInter.AddSubject(subject);
        cInter.AddClip(clip);
        cInter.Execute(ClipType.Intersection, FillRule.EvenOdd, inter);

        double areaInter = Math.Abs(Clipper.Area(inter));
        double areaRes = Math.Abs(Clipper.Area(diff));
        double tolArea = Math.Max(1e-6 * areaA, 1.0);

        if (Math.Abs(areaA - areaInter - areaRes) <= tolArea)
        {
            return diff;
        }

        // Fallback an toàn chống lỗi #1122: tính phần bù (bigBBox - clip) rồi giao với subject
        var bounds = Clipper.GetBounds(subject);
        var clipBounds = Clipper.GetBounds(clip);
        long pad = Math.Max(100000L, Math.Max(bounds.Width, bounds.Height));
        long minX = Math.Min(bounds.left, clipBounds.left) - pad;
        long minY = Math.Min(bounds.top, clipBounds.top) - pad;
        long maxX = Math.Max(bounds.right, clipBounds.right) + pad;
        long maxY = Math.Max(bounds.bottom, clipBounds.bottom) + pad;

        var bigBox = new Paths64
        {
            new Path64
            {
                new Point64(minX, minY),
                new Point64(maxX, minY),
                new Point64(maxX, maxY),
                new Point64(minX, maxY),
            },
        };

        var complement = new Paths64();
        var cComp = new Clipper64();
        cComp.AddSubject(bigBox);
        cComp.AddClip(clip);
        cComp.Execute(ClipType.Difference, FillRule.EvenOdd, complement);

        var fallback = new Paths64();
        var cFall = new Clipper64();
        cFall.AddSubject(subject);
        cFall.AddClip(complement);
        cFall.Execute(ClipType.Intersection, FillRule.EvenOdd, fallback);

        issues.Add(new Issue(
            Severity.Warning,
            "CLIPPER_AREA_GUARD",
            $"Phát hiện sai lệch diện tích ở phép trừ Boolean Clipper2 (kỳ vọng {(areaA - areaInter) / (Scale * Scale):0.###} mm², nhận {areaRes / (Scale * Scale):0.###} mm²); đã tự tính lại bằng phép giao phần bù."));

        return fallback;
    }

    public IReadOnlyList<IReadOnlyList<Point2D>> ClipOpen(
        IReadOnlyList<IReadOnlyList<Point2D>> lines,
        IReadOnlyList<Region> inside)
    {
        if (lines.Count == 0 || inside.Count == 0)
        {
            return [];
        }

        var openSubject = new Paths64();
        foreach (var line in lines)
        {
            if (line.Count < 2)
            {
                continue;
            }

            var path = new Path64(line.Count);
            foreach (var p in line)
            {
                path.Add(ToPoint64(p));
            }

            openSubject.Add(path);
        }

        if (openSubject.Count == 0)
        {
            return [];
        }

        var clipPaths = RegionsToPaths64(inside);
        var closedSol = new Paths64();
        var openSol = new Paths64();

        var clipper = new Clipper64();
        clipper.AddOpenSubject(openSubject);
        clipper.AddClip(clipPaths);
        clipper.Execute(ClipType.Intersection, FillRule.EvenOdd, closedSol, openSol);

        var result = new List<IReadOnlyList<Point2D>>(openSol.Count);
        foreach (var path in openSol)
        {
            var pts = new List<Point2D>(path.Count);
            foreach (var pt in path)
            {
                pts.Add(FromPoint64(pt));
            }

            result.Add(pts);
        }

        return result;
    }

    public double Area(IReadOnlyList<Region> regions)
    {
        double total = 0.0;
        foreach (var r in regions)
        {
            total += Math.Abs(GeometryOps.SignedArea(r.Outer));
            foreach (var island in r.Islands)
            {
                total -= Math.Abs(GeometryOps.SignedArea(island));
            }
        }

        return Math.Max(0.0, total);
    }

    private IReadOnlyList<Region> ExecuteDifferenceWithGuard(
        Paths64 pathsA,
        Paths64 pathsB,
        string layer,
        List<Issue> issues)
    {
        var guarded = ExecuteRawDifferenceWithGuard(pathsA, pathsB, FillRule.EvenOdd, issues);
        if (guarded.Count == 0)
        {
            return [];
        }

        var tree = new PolyTree64();
        var c = new Clipper64();
        c.AddSubject(guarded);
        c.Execute(ClipType.Union, FillRule.EvenOdd, tree);
        return PolyTreeToRegions(tree, layer);
    }

    private IReadOnlyList<Region> PolyTreeToRegions(PolyTree64 tree, string layer)
    {
        var regions = new List<Region>();
        int idx = 0;

        void Visit(PolyPath64 node)
        {
            for (int i = 0; i < node.Count; i++)
            {
                var child = node[i];
                if (!child.IsHole && child.Polygon is { Count: >= 3 })
                {
                    var outer = Path64ToContour(child.Polygon, $"REG_{++idx}", layer, wantCcw: true);
                    var islands = new List<Contour>();

                    for (int j = 0; j < child.Count; j++)
                    {
                        var hole = child[j];
                        if (hole.IsHole && hole.Polygon is { Count: >= 3 })
                        {
                            islands.Add(Path64ToContour(hole.Polygon, $"ISL_{++idx}", layer, wantCcw: false));
                            // Đệ quy xử lý đảo nằm bên trong đảo (nếu có)
                            Visit(hole);
                        }
                    }

                    regions.Add(new Region(outer, islands));
                }
            }
        }

        Visit(tree);
        return regions;
    }

    private Contour Path64ToContour(Path64 path, string id, string layer, bool wantCcw)
    {
        var pts = new List<Point2D>(path.Count);
        foreach (var pt in path)
        {
            pts.Add(FromPoint64(pt));
        }

        bool isPositive = Clipper.IsPositive(path);
        if (isPositive != wantCcw)
        {
            pts.Reverse();
        }

        if (_refitArcs && pts.Count >= 4)
        {
            var fitted = ArcFitter.FitArcs(pts, Tol.ArcFit, _maxArcRadius, isClosed: true, layer: layer, id: id);
            if (fitted.Segments.Count > 0)
            {
                return GeometryOps.EnsureOrientation(fitted, wantCcw);
            }
        }

        var segs = new List<Segment>(pts.Count);
        for (int i = 0; i < pts.Count; i++)
        {
            var a = pts[i];
            var b = pts[(i + 1) % pts.Count];
            if (GeometryOps.Distance(a, b) > Tol.Eps)
            {
                segs.Add(new Segment(SegmentKind.Line, a, b));
            }
        }

        return new Contour(id, segs, IsClosed: true, layer);
    }

    private static Paths64 RegionsToPaths64(IReadOnlyList<Region> regions)
    {
        var paths = new Paths64();
        foreach (var r in regions)
        {
            var outer = ContourToPath64(r.Outer, forceOrientation: true);
            if (outer.Count >= 3)
            {
                paths.Add(outer);
            }

            foreach (var island in r.Islands)
            {
                var hole = ContourToPath64(island, forceOrientation: false);
                if (hole.Count >= 3)
                {
                    paths.Add(hole);
                }
            }
        }

        return paths;
    }

    private static Path64 ContourToPath64(Contour contour, bool? forceOrientation)
    {
        var pts = GeometryOps.Flatten(contour, Tol.Flatten);
        var path = new Path64(pts.Count);
        foreach (var p in pts)
        {
            var pt64 = ToPoint64(p);
            if (path.Count == 0 || path[^1] != pt64)
            {
                path.Add(pt64);
            }
        }

        if (path.Count > 1 && path[^1] == path[0])
        {
            path.RemoveAt(path.Count - 1);
        }

        if (forceOrientation is { } wantPositive && path.Count >= 3)
        {
            if (Clipper.IsPositive(path) != wantPositive)
            {
                path.Reverse();
            }
        }

        return path;
    }

    private static Point64 ToPoint64(Point2D p) =>
        new((long)Math.Round(p.X * Scale), (long)Math.Round(p.Y * Scale));

    private static Point2D FromPoint64(Point64 p) =>
        new(p.X / Scale, p.Y / Scale);
}
