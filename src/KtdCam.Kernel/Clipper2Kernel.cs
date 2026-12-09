using Clipper2Lib;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.Kernel;

/// <summary>
/// IGeometryKernel dùng Clipper2 2.0.0 (Paths64, tỉ lệ 10 000 = 0.1 µm). Cung được làm phẳng (Tol.Flatten) trước khi tính
/// và khớp lại thành cung (FitArcs, Tol.ArcFit) sau mỗi phép. Luôn dùng FillRule.EvenOdd (tránh lỗi Difference+NonZero #1122)
/// và kiểm tra bảo toàn diện tích sau mỗi Difference.
/// </summary>
public sealed record BooleanResult(IReadOnlyList<Region> Regions, IReadOnlyList<Issue> Issues);

public class Clipper2Kernel : IGeometryKernel
{
    public const double Scale = 10000.0;
    public const double AreaGuardRelTol = 1e-6;

    /// <summary>Dung sai làm phẳng/cung offset trong kernel: mịn hơn Tol.Flatten để quỹ đạo lệch &lt; 0.0005 mm so với lý thuyết.</summary>
    public const double KernelFlatten = 0.0002;

    private readonly Action<Issue>? _issueSink;

    public Clipper2Kernel() { }

    /// <summary>
    /// <paramref name="issueSink"/> nhận cảnh báo (vd. CLIPPER_AREA_GUARD) khi gọi qua <see cref="IGeometryKernel.Boolean"/>.
    /// Kernel KHÔNG giữ trạng thái đổi được: an toàn dùng chung (singleton) giữa nhiều luồng; người gọi muốn Issue theo từng phép
    /// toán thì dùng <see cref="BooleanChecked"/>.
    /// </summary>
    public Clipper2Kernel(Action<Issue> issueSink) { _issueSink = issueSink; }

    // ------------------------------------------------------------------ chuyển đổi

    private static Path64 ToPath(Contour c)
    {
        var pts = ContourOps.Flatten(c, KernelFlatten);
        if (pts.Count > 1 && GeoMath.Dist(pts[0], pts[^1]) <= Tol.Chain) pts.RemoveAt(pts.Count - 1);
        var p = new Path64(pts.Count);
        foreach (var q in pts) p.Add(new Point64((long)Math.Round(q.X * Scale), (long)Math.Round(q.Y * Scale)));
        return p;
    }

    private static Path64 Orient(Path64 p, bool positive)
    {
        if (Clipper.IsPositive(p) != positive) p.Reverse();
        return p;
    }

    private static Paths64 RegionsToPaths(IReadOnlyList<Region> regions)
    {
        var res = new Paths64();
        foreach (var r in regions)
        {
            var o = ToPath(r.Outer);
            if (o.Count < 3) continue;
            res.Add(Orient(o, true));
            foreach (var isl in r.Islands)
            {
                var ip = ToPath(isl);
                if (ip.Count >= 3) res.Add(Orient(ip, false));
            }
        }
        return res;
    }

    private sealed class IdGen
    {
        public int N;
    }

    private static Contour ToContour(Path64 p, bool ccw, string id, string layer)
    {
        var pts = new List<Point2D>(p.Count + 1);
        foreach (var q in p) pts.Add(new Point2D(q.X / Scale, q.Y / Scale));
        pts.Add(pts[0]);
        var c = ArcFitting.FitArcs(pts, Tol.ArcFit, ArcFitting.DefaultMaxRadius, id, layer);
        if (!c.IsClosed) c = c with { IsClosed = true };
        if ((ContourOps.SignedArea(c) > 0) != ccw) c = ContourOps.Reverse(c);
        return c;
    }

    private static List<Region> FromTree(PolyTree64 tree, string layer)
    {
        var res = new List<Region>();
        var gen = new IdGen();
        foreach (var child in tree) Collect((PolyPath64)child, layer, gen, res);
        return res;
    }

    private static void Collect(PolyPath64 outerNode, string layer, IdGen gen, List<Region> res)
    {
        var outerPoly = outerNode.Polygon;
        if (outerPoly == null || outerPoly.Count < 3) return;
        int n = gen.N++;
        var outer = ToContour(outerPoly, true, $"R{n}", layer);
        var islands = new List<Contour>();
        int k = 0;
        foreach (var h in outerNode)
        {
            var hole = (PolyPath64)h;
            if (hole.Polygon is { Count: >= 3 } hp) islands.Add(ToContour(hp, false, $"R{n}.I{k++}", layer));
            foreach (var inner in hole) Collect((PolyPath64)inner, layer, gen, res);
        }
        res.Add(new Region(outer, islands));
    }

    private static string LayerOf(IReadOnlyList<Region> regions) => regions.Count > 0 ? regions[0].Outer.Layer : "";

    private static double TreeArea(PolyPath64 node)
    {
        double a = 0;
        foreach (var c in node)
        {
            var p = (PolyPath64)c;
            double s = p.Polygon == null ? 0 : Math.Abs(Clipper.Area(p.Polygon));
            a += p.IsHole ? -s : s;
            a += TreeArea(p);
        }
        return a;
    }

    /// <summary>Diện tích (đơn vị lưới²) của cây kết quả: ngoài trừ lỗ lồng nhau.</summary>
    private static double TreeArea(PolyTree64 tree) => TreeArea((PolyPath64)tree);

    private static double RegionsGridArea(IReadOnlyList<Region> regions)
    {
        double a = 0;
        foreach (var r in regions)
        {
            a += Math.Abs(Clipper.Area(ToPath(r.Outer)));
            foreach (var i in r.Islands) a -= Math.Abs(Clipper.Area(ToPath(i)));
        }
        return a;
    }

    // ------------------------------------------------------------------ IGeometryKernel

    /// <summary>
    /// Dựng quan hệ biên ngoài–đảo từ các contour kín (hợp EvenOdd: contour lồng nhau lẻ = lỗ, chẵn = vật liệu).
    /// Dữ liệu chồng lấn một phần không được hỗ trợ.
    /// </summary>
    public IReadOnlyList<Region> BuildRegions(IReadOnlyList<Contour> closed)
    {
        var paths = new Paths64();
        foreach (var c in closed)
        {
            var p = ToPath(c);
            if (p.Count >= 3) paths.Add(p);
        }
        if (paths.Count == 0) return Array.Empty<Region>();
        var tree = Execute(ClipType.Union, paths, new Paths64(), FillRule.EvenOdd);
        return FromTree(tree, closed.Count > 0 ? closed[0].Layer : "");
    }

    public IReadOnlyList<Region> Offset(IReadOnlyList<Region> regions, double delta)
    {
        if (regions.Count == 0) return Array.Empty<Region>();
        if (Math.Abs(delta) < Tol.Eps) return regions;
        var paths = RegionsToPaths(regions);
        var co = new ClipperOffset(2.0, KernelFlatten * Scale);
        co.AddPaths(paths, JoinType.Round, EndType.Polygon);
        var tree = new PolyTree64();
        co.Execute(delta * Scale, tree);
        return FromTree(tree, LayerOf(regions));
    }

    public IReadOnlyList<Region> Boolean(BoolOp op, IReadOnlyList<Region> a, IReadOnlyList<Region> b)
    {
        var res = BooleanChecked(op, a, b);
        if (_issueSink != null) foreach (var i in res.Issues) _issueSink(i);
        return res.Regions;
    }

    /// <summary>Boolean kèm danh sách Issue của chính phép toán này (không qua trạng thái dùng chung).</summary>
    public BooleanResult BooleanChecked(BoolOp op, IReadOnlyList<Region> a, IReadOnlyList<Region> b)
    {
        var issues = new List<Issue>();
        var sp = RegionsToPaths(a);
        var cp = RegionsToPaths(b);
        var type = op switch
        {
            BoolOp.Union => ClipType.Union,
            BoolOp.Difference => ClipType.Difference,
            BoolOp.Intersection => ClipType.Intersection,
            _ => ClipType.Xor,
        };
        var tree = Execute(type, sp, cp, FillRule.EvenOdd);

        if (op == BoolOp.Difference && sp.Count > 0)
        {
            double areaA = RegionsGridArea(a);
            double areaI = TreeArea(Execute(ClipType.Intersection, sp, cp, FillRule.EvenOdd));
            double areaR = TreeArea(tree);
            if (!AreaGuardOk(areaA, areaI, areaR))
            {
                issues.Add(new Issue(Severity.Warning, "CLIPPER_AREA_GUARD",
                    $"Phép trừ hình học Clipper2 sai diện tích (A={areaA / (Scale * Scale):F3}, A∩B={areaI / (Scale * Scale):F3}, " +
                    $"kết quả={areaR / (Scale * Scale):F3}); đã tính lại bằng giao với phần bù."));
                tree = DifferenceViaComplement(sp, cp);
            }
        }
        return new BooleanResult(FromTree(tree, LayerOf(a)), issues);
    }

    /// <summary>|A − A∩B − A(kết quả)| ≤ 1e-6·A.</summary>
    public static bool AreaGuardOk(double areaA, double areaIntersection, double areaResult) =>
        Math.Abs(areaA - areaIntersection - areaResult) <= AreaGuardRelTol * Math.Abs(areaA);

    private PolyTree64 DifferenceViaComplement(Paths64 subject, Paths64 clip)
    {
        var bounds = Clipper.GetBounds(subject);
        foreach (var p in clip)
        {
            var bb = Clipper.GetBounds(new Paths64 { p });
            bounds = new Rect64(Math.Min(bounds.left, bb.left), Math.Min(bounds.top, bb.top),
                                Math.Max(bounds.right, bb.right), Math.Max(bounds.bottom, bb.bottom));
        }
        long m = (long)(1000 * Scale);
        var big = new Paths64
        {
            new Path64
            {
                new Point64(bounds.left - m, bounds.top - m), new Point64(bounds.right + m, bounds.top - m),
                new Point64(bounds.right + m, bounds.bottom + m), new Point64(bounds.left - m, bounds.bottom + m),
            },
        };
        var complement = Clipper.PolyTreeToPaths64(Execute(ClipType.Difference, big, clip, FillRule.EvenOdd));
        return Execute(ClipType.Intersection, subject, complement, FillRule.EvenOdd);
    }

    public IReadOnlyList<IReadOnlyList<Point2D>> ClipOpen(IReadOnlyList<IReadOnlyList<Point2D>> lines, IReadOnlyList<Region> inside)
    {
        var open = new Paths64();
        foreach (var l in lines)
        {
            if (l.Count < 2) continue;
            var p = new Path64(l.Count);
            foreach (var q in l) p.Add(new Point64((long)Math.Round(q.X * Scale), (long)Math.Round(q.Y * Scale)));
            open.Add(p);
        }
        var result = new List<IReadOnlyList<Point2D>>();
        if (open.Count == 0) return result;

        var c = new Clipper64();
        c.AddOpenSubject(open);
        c.AddClip(RegionsToPaths(inside));
        var closedSol = new Paths64();
        var openSol = new Paths64();
        c.Execute(ClipType.Intersection, FillRule.EvenOdd, closedSol, openSol);
        foreach (var p in openSol)
        {
            if (p.Count < 2) continue;
            var pts = new List<Point2D>(p.Count);
            foreach (var q in p) pts.Add(new Point2D(q.X / Scale, q.Y / Scale));
            result.Add(pts);
        }
        return result;
    }

    public double Area(IReadOnlyList<Region> regions)
    {
        double a = 0;
        foreach (var r in regions)
        {
            a += ContourOps.Area(r.Outer);
            foreach (var i in r.Islands) a -= ContourOps.Area(i);
        }
        return a;
    }

    /// <summary>Điểm thực thi Clipper — virtual để test tái hiện lỗi #1122.</summary>
    protected virtual PolyTree64 Execute(ClipType type, Paths64 subject, Paths64 clip, FillRule rule)
    {
        var c = new Clipper64();
        c.AddSubject(subject);
        if (clip.Count > 0) c.AddClip(clip);
        var tree = new PolyTree64();
        c.Execute(type, rule, tree);
        return tree;
    }
}
