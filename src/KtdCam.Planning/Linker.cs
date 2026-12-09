using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Planning;

/// <summary>Thông tin phụ giúp Linker sắp thứ tự (Toolpath không mang loại nguyên công/đường kính dao).</summary>
public sealed record LinkerContext(IReadOnlyDictionary<string, OpKind>? Kinds = null, IReadOnlyDictionary<int, double>? ToolDiameters = null)
{
    public static LinkerContext From(CamJob job, ToolLibrary tools) => new(
        job.Operations.ToDictionary(o => o.Id, o => o.Kind),
        tools.Tools.ToDictionary(t => t.Number, t => t.Diameter));
}

/// <summary>
/// T14 – Tối ưu thứ tự nguyên công trong từng setup: Facing → hốc (dao lớn→nhỏ) → khoan/xoắn → vát → contour cuối;
/// gom theo dao, trong cùng dao sắp nearest-neighbour + 2-opt (chỉ hốc/khoan/vát). Không đổi nội dung chuyển động của từng
/// Toolpath nên mọi quy tắc nhấc dao an toàn do chiến lược sinh ra được giữ nguyên (xem <see cref="CheckRapids"/>).
/// </summary>
public sealed class Linker(LinkerContext? context = null) : ILinker
{
    private readonly LinkerContext _ctx = context ?? new LinkerContext();

    private int Priority(Toolpath p) => _ctx.Kinds != null && _ctx.Kinds.TryGetValue(p.OperationId, out var k)
        ? k switch
        {
            OpKind.Facing => 0,
            OpKind.PocketOffset or OpKind.PocketZigzag => 1,
            OpKind.Drill or OpKind.HelixBore => 2,
            OpKind.Chamfer => 3,
            OpKind.Contour => 4,
            _ => 1,
        }
        : 1;

    private static bool Reorderable(int prio) => prio is 1 or 2 or 3;

    public IReadOnlyList<Toolpath> Optimize(IReadOnlyList<Toolpath> paths, MachineConfig m)
    {
        var result = new List<Toolpath>(paths.Count);
        var setupOrder = paths.Select(p => p.SetupId).Distinct().ToList();
        foreach (var sid in setupOrder)
        {
            var inSetup = paths.Where(p => p.SetupId == sid && p.Items.Count > 0).ToList();
            var groups = inSetup.Select((p, i) => (p, i)).GroupBy(x => (Prio: Priority(x.p), x.p.ToolNumber))
                .OrderBy(g => g.Key.Prio)
                .ThenBy(g => g.Key.Prio == 1 ? -Dia(g.Key.ToolNumber) : 0)
                .ThenBy(g => g.Min(x => x.i)).ToList();
            Point2D? pos = null;
            foreach (var g in groups)
            {
                var list = g.OrderBy(x => x.i).Select(x => x.p).ToList();
                if (Reorderable(g.Key.Prio) && list.Count > 2) list = Order(list, pos);
                result.AddRange(list);
                pos = Exit(list[^1]);
            }
        }
        return LinkSameDepth(result);
    }

    // ------------------------------------------------------------------ nối G01 không nhấc dao

    private const int CircleSamples = 24;
    private const double CutTol = 0.005;

    /// <summary>
    /// Hai nguyên công hốc/facing liên tiếp cùng setup/dao/tốc độ/nước: nếu nguyên công A kết thúc ở độ sâu z và nguyên công B
    /// hạ dao thẳng đứng đúng độ sâu z đó, mà đoạn nối thẳng (kể cả đĩa dao quanh mọi điểm của nó) nằm hoàn toàn trong vùng A
    /// đã cắt ở độ sâu ≤ z thì bỏ nhấc dao: A không lui, B đi G01 thẳng tới điểm vào. Contour không bao giờ được nối kiểu này
    /// (cầu giữ phôi, tab, thân chi tiết).
    /// </summary>
    private IReadOnlyList<Toolpath> LinkSameDepth(List<Toolpath> list)
    {
        if (_ctx.Kinds == null || _ctx.ToolDiameters == null) return list;
        for (int i = 0; i + 1 < list.Count; i++)
        {
            var a = list[i]; var b = list[i + 1];
            if (a.SetupId != b.SetupId || a.ToolNumber != b.ToolNumber || a.Coolant != b.Coolant || Math.Abs(a.Rpm - b.Rpm) > 0.5) continue;
            if (!IsAreaClearing(a) || !IsAreaClearing(b)) continue;
            double r = Dia(a.ToolNumber) / 2;
            if (r <= 0) continue;

            // đuôi của A: nước cắt cuối + chỉ còn Rapid thuần Z lên / chú thích
            int lastCut = -1;
            for (int k = a.Items.Count - 1; k >= 0; k--)
                if (a.Items[k] is Move { Type: not MoveType.Rapid } || a.Items[k] is DrillCycle) { lastCut = k; break; }
            if (lastCut < 0 || a.Items[lastCut] is not Move cutEnd) continue;
            var ea = cutEnd.End;
            bool tailOk = true; int tailCount = 0;
            for (int k = lastCut + 1; k < a.Items.Count; k++)
            {
                tailCount++;
                if (a.Items[k] is PathComment) continue;
                if (a.Items[k] is Move { Type: MoveType.Rapid } t && Math.Abs(t.End.X - ea.X) < 1e-9 && Math.Abs(t.End.Y - ea.Y) < 1e-9 && t.End.Z >= ea.Z) continue;
                tailOk = false; break;
            }
            if (!tailOk || tailCount == 0 || ea.Z >= -1e-9) continue;

            // đầu của B: Rapid... rồi một nước hạ thẳng đứng tới đúng độ sâu ea.Z
            int plunge = -1; Move? lastRapid = null;
            for (int k = 0; k < b.Items.Count; k++)
            {
                if (b.Items[k] is PathComment) continue;
                if (b.Items[k] is Move { Type: MoveType.Rapid } rp) { lastRapid = rp; continue; }
                if (b.Items[k] is Move { Type: MoveType.Linear } pl && lastRapid != null) { plunge = k; break; }
                break;
            }
            if (plunge < 0 || lastRapid == null) continue;
            var pm = (Move)b.Items[plunge];
            if (Math.Abs(pm.End.X - lastRapid.End.X) > 1e-9 || Math.Abs(pm.End.Y - lastRapid.End.Y) > 1e-9) continue;
            if (Math.Abs(pm.End.Z - ea.Z) > 1e-6) continue;

            var cutPts = CutPolyline(a, ea.Z + 1e-6);
            if (cutPts.Count < 2 || !ChordInsideCut(new Point2D(ea.X, ea.Y), new Point2D(pm.End.X, pm.End.Y), r, cutPts)) continue;

            var newA = a with { Items = a.Items.Take(lastCut + 1).ToList() };
            var newItems = new List<PathItem> { new Move(MoveType.Linear, new Point3D(pm.End.X, pm.End.Y, ea.Z), null, cutEnd.Feed > 0 ? cutEnd.Feed : pm.Feed) };
            newItems.AddRange(b.Items.Skip(plunge + 1));
            list[i] = newA;
            list[i + 1] = b with { Items = newItems };
        }
        return list;
    }

    private bool IsAreaClearing(Toolpath p) => _ctx.Kinds != null && _ctx.Kinds.TryGetValue(p.OperationId, out var k)
        && k is OpKind.PocketOffset or OpKind.PocketZigzag or OpKind.Facing;

    /// <summary>Đường tâm dao đã cắt ở độ sâu ≤ zMax (làm phẳng cung), mỗi nước cắt là một cặp điểm liền kề — nối bằng NaN-separator.</summary>
    private static List<(Point2D P, Point2D Q)> CutPolyline(Toolpath t, double zMax)
    {
        var res = new List<(Point2D P, Point2D Q)>();
        var cur = new Point3D(t.Start.X, t.Start.Y, t.Start.Z);
        foreach (var it in t.Items)
        {
            if (it is Move mv)
            {
                if (mv.Type != MoveType.Rapid && cur.Z <= zMax && mv.End.Z <= zMax)
                {
                    var p0 = new Point2D(cur.X, cur.Y); var p1 = new Point2D(mv.End.X, mv.End.Y);
                    if (mv.Type == MoveType.Linear || mv.Center == null) res.Add((p0, p1));
                    else
                    {
                        var seg = SegmentOps.Arc(p0, p1, mv.Center.Value, mv.Type == MoveType.ArcCCW);
                        double sw = Math.Abs(SegmentOps.Sweep(seg));
                        if (sw < 1e-9) sw = GeoMath.TwoPi;
                        int n = Math.Max(2, ContourOps.ArcSegmentCount(SegmentOps.Radius(seg), sw, 0.002));
                        var prev = p0;
                        for (int k = 1; k <= n; k++)
                        {
                            var q = k == n ? p1 : PointOnArc(seg, mv.Type == MoveType.ArcCCW, sw, (double)k / n);
                            res.Add((prev, q)); prev = q;
                        }
                    }
                }
                cur = mv.End;
            }
            else if (it is DrillCycle dc && dc.Holes.Count > 0) cur = new Point3D(dc.Holes[^1].X, dc.Holes[^1].Y, dc.InitialZ);
        }
        return res;
    }

    private static Point2D PointOnArc(Segment seg, bool ccw, double sweepAbs, double t)
    {
        double ang = SegmentOps.StartAngle(seg) + (ccw ? 1 : -1) * sweepAbs * t, r = SegmentOps.Radius(seg);
        return new Point2D(seg.Center.X + r * Math.Cos(ang), seg.Center.Y + r * Math.Sin(ang));
    }

    private static bool ChordInsideCut(Point2D a, Point2D b, double r, List<(Point2D P, Point2D Q)> cut)
    {
        double len = GeoMath.Dist(a, b);
        int steps = Math.Max(1, (int)Math.Ceiling(len / Math.Max(0.25, r / 2)));
        for (int k = 0; k <= steps; k++)
        {
            var c = GeoMath.Lerp(a, b, (double)k / steps);
            if (!DiscInside(c, r, cut)) return false;
        }
        return true;
    }

    /// <summary>Mọi điểm mẫu trên vòng tròn dao phải nằm trong vùng đã quét (cách đường tâm cắt ≤ r).</summary>
    private static bool DiscInside(Point2D c, double r, List<(Point2D P, Point2D Q)> cut)
    {
        for (int k = 0; k < CircleSamples; k++)
        {
            double ang = GeoMath.TwoPi * k / CircleSamples;
            var q = new Point2D(c.X + r * Math.Cos(ang), c.Y + r * Math.Sin(ang));
            if (DistToCut(q, cut) > r + CutTol) return false;
        }
        return true;
    }

    private static double DistToCut(Point2D p, List<(Point2D P, Point2D Q)> cut)
    {
        double best = double.MaxValue;
        foreach (var (u, v) in cut)
        {
            var d = GeoMath.Sub(v, u);
            double l2 = GeoMath.Dot(d, d);
            double t = l2 < 1e-18 ? 0 : Math.Clamp(GeoMath.Dot(GeoMath.Sub(p, u), d) / l2, 0, 1);
            double dist = GeoMath.Dist(p, GeoMath.Add(u, GeoMath.Mul(d, t)));
            if (dist < best) { best = dist; if (best < 1e-9) break; }
        }
        return best;
    }

    private double Dia(int tool) => _ctx.ToolDiameters != null && _ctx.ToolDiameters.TryGetValue(tool, out var d) ? d : 0;

    // ------------------------------------------------------------------ thứ tự

    private static List<Toolpath> Order(List<Toolpath> list, Point2D? from)
    {
        int n = list.Count;
        var entry = list.Select(Entry).ToArray();
        var exit = list.Select(Exit).ToArray();
        var left = Enumerable.Range(0, n).ToList();
        var order = new List<int>(n);
        // nếu chưa có vị trí trước đó: bắt đầu từ nguyên công đầu (giữ điểm vào quen thuộc)
        Point2D cur;
        if (from == null) { order.Add(0); left.Remove(0); cur = exit[0]; } else cur = from.Value;
        while (left.Count > 0)
        {
            int best = left.OrderBy(i => GeoMath.Dist(cur, entry[i])).First();
            order.Add(best); left.Remove(best); cur = exit[best];
        }
        // 2-opt trên chuỗi mở (đảo đoạn, chi phí = khoảng cách exit→entry)
        double Cost(List<int> o)
        {
            double c = from == null ? 0 : GeoMath.Dist(from.Value, entry[o[0]]);
            for (int i = 1; i < o.Count; i++) c += GeoMath.Dist(exit[o[i - 1]], entry[o[i]]);
            return c;
        }
        bool improved = true; int guard = 0;
        int firstFixed = from == null ? 1 : 0;
        while (improved && guard++ < 50)
        {
            improved = false;
            double cost = Cost(order);
            for (int i = firstFixed; i < n - 1; i++)
                for (int j = i + 1; j < n; j++)
                {
                    var cand = new List<int>(order);
                    cand.Reverse(i, j - i + 1);
                    double c = Cost(cand);
                    if (c < cost - 1e-9) { order = cand; cost = c; improved = true; }
                }
        }
        return order.Select(i => list[i]).ToList();
    }

    private static Point2D Entry(Toolpath p)
    {
        foreach (var it in p.Items)
            if (it is Move mv) return new Point2D(mv.End.X, mv.End.Y);
            else if (it is DrillCycle dc && dc.Holes.Count > 0) return dc.Holes[0];
        return new Point2D(p.Start.X, p.Start.Y);
    }

    private static Point2D Exit(Toolpath p)
    {
        for (int i = p.Items.Count - 1; i >= 0; i--)
            if (p.Items[i] is Move mv) return new Point2D(mv.End.X, mv.End.Y);
            else if (p.Items[i] is DrillCycle dc && dc.Holes.Count > 0) return dc.Holes[^1];
        return new Point2D(p.Start.X, p.Start.Y);
    }

    // ------------------------------------------------------------------ đo / kiểm tra

    /// <summary>Tổng độ dài Rapid, kể cả đoạn nối từ điểm cuối nguyên công trước tới Rapid đầu của nguyên công sau.</summary>
    public static double RapidLength(IReadOnlyList<Toolpath> paths)
    {
        double total = 0; Point2D? last = null;
        foreach (var p in paths)
        {
            
            foreach (var it in p.Items)
            {
                if (it is Move mv)
                {
                    var q = new Point2D(mv.End.X, mv.End.Y);
                    if (mv.Type == MoveType.Rapid && last != null) total += GeoMath.Dist(last.Value, q);
                    last = q;
                }
                else if (it is DrillCycle dc && dc.Holes.Count > 0) { last = dc.Holes[^1]; }
            }
        }
        return total;
    }

    /// <summary>Mọi Rapid có Z ≥ retractZ, trừ Rapid thuần Z đi lên (cùng XY, Z tăng) hoặc đi xuống tới đúng retractZ.</summary>
    public static IReadOnlyList<Issue> CheckRapids(IReadOnlyList<Toolpath> paths, double retractZ)
    {
        var issues = new List<Issue>();
        foreach (var p in paths)
        {
            var cur = p.Start;
            foreach (var it in p.Items)
            {
                if (it is DrillCycle dc)
                {
                    var at = dc.Holes.Count > 0 ? dc.Holes[0] : new Point2D(cur.X, cur.Y);
                    if (dc.InitialZ < retractZ - 1e-9)
                        issues.Add(new Issue(Severity.Error, "DRILL_INITIAL_LOW", $"Chu trình khoan có mặt khởi đầu Z{dc.InitialZ:0.###} thấp hơn mặt lui dao {retractZ:0.###}: Rapid XY giữa các lỗ có thể quẹt phôi.", at, p.OperationId));
                    if (dc.RPlane > dc.InitialZ + 1e-9)
                        issues.Add(new Issue(Severity.Error, "DRILL_R_ABOVE_INITIAL", $"Mặt R{dc.RPlane:0.###} cao hơn mặt khởi đầu Z{dc.InitialZ:0.###}.", at, p.OperationId));
                    if (dc.ZBottom >= dc.RPlane - 1e-9)
                        issues.Add(new Issue(Severity.Error, "DRILL_Z_ABOVE_R", $"Đáy lỗ Z{dc.ZBottom:0.###} không thấp hơn mặt R{dc.RPlane:0.###}.", at, p.OperationId));
                    if (dc.Holes.Count > 0) cur = new Point3D(dc.Holes[^1].X, dc.Holes[^1].Y, dc.InitialZ);
                    continue;
                }
                if (it is not Move mv) continue;
                if (mv.Type == MoveType.Rapid && mv.End.Z < retractZ - 1e-9)
                {
                    bool pureUp = Math.Abs(mv.End.X - cur.X) < 1e-9 && Math.Abs(mv.End.Y - cur.Y) < 1e-9 && mv.End.Z >= cur.Z;
                    if (!pureUp)
                        issues.Add(new Issue(Severity.Error, "RAPID_LOW", $"Rapid xuống Z{mv.End.Z:0.###} thấp hơn mặt lui dao {retractZ:0.###}.",
                            new Point2D(mv.End.X, mv.End.Y), p.OperationId));
                }
                cur = mv.End;
            }
        }
        return issues;
    }
}
