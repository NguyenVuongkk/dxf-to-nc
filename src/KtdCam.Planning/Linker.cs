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
        return result;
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
