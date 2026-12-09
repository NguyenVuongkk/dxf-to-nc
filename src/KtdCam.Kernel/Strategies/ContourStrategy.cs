using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Phay biên dạng (OpKind.Contour). Hình học đã ở "setup space". Phay thuận với M03: Outside đi CW, Inside đi CCW
/// (Conventional thì đảo). Cung vào/ra tiếp tuyến đặt phía phế liệu; nhiều lớp Z; tab; vòng tinh StockXY=0.
/// Contour hở: chạy tâm dao trên đường (không bù, không lead) kèm cảnh báo.
/// </summary>
public sealed class ContourStrategy(IGeometryKernel kernel) : IToolpathStrategy
{
    public OpKind Kind => OpKind.Contour;

    private const double ClearTol = 0.001;

    private sealed class Plan
    {
        public required Contour Source;
        public required ContourSide Side;
        public double D;                 // khoảng cách tâm dao tới biên gốc
        public bool Closed = true;
        public bool WasteLeft;
        public List<Segment> Loop = new();
        public Point2D Entry;
        public bool HasLead;
        public double LeadR;
        public Point2D LeadStart, LeadCenter, LeadEnd;
        public List<(int Seg, double T0, double T1)> Tabs = new();

        public Point2D ApproachPoint => HasLead ? LeadStart : Entry;
        public Point2D ExitPoint => HasLead ? LeadEnd : (Closed ? Entry : Loop[^1].End);
    }

    public StrategyResult Generate(StrategyInput input)
    {
        var issues = new List<Issue>();
        var op = input.Op;
        var cut = op.Cut;
        var items = new List<PathItem>();
        var empty = new Toolpath(op.Id, op.SetupId, op.ToolNumber, cut.Rpm, true, new Point3D(0, 0, cut.ClearanceZ), items);

        if (op.Params is not ContourParams prm)
        {
            issues.Add(new Issue(Severity.Error, "BAD_PARAMS", "Thông số Contour không hợp lệ.", null, op.Id));
            return new StrategyResult(empty, issues);
        }
        if (cut.Depth <= 0)
        {
            issues.Add(new Issue(Severity.Error, "BAD_DEPTH", "Chiều sâu cắt phải dương.", null, op.Id));
            return new StrategyResult(empty, issues);
        }

        double rTool = input.Tool.Diameter / 2;
        var plansRough = new List<Plan>();
        var plansFinish = new List<Plan>();
        foreach (var c in input.Geometry)
        {
            if (c.Segments.Count == 0) continue;
            bool finishOnly = prm.FinishPass && cut.StockXY > Tol.Eps;
            BuildPlans(c, prm, cut, rTool, cut.StockXY, input, issues, plansRough);
            if (finishOnly) BuildPlans(c, prm, cut, rTool, 0, input, issues, plansFinish);
        }
        if (plansRough.Count == 0) return new StrategyResult(empty, issues);

        // ---- lớp Z ----
        double zFinal = -(cut.Depth + prm.OvercutZ);
        int n = cut.StepDown > Tol.Eps ? Math.Max(1, (int)Math.Ceiling(cut.Depth / cut.StepDown - 1e-9)) : 1;
        var zs = new List<double>();
        for (int i = 1; i < n; i++) zs.Add(-cut.Depth * i / n);
        zs.Add(zFinal);
        double zTab = -cut.Depth + prm.TabHeight;

        // chọn vị trí tab (theo từng plan)
        if (prm.TabCount > 0 && prm.TabWidth > 0 && prm.TabHeight > 0)
            foreach (var p in plansRough.Concat(plansFinish)) PlaceTabs(p, prm, issues, op.Id);

        var geomForCheck = input.Geometry;
        Point3D? start = null;
        Point2D? cur = null;        // vị trí XY hiện tại (null = chưa ở đâu)
        Plan? prevPlan = null;
        double prevZ = 0;
        bool atDepth = false;       // đang ở độ sâu cắt (chưa nhấc)

        void Rapid(Point2D p, double z) => items.Add(new Move(MoveType.Rapid, new Point3D(p.X, p.Y, z)));

        void Approach(Plan p, double z)
        {
            var a = p.ApproachPoint;
            if (atDepth && prevPlan != null && ChordClear(prevPlan.ExitPoint, a, prevPlan, p, geomForCheck, rTool))
            {
                // không nhấc dao: đi tới điểm vào của lớp kế rồi hạ thẳng đứng
                items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, prevZ), null, cut.FeedXY));
                items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, z), null, cut.FeedZ));
                return;
            }
            if (cur == null)
            {
                start = new Point3D(a.X, a.Y, cut.ClearanceZ);
                Rapid(a, cut.ClearanceZ);
            }
            else
            {
                if (atDepth) items.Add(new Move(MoveType.Rapid, new Point3D(cur.Value.X, cur.Value.Y, cut.RetractZ)));
                Rapid(a, cut.RetractZ);
            }
            if (cur == null) items.Add(new Move(MoveType.Rapid, new Point3D(a.X, a.Y, cut.RetractZ)));
            items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, z), null, cut.FeedZ));
            atDepth = true;
        }

        void EmitPass(Plan p, double z)
        {
            Approach(p, z);
            if (p.HasLead)
            {
                items.Add(new Move(p.WasteLeft ? MoveType.ArcCCW : MoveType.ArcCW, new Point3D(p.Entry.X, p.Entry.Y, z), p.LeadCenter, cut.FeedXY));
            }
            bool useTabs = p.Tabs.Count > 0 && z < zTab - 1e-9;
            for (int si = 0; si < p.Loop.Count; si++)
            {
                var s = p.Loop[si];
                var tab = useTabs ? p.Tabs.FirstOrDefault(t => t.Seg == si) : default;
                if (useTabs && tab != default && s.Kind == SegmentKind.Line)
                {
                    var d = GeoMath.Normalize(GeoMath.Sub(s.End, s.Start));
                    var a = GeoMath.Add(s.Start, GeoMath.Mul(d, tab.T0));
                    var b = GeoMath.Add(s.Start, GeoMath.Mul(d, tab.T1));
                    items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, z), null, cut.FeedXY));
                    items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, zTab), null, cut.FeedZ));
                    items.Add(new Move(MoveType.Linear, new Point3D(b.X, b.Y, zTab), null, cut.FeedXY));
                    items.Add(new Move(MoveType.Linear, new Point3D(b.X, b.Y, z), null, cut.FeedZ));
                    items.Add(new Move(MoveType.Linear, new Point3D(s.End.X, s.End.Y, z), null, cut.FeedXY));
                    continue;
                }
                items.Add(SegToMove(s, z, cut.FeedXY));
            }
            if (p.HasLead)
            {
                items.Add(new Move(p.WasteLeft ? MoveType.ArcCCW : MoveType.ArcCW, new Point3D(p.LeadEnd.X, p.LeadEnd.Y, z), p.LeadCenter, cut.FeedXY));
            }
            cur = p.ExitPoint;
            prevPlan = p;
            prevZ = z;
        }

        // Thứ tự: mỗi contour — hết các lớp thô, rồi (nếu có) vòng tinh.
        for (int pi = 0; pi < plansRough.Count; pi++)
        {
            var rough = plansRough[pi];
            foreach (var z in zs) EmitPass(rough, z);
            if (plansFinish.Count > 0)
            {
                // vòng tinh cùng contour (plansFinish xây theo cùng thứ tự)
                var fin = plansFinish.ElementAtOrDefault(pi);
                if (fin != null) EmitPass(fin, zFinal);
            }
            if (cur != null && atDepth)
            {
                items.Add(new Move(MoveType.Rapid, new Point3D(cur.Value.X, cur.Value.Y, cut.RetractZ)));
                atDepth = false;
            }
            prevPlan = null;
        }

        var path = new Toolpath(op.Id, op.SetupId, op.ToolNumber, cut.Rpm, true, start ?? new Point3D(0, 0, cut.ClearanceZ), items);
        return new StrategyResult(path, issues);
    }

    // ------------------------------------------------------------------ lập kế hoạch từng vòng

    private void BuildPlans(Contour c, ContourParams prm, CutParams cut, double rTool, double stock, StrategyInput input,
        List<Issue> issues, List<Plan> plans)
    {
        var side = prm.Side;
        if (!c.IsClosed)
        {
            issues.Add(new Issue(Severity.Warning, "OPEN_CONTOUR_ON",
                $"Contour '{c.Id}' hở: chạy tâm dao trên đường (không bù bán kính, không lead).", c.Segments[0].Start, c.Id));
            plans.Add(new Plan { Source = c, Side = ContourSide.On, Closed = false, Loop = c.Segments.ToList(), Entry = c.Segments[0].Start });
            return;
        }

        double d = side == ContourSide.On ? 0 : rTool + stock;
        List<Contour> loops;
        if (side == ContourSide.On)
        {
            var reg = kernel.BuildRegions(new[] { c });
            loops = reg.Select(r => r.Outer).ToList();
        }
        else
        {
            var reg = kernel.BuildRegions(new[] { c });
            var off = kernel.Offset(reg, side == ContourSide.Outside ? d : -d);
            loops = off.Select(r => r.Outer).ToList();
        }
        if (loops.Count == 0)
        {
            issues.Add(new Issue(Severity.Error, "TOOL_TOO_BIG",
                $"Dao Ø{rTool * 2:0.###} quá lớn để phay trong contour '{c.Id}'.", c.Segments[0].Start, c.Id));
            return;
        }

        bool cw = (side != ContourSide.Inside) == (cut.Dir == CutDirection.Climb);
        bool wasteLeft = cw == (side != ContourSide.Inside);

        foreach (var l in loops)
        {
            var loop = ContourOps.IsCcw(l) == cw ? ContourOps.Reverse(l) : l;
            var plan = new Plan { Source = c, Side = side, D = d, WasteLeft = wasteLeft, Loop = loop.Segments.ToList() };
            RotateToEntry(plan);
            BuildLead(plan, prm.LeadRadius, rTool, input.Geometry, issues);
            plans.Add(plan);
        }
    }

    /// <summary>Điểm vào = giữa cạnh thẳng dài nhất (hoà → cạnh thấp nhất theo Y); không có cạnh thẳng → đầu đoạn đầu.</summary>
    private static void RotateToEntry(Plan p)
    {
        int best = -1;
        double bestLen = 0, bestY = 0;
        for (int i = 0; i < p.Loop.Count; i++)
        {
            var s = p.Loop[i];
            if (s.Kind != SegmentKind.Line) continue;
            double len = SegmentOps.Length(s), y = (s.Start.Y + s.End.Y) / 2;
            if (best < 0 || len > bestLen + 1e-3 || (Math.Abs(len - bestLen) <= 1e-3 && y < bestY - 1e-6))
            {
                best = i; bestLen = len; bestY = y;
            }
        }
        if (best < 0)
        {
            p.Entry = p.Loop[0].Start;
            return;
        }
        var line = p.Loop[best];
        var mid = GeoMath.Mid(line.Start, line.End);
        var rotated = new List<Segment> { SegmentOps.Line(mid, line.End) };
        for (int k = 1; k < p.Loop.Count; k++) rotated.Add(p.Loop[(best + k) % p.Loop.Count]);
        rotated.Add(SegmentOps.Line(line.Start, mid));
        p.Loop = rotated;
        p.Entry = mid;
    }

    private static void BuildLead(Plan p, double leadR, double rTool, IReadOnlyList<Contour> geom, List<Issue> issues)
    {
        if (leadR <= Tol.Eps) return;
        var t = SegmentOps.TangentAt(p.Loop[0], 0);
        var n = p.WasteLeft ? GeoMath.Perp(t) : GeoMath.Mul(GeoMath.Perp(t), -1);
        double r = leadR;
        double rMin = 0.5 * rTool;
        while (true)
        {
            if (r < rMin - 1e-9) break;
            var center = GeoMath.Add(p.Entry, GeoMath.Mul(n, r));
            var er = GeoMath.Sub(p.Entry, center);
            double ang = p.WasteLeft ? -Math.PI / 2 : Math.PI / 2;
            var s = GeoMath.Add(center, GeoMath.Rotate(er, ang));
            var x = GeoMath.Add(center, GeoMath.Rotate(er, -ang));
            if (LeadClear(p, center, r, s, x, geom))
            {
                p.HasLead = true; p.LeadR = r; p.LeadCenter = center; p.LeadStart = s; p.LeadEnd = x;
                if (r < leadR - 1e-9)
                    issues.Add(new Issue(Severity.Info, "LEAD_REDUCED", $"Giảm bán kính vào dao còn {r:0.###} mm để tránh biên khác.", p.Entry, p.Source.Id));
                return;
            }
            if (r <= rMin + 1e-9) break;
            r = Math.Max(rMin, r * 0.75);
        }
        issues.Add(new Issue(Severity.Warning, "LEAD_FALLBACK",
            "Cung vào dao giao biên khác: vào dao thẳng đứng tại điểm vào.", p.Entry, p.Source.Id));
    }

    private static bool LeadClear(Plan p, Point2D center, double r, Point2D s, Point2D x, IReadOnlyList<Contour> geom)
    {
        if (p.D <= Tol.Eps) return true;
        for (int pass = 0; pass < 2; pass++)
        {
            var seg = pass == 0
                ? SegmentOps.Arc(s, p.Entry, center, p.WasteLeft)
                : SegmentOps.Arc(p.Entry, x, center, p.WasteLeft);
            for (int k = 0; k <= 12; k++)
            {
                var pt = SegmentOps.PointAt(seg, k / 12.0);
                if (!PointClear(pt, p, geom)) return false;
            }
        }
        return true;
    }

    /// <summary>Điểm tâm dao hợp lệ: cách mọi biên ≥ D−tol và nằm phía phế liệu của contour gốc.</summary>
    private static bool PointClear(Point2D pt, Plan p, IReadOnlyList<Contour> geom)
    {
        foreach (var g in geom)
        {
            double dist = g.Segments.Min(sg => ArcFitting.DistanceToSegment(pt, sg));
            if (dist < p.D - ClearTol) return false;
        }
        bool inside = PointInside(pt, p.Source);
        return p.Side == ContourSide.Inside ? inside : !inside;
    }

    private static bool PointInside(Point2D pt, Contour c)
    {
        var poly = ContourOps.Flatten(c, 0.01);
        bool inside = false;
        for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
        {
            var a = poly[i]; var b = poly[j];
            if ((a.Y > pt.Y) != (b.Y > pt.Y) && pt.X < (b.X - a.X) * (pt.Y - a.Y) / (b.Y - a.Y) + a.X) inside = !inside;
        }
        return inside;
    }

    private static bool ChordClear(Point2D a, Point2D b, Plan prev, Plan next, IReadOnlyList<Contour> geom, double rTool)
    {
        if (!prev.Closed || !next.Closed) return false;
        if (!ReferenceEquals(prev.Source, next.Source)) return false;
        if (prev.Side != next.Side) return false;
        var probe = new Plan { Source = next.Source, Side = next.Side, D = Math.Min(prev.D, next.D) };
        for (int k = 0; k <= 10; k++)
        {
            var pt = GeoMath.Lerp(a, b, k / 10.0);
            if (!PointClear(pt, probe, geom)) return false;
        }
        return true;
    }

    // ------------------------------------------------------------------ tab

    private static void PlaceTabs(Plan p, ContourParams prm, List<Issue> issues, string opId)
    {
        if (!p.Closed) return;
        double total = p.Loop.Sum(SegmentOps.Length);
        double margin = 0.5;
        var cum = new List<double>();
        double acc = 0;
        foreach (var s in p.Loop) { cum.Add(acc); acc += SegmentOps.Length(s); }

        var used = new HashSet<int>();
        for (int k = 0; k < prm.TabCount; k++)
        {
            double target = (k + 0.5) * total / prm.TabCount;
            int best = -1; double bestDist = double.MaxValue;
            for (int i = 0; i < p.Loop.Count; i++)
            {
                var s = p.Loop[i];
                if (s.Kind != SegmentKind.Line || used.Contains(i)) continue;
                double len = SegmentOps.Length(s);
                if (len < prm.TabWidth + 2 * margin) continue;
                double mid = cum[i] + len / 2;
                double dist = Math.Abs(mid - target);
                if (dist < bestDist) { bestDist = dist; best = i; }
            }
            if (best < 0)
            {
                issues.Add(new Issue(Severity.Warning, "TAB_NO_ROOM", $"Không đủ cạnh thẳng đặt tab thứ {k + 1}.", null, opId));
                continue;
            }
            used.Add(best);
            double l = SegmentOps.Length(p.Loop[best]);
            double centre = Math.Clamp(target - cum[best], prm.TabWidth / 2 + margin, l - prm.TabWidth / 2 - margin);
            p.Tabs.Add((best, centre - prm.TabWidth / 2, centre + prm.TabWidth / 2));
        }
    }

    private static Move SegToMove(Segment s, double z, double feed) =>
        s.Kind == SegmentKind.Line
            ? new Move(MoveType.Linear, new Point3D(s.End.X, s.End.Y, z), null, feed)
            : new Move(s.Ccw ? MoveType.ArcCCW : MoveType.ArcCW, new Point3D(s.End.X, s.End.Y, z), s.Center, feed);
}
