using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Phay hốc offset đồng tâm có đảo (OpKind.PocketOffset).
/// R0 = Offset(vùng, −(R dao + StockXY)); Rk = Offset(R0, −k·stepover) tới khi rỗng; các vùng lồng nhau thành cây
/// (tách nhánh = nhiều con). Xuất từ trong ra ngoài (nhánh sâu trước). Nối vòng không nhấc dao chỉ khi đoạn nối nằm hoàn toàn
/// trong vùng tâm dao hợp lệ (ClipOpen) và ngắn; ngược lại nhấc tới RetractZ. Vào dao: xoắn ốc → ramp theo cạnh dài nhất → cắm thẳng.
/// </summary>
public sealed class PocketOffsetStrategy(IGeometryKernel kernel) : IToolpathStrategy
{
    public OpKind Kind => OpKind.PocketOffset;

    private const int MaxLevels = 5000;
    private const double MinRestPieceArea = 0.5;

    private sealed class Node
    {
        public int Level;
        public required Region Region;
        public Node? Parent;
        public List<Node> Children = new();
        public List<Contour> Loops = new();          // đã định hướng theo chiều phay
        public Helix? Plan;
        public bool PlanComputed;
    }

    private sealed record Helix(Point2D Center, double R);
    private sealed record Step(Node Node, Contour Loop, bool LeafEntry);

    public StrategyResult Generate(StrategyInput input)
    {
        var issues = new List<Issue>();
        var op = input.Op;
        var cut = op.Cut;
        var items = new List<PathItem>();
        var empty = new Toolpath(op.Id, op.SetupId, op.ToolNumber, cut.Rpm, true, new Point3D(0, 0, cut.ClearanceZ), items);

        if (op.Params is not PocketParams prm)
        {
            issues.Add(new Issue(Severity.Error, "BAD_PARAMS", "Thông số Pocket không hợp lệ.", null, op.Id));
            return new StrategyResult(empty, issues);
        }
        if (cut.Depth <= 0 || input.Tool.Diameter <= 0)
        {
            issues.Add(new Issue(Severity.Error, "BAD_DEPTH", "Chiều sâu cắt và đường kính dao phải dương.", null, op.Id));
            return new StrategyResult(empty, issues);
        }
        if (input.Tool.FluteLength > 0 && cut.Depth > input.Tool.FluteLength + 1e-9)
            issues.Add(new Issue(Severity.Warning, "DEPTH_OVER_FLUTE",
                $"Chiều sâu {cut.Depth:0.###} mm lớn hơn chiều dài lưỡi cắt {input.Tool.FluteLength:0.###} mm của dao T{input.Tool.Number}: thân dao sẽ chà vào vật liệu.", null, op.Id));

        double rTool = input.Tool.Diameter / 2;
        double step = Math.Max(0.05, prm.StepoverPct / 100.0 * input.Tool.Diameter);
        bool climb = cut.Dir == CutDirection.Climb;

        var closed = input.Geometry.Where(g => g.IsClosed && g.Segments.Count > 0).ToList();
        if (closed.Count != input.Geometry.Count)
            issues.Add(new Issue(Severity.Warning, "OPEN_CONTOUR_SKIPPED", "Bỏ qua contour hở trong thao tác hốc.", null, op.Id));
        var region = kernel.BuildRegions(closed);
        if (region.Count == 0) return new StrategyResult(empty, issues);

        // cảnh báo góc trong nhỏ hơn bán kính dao
        foreach (var r in region)
        {
            double mr = Fillet.MinInternalCornerRadius(r.Outer);
            if (mr < rTool - 1e-6)
                issues.Add(new Issue(Severity.Info, "INNER_CORNER_SMALL",
                    $"Góc trong R{(double.IsInfinity(mr) ? 0 : mr):0.###} nhỏ hơn bán kính dao {rTool:0.###}: còn vật liệu ở góc.", r.Outer.Segments[0].Start, op.Id));
        }

        // ---- các mức offset và cây ----
        var levels = new List<IReadOnlyList<Region>>();
        double off0 = rTool + cut.StockXY;
        var r0 = kernel.Offset(region, -off0);
        if (r0.Count == 0)
        {
            issues.Add(new Issue(Severity.Error, "TOOL_TOO_BIG", $"Dao Ø{input.Tool.Diameter:0.###} quá lớn để phay hốc này.", region[0].Outer.Segments[0].Start, op.Id));
            return new StrategyResult(empty, issues);
        }
        levels.Add(r0);
        for (int k = 1; k < MaxLevels; k++)
        {
            var rk = kernel.Offset(r0, -k * step);
            if (rk.Count == 0) break;
            levels.Add(rk);
        }

        var allNodes = new List<List<Node>>();
        for (int k = 0; k < levels.Count; k++)
        {
            var nodes = levels[k].Select(r => new Node { Level = k, Region = r }).ToList();
            if (k > 0)
            {
                foreach (var n in nodes)
                {
                    var probe = n.Region.Outer.Segments[0].Start;
                    var parent = allNodes[k - 1].FirstOrDefault(p => InRegion(p.Region, probe)) ?? allNodes[k - 1][0];
                    n.Parent = parent; parent.Children.Add(n);
                }
            }
            allNodes.Add(nodes);
        }
        foreach (var n in allNodes.SelectMany(x => x))
        {
            n.Loops.Add(Orient(n.Region.Outer, climb));
            foreach (var isl in n.Region.Islands) n.Loops.Add(Orient(isl, climb));
        }

        // ---- thứ tự vòng: DFS con trước, rồi vòng của chính nó ----
        var steps = new List<Step>();
        void Visit(Node n)
        {
            foreach (var c in n.Children) Visit(c);
            for (int i = 0; i < n.Loops.Count; i++)
                steps.Add(new Step(n, n.Loops[i], n.Children.Count == 0 && i == 0));
        }
        foreach (var root in allNodes[0]) Visit(root);

        // ---- lớp Z ----
        double rough = Math.Max(0, cut.Depth - cut.StockZ);
        var zs = new List<double>();
        if (rough > Tol.Eps)
        {
            int n = cut.StepDown > Tol.Eps ? Math.Max(1, (int)Math.Ceiling(rough / cut.StepDown - 1e-9)) : 1;
            for (int i = 1; i <= n; i++) zs.Add(-rough * i / n);
        }
        if (cut.StockZ > Tol.Eps || zs.Count == 0) zs.Add(-cut.Depth);

        // ---- phát sinh ----
        var ctx = new Ctx(kernel, input, prm, items, issues, step, rTool);
        foreach (var node in allNodes.SelectMany(x => x)) if (node.Children.Count == 0) ComputeHelix(node, prm, rTool);

        double zPrev = 0;
        foreach (double z in zs)
        {
            ctx.BeginLayer();
            foreach (var st in steps) ctx.EmitStep(st, z, zPrev);
            ctx.EndLayer();
            zPrev = z;
        }

        if (prm.FinishWall) FinishWalls(ctx, region, r0, rTool, cut, climb, zs[^1]);

        ctx.Finish();

        // ---- vật liệu sót ----
        CheckRest(levels, region, r0, rTool, cut, op, issues);

        var path = new Toolpath(op.Id, op.SetupId, op.ToolNumber, cut.Rpm, true, ctx.Start ?? new Point3D(0, 0, cut.ClearanceZ), items);
        return new StrategyResult(path, issues);
    }

    // ------------------------------------------------------------------ helper hình học

    private static Contour Orient(Contour c, bool climb) => climb ? c : ContourOps.Reverse(c);

    private static bool InRegion(Region r, Point2D p) =>
        ContourOps.Contains(r.Outer, p) && !r.Islands.Any(i => ContourOps.Contains(i, p));

    private bool NonEmpty(Region r, double d) => kernel.Offset(new[] { r }, -d).Count > 0;

    /// <summary>Tâm xoắn ốc = tâm đường tròn nội tiếp lớn nhất (luôn nằm trong vùng, kể cả vùng không lồi / lưỡi liềm / có đảo).</summary>
    private void ComputeHelix(Node node, PocketParams prm, double rTool)
    {
        if (node.PlanComputed) return;
        node.PlanComputed = true;
        if (prm.Entry != EntryMode.Helix) return;
        var (center, rin) = InscribedCircle.Find(node.Region);
        if (rin < 0.2) return;
        double rh = Math.Min(prm.HelixRadius > 0 ? prm.HelixRadius : rTool, 0.9 * rin);
        if (rh < 0.1) return;
        node.Plan = new Helix(center, rh);
    }

    private static Point2D Centroid(Contour c)
    {
        var pts = ContourOps.Flatten(c, 0.01);
        double a = 0, cx = 0, cy = 0;
        for (int i = 0; i < pts.Count - 1; i++)
        {
            double cr = GeoMath.Cross(pts[i], pts[i + 1]);
            a += cr; cx += (pts[i].X + pts[i + 1].X) * cr; cy += (pts[i].Y + pts[i + 1].Y) * cr;
        }
        if (Math.Abs(a) < 1e-12) return pts[0];
        return new Point2D(cx / (3 * a), cy / (3 * a));
    }

    // ------------------------------------------------------------------ vòng tinh thành

    private void FinishWalls(Ctx ctx, IReadOnlyList<Region> region, IReadOnlyList<Region> r0, double rTool, CutParams cut, bool climb, double zFinal)
    {
        if (cut.StockXY <= Tol.Eps) return; // không còn gì để tinh
        var wall = kernel.Offset(region, -rTool);
        var r0Loops = r0.SelectMany(r => new[] { r.Outer }.Concat(r.Islands)).ToList();
        foreach (var w in wall)
        {
            var loops = new List<Contour> { Orient(w.Outer, climb) };
            loops.AddRange(w.Islands.Select(i => Orient(i, climb)));
            foreach (var loop in loops) ctx.EmitFinishLoop(loop, r0Loops, zFinal);
        }
    }

    // ------------------------------------------------------------------ vật liệu sót

    private void CheckRest(List<IReadOnlyList<Region>> levels, IReadOnlyList<Region> region, IReadOnlyList<Region> r0,
        double rTool, CutParams cut, Operation op, List<Issue> issues)
    {
        if (levels.Count > 150) { issues.Add(new Issue(Severity.Info, "REST_SKIPPED", "Bỏ qua kiểm tra vật liệu sót (quá nhiều vòng).", null, op.Id)); return; }
        var reach = kernel.Offset(r0, rTool);                        // vùng dao với tới được (đã trừ StockXY)
        IReadOnlyList<Region> swept = Array.Empty<Region>();
        foreach (var lvl in levels)
        {
            var outer = kernel.Offset(lvl, rTool);
            var inner = kernel.Offset(lvl, -rTool);
            var band = inner.Count == 0 ? outer : kernel.Boolean(BoolOp.Difference, outer, inner);
            swept = swept.Count == 0 ? band : kernel.Boolean(BoolOp.Union, swept, band);
        }
        var rest = kernel.Boolean(BoolOp.Difference, reach, swept);
        double total = kernel.Area(reach);
        double restArea = kernel.Area(rest);
        // vật liệu sót thật = mảnh còn sống sau khi bào mòn 0.05 mm (bỏ vệt mảnh do làm phẳng cung) và rộng > 0.5 mm²,
        // kể cả mảnh nhỏ bị kẹp giữa các đảo; không phụ thuộc tỉ lệ so với cả hốc
        var real = new List<(Region R, double Area)>();
        foreach (var piece in rest)
        {
            double a = kernel.Area(new[] { piece });
            if (a > MinRestPieceArea && kernel.Offset(new[] { piece }, -0.05).Count > 0) real.Add((piece, a));
        }
        if (real.Count > 0 && total > Tol.Eps)
        {
            double realArea = real.Sum(x => x.Area);
            var big = real.OrderByDescending(x => x.Area).First().R;
            var at = Centroid(big.Outer);
            if (!ContourOps.Contains(big.Outer, at) || big.Islands.Any(i => ContourOps.Contains(i, at))) at = InscribedCircle.Find(big).Center;
            issues.Add(new Issue(Severity.Warning, "REST_MATERIAL",
                $"Còn vật liệu sót {realArea:0.##} mm² ({realArea / total * 100:0.#}% vùng hốc, {real.Count} vùng) quanh ({at.X:0.###}, {at.Y:0.###}).", at, op.Id));
        }
        _ = restArea;
        _ = cut;
        _ = region;
    }

    // ------------------------------------------------------------------ bộ phát chuyển động

    private sealed class Ctx
    {
        private readonly IGeometryKernel _k;
        private readonly StrategyInput _in;
        private readonly PocketParams _p;
        private readonly List<PathItem> _items;
        private readonly List<Issue> _issues;
        private readonly double _step, _rTool;
        private readonly CutParams _cut;

        private Point2D? _cur;
        private bool _atDepth;
        private double _zNow;
        public Point3D? Start;

        public Ctx(IGeometryKernel k, StrategyInput input, PocketParams p, List<PathItem> items, List<Issue> issues, double step, double rTool)
        {
            _k = k; _in = input; _p = p; _items = items; _issues = issues; _step = step; _rTool = rTool; _cut = input.Op.Cut;
        }

        public void BeginLayer() { }

        public void EndLayer()
        {
            Lift();
        }

        public void Finish() => Lift();

        private void Lift()
        {
            if (_cur != null && _atDepth)
            {
                _items.Add(new Move(MoveType.Rapid, new Point3D(_cur.Value.X, _cur.Value.Y, _cut.RetractZ)));
                _atDepth = false;
            }
        }

        private void RapidTo(Point2D a)
        {
            if (_cur == null)
            {
                Start = new Point3D(a.X, a.Y, _cut.ClearanceZ);
                _items.Add(new Move(MoveType.Rapid, new Point3D(a.X, a.Y, _cut.ClearanceZ)));
                _items.Add(new Move(MoveType.Rapid, new Point3D(a.X, a.Y, _cut.RetractZ)));
            }
            else
            {
                Lift();
                _items.Add(new Move(MoveType.Rapid, new Point3D(a.X, a.Y, _cut.RetractZ)));
            }
            _cur = a;
        }

        private void Down(Point2D a, double z)
        {
            _items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, z), null, _cut.FeedZ));
            _atDepth = true; _zNow = z; _cur = a;
        }

        private void Line(Point2D a, double z)
        {
            _items.Add(new Move(MoveType.Linear, new Point3D(a.X, a.Y, z), null, _cut.FeedXY));
            _cur = a;
        }

        private void EmitLoop(Contour loop, double z)
        {
            foreach (var s in loop.Segments)
            {
                _items.Add(s.Kind == SegmentKind.Line
                    ? new Move(MoveType.Linear, new Point3D(s.End.X, s.End.Y, z), null, _cut.FeedXY)
                    : new Move(s.Ccw ? MoveType.ArcCCW : MoveType.ArcCW, new Point3D(s.End.X, s.End.Y, z), s.Center, _cut.FeedXY));
            }
            _cur = loop.Segments[^1].End;
        }

        public void EmitStep(Step st, double z, double zPrev)
        {
            var loop = st.Loop;
            if (st.LeafEntry || _cur == null)
            {
                EnterWithPlan(st, z, zPrev);
                return;
            }
            var (pn, dist, _) = ContourOps.Nearest(loop, _cur.Value);
            if (_atDepth && dist <= 2 * _step + 1e-6 && ConnectorInside(_cur.Value, pn, st.Node.Region))
            {
                Line(pn, z);
                var rot = ContourOps.RotateStart(loop, pn);
                EmitLoop(rot, z);
                return;
            }
            if (dist <= 3 * _step + 1e-6)
            {
                // nhấc dao và cắm xuống điểm gần nhất (nằm trong vệt dao của vòng trước)
                RapidTo(pn);
                Down(pn, z);
                EmitLoop(ContourOps.RotateStart(loop, pn), z);
                return;
            }
            EnterWithPlan(st, z, zPrev);
        }

        private bool ConnectorInside(Point2D a, Point2D b, Region region)
        {
            if (GeoMath.Dist(a, b) < 1e-6) return true;
            var res = _k.ClipOpen(new IReadOnlyList<Point2D>[] { new[] { a, b } }, new[] { region });
            if (res.Count != 1) return false;
            double len = 0;
            for (int i = 1; i < res[0].Count; i++) len += GeoMath.Dist(res[0][i - 1], res[0][i]);
            return len >= GeoMath.Dist(a, b) - 0.01;
        }

        private void EnterWithPlan(Step st, double z, double zPrev)
        {
            var node = st.Node;
            var loop = st.Loop;
            if (_p.Entry == EntryMode.Helix && node.Plan == null && !node.PlanComputed) { }
            var plan = node.Plan;
            if (_p.Entry == EntryMode.Helix && plan != null)
            {
                EmitHelixEntry(node, plan, loop, z, zPrev);
                return;
            }
            if (_p.Entry != EntryMode.Plunge && TryRamp(loop, z, zPrev)) return;

            // cắm thẳng
            var from = _cur ?? loop.Segments[0].Start;
            var (pn, _, _) = ContourOps.Nearest(loop, from);
            RapidTo(pn);
            Down(pn, z);
            if (_p.Entry != EntryMode.Plunge || true)
                _issues.Add(new Issue(Severity.Warning, "PLUNGE_ENTRY", "Không vào dao xoắn ốc/ramp được: cắm thẳng đứng (kiểm tra dao có cắt tâm không).", pn, _in.Op.Id));
            EmitLoop(ContourOps.RotateStart(loop, pn), z);
        }

        private void EmitHelixEntry(Node node, Helix h, Contour loop, double z, double zPrev)
        {
            bool ccw = _cut.Dir == CutDirection.Climb;
            var toward = _cur ?? new Point2D(h.Center.X + 1, h.Center.Y);
            double th = Math.Atan2(toward.Y - h.Center.Y, toward.X - h.Center.X);
            var h0 = new Point2D(h.Center.X + h.R * Math.Cos(th), h.Center.Y + h.R * Math.Sin(th));
            RapidTo(h0);
            Down(h0, zPrev);

            double dz = zPrev - z;
            double slope = Math.Tan(GeoMath.ToRad(_p.RampAngleDeg > 0 ? _p.RampAngleDeg : 3));
            double pitch = slope * GeoMath.TwoPi * h.R;
            int halves = Math.Max(2, 2 * (int)Math.Ceiling(dz / pitch - 1e-9));
            double dir = ccw ? 1 : -1;
            for (int i = 1; i <= halves; i++)
            {
                double ang = th + dir * Math.PI * i;
                var e = new Point2D(h.Center.X + h.R * Math.Cos(ang), h.Center.Y + h.R * Math.Sin(ang));
                double zi = zPrev - dz * i / halves;
                _items.Add(new Move(ccw ? MoveType.ArcCCW : MoveType.ArcCW, new Point3D(e.X, e.Y, zi), h.Center, _cut.FeedXY));
            }
            for (int i = 1; i <= 2; i++)   // vòng phẳng 360° ở đáy (tách 2 nửa)
            {
                double ang = th + dir * Math.PI * (halves + i);
                var e = new Point2D(h.Center.X + h.R * Math.Cos(ang), h.Center.Y + h.R * Math.Sin(ang));
                _items.Add(new Move(ccw ? MoveType.ArcCCW : MoveType.ArcCW, new Point3D(e.X, e.Y, z), h.Center, _cut.FeedXY));
            }
            _cur = h0; _zNow = z;

            var (pn, _, _) = ContourOps.Nearest(loop, h0);
            if (!ConnectorInside(h0, pn, node.Region))
                _issues.Add(new Issue(Severity.Warning, "HELIX_LINK_OUTSIDE", "Đoạn nối từ xoắn ốc tới vòng đầu ra ngoài vùng hợp lệ.", pn, _in.Op.Id));
            Line(pn, z);
            EmitLoop(ContourOps.RotateStart(loop, pn), z);
        }

        private bool TryRamp(Contour loop, double z, double zPrev)
        {
            // cạnh thẳng dài nhất
            int best = -1; double bl = 0;
            for (int i = 0; i < loop.Segments.Count; i++)
            {
                var s = loop.Segments[i];
                if (s.Kind != SegmentKind.Line) continue;
                double l = SegmentOps.Length(s);
                if (l > bl) { bl = l; best = i; }
            }
            double slope = Math.Tan(GeoMath.ToRad(_p.RampAngleDeg > 0 ? _p.RampAngleDeg : 3));
            if (best < 0 || bl < 1.0) return false;
            var seg = loop.Segments[best];
            double dz = zPrev - z;
            int passes = Math.Max(1, (int)Math.Ceiling(dz / (bl * slope) - 1e-9));
            if ((passes + 1) % 2 != 0) passes++;      // tổng số lượt (kể cả lượt phẳng) chẵn → kết thúc tại điểm đầu

            RapidTo(seg.Start);
            Down(seg.Start, zPrev);
            for (int i = 1; i <= passes; i++)
            {
                var to = i % 2 == 1 ? seg.End : seg.Start;
                double zi = zPrev - dz * i / passes;
                _items.Add(new Move(MoveType.Linear, new Point3D(to.X, to.Y, zi), null, _cut.FeedXY));
                _cur = to;
            }
            // lượt phẳng cuối để dọn dốc
            var last = passes % 2 == 1 ? seg.Start : seg.End;
            _items.Add(new Move(MoveType.Linear, new Point3D(last.X, last.Y, z), null, _cut.FeedXY));
            _cur = last; _zNow = z;
            EmitLoop(ContourOps.RotateStart(loop, seg.Start), z);
            return true;
        }

        // ---- vòng tinh thành: từ vùng đã dọn (vòng R0) tiến vào thành ----
        public void EmitFinishLoop(Contour loop, List<Contour> r0Loops, double z)
        {
            var from = _cur ?? loop.Segments[0].Start;
            var (pn, _, _) = ContourOps.Nearest(loop, from);
            // điểm gần nhất trên vòng R0 (đã dọn ở độ sâu cuối)
            Point2D pa = pn; double bd = double.MaxValue;
            foreach (var l in r0Loops)
            {
                var (q, d, _) = ContourOps.Nearest(l, pn);
                if (d < bd) { bd = d; pa = q; }
            }
            if (_cur == null || !_atDepth || GeoMath.Dist(_cur.Value, pa) > 2 * _step)
            {
                RapidTo(pa);
                Down(pa, z);
            }
            else Line(pa, z);
            Line(pn, z);
            EmitLoop(ContourOps.RotateStart(loop, pn), z);
        }
    }
}
