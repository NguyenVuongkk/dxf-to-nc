using System.Globalization;
using System.Text.RegularExpressions;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.Planning;

/// <summary>
/// T04 – Quy tắc tự động KTD: layer → nguyên công. Không sửa hình, chỉ đề xuất (Issue).
/// 91 = biên dạng; F{d} = hốc mặt trước; B{d} = hốc mặt sau (setup 2); THR = thủng; -C{n} = vát; lỗ định vị → PinA/PinB.
/// </summary>
public sealed partial class KtdAutoPlanner(IGeometryKernel kernel) : IAutoPlanner
{
    private enum Kind { Outline, Front, Back, Through, Other }
    private sealed record LayerInfo(Kind Kind, double Depth, double Chamfer, bool Fpc);

    [GeneratedRegex(@"^(?:(?<f0>FPC)[-_ ]?)?(?<s>[FB])(?<d>\d+(?:[.,]\d+)?)(?:[-_ ]?C(?<c>\d+(?:[.,]\d+)?))?(?:[-_ ]?(?<f>FPC))?$", RegexOptions.IgnoreCase | RegexOptions.CultureInvariant)]
    private static partial Regex FbRx();
    [GeneratedRegex(@"^THR(-C(?<c>\d+(\.\d+)?))?$", RegexOptions.IgnoreCase | RegexOptions.CultureInvariant)]
    private static partial Regex ThrRx();
    [GeneratedRegex(@"(\d+(?:\.\d+)?)\s*x\s*(\d+(?:\.\d+)?)\s*x\s*(\d+(?:\.\d+)?)", RegexOptions.IgnoreCase | RegexOptions.CultureInvariant)]
    private static partial Regex ThickRx();

    private static double D(string s) => double.Parse(s.Replace(',', '.'), CultureInfo.InvariantCulture);

    private static LayerInfo Parse(string layer)
    {
        var l = layer.Trim();
        if (l == "91") return new(Kind.Outline, 0, 0, false);
        var m = FbRx().Match(l);
        if (m.Success)
            return new(char.ToUpperInvariant(m.Groups["s"].Value[0]) == 'F' ? Kind.Front : Kind.Back, D(m.Groups["d"].Value),
                m.Groups["c"].Success ? D(m.Groups["c"].Value) : 0, m.Groups["f"].Success || m.Groups["f0"].Success);
        m = ThrRx().Match(l);
        if (m.Success) return new(Kind.Through, 0, m.Groups["c"].Success ? D(m.Groups["c"].Value) : 0, false);
        return new(Kind.Other, 0, 0, false);
    }

    private static bool IsLocatingName(string layer)
    {
        var l = layer.ToLowerInvariant();
        return l.Contains("định vị") || l.Contains("dinh vi") || l.Contains("ø3.4") || l.Contains("ø3.2");
    }

    // ------------------------------------------------------------------ Plan

    public CamJob Plan(DxfImportResult dxf, JobInput input, ToolLibrary tools, RuleSet rules)
    {
        var issues = new List<Issue>(dxf.Issues);
        var geo = new List<Contour>();
        var circlesOut = new List<CircleFeature>();
        var s1 = new List<Operation>();
        var s2 = new List<Operation>();
        int opNo = 0;
        string NextId() => $"OP{++opNo:00}";
        void AddGeo(Contour c) { if (geo.All(g => g.Id != c.Id)) geo.Add(c); }
        void AddCircle(CircleFeature c) { if (circlesOut.All(g => g.Id != c.Id)) circlesOut.Add(c); }

        // --- độ dày
        double T = input.PartThickness;
        if (T <= 0)
        {
            foreach (var t in dxf.Texts)
            {
                var m = ThickRx().Match(t);
                if (m.Success) { T = D(m.Groups[3].Value); issues.Add(new Issue(Severity.Info, "THICKNESS_FROM_TEXT", $"Độ dày {T:0.###} mm lấy từ chú thích \"{t.Trim()}\".")); break; }
            }
        }
        if (T <= 0) issues.Add(new Issue(Severity.Error, "NO_THICKNESS", "Không có độ dày phôi (nhập tay hoặc có chú thích dạng 220x160x3.0)."));

        // --- đường bao 91
        var outlines = dxf.Contours.Where(c => Parse(c.Layer).Kind == Kind.Outline && c.IsClosed).ToList();
        if (outlines.Count != 1)
        {
            issues.Add(new Issue(Severity.Error, outlines.Count == 0 ? "NO_OUTLINE" : "MULTI_OUTLINE",
                outlines.Count == 0 ? "Không tìm thấy đường bao layer 91 khép kín." : $"Có {outlines.Count} đường bao layer 91 (cần đúng 1)."));
            return new CamJob(input, new PartFrame(default, default, null, null), Array.Empty<Setup>(), Array.Empty<Operation>(), dxf.Contours, dxf.Circles, issues);
        }
        var outline = outlines[0];
        AddGeo(outline);
        var (bmin, bmax) = ContourOps.BBox(outline);

        // --- lỗ định vị → pin
        var locating = dxf.Circles.Where(c => IsLocatingName(c.Layer) || Math.Abs(2 * c.Radius - 3.4) < 0.01 || Math.Abs(2 * c.Radius - 3.2) < 0.01)
            .OrderBy(c => c.Center.X).ThenBy(c => c.Center.Y).ToList();
        Point2D? pinA = locating.Count > 0 ? locating[0].Center : null, pinB = locating.Count > 1 ? locating[1].Center : null;
        if (locating.Count > 2) issues.Add(new Issue(Severity.Warning, "MANY_PINS", $"Có {locating.Count} lỗ định vị, chỉ dùng 2 lỗ đầu làm PinA/PinB."));
        if (input.Origin == OriginMode.LocatingPin && pinA == null)
            issues.Add(new Issue(Severity.Error, "NO_PIN", "Chọn gốc theo lỗ định vị nhưng không có lỗ định vị."));
        var frame = new PartFrame(bmin, bmax, pinA, pinB);

        var flats = tools.Tools.Where(t => t.Type == ToolType.FlatEndMill).OrderByDescending(t => t.Diameter).ToList();
        var drills = tools.Tools.Where(t => t.Type == ToolType.Drill).OrderByDescending(t => t.Diameter).ToList();
        var chamferTool = tools.Tools.FirstOrDefault(t => t.Type == ToolType.ChamferMill);

        CutParams Cut(Tool t, double depth, double stockXY = 0, double stockZ = 0, double? step = null) =>
            new(depth, Math.Max(0.1, Math.Min(depth, step ?? rules.StepDownPerDia * t.Diameter)), stockXY, stockZ, rules.FeedXY, rules.FeedZ,
                rules.Rpm, rules.ClearanceZ, rules.RetractZ, CutDirection.Climb);

        // --- chọn dao phay cho vùng
        Tool? PickMill(double maxDia, string what, string? src, Point2D? at)
        {
            if (flats.Count == 0) { issues.Add(new Issue(Severity.Error, "NO_TOOL", "Thư viện không có dao phẳng.", at, src)); return null; }
            var t = flats.FirstOrDefault(x => x.Diameter <= maxDia + 1e-6);
            if (t != null) return t;
            t = flats[^1];
            issues.Add(new Issue(Severity.Warning, "NO_TOOL_FITS",
                $"{what}: không có dao Ø ≤ {maxDia:0.###} mm; tạm dùng Ø{t.Diameter:0.###}. Đề xuất bo góc/khấc góc (square_notches) hoặc thêm dao nhỏ hơn.", at, src));
            return t;
        }

        double Inradius(IReadOnlyList<Region> reg)
        {
            if (reg.Count == 0) return 0;
            var (mn, mx) = ContourOps.BBox(reg[0].Outer);
            double lo = 0, hi = Math.Min(mx.X - mn.X, mx.Y - mn.Y) / 2 + 0.01;
            if (hi < 0.02 || kernel.Offset(reg, -0.01).Count == 0) return 0;
            for (int i = 0; i < 18; i++) { double mid = (lo + hi) / 2; if (kernel.Offset(reg, -mid).Count > 0) lo = mid; else hi = mid; }
            return lo;
        }

        // giới hạn đường kính dao do góc trong hốc: cung lồi của hốc R → Ø ≤ 2R; góc nhọn → 0
        static double PocketCornerLimit(Contour c, bool island)
        {
            bool ccw = ContourOps.SignedArea(c) >= 0;
            bool eff = island ? !ccw : ccw;
            double best = double.PositiveInfinity;
            var segs = c.Segments;
            foreach (var s in segs)
                if (s.Kind == SegmentKind.Arc && s.Ccw == eff) best = Math.Min(best, SegmentOps.Radius(s));
            for (int k = 0; k < segs.Count; k++)
            {
                var a = segs[k]; var b = segs[(k + 1) % segs.Count];
                var ta = SegmentOps.TangentAt(a, 1); var tb = SegmentOps.TangentAt(b, 0);
                double turn = Math.Atan2(GeoMath.Cross(ta, tb), GeoMath.Dot(ta, tb));
                if (Math.Abs(turn) < 1e-6) continue;
                if (eff ? turn > 0 : turn < 0) best = 0;
            }
            return 2 * best;
        }

        Tool? PickForGroup(List<Contour> group, string what, string src, bool widthRule = true)
        {
            double lim = double.PositiveInfinity;
            for (int i = 0; i < group.Count; i++) lim = Math.Min(lim, PocketCornerLimit(group[i], i > 0));
            if (widthRule)
            {
                var reg = kernel.BuildRegions(group);
                double w = 2 * Inradius(reg);
                if (w > 0) lim = Math.Min(lim, rules.WidthFactor * w);
            }
            if (double.IsInfinity(lim)) lim = double.MaxValue;
            return PickMill(lim, what, src, group[0].Segments[0].Start);
        }

        void CheckDepth(LayerInfo li, string layer, string src)
        {
            if (!rules.StandardDepths.Any(d => Math.Abs(d - li.Depth) < 1e-6))
                issues.Add(new Issue(Severity.Warning, "ODD_DEPTH", $"Layer {layer}: độ sâu {li.Depth:0.###} không nằm trong danh sách độ sâu chuẩn.", null, src));
            if (T > 0 && li.Depth >= T - 1e-9)
                issues.Add(new Issue(Severity.Warning, "DEPTH_GE_THICKNESS", $"Layer {layer}: độ sâu {li.Depth:0.###} ≥ độ dày {T:0.###}.", null, src));
        }

        void AddChamfer(List<Operation> list, string setupId, double size, IReadOnlyList<string> ids, string name)
        {
            if (size <= 0) return;
            if (chamferTool == null) { issues.Add(new Issue(Severity.Warning, "NO_CHAMFER_TOOL", $"{name}: thư viện không có dao vát.")); return; }
            list.Add(new Operation(NextId(), $"{name} vát {size:0.###}", OpKind.Chamfer, setupId, chamferTool.Number, ids,
                Cut(chamferTool, size, step: size), new ChamferParams(size, 0)));
        }

        // --- phân loại contour
        var byLayer = dxf.Contours.GroupBy(c => c.Layer).ToList();
        foreach (var g in byLayer)
        {
            var li = Parse(g.Key);
            if (li.Kind == Kind.Other && !IsLocatingName(g.Key))
            {
                issues.Add(new Issue(Severity.Info, "IGNORED_LAYER", $"Bỏ qua layer \"{g.Key}\" ({g.Count()} đối tượng); vẫn hiển thị để gán thủ công."));
                foreach (var c in g) AddGeo(c);
            }
        }

        // --- facing
        var faceTool = tools.Tools.FirstOrDefault(t => t.Type == ToolType.FaceMill) ?? flats.FirstOrDefault();
        void AddFacing(List<Operation> list, string setupId)
        {
            if (rules.FaceAllowance <= 0 || faceTool == null) return;
            list.Add(new Operation(NextId(), "Phay mặt", OpKind.Facing, setupId, faceTool.Number, new[] { outline.Id },
                Cut(faceTool, rules.FaceAllowance, step: rules.FaceAllowance), new FacingParams(input.StockMarginXY, 70, false, 0)));
        }
        AddFacing(s1, "S1");

        // --- hốc F / B
        foreach (var kind in new[] { Kind.Front, Kind.Back })
        {
            var list = kind == Kind.Front ? s1 : s2;
            string sid = kind == Kind.Front ? "S1" : "S2";
            foreach (var g in byLayer.Where(x => Parse(x.Key).Kind == kind).OrderBy(x => x.Key, StringComparer.Ordinal))
            {
                var li = Parse(g.Key);
                var closed = g.Where(c => c.IsClosed).ToList();
                var open = g.Where(c => !c.IsClosed).ToList();
                CheckDepth(li, g.Key, g.Key);

                int n = 0;
                foreach (var grp in Nest(closed))
                {
                    n++;
                    foreach (var c in grp) AddGeo(c);
                    var tool = PickForGroup(grp, $"Hốc {g.Key} #{n}", g.Key);
                    if (tool == null) continue;
                    AddPocket(list, sid, $"{g.Key} hốc #{n}", tool, grp.Select(c => c.Id).ToList(), li);
                    AddChamfer(list, sid, li.Chamfer, new[] { grp[0].Id }, $"{g.Key} #{n}");
                }
                foreach (var oc in open)
                {
                    var step = TryOpenStep(oc, outline, flats, rules, out var reason);
                    if (step == null)
                    {
                        issues.Add(new Issue(Severity.Warning, "OPEN_CONTOUR", $"Layer {g.Key}: chuỗi không khép kín ({reason}); bỏ qua.", oc.Segments.Count > 0 ? oc.Segments[0].Start : null, oc.Id));
                        continue;
                    }
                    AddGeo(step);
                    issues.Add(new Issue(Severity.Info, "OPEN_STEP_DETECTED", $"Layer {g.Key}: nhận diện bậc hở 2 đầu, đã cắt phần ngoài 91 và đóng vùng.", null, oc.Id));
                    var tool = PickForGroup(new List<Contour> { step }, $"Bậc hở {g.Key}", g.Key);
                    if (tool == null) continue;
                    AddPocket(list, sid, $"OPEN_STEP {g.Key}", tool, new[] { step.Id }, li);
                }
            }
        }

        void AddPocket(List<Operation> list, string sid, string name, Tool tool, IReadOnlyList<string> ids, LayerInfo li)
        {
            double sxy = li.Fpc ? rules.FpcStockXY : 0, sz = li.Fpc ? rules.FpcStockZ : 0;
            list.Add(new Operation(NextId(), name, OpKind.PocketOffset, sid, tool.Number, ids, Cut(tool, li.Depth, sxy, sz),
                new PocketParams(rules.PocketStepoverPct, 0, EntryMode.Helix, 3, 0.4 * tool.Diameter, li.Fpc)));
        }

        // --- lỗ tròn
        double throughDepth = T + rules.OvercutZ;
        void AddHole(CircleFeature c, List<Operation> list, string sid, double depth, bool locatingHole)
        {
            double dia = 2 * c.Radius;
            AddCircle(c);
            var drill = drills.FirstOrDefault(t => Math.Abs(t.Diameter - dia) <= rules.DrillMatchTol + 1e-9);
            if (locatingHole)
            {
                var pilot = drills.FirstOrDefault(t => t.Diameter <= dia - 0.5);
                if (pilot != null)
                    list.Add(new Operation(NextId(), $"Khoan mồi định vị Ø{dia:0.###}", OpKind.Drill, sid, pilot.Number, new[] { c.Id }, Cut(pilot, depth, step: depth),
                        new DrillParams(depth > 3 * pilot.Diameter ? DrillCycleType.G83 : DrillCycleType.G81, pilot.Diameter, 0, 0, 0, false)));
                else issues.Add(new Issue(Severity.Info, "NO_PILOT_DRILL", $"Lỗ định vị Ø{dia:0.###}: không có mũi khoan mồi, phay xoắn trực tiếp.", c.Center, c.Id));
                AddBore(c, list, sid, depth, rules.LocatingTol);
                return;
            }
            if (drill != null)
                list.Add(new Operation(NextId(), $"Khoan Ø{dia:0.###}", OpKind.Drill, sid, drill.Number, new[] { c.Id }, Cut(drill, depth, step: depth),
                    new DrillParams(depth > 3 * dia ? DrillCycleType.G83 : DrillCycleType.G81, dia, 0, dia - rules.DrillMatchTol, dia + rules.DrillMatchTol, false)));
            else AddBore(c, list, sid, depth, rules.DrillMatchTol);
        }

        void AddBore(CircleFeature c, List<Operation> list, string sid, double depth, double tol)
        {
            double dia = 2 * c.Radius;
            var tool = flats.FirstOrDefault(t => t.Diameter <= 0.7 * dia + 1e-6);
            if (tool == null)
            {
                issues.Add(new Issue(Severity.Warning, "NO_TOOL_FOR_HOLE", $"Lỗ Ø{dia:0.###}: không có dao phay Ø ≤ {0.7 * dia:0.###} để phay xoắn.", c.Center, c.Id));
                return;
            }
            list.Add(new Operation(NextId(), $"Phay xoắn lỗ Ø{dia:0.###}", OpKind.HelixBore, sid, tool.Number, new[] { c.Id }, Cut(tool, depth),
                new DrillParams(DrillCycleType.G81, 0, 0, dia - tol, dia + tol, true)));
        }

        foreach (var c in locating) AddHole(c, s1, "S1", throughDepth, true);

        foreach (var c in dxf.Circles.Where(x => !locating.Contains(x)))
        {
            var li = Parse(c.Layer);
            switch (li.Kind)
            {
                case Kind.Front:
                    CheckDepth(li, c.Layer, c.Id);
                    AddHole(c, s1, "S1", li.Depth, false);
                    AddChamfer(s1, "S1", li.Chamfer, new[] { c.Id }, $"Lỗ Ø{2 * c.Radius:0.###}");
                    break;
                case Kind.Back:
                    CheckDepth(li, c.Layer, c.Id);
                    AddHole(c, s2, "S2", li.Depth, false);
                    AddChamfer(s2, "S2", li.Chamfer, new[] { c.Id }, $"Lỗ Ø{2 * c.Radius:0.###}");
                    break;
                default:
                    if (li.Kind == Kind.Other)
                        issues.Add(new Issue(Severity.Info, "CIRCLE_OTHER_LAYER", $"Lỗ Ø{2 * c.Radius:0.###} ở layer \"{c.Layer}\" xử lý như lỗ thủng.", c.Center, c.Id));
                    AddHole(c, s1, "S1", throughDepth, false);
                    if (li.Chamfer > 0)
                    {
                        AddChamfer(s1, "S1", li.Chamfer, new[] { c.Id }, $"Lỗ Ø{2 * c.Radius:0.###} mặt trước");
                        AddChamfer(s2, "S2", li.Chamfer, new[] { c.Id }, $"Lỗ Ø{2 * c.Radius:0.###} mặt sau");
                    }
                    break;
            }
        }

        // --- THR contour (cắt thủng)
        var thr = dxf.Contours.Where(c => Parse(c.Layer).Kind == Kind.Through).ToList();
        foreach (var c in thr.Where(c => !c.IsClosed))
            issues.Add(new Issue(Severity.Warning, "OPEN_CONTOUR", $"Layer {c.Layer}: chuỗi không khép kín; bỏ qua.", c.Segments.Count > 0 ? c.Segments[0].Start : null, c.Id));
        var thrClosed = thr.Where(c => c.IsClosed).ToList();
        foreach (var grp in Nest(thrClosed))
        {
            var c = grp[0];
            if (grp.Count > 1) issues.Add(new Issue(Severity.Warning, "THR_NESTED", "Layer THR có contour lồng nhau; chỉ cắt biên ngoài.", null, c.Id));
            AddGeo(c);
            var li = Parse(c.Layer);
            var tool = PickForGroup(new List<Contour> { c }, "Cắt thủng " + c.Id, c.Id);
            if (tool == null) continue;
            s1.Add(new Operation(NextId(), $"Cắt thủng {c.Id}", OpKind.Contour, "S1", tool.Number, new[] { c.Id }, Cut(tool, T),
                new ContourParams(ContourSide.Inside, 0.5 * tool.Diameter, rules.OvercutZ, 0, 0, 0, false)));
            if (li.Chamfer > 0)
            {
                AddChamfer(s1, "S1", li.Chamfer, new[] { c.Id }, $"Thủng {c.Id} mặt trước");
                AddChamfer(s2, "S2", li.Chamfer, new[] { c.Id }, $"Thủng {c.Id} mặt sau");
            }
        }

        // --- biên dạng 91 (cuối setup 1)
        {
            double lim = MinConcaveRadius(outline);
            lim = double.IsInfinity(lim) ? rules.OutlineMaxDia : Math.Min(rules.OutlineMaxDia, 2 * lim);
            var tool = PickMill(lim, "Biên dạng 91", outline.Id, outline.Segments[0].Start);
            if (tool != null && T > 0)
            {
                bool tabs = rules.OutlineTabCount > 0;
                double depth = tabs || rules.OutlineSkin <= 0 ? T : T - rules.OutlineSkin;
                s1.Add(new Operation(NextId(), "Cắt biên dạng 91", OpKind.Contour, "S1", tool.Number, new[] { outline.Id }, Cut(tool, depth),
                    new ContourParams(ContourSide.Outside, 0.5 * tool.Diameter, tabs || rules.OutlineSkin <= 0 ? rules.OvercutZ : 0,
                        tabs ? rules.OutlineTabCount : 0, tabs ? rules.TabWidth : 0, tabs ? rules.TabHeight : 0, false)));
            }
        }

        // --- setup
        var setups = new List<Setup> { new("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, input.Origin, T, rules.FaceAllowance) };
        if (s2.Count > 0)
        {
            var flip = input.Flip == FlipAxis.None ? FlipAxis.AboutY : input.Flip;
            if (input.Flip == FlipAxis.None) issues.Add(new Issue(Severity.Info, "FLIP_DEFAULT", "Chưa chọn trục lật: mặc định lật quanh trục Y."));
            var s2all = new List<Operation>();
            var tmp = new List<Operation>();
            AddFacing(tmp, "S2");
            s2all.AddRange(tmp); s2all.AddRange(s2);
            s2 = s2all;
            setups.Add(new Setup("S2", "MẶT SAU", "G55", flip, input.Origin, T, rules.FaceAllowance));
        }

        var ops = s1.Concat(s2).ToList();
        return new CamJob(input, frame, setups, ops, geo, circlesOut, issues);
    }

    // ------------------------------------------------------------------ helper

    /// <summary>Bán kính nhỏ nhất của góc lõm của biên (Outside): cung lõm R, góc nhọn lõm = 0.</summary>
    private static double MinConcaveRadius(Contour c) => Fillet.MinInternalCornerRadius(c);

    /// <summary>Nhóm contour kín theo lồng nhau: [biên ngoài, đảo...]; contour độ sâu lồng chẵn là biên ngoài.</summary>
    private static List<List<Contour>> Nest(IReadOnlyList<Contour> closed)
    {
        var sorted = closed.Where(c => c.Segments.Count > 0).OrderByDescending(ContourOps.Area).ToList();
        var parent = new Dictionary<Contour, Contour?>();
        var depth = new Dictionary<Contour, int>();
        foreach (var c in sorted)
        {
            var cont = sorted.Where(o => !ReferenceEquals(o, c) && ContourOps.Area(o) > ContourOps.Area(c) &&
                                         ContourOps.Contains(o, InteriorProbe(c))).OrderBy(ContourOps.Area).ToList();
            parent[c] = cont.FirstOrDefault();
            depth[c] = cont.Count;
        }
        var groups = new List<List<Contour>>();
        foreach (var c in sorted.Where(c => depth[c] % 2 == 0))
        {
            var g = new List<Contour> { c };
            g.AddRange(sorted.Where(i => depth[i] % 2 == 1 && ReferenceEquals(parent[i], c)));
            groups.Add(g);
        }
        return groups;
    }

    private static Point2D InteriorProbe(Contour c) => c.Segments[0].Start;

    /// <summary>
    /// Bậc hở: polyline hở có đoạn thò ra ngoài 91. Cắt phần ngoài, đóng bằng đoạn biên 91 phía nhỏ hơn, rồi nới ra ngoài 91 một đường kính dao.
    /// </summary>
    private Contour? TryOpenStep(Contour oc, Contour outline, IReadOnlyList<Tool> flats, RuleSet rules, out string reason)
    {
        reason = "";
        var pts = ContourOps.Flatten(oc, 0.01);
        if (pts.Count < 2) { reason = "quá ngắn"; return null; }
        var outReg = kernel.BuildRegions(new[] { outline });
        var pieces = kernel.ClipOpen(new IReadOnlyList<Point2D>[] { pts }, outReg);
        if (pieces.Count != 1 || pieces[0].Count < 2) { reason = "không cắt 91 thành 1 đoạn"; return null; }
        var p = pieces[0].ToList();
        var a = p[0]; var b = p[^1];
        if (ContourOps.Nearest(outline, a).Dist > 0.05 || ContourOps.Nearest(outline, b).Dist > 0.05) { reason = "hai đầu không chạm biên 91"; return null; }

        var ring = ContourOps.Flatten(outline, 0.01);
        if (GeoMath.Dist(ring[0], ring[^1]) < 1e-9) ring.RemoveAt(ring.Count - 1);
        Point2D Insert(Point2D q)
        {
            int best = 0; double bd = double.MaxValue; Point2D bp = q;
            for (int i = 0; i < ring.Count; i++)
            {
                var s = SegmentOps.Line(ring[i], ring[(i + 1) % ring.Count]);
                var np = SegmentOps.NearestPoint(s, q);
                double d = GeoMath.Dist(np, q);
                if (d < bd) { bd = d; best = i; bp = np; }
            }
            if (GeoMath.Dist(bp, ring[best]) < 1e-6) return ring[best];
            if (GeoMath.Dist(bp, ring[(best + 1) % ring.Count]) < 1e-6) return ring[(best + 1) % ring.Count];
            ring.Insert(best + 1, bp);
            return bp;
        }
        var pa = Insert(a);
        var pb = Insert(b);
        int ia = ring.IndexOf(pa), ib = ring.IndexOf(pb);
        if (ia == ib) { reason = "hai đầu trùng nhau"; return null; }
        int n = ring.Count;

        List<Point2D> Walk(int from, int to, int dir)
        {
            var l = new List<Point2D>();
            int i = from;
            while (i != to) { i = ((i + dir) % n + n) % n; l.Add(ring[i]); }
            return l;
        }
        List<Point2D> Poly(int dir)
        {
            var l = new List<Point2D>(p);
            var w = Walk(ib, ia, dir);
            if (w.Count > 0) w.RemoveAt(w.Count - 1);
            l.AddRange(w);
            l.Add(p[0]);
            return l;
        }
        static double Area(List<Point2D> l)
        {
            double s = 0;
            for (int i = 0; i < l.Count - 1; i++) s += GeoMath.Cross(l[i], l[i + 1]);
            return Math.Abs(s) / 2;
        }
        var c1 = Poly(1); var c2 = Poly(-1);
        var poly = Area(c1) <= Area(c2) ? c1 : c2;
        var fit = ArcFitting.FitArcs(poly, Tol.ArcFit, 5000, oc.Id + "_STEP", oc.Layer);
        if (!fit.IsClosed || fit.Segments.Count < 3) { reason = "không đóng được vùng"; return null; }

        // nới ra ngoài 91 một đường kính dao (dao chọn theo bề rộng bậc)
        var q = kernel.BuildRegions(new[] { fit });
        double w2 = 0;
        {
            var (mn, mx) = ContourOps.BBox(fit);
            double lo = 0, hi = Math.Min(mx.X - mn.X, mx.Y - mn.Y) / 2 + 0.01;
            if (hi > 0.02 && kernel.Offset(q, -0.01).Count > 0)
            {
                for (int i = 0; i < 18; i++) { double mid = (lo + hi) / 2; if (kernel.Offset(q, -mid).Count > 0) lo = mid; else hi = mid; }
                w2 = 2 * lo;
            }
        }
        var tool = flats.FirstOrDefault(t => t.Diameter <= rules.WidthFactor * w2 + 1e-6) ?? (flats.Count > 0 ? flats[^1] : null);
        double ext = tool?.Diameter ?? 3;
        var (omn, omx) = ContourOps.BBox(outline);
        double pad = ext * 4 + 20;
        var big = new Contour("big", new[]
        {
            SegmentOps.Line(new(omn.X - pad, omn.Y - pad), new(omx.X + pad, omn.Y - pad)), SegmentOps.Line(new(omx.X + pad, omn.Y - pad), new(omx.X + pad, omx.Y + pad)),
            SegmentOps.Line(new(omx.X + pad, omx.Y + pad), new(omn.X - pad, omx.Y + pad)), SegmentOps.Line(new(omn.X - pad, omx.Y + pad), new(omn.X - pad, omn.Y - pad)),
        }, true, "");
        var outside = kernel.Boolean(BoolOp.Difference, kernel.BuildRegions(new[] { big }), outReg);
        var rim = kernel.Boolean(BoolOp.Intersection, kernel.Offset(q, ext), outside);
        var union = kernel.Boolean(BoolOp.Union, q, rim);
        if (union.Count == 0) { reason = "nới vùng thất bại"; return null; }
        var best2 = union.OrderByDescending(r => ContourOps.Area(r.Outer)).First();
        return best2.Outer with { Id = oc.Id + "_STEP", Layer = oc.Layer };
    }
}
