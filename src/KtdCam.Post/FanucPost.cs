using System.Text;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Post;

/// <summary>
/// Post Fanuc 0i-MF/31i-B 3 trục. Mọi giá trị X Y Z I J R Q F đều có dấu chấm, 3 chữ số lẻ bỏ số 0 thừa; cung xuất I/J
/// (R tuỳ chọn, cung 360° luôn I/J); chênh bán kính đầu/cuối cung sau làm tròn &gt; Tol.ArcRadiusCheck thì tách thành G01
/// (tránh PS0020). Dòng CRLF, bao bởi %, kết thúc G90 M30.
/// </summary>
public sealed class FanucPost : IPostProcessor
{
    public PostOutput Post(CamJob job, Setup setup, IReadOnlyList<Toolpath> paths, ToolLibrary tools, MachineConfig m, PostOptions o)
    {
        var w = new Writer(m, o);
        var issues = new List<Issue>();
        var ops = new Dictionary<string, Operation>();
        foreach (var op in job.Operations) ops.TryAdd(op.Id, op);
        // bản đồ T → H thật sự dùng trong chương trình (Tool.H = 0 nghĩa là H = số dao)
        var toolToH = tools.Tools.ToDictionary(t => t.Number, t => t.H != 0 ? t.H : t.Number);
        IGcodeValidator validator = new FanucValidator(toolToH);

        var mine = new List<Toolpath>();
        foreach (var p in paths)
        {
            if (p.SetupId != setup.Id)
                issues.Add(new Issue(Severity.Error, "POST_SETUP_MISMATCH", $"Toolpath '{p.OperationId}' thuộc setup '{p.SetupId}', không phải '{setup.Id}'.", null, p.OperationId));
            else mine.Add(p);
        }

        // ---- đầu chương trình ----
        w.Line("%");
        string name = GcodeFormat.Comment(o.ProgramName);
        w.Line($"O{o.ProgramNumber:0000}" + (name.Length > 0 ? $" ({name})" : ""));
        foreach (int tn in mine.Select(p => p.ToolNumber).Distinct())
        {
            var t = tools.Find(tn);
            if (t == null)
                issues.Add(new Issue(Severity.Error, "TOOL_NOT_FOUND", $"Không tìm thấy dao T{tn} trong thư viện dao.", null, null));
            else
                w.Line($"({GcodeFormat.Comment($"T{t.Number} D{GcodeFormat.Num(t.Diameter, o.Decimals)} {TypeName(t.Type)}")})");
        }
        w.Line("G21");
        w.Line("G17 G40 G49 G80 G90 G94");

        // ---- thân ----
        int currentTool = -1;
        bool coolantOn = false;
        foreach (var p in mine)
        {
            var tool = tools.Find(p.ToolNumber);
            int h = tool != null && tool.H != 0 ? tool.H : p.ToolNumber;
            double rpm = Math.Min(p.Rpm, m.MaxRpm);
            if (p.Rpm > m.MaxRpm)
                issues.Add(new Issue(Severity.Warning, "RPM_CLAMPED", $"Tốc độ trục chính S{p.Rpm:0} vượt giới hạn máy, kẹp về S{m.MaxRpm:0}.", null, p.OperationId));
            if (p.ToolNumber != currentTool)
            {
                if (currentTool >= 0) w.ToolChangeRetract();
                w.Line($"T{p.ToolNumber:00} M06");
                w.Line($"G00 G90 {setup.Wcs} X{w.Fmt(p.Start.X)} Y{w.Fmt(p.Start.Y)}");
                w.SetRapidAt(p.Start.X, p.Start.Y);
                w.Line($"S{GcodeFormat.Int(rpm)} M03");
                w.Rpm = rpm;
                string g43 = o.UseG43 ? $"G43 H{h:00} " : "";
                w.Line($"{g43}Z{w.Fmt(m.SafeZ)}" + (p.Coolant ? " M08" : ""));
                w.SetZ(m.SafeZ);
                coolantOn = p.Coolant;
                currentTool = p.ToolNumber;
            }
            else
            {
                if (Math.Abs(rpm - w.Rpm) > 0.5)
                {
                    w.Line($"S{GcodeFormat.Int(rpm)} M03");
                    w.Rpm = rpm;
                }
                if (p.Coolant != coolantOn)
                {
                    w.Line(p.Coolant ? "M08" : "M09");
                    coolantOn = p.Coolant;
                }
            }

            // bù bán kính dao: chỉ cho nguyên công Contour có Side Inside/Outside (phay thuận → G41, phay nghịch → G42)
            string? compG = null;
            int dNum = tool != null && tool.D != 0 ? tool.D : p.ToolNumber;
            if (o.UseCutterComp && ops.TryGetValue(p.OperationId, out var cop) && cop.Kind == OpKind.Contour
                && cop.Params is ContourParams cpar && cpar.Side != ContourSide.On)
            {
                compG = cop.Cut.Dir == CutDirection.Climb ? "G41" : "G42";
                issues.Add(new Issue(Severity.Info, "COMP_WEAR_ONLY",
                    $"Nguyên công '{p.OperationId}': đường dao đã là quỹ đạo tâm dao nên {compG} D{dNum:00} chỉ để chỉnh mòn — đặt D{dNum:00} = 0 (danh nghĩa); KHÔNG nhập bán kính dao vào D{dNum:00} (sẽ bù đôi, hỏng phôi).",
                    null, p.OperationId));
                w.Line($"({GcodeFormat.Comment($"{compG} D{dNum:00} CHI CHINH MON, D{dNum:00}=0 DANH NGHIA")})");
            }

            foreach (var item in p.Items)
            {
                switch (item)
                {
                    case PathComment c:
                        {
                            string t = GcodeFormat.Comment(c.Text);
                            if (t.Length > 0) w.Line($"({t})");
                            break;
                        }
                    case Move mv:
                        if (compG != null && w.CompActive && mv.Type == MoveType.Rapid) w.CancelComp();
                        w.EmitMove(mv, issues, p.OperationId, compG, dNum);
                        break;
                    case DrillCycle dc:
                        if (w.CompActive) w.CancelComp();
                        w.EmitDrill(dc, issues, p.OperationId);
                        break;
                }
            }
            if (w.CompActive) w.CancelComp();
        }

        // ---- cuối chương trình ----
        w.Line($"G00 Z{w.Fmt(m.SafeZ)}");
        w.Line("M09");
        w.Line("M05");
        w.Line("G91 G28 Z0.");
        w.Line("G28 Y0.");
        w.Line("G90");
        w.Line("M30");
        w.Line("%");

        string text = w.ToString();
        issues.AddRange(w.Issues);
        issues.AddRange(validator.Validate(text, m));
        return new PostOutput(text, issues);
    }

    private static string TypeName(ToolType t) => t switch
    {
        ToolType.FlatEndMill => "FLAT EM",
        ToolType.BallEndMill => "BALL EM",
        ToolType.Drill => "DRILL",
        ToolType.SpotDrill => "SPOT DRILL",
        ToolType.ChamferMill => "CHAMFER MILL",
        ToolType.FaceMill => "FACE MILL",
        _ => "TOOL",
    };

    // ------------------------------------------------------------------------------------------------

    private sealed class Writer
    {
        private readonly StringBuilder _sb = new();
        private readonly MachineConfig _m;
        private readonly int _dec;
        public readonly List<Issue> Issues = new();

        private double _x, _y, _z;
        private int _mode = -1;          // 0,1,2,3 ; -1 chưa biết
        private double _feed = -1;
        public double Rpm = -1;
        public bool CompActive { get; private set; }
        public double Z => _z;

        public void CancelComp()
        {
            Line("G40");
            CompActive = false;
        }

        public Writer(MachineConfig m, PostOptions o)
        {
            _m = m; _dec = Math.Clamp(o.Decimals, 0, 4);
        }

        public string Fmt(double v) => GcodeFormat.Num(v, _dec);
        private double R(double v) => GcodeFormat.Round(v, _dec);

        public void Line(string s) => _sb.Append(s).Append("\r\n");
        public override string ToString() => _sb.ToString();

        public void SetRapidAt(double x, double y) { _x = R(x); _y = R(y); _mode = 0; _feed = -1; }
        public void SetZ(double z) { _z = R(z); _mode = 0; }

        public void ToolChangeRetract()
        {
            Line("M09");
            Line("M05");
            if (_m.ToolChangeNeedsZHome)
            {
                Line("G91 G28 Z0.");
                Line("G90");
            }
            else Line($"G00 G90 Z{Fmt(_m.SafeZ)}");
            _mode = -1;
        }

        // ---------------------------------------------------------------- Move

        public void EmitMove(Move mv, List<Issue> issues, string opId, string? compG = null, int dNum = 0)
        {
            double ex = R(mv.End.X), ey = R(mv.End.Y), ez = R(mv.End.Z);
            switch (mv.Type)
            {
                case MoveType.Rapid:
                    EmitRapid(ex, ey, ez);
                    break;
                case MoveType.Linear:
                    {
                        // G41/G42 chỉ được bật trên khối G01 có chuyển động XY, khi dao đã ở độ sâu cắt (Z < 0)
                        bool startComp = compG != null && !CompActive && _z < -1e-9 && (Differs(ex, _x) || Differs(ey, _y));
                        EmitLinear(ex, ey, ez, mv.Feed, issues, opId, startComp ? compG : null, dNum);
                        if (startComp) CompActive = true;
                    }
                    break;
                default:
                    EmitArc(mv, ex, ey, ez, issues, opId);
                    break;
            }
        }

        private void EmitRapid(double ex, double ey, double ez)
        {
            bool xy = Differs(ex, _x) || Differs(ey, _y);
            bool zc = Differs(ez, _z);
            if (!xy && !zc) return;
            if (xy && zc)
            {
                // Z lên thì lên trước rồi mới chạy XY; Z xuống thì chạy XY trước rồi xuống: không bao giờ chéo ở độ cao thấp.
                if (ez > _z) { RapidBlock(null, null, ez); RapidBlock(ex, ey, null); }
                else { RapidBlock(ex, ey, null); RapidBlock(null, null, ez); }
                return;
            }
            RapidBlock(xy ? ex : null, xy ? ey : null, zc ? ez : null);
        }

        private void RapidBlock(double? x, double? y, double? z)
        {
            var sb = new StringBuilder();
            if (_mode != 0) sb.Append("G00 ");
            if (x != null && Differs(x.Value, _x)) { sb.Append('X').Append(Fmt(x.Value)).Append(' '); _x = x.Value; }
            if (y != null && Differs(y.Value, _y)) { sb.Append('Y').Append(Fmt(y.Value)).Append(' '); _y = y.Value; }
            if (z != null && Differs(z.Value, _z)) { sb.Append('Z').Append(Fmt(z.Value)).Append(' '); _z = z.Value; }
            string line = sb.ToString().TrimEnd();
            if (line.Length == 0 || line == "G00") return;
            _mode = 0;
            Line(line);
        }

        private void EmitLinear(double ex, double ey, double ez, double feed, List<Issue> issues, string opId, string? compG = null, int dNum = 0)
        {
            bool dx = Differs(ex, _x), dy = Differs(ey, _y), dz = Differs(ez, _z);
            if (!dx && !dy && !dz) return;
            var sb = new StringBuilder();
            if (_mode != 1 || compG != null) sb.Append("G01 ");
            if (compG != null) sb.Append(compG).Append(' ');
            if (dx) sb.Append('X').Append(Fmt(ex)).Append(' ');
            if (dy) sb.Append('Y').Append(Fmt(ey)).Append(' ');
            if (dz) sb.Append('Z').Append(Fmt(ez)).Append(' ');
            if (compG != null) sb.Append('D').Append(dNum.ToString("00", System.Globalization.CultureInfo.InvariantCulture)).Append(' ');
            AppendFeed(sb, feed, issues, opId);
            _x = ex; _y = ey; _z = ez; _mode = 1;
            Line(sb.ToString().TrimEnd());
        }

        private void AppendFeed(StringBuilder sb, double feed, List<Issue> issues, string opId)
        {
            double f = feed > 0 ? Math.Min(feed, _m.MaxFeed) : _feed;
            if (feed > _m.MaxFeed)
                issues.Add(new Issue(Severity.Info, "FEED_CLAMPED", $"Tốc độ ăn dao {feed:0.#} vượt giới hạn máy, kẹp về {_m.MaxFeed:0.#}.", null, opId));
            if (f <= 0)
            {
                issues.Add(new Issue(Severity.Error, "POST_NO_FEED", "Đoạn cắt không có tốc độ ăn dao (F).", null, opId));
                return;
            }
            if (Math.Abs(f - _feed) > 1e-9)
            {
                sb.Append('F').Append(Fmt(f)).Append(' ');
                _feed = f;
            }
        }

        private void EmitArc(Move mv, double ex, double ey, double ez, List<Issue> issues, string opId)
        {
            bool ccw = mv.Type == MoveType.ArcCCW;
            if (mv.Center is not { } c)
            {
                issues.Add(new Issue(Severity.Error, "POST_ARC_NO_CENTER", "Cung không có tâm.", null, opId));
                return;
            }
            double i = R(c.X - _x), j = R(c.Y - _y);
            double rs = Math.Sqrt(i * i + j * j);
            double re = Math.Sqrt(Math.Pow(ex - (_x + i), 2) + Math.Pow(ey - (_y + j), 2));
            bool full = Math.Abs(ex - _x) < 1e-9 && Math.Abs(ey - _y) < 1e-9;

            if (Math.Abs(rs - re) > Tol.ArcRadiusCheck + 1e-9 || rs < 1e-9)
            {
                issues.Add(new Issue(Severity.Warning, "POST_ARC_TO_LINES",
                    $"Cung lệch bán kính đầu/cuối {Math.Abs(rs - re):0.0000} mm (> {Tol.ArcRadiusCheck}), đã tách thành các đoạn G01 để tránh alarm PS0020.",
                    new Point2D(ex, ey), opId));
                SplitArc(mv, c, ccw, ex, ey, ez, issues, opId);
                return;
            }

            var sb = new StringBuilder();
            sb.Append(ccw ? "G03 " : "G02 ");
            sb.Append('X').Append(Fmt(ex)).Append(' ').Append('Y').Append(Fmt(ey)).Append(' ');
            if (Differs(ez, _z)) sb.Append('Z').Append(Fmt(ez)).Append(' ');

            if (_m.ArcsAsIJ || full)
            {
                sb.Append('I').Append(Fmt(i)).Append(' ').Append('J').Append(Fmt(j)).Append(' ');
            }
            else
            {
                double sweep = SweepAbs(_x, _y, ex, ey, _x + i, _y + j, ccw);
                double rad = (rs + re) / 2;
                // gần nửa vòng tròn (dây ≈ 2R) dạng R mất ổn định số học → dùng I/J
                bool nearSemi = Math.Abs(sweep - Math.PI) < 0.01;
                if (rad > _m.MaxArcRadius || nearSemi)
                {
                    sb.Append('I').Append(Fmt(i)).Append(' ').Append('J').Append(Fmt(j)).Append(' ');
                }
                else
                {
                    sb.Append('R').Append(Fmt(sweep > Math.PI + 1e-9 ? -rad : rad)).Append(' ');
                }
            }
            AppendFeed(sb, mv.Feed, issues, opId);
            _x = ex; _y = ey; _z = ez; _mode = ccw ? 3 : 2;
            Line(sb.ToString().TrimEnd());
        }

        private static double SweepAbs(double sx, double sy, double ex, double ey, double cx, double cy, bool ccw)
        {
            double a0 = Math.Atan2(sy - cy, sx - cx), a1 = Math.Atan2(ey - cy, ex - cx);
            double d = ccw ? GeoMath.NormalizeAngle(a1 - a0) : GeoMath.NormalizeAngle(a0 - a1);
            return d;
        }

        private void SplitArc(Move mv, Point2D c, bool ccw, double ex, double ey, double ez, List<Issue> issues, string opId)
        {
            var start = new Point2D(_x, _y);
            double r = (GeoMath.Dist(start, c) + GeoMath.Dist(new Point2D(ex, ey), c)) / 2;
            var seg = SegmentOps.Arc(start, new Point2D(ex, ey), c, ccw);
            double sweep = Math.Abs(SegmentOps.Sweep(seg));
            if (sweep < 1e-9) sweep = GeoMath.TwoPi;
            int n = ContourOps.ArcSegmentCount(r, sweep, Tol.Flatten);
            double z0 = _z;
            double a0 = SegmentOps.StartAngle(seg);
            double dir = ccw ? 1 : -1;
            for (int k = 1; k <= n; k++)
            {
                double t = (double)k / n;
                double px, py;
                if (k == n) { px = ex; py = ey; }
                else
                {
                    double ang = a0 + dir * sweep * t;
                    px = c.X + r * Math.Cos(ang); py = c.Y + r * Math.Sin(ang);
                }
                EmitLinear(R(px), R(py), R(z0 + (ez - z0) * t), mv.Feed, issues, opId);
            }
        }

        // ---------------------------------------------------------------- khoan

        public void EmitDrill(DrillCycle dc, List<Issue> issues, string opId)
        {
            if (dc.Holes.Count == 0) return;
            if (Differs(R(dc.InitialZ), _z)) RapidBlock(null, null, R(dc.InitialZ));
            var type = dc.Type;
            if (type is DrillCycleType.G83 or DrillCycleType.G73 && R(Math.Abs(dc.Peck)) <= 0)
            {
                issues.Add(new Issue(Severity.Warning, "POST_PECK_ZERO",
                    $"Chu trình {type} có bước khoan Q ≤ 0 (Q0 gây alarm), đã đổi sang G81.", null, opId));
                type = DrillCycleType.G81;
            }
            if (R(dc.RPlane) <= R(dc.ZBottom))
                issues.Add(new Issue(Severity.Error, "POST_DRILL_R_BELOW_Z", $"Mặt R ({Fmt(dc.RPlane)}) không cao hơn đáy lỗ Z ({Fmt(dc.ZBottom)}).", null, opId));
            double feed = Math.Min(dc.Feed, _m.MaxFeed);
            if (dc.Feed > _m.MaxFeed)
                issues.Add(new Issue(Severity.Info, "FEED_CLAMPED", $"Tốc độ khoan {dc.Feed:0.#} vượt giới hạn máy, kẹp về {_m.MaxFeed:0.#}.", null, opId));
            if (feed <= 0)
                issues.Add(new Issue(Severity.Error, "POST_NO_FEED", "Chu trình khoan không có tốc độ ăn dao (F).", null, opId));
            string g = type switch { DrillCycleType.G81 => "G81", DrillCycleType.G82 => "G82", DrillCycleType.G83 => "G83", _ => "G73" };
            bool first = true;
            foreach (var h in dc.Holes)
            {
                double hx = R(h.X), hy = R(h.Y);
                var sb = new StringBuilder();
                if (first)
                {
                    sb.Append("G98 ").Append(g).Append(' ');
                    sb.Append('X').Append(Fmt(hx)).Append(' ').Append('Y').Append(Fmt(hy)).Append(' ');
                    sb.Append('Z').Append(Fmt(dc.ZBottom)).Append(' ').Append('R').Append(Fmt(dc.RPlane)).Append(' ');
                    if (type is DrillCycleType.G83 or DrillCycleType.G73) sb.Append('Q').Append(Fmt(Math.Abs(dc.Peck))).Append(' ');
                    if (type == DrillCycleType.G82) sb.Append('P').Append(GcodeFormat.Int(dc.DwellSec * 1000)).Append(' ');
                    sb.Append('F').Append(Fmt(feed));
                    _feed = feed;
                    first = false;
                }
                else
                {
                    sb.Append('X').Append(Fmt(hx)).Append(' ').Append('Y').Append(Fmt(hy));
                }
                _x = hx; _y = hy;
                Line(sb.ToString());
            }
            Line("G80");
            _z = R(dc.InitialZ);
            _mode = -1;
        }

        private static bool Differs(double a, double b) => Math.Abs(a - b) > 1e-9;
    }
}
