using System.Globalization;
using System.Text.RegularExpressions;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.Post;

/// <summary>
/// Đọc lại G-code Fanuc và kiểm tra an toàn: dấu chấm thập phân, bán kính cung (và R với 360°), rapid xuống Z âm,
/// G43 sau mỗi M06, F &gt; 0 trước chuyển động cắt đầu tiên, S ≤ MaxRpm, ký tự ngoài ASCII, G90 trước M30.
/// </summary>
public sealed partial class FanucValidator : IGcodeValidator
{
    [GeneratedRegex(@"([A-Z])\s*([-+]?[0-9]*\.?[0-9]*)")]
    private static partial Regex WordRegex();

    private static readonly HashSet<char> DotRequired = new() { 'X', 'Y', 'Z', 'I', 'J', 'K', 'R', 'Q', 'F' };

    private readonly IReadOnlyDictionary<int, int>? _toolToH;

    /// <summary>Không có bản đồ T→H: mặc định H phải bằng số dao T.</summary>
    public FanucValidator() { }

    /// <summary>Bản đồ T → H thật sự dùng (Tool.H = 0 nghĩa là H = T).</summary>
    public FanucValidator(IReadOnlyDictionary<int, int> toolToH) { _toolToH = toolToH; }

    public IReadOnlyList<Issue> Validate(string gcode, MachineConfig m)
    {
        var issues = new List<Issue>();
        var lines = gcode.Replace("\r\n", "\n").Split('\n');

        bool absolute = true;
        double? x = null, y = null, z = null;
        int motion = -1;
        double feed = 0;
        bool needG43 = false;
        bool sawM30 = false;
        bool absoluteAtM30 = true;
        int firstSig = -1, lastSig = -1;
        bool cycleActive = false;      // đang trong chu trình khoan (G73/G81..G89)
        bool afterG80 = false;         // vừa G80: khối chuyển động kế tiếp bắt buộc có G00/G01/G02/G03 tường minh
        int comp = 0;                  // 0, 41, 42
        int? currentT = null;

        void Err(int ln, string code, string msg) => issues.Add(new Issue(Severity.Error, code, $"Dòng {ln}: {msg}", null, $"dòng {ln}"));
        void Warn(int ln, string code, string msg) => issues.Add(new Issue(Severity.Warning, code, $"Dòng {ln}: {msg}", null, $"dòng {ln}"));

        for (int li = 0; li < lines.Length; li++)
        {
            int ln = li + 1;
            string raw = lines[li];
            if (raw.Length == 0) continue;
            if (raw.Any(ch => ch > 127)) Err(ln, "NON_ASCII", "có ký tự ngoài ASCII (Fanuc không đọc được).");

            // bỏ chú thích; ngoặc lồng/thiếu → lỗi
            string code = StripComments(raw, out bool badParen);
            if (badParen) Err(ln, "BAD_COMMENT", "ngoặc chú thích bị lồng hoặc thiếu.");
            code = code.Trim().ToUpperInvariant();
            if (code.Length == 0) continue;
            if (firstSig < 0) firstSig = li;
            lastSig = li;
            if (code == "%") continue;

            var words = new List<(char L, string V)>();
            foreach (Match mt in WordRegex().Matches(code))
                words.Add((mt.Groups[1].Value[0], mt.Groups[2].Value));

            double? Val(char l)
            {
                foreach (var (L, V) in words)
                    if (L == l && double.TryParse(V, NumberStyles.Float, CultureInfo.InvariantCulture, out var d)) return d;
                return null;
            }
            bool Has(char l) => words.Any(w => w.L == l);

            // dấu chấm thập phân
            foreach (var (L, V) in words)
                if (DotRequired.Contains(L) && V.Length > 0 && !V.Contains('.'))
                    Err(ln, "NO_DECIMAL_POINT", $"giá trị {L}{V} thiếu dấu chấm thập phân (máy IS-B hiểu sai đơn vị, có thể đâm dao).");

            // G-code của khối
            var gs = words.Where(w => w.L == 'G' && w.V.Length > 0).Select(w => (int)Math.Round(double.Parse(w.V, CultureInfo.InvariantCulture))).ToList();
            var ms = words.Where(w => w.L == 'M' && w.V.Length > 0).Select(w => (int)Math.Round(double.Parse(w.V, CultureInfo.InvariantCulture))).ToList();

            if (gs.Contains(90)) absolute = true;
            if (gs.Contains(91)) absolute = false;

            var s = Val('S');
            if (s > m.MaxRpm) Err(ln, "RPM_OVER", $"S{s:0} vượt tốc độ tối đa {m.MaxRpm:0}.");

            if (Val('F') is { } fw && fw > m.MaxFeed + 1e-9) Err(ln, "FEED_OVER", $"F{fw:0.###} vượt tốc độ ăn dao tối đa của máy {m.MaxFeed:0.###}.");
            if (Val('F') is { } fz && fz <= 0) Err(ln, "FEED_NONPOSITIVE", $"F{fz:0.###} phải lớn hơn 0.");

            if (Val('T') is { } tw) currentT = (int)Math.Round(tw);

            if (ms.Contains(6))
            {
                needG43 = true;
                if (comp != 0) Err(ln, "COMP_ACTIVE_AT_M06", "đổi dao khi bù bán kính (G41/G42) chưa hủy bằng G40.");
            }
            if (gs.Contains(43))
            {
                needG43 = false;
                if (!Has('H')) Err(ln, "G43_NO_H", "G43 thiếu H.");
                else if (currentT is { } tn && Val('H') is { } hv)
                {
                    int expectH = _toolToH != null && _toolToH.TryGetValue(tn, out var mapped) ? mapped : tn;
                    if ((int)Math.Round(hv) != expectH)
                        Err(ln, "T_H_MISMATCH", $"G43 H{(int)Math.Round(hv):00} không khớp dao T{tn:00} (cần H{expectH:00}) — bù chiều dài sai có thể đâm dao.");
                }
            }
            if (ms.Contains(30))
            {
                sawM30 = true; absoluteAtM30 = absolute;
                if (comp != 0) Err(ln, "COMP_ACTIVE_AT_END", "kết thúc chương trình khi bù bán kính (G41/G42) chưa hủy bằng G40.");
            }

            if (gs.Contains(28) || gs.Contains(53))
            {
                x = y = z = null;
                motion = -1;
                afterG80 = false;
                continue;
            }

            bool hasMotionWords = Has('X') || Has('Y') || Has('Z');
            bool explicitMotion = gs.Any(g => g is 0 or 1 or 2 or 3);
            bool isCycle = gs.Any(g => g is 73 or 81 or 82 or 83 or 85 or 86 or 89);

            // --- bù bán kính dao
            if (gs.Contains(40)) comp = 0;
            if (gs.Contains(41) || gs.Contains(42))
            {
                if (!Has('D')) Err(ln, "COMP_NO_D", "G41/G42 thiếu địa chỉ D.");
                int effective = explicitMotion ? gs.Last(g => g is 0 or 1 or 2 or 3) : motion;
                if (effective is 2 or 3) Err(ln, "COMP_ON_ARC", "G41/G42 không được bật trên khối cung G02/G03 (alarm PS0034).");
                if (!hasMotionWords) Warn(ln, "COMP_NO_MOVE", "G41/G42 bật mà khối không có chuyển động XY.");
                comp = gs.Contains(41) ? 41 : 42;
            }

            // --- chu trình khoan: kiểm tra riêng
            if (gs.Contains(80)) { cycleActive = false; afterG80 = true; }
            if (isCycle)
            {
                if (gs.Any(g => g is 73 or 83) && (Val('Q') is not { } q || q <= 0))
                    Err(ln, "DRILL_Q_INVALID", "G73/G83 cần Q > 0 (Q thiếu hoặc ≤ 0 gây alarm hoặc khoan không đứt phoi).");
                if (Val('R') is { } rr && Val('Z') is { } zz2 && absolute && rr <= zz2 + 1e-9)
                    Err(ln, "CYCLE_R_BELOW_Z", $"mặt R{rr:0.###} không cao hơn đáy Z{zz2:0.###}.");
                cycleActive = true;
                afterG80 = false;
            }

            if (explicitMotion) afterG80 = false;
            else if (afterG80 && hasMotionWords && !isCycle && !gs.Contains(80))
            {
                Err(ln, "MODAL_AFTER_G80", "sau G80 khối chuyển động không có G00/G01/G02/G03 tường minh (trạng thái modal không xác định).");
                afterG80 = false;
            }

            foreach (int g in gs) if (g is 0 or 1 or 2 or 3) { motion = g; cycleActive = false; }
            if (gs.Contains(80)) motion = -1;

            // --- G00 trong G91 (trừ G28 đã xử lý ở trên)
            if (!absolute)
            {
                int eff = explicitMotion ? gs.Last(g => g is 0 or 1 or 2 or 3) : motion;
                if (hasMotionWords && eff == 0) Err(ln, "G00_IN_G91", "G00 trong chế độ tương đối G91 (chỉ cho phép G91 G28) — dễ chạy sai vị trí.");
                else if (hasMotionWords && eff is 1 or 2 or 3) Warn(ln, "CUT_IN_G91", "chuyển động cắt trong chế độ tương đối G91.");
                x = y = z = null;
                continue;
            }

            if (!isCycle && (motion < 0 || !(hasMotionWords || explicitMotion))) continue;

            double? nx = Val('X') ?? x, ny = Val('Y') ?? y, nz = Val('Z') ?? z;

            if (isCycle)
            {
                if (needG43) Err(ln, "NO_G43_AFTER_M06", "chu trình khoan chạy khi chưa có G43 sau M06.");
                var f = Val('F');
                if (f != null) feed = f.Value;
                if (feed <= 0) Err(ln, "NO_FEED", "chu trình khoan chưa có F > 0.");
                if (!Has('R') && Has('X') && Has('Y') && Has('Z')) Warn(ln, "CYCLE_NO_R", "chu trình khoan thiếu R.");
                x = nx; y = ny;
                continue;
            }

            if (cycleActive) { x = nx; y = ny; continue; }   // khối chỉ có X Y trong chu trình = lỗ kế tiếp

            if (motion == 0)
            {
                bool xy = Has('X') || Has('Y');
                if (comp != 0 && xy) Warn(ln, "COMP_G00", "G00 chạy XY khi đang bù bán kính dao.");
                if (Val('Z') is { } zz && zz < -1e-9) Err(ln, "RAPID_BELOW_Z0", $"G00 xuống Z{zz:0.###} (dưới mặt phôi).");
                else if (xy && nz is { } zc && zc < -1e-9) Err(ln, "RAPID_BELOW_Z0", "G00 chạy XY khi Z đang dưới mặt phôi.");
            }
            else if (motion is 1 or 2 or 3)
            {
                if (needG43) Err(ln, "NO_G43_AFTER_M06", "chuyển động cắt khi chưa có G43 sau M06.");
                var f = Val('F');
                if (f != null) feed = f.Value;
                if (feed <= 0) Err(ln, "NO_FEED", "chuyển động cắt chưa có F > 0.");

                if (motion is 2 or 3) CheckArc(ln, x, y, nx, ny, Val('I'), Val('J'), Val('R'), Err);
            }
            x = nx; y = ny; z = nz;
        }

        if (firstSig < 0 || lines[firstSig].Trim() != "%") Warn(firstSig + 1, "NO_PERCENT_START", "file nên bắt đầu bằng %.");
        if (lastSig < 0 || lines[lastSig].Trim() != "%") Warn(lastSig + 1, "NO_PERCENT_END", "file nên kết thúc bằng %.");
        if (!sawM30) issues.Add(new Issue(Severity.Error, "NO_M30", "Chương trình không có M30."));
        else if (!absoluteAtM30) issues.Add(new Issue(Severity.Error, "NO_G90_BEFORE_M30", "Chưa trả về G90 trước M30."));
        return issues;
    }

    private static void CheckArc(int ln, double? sx, double? sy, double? ex, double? ey, double? i, double? j, double? r,
        Action<int, string, string> err)
    {
        if (sx == null || sy == null || ex == null || ey == null) return;
        bool full = Math.Abs(ex.Value - sx.Value) < 1e-9 && Math.Abs(ey.Value - sy.Value) < 1e-9;
        if (r != null && (i != null || j != null))
        {
            err(ln, "ARC_R_AND_IJ", "cung vừa có R vừa có I/J.");
            return;
        }
        if (r != null)
        {
            if (full) { err(ln, "ARC_360_WITH_R", "cung 360° (điểm đầu ≡ điểm cuối) không dùng được R, phải dùng I J."); return; }
            double half = GeoMath.Dist(new Point2D(sx.Value, sy.Value), new Point2D(ex.Value, ey.Value)) / 2;
            if (Math.Abs(r.Value) < half - Tol.ArcRadiusCheck) err(ln, "ARC_R_TOO_SMALL", $"|R|={Math.Abs(r.Value):0.###} nhỏ hơn nửa dây cung {half:0.###}.");
            return;
        }
        if (i == null && j == null) { err(ln, "ARC_NO_CENTER", "cung thiếu I/J (hoặc R)."); return; }
        double ii = i ?? 0, jj = j ?? 0;
        double rs = Math.Sqrt(ii * ii + jj * jj);
        double re = Math.Sqrt(Math.Pow(ex.Value - (sx.Value + ii), 2) + Math.Pow(ey.Value - (sy.Value + jj), 2));
        if (Math.Abs(rs - re) > Tol.ArcRadiusCheck + 1e-9)
            err(ln, "ARC_RADIUS_MISMATCH", $"bán kính đầu {rs:0.0000} ≠ cuối {re:0.0000} (chênh {Math.Abs(rs - re):0.0000} > {Tol.ArcRadiusCheck}) → alarm PS0020.");
    }

    private static string StripComments(string s, out bool bad)
    {
        bad = false;
        var sb = new System.Text.StringBuilder();
        int depth = 0;
        foreach (char ch in s)
        {
            if (ch == '(') { if (depth > 0) bad = true; depth++; continue; }
            if (ch == ')') { if (depth == 0) bad = true; else depth--; continue; }
            if (depth == 0) sb.Append(ch);
        }
        if (depth != 0) bad = true;
        return sb.ToString();
    }
}
