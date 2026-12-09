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
            var gs = words.Where(w => w.L == 'G').Select(w => (int)Math.Round(double.Parse(w.V, CultureInfo.InvariantCulture))).ToList();
            var ms = words.Where(w => w.L == 'M').Select(w => (int)Math.Round(double.Parse(w.V, CultureInfo.InvariantCulture))).ToList();

            if (gs.Contains(90)) absolute = true;
            if (gs.Contains(91)) absolute = false;

            var s = Val('S');
            if (s > m.MaxRpm) Err(ln, "RPM_OVER", $"S{s:0} vượt tốc độ tối đa {m.MaxRpm:0}.");

            if (ms.Contains(6)) needG43 = true;
            if (gs.Contains(43))
            {
                needG43 = false;
                if (!Has('H')) Err(ln, "G43_NO_H", "G43 thiếu H.");
            }
            if (ms.Contains(30)) { sawM30 = true; absoluteAtM30 = absolute; }

            if (gs.Contains(28) || gs.Contains(53))
            {
                x = y = z = null;
                motion = -1;
                continue;
            }

            bool isCycle = gs.Any(g => g is 73 or 81 or 82 or 83 or 85 or 86 or 89);
            if (gs.Contains(80)) motion = -1;
            foreach (int g in gs) if (g is 0 or 1 or 2 or 3) motion = g;

            bool hasMotionWords = Has('X') || Has('Y') || Has('Z');
            if (!isCycle && (motion < 0 || !(hasMotionWords || gs.Any(g => g is 0 or 1 or 2 or 3)))) continue;
            if (!absolute) { x = y = z = null; continue; }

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

            if (motion == 0)
            {
                bool xy = Has('X') || Has('Y');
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
        if (Math.Abs(rs - re) > Tol.ArcRadiusCheck)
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
