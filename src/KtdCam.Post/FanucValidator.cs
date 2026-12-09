using System.Globalization;
using System.Text.RegularExpressions;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.Post;

/// <summary>
/// Bộ kiểm tra an toàn G-code Fanuc (T15): parse lại toàn bộ tệp .nc để kiểm tra:
/// - Ký tự ngoài ASCII
/// - Dấu chấm thập phân trên X Y Z I J R Q F
/// - Sai lệch bán kính cung (PS0020: |R_đầu − R_cuối| ≤ Tol.ArcRadiusCheck) và cấm dùng R cho cung 360°
/// - Có G43 H sau mỗi M06 trước khi cắt
/// - Có F > 0 trước lệnh cắt đầu tiên
/// - S ≤ MaxRpm
/// - Không có G00 hạ Z âm (đâm vào phôi)
/// - Có G90 trước M30 sau khi dùng G91
/// </summary>
public sealed partial class FanucValidator : IGcodeValidator
{
    private static readonly HashSet<char> DecimalRequiredWords = ['X', 'Y', 'Z', 'I', 'J', 'R', 'Q', 'F'];

    [GeneratedRegex(@"\([^)]*\)")]
    private static partial Regex CommentRegex();

    [GeneratedRegex(@"([A-Z])([+-]?\d*(?:\.\d*)?)")]
    private static partial Regex WordRegex();

    public IReadOnlyList<Issue> Validate(string gcode, MachineConfig m)
    {
        var issues = new List<Issue>();
        if (string.IsNullOrWhiteSpace(gcode))
        {
            issues.Add(new Issue(Severity.Error, "GCODE_EMPTY", "Nội dung G-code rỗng."));
            return issues;
        }

        double curX = 0, curY = 0, curZ = m.SafeZ > 0 ? m.SafeZ : 50.0;
        bool hasXY = false;
        int modalMotion = 0; // 0=G00, 1=G01, 2=G02, 3=G03, 81/82/83/73=drill
        bool isIncremental = false; // G91
        bool needsG43 = false;
        double modalFeed = 0;
        bool sawM30 = false;

        string[] lines = gcode.Split(["\r\n", "\n"], StringSplitOptions.None);
        for (int idx = 0; idx < lines.Length; idx++)
        {
            int lineNo = idx + 1;
            string rawLine = lines[idx];

            // 1. Kiểm tra ký tự ngoài ASCII
            foreach (char ch in rawLine)
            {
                if (ch > 127)
                {
                    issues.Add(new Issue(Severity.Error, "GCODE_NON_ASCII",
                        $"Dòng {lineNo}: Chứa ký tự ngoài bảng ASCII ('{ch}'). Máy Fanuc chỉ chấp nhận ASCII.",
                        SourceId: $"L{lineNo}"));
                    break;
                }
            }

            string codeOnly = CommentRegex().Replace(rawLine, string.Empty).Trim();
            if (string.IsNullOrEmpty(codeOnly) || codeOnly == "%")
            {
                continue;
            }

            var words = new List<(char Letter, string RawVal, double Val)>();
            foreach (Match match in WordRegex().Matches(codeOnly.ToUpperInvariant()))
            {
                char letter = match.Groups[1].Value[0];
                string rawVal = match.Groups[2].Value;
                if (string.IsNullOrEmpty(rawVal) || rawVal is "+" or "-" or ".")
                {
                    continue;
                }

                // 2. Kiểm tra dấu chấm thập phân (bỏ qua nếu dòng là G28 Z0. vẫn có chấm, kiểm tất cả X Y Z I J R Q F)
                if (DecimalRequiredWords.Contains(letter) && !rawVal.Contains('.'))
                {
                    issues.Add(new Issue(Severity.Error, "GCODE_MISSING_DECIMAL",
                        $"Dòng {lineNo}: Giá trị '{letter}{rawVal}' thiếu dấu chấm thập phân (nguy cơ máy Fanuc IS-B hiểu sai thành 0.001 mm).",
                        SourceId: $"L{lineNo}"));
                }

                if (double.TryParse(rawVal, NumberStyles.Float, CultureInfo.InvariantCulture, out double num))
                {
                    words.Add((letter, rawVal, num));
                }
            }

            bool isG28 = false;
            bool lineHasG43 = false;
            bool lineHasH = false;
            double? xWord = null, yWord = null, zWord = null, iWord = null, jWord = null, rWord = null;

            foreach (var (letter, _, val) in words)
            {
                switch (letter)
                {
                    case 'G':
                    {
                        int g = (int)Math.Round(val);
                        if (g is 0 or 1 or 2 or 3 or 81 or 82 or 83 or 73) modalMotion = g;
                        else if (g == 80) modalMotion = 0;
                        else if (g == 90) isIncremental = false;
                        else if (g == 91) isIncremental = true;
                        else if (g == 28) isG28 = true;
                        else if (g == 43) lineHasG43 = true;
                        break;
                    }
                    case 'M':
                    {
                        int mc = (int)Math.Round(val);
                        if (mc == 6) needsG43 = true;
                        else if (mc == 30)
                        {
                            sawM30 = true;
                            if (isIncremental)
                            {
                                issues.Add(new Issue(Severity.Error, "GCODE_NO_G90_BEFORE_M30",
                                    $"Dòng {lineNo}: Phải trả về chế độ tọa độ tuyệt đối G90 trước M30.",
                                    SourceId: $"L{lineNo}"));
                            }
                        }

                        break;
                    }
                    case 'H': lineHasH = true; break;
                    case 'S':
                        if (m.MaxRpm > 0 && val > m.MaxRpm + 0.5)
                        {
                            issues.Add(new Issue(Severity.Error, "GCODE_RPM_EXCEEDED",
                                $"Dòng {lineNo}: Tốc độ trục chính S{val:0} vượt giới hạn máy MaxRpm={m.MaxRpm:0}.",
                                SourceId: $"L{lineNo}"));
                        }

                        break;
                    case 'F': modalFeed = val; break;
                    case 'X': xWord = val; break;
                    case 'Y': yWord = val; break;
                    case 'Z': zWord = val; break;
                    case 'I': iWord = val; break;
                    case 'J': jWord = val; break;
                    case 'R': rWord = val; break;
                }
            }

            if (lineHasG43 && lineHasH)
            {
                needsG43 = false;
            }

            if (isG28)
            {
                continue;
            }

            double nextX = xWord.HasValue ? (isIncremental ? curX + xWord.Value : xWord.Value) : curX;
            double nextY = yWord.HasValue ? (isIncremental ? curY + yWord.Value : yWord.Value) : curY;
            double nextZ = zWord.HasValue ? (isIncremental ? curZ + zWord.Value : zWord.Value) : curZ;

            bool hasAxisMove = xWord.HasValue || yWord.HasValue || zWord.HasValue || iWord.HasValue || jWord.HasValue;
            bool isCutting = modalMotion is 1 or 2 or 3 or 81 or 82 or 83 or 73;

            if (hasAxisMove && isCutting)
            {
                if (needsG43)
                {
                    issues.Add(new Issue(Severity.Error, "GCODE_MISSING_G43",
                        $"Dòng {lineNo}: Chưa kích hoạt bù chiều dài dao G43 Hxx sau lệnh thay dao M06.",
                        SourceId: $"L{lineNo}"));
                    needsG43 = false;
                }

                if (modalFeed <= 0)
                {
                    issues.Add(new Issue(Severity.Error, "GCODE_MISSING_FEED",
                        $"Dòng {lineNo}: Thực hiện lệnh cắt (G{modalMotion:00}) khi chưa có bước tiến F > 0.",
                        SourceId: $"L{lineNo}"));
                }
            }

            // Kiểm tra G00 hạ Z xuống dưới mặt phôi Z < 0
            if (modalMotion == 0 && zWord.HasValue && nextZ < -Tol.Eps && !isIncremental)
            {
                issues.Add(new Issue(Severity.Error, "GCODE_RAPID_NEGATIVE_Z",
                    $"Dòng {lineNo}: Phát hiện lệnh chạy nhanh G00 xuống Z={nextZ:0.###} (Z âm trong phôi — nguy cơ đâm dao).",
                    At: new Point2D(nextX, nextY), SourceId: $"L{lineNo}"));
            }

            // Kiểm tra cung tròn G02/G03 (PS0020 và cấm R với cung 360°)
            if (modalMotion is 2 or 3 && hasXY && (xWord.HasValue || yWord.HasValue || iWord.HasValue || jWord.HasValue || rWord.HasValue))
            {
                double chord = double.Hypot(nextX - curX, nextY - curY);
                if (rWord.HasValue)
                {
                    if (chord <= Tol.Eps)
                    {
                        issues.Add(new Issue(Severity.Error, "GCODE_FULL_ARC_WITH_R",
                            $"Dòng {lineNo}: Cung 360° không được lập trình bằng R trên máy Fanuc; phải dùng I/J.",
                            At: new Point2D(curX, curY), SourceId: $"L{lineNo}"));
                    }
                    else if (2.0 * Math.Abs(rWord.Value) + Tol.ArcRadiusCheck < chord)
                    {
                        issues.Add(new Issue(Severity.Error, "GCODE_PS0020_RADIUS",
                            $"Dòng {lineNo}: Bán kính R={rWord.Value:0.###} nhỏ hơn nửa dây cung ({chord * 0.5:0.###} mm) — gây alarm PS0020.",
                            At: new Point2D(curX, curY), SourceId: $"L{lineNo}"));
                    }
                }
                else if (iWord.HasValue || jWord.HasValue)
                {
                    double iv = iWord ?? 0.0;
                    double jv = jWord ?? 0.0;
                    double cx = curX + iv;
                    double cy = curY + jv;
                    double rStart = double.Hypot(curX - cx, curY - cy);
                    double rEnd = double.Hypot(nextX - cx, nextY - cy);
                    double diff = Math.Abs(rStart - rEnd);
                    if (diff > Tol.ArcRadiusCheck)
                    {
                        issues.Add(new Issue(Severity.Error, "GCODE_PS0020_RADIUS",
                            $"Dòng {lineNo}: Chênh lệch bán kính đầu/cuối cung |R_đầu − R_cuối| = {diff:0.####} mm > {Tol.ArcRadiusCheck} mm (alarm PS0020).",
                            At: new Point2D(curX, curY), SourceId: $"L{lineNo}"));
                    }
                }
            }

            if (xWord.HasValue || yWord.HasValue)
            {
                hasXY = true;
            }

            curX = nextX;
            curY = nextY;
            curZ = nextZ;
        }

        if (!sawM30 && gcode.Contains("O0", StringComparison.Ordinal))
        {
            issues.Add(new Issue(Severity.Warning, "GCODE_MISSING_M30",
                "Không tìm thấy lệnh kết thúc chương trình M30."));
        }

        return issues;
    }
}
