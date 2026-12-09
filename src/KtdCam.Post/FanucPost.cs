using System.Text;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Post;

/// <summary>
/// Post-processor Fanuc 0i-MF / 31i-B 3 trục (T15):
/// - Luôn xuất dấu chấm thập phân (X10., F800.), không "-0.".
/// - Cung mặc định I/J (tính gia số từ điểm đầu tới tâm, luôn ghi cả I và J); hỗ trợ chế độ R (cung > 180° R âm, cung 360° bắt buộc I/J).
/// - Kiểm tra |R_đầu − R_cuối| ≤ Tol.ArcRadiusCheck sau làm tròn (tránh alarm PS0020); vi phạm → tách thành G01.
/// - Header/footer an toàn chuẩn Fanuc (G21, G17 G40 G49 G80 G90 G94, Txx M06, G43 Hxx, M09/M05, G91 G28 Z0., G28 Y0., G90, M30), CRLF, ASCII thuần.
/// </summary>
public sealed class FanucPost : IPostProcessor
{
    private const string CrLf = "\r\n";

    public PostOutput Post(
        CamJob job,
        Setup setup,
        IReadOnlyList<Toolpath> paths,
        ToolLibrary tools,
        MachineConfig m,
        PostOptions o)
    {
        var issues = new List<Issue>();
        var sb = new StringBuilder(4096);
        int decimals = o.Decimals > 0 ? o.Decimals : (m.Decimals > 0 ? m.Decimals : 3);
        int progNum = Math.Clamp(o.ProgramNumber, 1, 9999);
        string progComment = FanucFormatter.SanitizeComment(string.IsNullOrWhiteSpace(o.ProgramName)
            ? $"KTD {setup.Name}"
            : o.ProgramName);

        string safeZStr = FanucFormatter.FormatDecimal(m.SafeZ > 0 ? m.SafeZ : 50.0, decimals);
        string wcs = string.IsNullOrWhiteSpace(setup.Wcs) ? "G54" : setup.Wcs.Trim().ToUpperInvariant();

        // Header chuẩn Fanuc
        AppendLine(sb, "%");
        AppendLine(sb, $"O{progNum:0000} ({progComment})");

        // Danh sách dao sử dụng trong chương trình
        var usedTools = paths.Select(p => p.ToolNumber).Distinct().ToList();
        foreach (int tNum in usedTools)
        {
            var t = tools.FindByNumber(tNum);
            string desc = t is not null
                ? FanucFormatter.SanitizeComment($"T{t.Number} D{FanucFormatter.FormatDecimal(t.Diameter, decimals)} {t.Name}")
                : $"T{tNum}";
            AppendLine(sb, $"({desc})");
        }

        AppendLine(sb, "G21");
        AppendLine(sb, "G17 G40 G49 G80 G90 G94");

        int? activeTool = null;
        double modalRpm = -1;
        bool coolantOn = false;

        foreach (var tp in paths)
        {
            if (tp.Items.Count == 0)
            {
                continue;
            }

            var tool = tools.FindByNumber(tp.ToolNumber);
            int hNum = tool is { H: > 0 } ? tool.H : tp.ToolNumber;
            double rpm = Math.Round(tp.Rpm > 0 ? tp.Rpm : 1000.0);
            if (m.MaxRpm > 0 && rpm > m.MaxRpm)
            {
                issues.Add(new Issue(Severity.Warning, "POST_RPM_CLAMPED",
                    $"Tốc độ trục chính S{rpm:0} vượt MaxRpm ({m.MaxRpm:0}); đã kẹp về S{m.MaxRpm:0}.",
                    SourceId: tp.OperationId));
                rpm = Math.Round(m.MaxRpm);
            }

            // Xác định điểm XY đầu tiên để đưa dao tới an toàn khi đổi dao
            Point2D firstXY = ResolveInitialXY(tp);

            if (activeTool is null)
            {
                EmitToolStartBlock(sb, tp.ToolNumber, hNum, wcs, firstXY, rpm, safeZStr, tp.Coolant, o.UseG43, decimals);
                activeTool = tp.ToolNumber;
                modalRpm = rpm;
                coolantOn = tp.Coolant;
            }
            else if (activeTool.Value != tp.ToolNumber)
            {
                // Khối thay dao an toàn theo đặc tả T15
                AppendLine(sb, $"G00 Z{safeZStr}");
                if (coolantOn) AppendLine(sb, "M09");
                AppendLine(sb, "M05");
                if (m.ToolChangeNeedsZHome)
                {
                    AppendLine(sb, "G91 G28 Z0.");
                    AppendLine(sb, "G90");
                }

                EmitToolStartBlock(sb, tp.ToolNumber, hNum, wcs, firstXY, rpm, safeZStr, tp.Coolant, o.UseG43, decimals);
                activeTool = tp.ToolNumber;
                modalRpm = rpm;
                coolantOn = tp.Coolant;
            }
            else if (Math.Abs(rpm - modalRpm) > 0.5)
            {
                AppendLine(sb, $"S{(int)rpm} M03");
                modalRpm = rpm;
            }

            EmitToolpathBody(sb, tp, firstXY, m, o, decimals, issues);
        }

        // Footer an toàn chuẩn Fanuc (luôn trả G90 trước M30)
        AppendLine(sb, $"G00 Z{safeZStr}");
        AppendLine(sb, "M09");
        AppendLine(sb, "M05");
        AppendLine(sb, "G91 G28 Z0.");
        AppendLine(sb, "G28 Y0.");
        AppendLine(sb, "G90");
        AppendLine(sb, "M30");
        AppendLine(sb, "%");

        return new PostOutput(sb.ToString(), issues);
    }

    /// <summary>
    /// Xuất phần thân lệnh G-code của 1 Toolpath (hữu ích cho test golden ngắn gọn của T07/T15).
    /// </summary>
    public string PostBodyOnly(Toolpath tp, MachineConfig m, PostOptions o, List<Issue>? issues = null)
    {
        var sb = new StringBuilder();
        var issueList = issues ?? [];
        int decimals = o.Decimals > 0 ? o.Decimals : (m.Decimals > 0 ? m.Decimals : 3);
        Point2D firstXY = ResolveInitialXY(tp);
        EmitToolpathBody(sb, tp, firstXY, m, o, decimals, issueList, initialZ: tp.Start.Z, trackStartMove: true);
        return sb.ToString();
    }

    private static void EmitToolStartBlock(
        StringBuilder sb,
        int toolNum,
        int hNum,
        string wcs,
        Point2D xy,
        double rpm,
        string safeZStr,
        bool coolant,
        bool useG43,
        int decimals)
    {
        AppendLine(sb, $"T{toolNum:00} M06");
        AppendLine(sb, $"G00 G90 {wcs} X{FanucFormatter.FormatDecimal(xy.X, decimals)} Y{FanucFormatter.FormatDecimal(xy.Y, decimals)}");
        AppendLine(sb, $"S{(int)rpm} M03");
        string coolCode = coolant ? " M08" : string.Empty;
        if (useG43)
        {
            AppendLine(sb, $"G43 H{hNum:00} Z{safeZStr}{coolCode}");
        }
        else
        {
            AppendLine(sb, $"G00 Z{safeZStr}{coolCode}");
        }
    }

    private static void EmitToolpathBody(
        StringBuilder sb,
        Toolpath tp,
        Point2D firstXY,
        MachineConfig m,
        PostOptions o,
        int decimals,
        List<Issue> issues,
        double? initialZ = null,
        bool trackStartMove = false)
    {
        double safeZ = m.SafeZ > 0 ? m.SafeZ : 50.0;
        double curX = trackStartMove ? double.NaN : FanucFormatter.Round(firstXY.X, decimals);
        double curY = trackStartMove ? double.NaN : FanucFormatter.Round(firstXY.Y, decimals);
        double curZ = trackStartMove ? double.NaN : FanucFormatter.Round(initialZ ?? safeZ, decimals);
        MoveType? modalMove = null;
        double modalFeed = -1;

        foreach (var item in tp.Items)
        {
            switch (item)
            {
                case PathComment comment:
                {
                    string clean = FanucFormatter.SanitizeComment(comment.Text);
                    if (!string.IsNullOrEmpty(clean))
                    {
                        AppendLine(sb, $"({clean})");
                    }

                    break;
                }

                case Move move:
                    EmitMove(sb, move, ref curX, ref curY, ref curZ, ref modalMove, ref modalFeed, m, decimals, issues, tp.OperationId);
                    break;

                case DrillCycle drill:
                    EmitDrillCycle(sb, drill, ref curX, ref curY, ref curZ, ref modalMove, ref modalFeed, decimals, issues, tp.OperationId);
                    break;
            }
        }
    }

    private static void EmitMove(
        StringBuilder sb,
        Move move,
        ref double curX,
        ref double curY,
        ref double curZ,
        ref MoveType? modalMove,
        ref double modalFeed,
        MachineConfig m,
        int decimals,
        List<Issue> issues,
        string opId)
    {
        double nx = FanucFormatter.Round(move.End.X, decimals);
        double ny = FanucFormatter.Round(move.End.Y, decimals);
        double nz = FanucFormatter.Round(move.End.Z, decimals);

        bool xChanged = double.IsNaN(curX) || Math.Abs(nx - curX) > Tol.Eps;
        bool yChanged = double.IsNaN(curY) || Math.Abs(ny - curY) > Tol.Eps;
        bool zChanged = double.IsNaN(curZ) || Math.Abs(nz - curZ) > Tol.Eps;

        if (move.Type is MoveType.Rapid or MoveType.Linear)
        {
            if (!xChanged && !yChanged && !zChanged)
            {
                return;
            }

            var line = new StringBuilder();
            string gCode = move.Type == MoveType.Rapid ? "G00" : "G01";
            if (modalMove != move.Type)
            {
                line.Append(gCode);
                modalMove = move.Type;
            }

            if (xChanged) AppendWord(line, 'X', nx, decimals);
            if (yChanged) AppendWord(line, 'Y', ny, decimals);
            if (zChanged) AppendWord(line, 'Z', nz, decimals);

            if (move.Type == MoveType.Linear && move.Feed > Tol.Eps)
            {
                double f = FanucFormatter.Round(move.Feed, decimals);
                if (Math.Abs(f - modalFeed) > Tol.Eps)
                {
                    AppendWord(line, 'F', f, decimals);
                    modalFeed = f;
                }
            }

            if (line.Length > 0)
            {
                AppendLine(sb, line.ToString());
            }

            curX = nx;
            curY = ny;
            curZ = nz;
            return;
        }

        // Xử lý cung tròn / xoắn ốc (ArcCW / ArcCCW)
        if (move.Center is null || double.IsNaN(curX) || double.IsNaN(curY))
        {
            // Fallback sang G01 nếu thiếu tâm
            EmitMove(sb, move with { Type = MoveType.Linear, Center = null },
                ref curX, ref curY, ref curZ, ref modalMove, ref modalFeed, m, decimals, issues, opId);
            return;
        }

        var center = move.Center.Value;
        double iVal = FanucFormatter.Round(center.X - curX, decimals);
        double jVal = FanucFormatter.Round(center.Y - curY, decimals);

        // Kiểm tra PS0020 sau làm tròn: |R_start - R_end| <= Tol.ArcRadiusCheck (0.002)
        double rStart = double.Hypot(iVal, jVal);
        double rEnd = double.Hypot(nx - (curX + iVal), ny - (curY + jVal));
        double radiusErr = Math.Abs(rStart - rEnd);

        if (rStart <= Tol.Eps || radiusErr > Tol.ArcRadiusCheck || rStart > m.MaxArcRadius)
        {
            // Vi phạm dung sai bán kính PS0020 hoặc bán kính quá lớn -> tách thành các đoạn thẳng G01
            if (radiusErr > Tol.ArcRadiusCheck)
            {
                issues.Add(new Issue(Severity.Warning, "ARC_SPLIT_PS0020",
                    $"Cung tròn tại ({curX:0.###}, {curY:0.###}) lệch bán kính {radiusErr:0.####} mm (> {Tol.ArcRadiusCheck}); đã tự tách thành G01 để tránh alarm PS0020.",
                    At: new Point2D(curX, curY), SourceId: opId));
            }

            EmitLinearizedArc(sb, curX, curY, curZ, move, ref curX, ref curY, ref curZ, ref modalMove, ref modalFeed, m, decimals, issues, opId);
            return;
        }

        bool isFullCircle = !xChanged && !yChanged;
        bool useIJ = m.ArcsAsIJ || isFullCircle;

        var arcLine = new StringBuilder();
        string arcG = move.Type == MoveType.ArcCW ? "G02" : "G03";
        arcLine.Append(arcG);
        modalMove = move.Type;

        if (xChanged || isFullCircle) AppendWord(arcLine, 'X', nx, decimals);
        if (yChanged || isFullCircle) AppendWord(arcLine, 'Y', ny, decimals);
        if (zChanged) AppendWord(arcLine, 'Z', nz, decimals);

        if (useIJ)
        {
            // Luôn xuất cả I và J theo đặc tả T15
            AppendWord(arcLine, 'I', iVal, decimals);
            AppendWord(arcLine, 'J', jVal, decimals);
        }
        else
        {
            // Chế độ R: cung > 180° dùng R âm
            double a0 = Math.Atan2(curY - center.Y, curX - center.X);
            double a1 = Math.Atan2(ny - center.Y, nx - center.X);
            bool ccw = move.Type == MoveType.ArcCCW;
            double sweep = ccw ? a1 - a0 : a0 - a1;
            while (sweep <= Tol.Eps) sweep += 2.0 * Math.PI;
            double signedR = sweep > Math.PI + 1e-6 ? -rStart : rStart;
            AppendWord(arcLine, 'R', signedR, decimals);
        }

        if (move.Feed > Tol.Eps)
        {
            double f = FanucFormatter.Round(move.Feed, decimals);
            if (Math.Abs(f - modalFeed) > Tol.Eps)
            {
                AppendWord(arcLine, 'F', f, decimals);
                modalFeed = f;
            }
        }

        AppendLine(sb, arcLine.ToString());
        curX = nx;
        curY = ny;
        curZ = nz;
    }

    private static void EmitLinearizedArc(
        StringBuilder sb,
        double sx,
        double sy,
        double sz,
        Move move,
        ref double curX,
        ref double curY,
        ref double curZ,
        ref MoveType? modalMove,
        ref double modalFeed,
        MachineConfig m,
        int decimals,
        List<Issue> issues,
        string opId)
    {
        var c = move.Center!.Value;
        double r = double.Hypot(sx - c.X, sy - c.Y);
        double a0 = Math.Atan2(sy - c.Y, sx - c.X);
        double a1 = Math.Atan2(move.End.Y - c.Y, move.End.X - c.X);
        bool ccw = move.Type == MoveType.ArcCCW;
        double sweep = ccw ? a1 - a0 : a0 - a1;
        while (sweep <= Tol.Eps) sweep += 2.0 * Math.PI;

        double cosArg = r > Tol.Flatten ? Math.Clamp(1.0 - Tol.Flatten / r, -1.0, 1.0) : -1.0;
        double stepAng = 2.0 * Math.Acos(cosArg);
        int count = stepAng > Tol.Eps ? Math.Clamp((int)Math.Ceiling(sweep / stepAng), 4, 360) : 16;
        double dir = ccw ? 1.0 : -1.0;

        for (int i = 1; i <= count; i++)
        {
            double frac = (double)i / count;
            double ang = a0 + dir * sweep * frac;
            var pt = i == count
                ? move.End
                : new Point3D(c.X + r * Math.Cos(ang), c.Y + r * Math.Sin(ang), sz + (move.End.Z - sz) * frac);

            EmitMove(sb, new Move(MoveType.Linear, pt, null, move.Feed),
                ref curX, ref curY, ref curZ, ref modalMove, ref modalFeed, m, decimals, issues, opId);
        }
    }

    private static void EmitDrillCycle(
        StringBuilder sb,
        DrillCycle drill,
        ref double curX,
        ref double curY,
        ref double curZ,
        ref MoveType? modalMove,
        ref double modalFeed,
        int decimals,
        List<Issue> issues,
        string opId)
    {
        if (drill.Holes.Count == 0)
        {
            return;
        }

        double feed = FanucFormatter.Round(drill.Feed, decimals);
        if (feed <= 0)
        {
            issues.Add(new Issue(Severity.Error, "POST_DRILL_ZERO_FEED",
                $"Chu trình khoan {drill.Type} có bước tiến F = 0.", SourceId: opId));
            return;
        }

        string cycleCode = drill.Type.ToString(); // G81, G82, G83, G73
        var first = drill.Holes[0];
        var line = new StringBuilder($"G98 {cycleCode}");
        AppendWord(line, 'X', first.X, decimals);
        AppendWord(line, 'Y', first.Y, decimals);
        AppendWord(line, 'Z', drill.ZBottom, decimals);
        AppendWord(line, 'R', drill.RPlane, decimals);

        if (drill.Type is DrillCycleType.G83 or DrillCycleType.G73)
        {
            double q = Math.Abs(drill.Peck);
            AppendWord(line, 'Q', q, decimals);
        }
        else if (drill.Type == DrillCycleType.G82 && drill.DwellSec > Tol.Eps)
        {
            // Fanuc P tính bằng mili-giây (số nguyên)
            int pMs = (int)Math.Round(drill.DwellSec * 1000.0);
            line.Append($" P{pMs}");
        }

        AppendWord(line, 'F', feed, decimals);
        AppendLine(sb, line.ToString());

        for (int i = 1; i < drill.Holes.Count; i++)
        {
            var h = drill.Holes[i];
            var holeLine = new StringBuilder();
            AppendWord(holeLine, 'X', h.X, decimals);
            AppendWord(holeLine, 'Y', h.Y, decimals);
            AppendLine(sb, holeLine.ToString());
        }

        AppendLine(sb, "G80");
        var last = drill.Holes[^1];
        curX = FanucFormatter.Round(last.X, decimals);
        curY = FanucFormatter.Round(last.Y, decimals);
        curZ = FanucFormatter.Round(drill.InitialZ, decimals);
        modalMove = null;
        modalFeed = feed;
    }

    private static Point2D ResolveInitialXY(Toolpath tp)
    {
        foreach (var item in tp.Items)
        {
            if (item is Move m)
            {
                return new Point2D(m.End.X, m.End.Y);
            }

            if (item is DrillCycle d && d.Holes.Count > 0)
            {
                return d.Holes[0];
            }
        }

        return new Point2D(tp.Start.X, tp.Start.Y);
    }

    private static void AppendWord(StringBuilder sb, char letter, double value, int decimals)
    {
        if (sb.Length > 0)
        {
            sb.Append(' ');
        }

        sb.Append(letter);
        sb.Append(FanucFormatter.FormatDecimal(value, decimals));
    }

    private static void AppendLine(StringBuilder sb, string line)
    {
        sb.Append(line);
        sb.Append(CrLf);
    }
}
