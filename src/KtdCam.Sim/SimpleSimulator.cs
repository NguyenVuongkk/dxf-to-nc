using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Sim;

/// <summary>
/// Mô phỏng thời gian chạy dao (backplot): mỗi nước đi được chia mẫu theo profile tốc độ hình thang (gia tốc <see cref="MachineConfig.AccelMmS2"/>,
/// tốc độ = F của nước cắt kẹp ≤ MaxFeed, hoặc RapidXY/RapidZ cho G00). Cung được làm phẳng (Tol.Flatten) thành các mẫu.
/// <see cref="SimSample.Line"/> = số thứ tự (từ 1) của phần tử PathItem trong toàn bộ danh sách toolpath; chu trình khoan chiếm 1 phần tử.
/// </summary>
public sealed class SimpleSimulator : ISimulator
{
    private const double ToolChangeSec = 5;

    public IReadOnlyList<SimSample> Build(IReadOnlyList<Toolpath> paths, MachineConfig m)
    {
        var res = new List<SimSample>();
        double t = 0;
        int line = 0;
        Point3D? cur = null;
        double feed = 0;
        int lastTool = -1;
        foreach (var p in paths)
        {
            if (lastTool >= 0 && p.ToolNumber != lastTool) t += ToolChangeSec;
            lastTool = p.ToolNumber;
            cur ??= p.Start;
            if (res.Count == 0) res.Add(new SimSample(t, cur.Value, MoveType.Rapid, 0));
            foreach (var it in p.Items)
            {
                line++;
                if (it is Move mv)
                {
                    if (mv.Feed > 0) feed = Math.Min(mv.Feed, m.MaxFeed);
                    cur = EmitMove(res, ref t, cur.Value, mv, feed, m, line);
                }
                else if (it is DrillCycle dc)
                {
                    double f = dc.Feed > 0 ? Math.Min(dc.Feed, m.MaxFeed) : Math.Max(feed, 1);
                    foreach (var h in dc.Holes)
                    {
                        var top = new Point3D(h.X, h.Y, dc.InitialZ);
                        t += Dur(GeoMath.Dist(new Point2D(cur!.Value.X, cur.Value.Y), h), m.RapidXY, m.AccelMmS2);
                        res.Add(new SimSample(t, top, MoveType.Rapid, line));
                        var bottom = new Point3D(h.X, h.Y, dc.ZBottom);
                        t += Dur(Math.Abs(dc.InitialZ - dc.ZBottom), f, m.AccelMmS2) + dc.DwellSec;
                        res.Add(new SimSample(t, bottom, MoveType.Linear, line));
                        t += Dur(Math.Abs(dc.InitialZ - dc.ZBottom), m.RapidZ, m.AccelMmS2);
                        res.Add(new SimSample(t, top, MoveType.Rapid, line));
                        cur = top;
                    }
                }
            }
        }
        return res;
    }

    public double TotalTimeSec(IReadOnlyList<Toolpath> paths, MachineConfig m)
    {
        var s = Build(paths, m);
        return s.Count == 0 ? 0 : s[^1].TimeSec;
    }

    private static Point3D EmitMove(List<SimSample> res, ref double t, Point3D from, Move mv, double feed, MachineConfig m, int line)
    {
        if (mv.Type == MoveType.Rapid)
        {
            double dxy = GeoMath.Dist(new Point2D(from.X, from.Y), new Point2D(mv.End.X, mv.End.Y)), dz = Math.Abs(mv.End.Z - from.Z);
            double tt = Math.Max(Dur(dxy, m.RapidXY, m.AccelMmS2), Dur(dz, m.RapidZ, m.AccelMmS2));
            t += tt;
            res.Add(new SimSample(t, mv.End, MoveType.Rapid, line));
            return mv.End;
        }
        double speed = Math.Max(feed, 1);
        if (mv.Type == MoveType.Linear || mv.Center == null)
        {
            double len = Dist3(from, mv.End);
            t += Dur(len, speed, m.AccelMmS2);
            res.Add(new SimSample(t, mv.End, mv.Type, line));
            return mv.End;
        }
        var seg = SegmentOps.Arc(new Point2D(from.X, from.Y), new Point2D(mv.End.X, mv.End.Y), mv.Center.Value, mv.Type == MoveType.ArcCCW);
        double sweep = Math.Abs(SegmentOps.Sweep(seg));
        if (sweep < 1e-9) sweep = GeoMath.TwoPi;                                  // cung 360° (đầu ≡ cuối)
        double r = SegmentOps.Radius(seg);
        int n = Math.Max(2, ContourOps.ArcSegmentCount(r, sweep, Tol.Flatten));
        double dir = mv.Type == MoveType.ArcCCW ? 1 : -1, a0 = SegmentOps.StartAngle(seg);
        double arcLen = Math.Sqrt(Math.Pow(r * sweep, 2) + Math.Pow(mv.End.Z - from.Z, 2));
        double total = Dur(arcLen, speed, m.AccelMmS2), t0 = t;
        for (int k = 1; k <= n; k++)
        {
            double f = (double)k / n;
            double x, y;
            if (k == n) { x = mv.End.X; y = mv.End.Y; }
            else { double ang = a0 + dir * sweep * f; x = mv.Center.Value.X + r * Math.Cos(ang); y = mv.Center.Value.Y + r * Math.Sin(ang); }
            res.Add(new SimSample(t0 + total * f, new Point3D(x, y, from.Z + (mv.End.Z - from.Z) * f), mv.Type, line));
        }
        t = t0 + total;
        return mv.End;
    }

    private static double Dist3(Point3D a, Point3D b) =>
        Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y) + (a.Z - b.Z) * (a.Z - b.Z));

    /// <summary>Thời gian (giây) đi quãng len mm với tốc độ tối đa feedMmMin (mm/phút), gia tốc a (mm/s²), hình thang/tam giác.</summary>
    public static double Dur(double len, double feedMmMin, double a)
    {
        if (len <= 1e-12) return 0;
        double v = Math.Max(feedMmMin, 1e-6) / 60.0;
        if (a <= 1e-9) return len / v;
        double dAcc = v * v / a;                 // quãng tăng + giảm tốc
        return len >= dAcc ? len / v + v / a : 2 * Math.Sqrt(len / a);
    }
}

/// <summary>Vị trí dao tại thời điểm t (nội suy tuyến tính giữa các mẫu) cho thanh trượt/Play của backplot.</summary>
public sealed class Playback(IReadOnlyList<SimSample> samples)
{
    public double Duration => samples.Count == 0 ? 0 : samples[^1].TimeSec;

    public Point3D PositionAt(double t)
    {
        if (samples.Count == 0) return default;
        if (t <= samples[0].TimeSec) return samples[0].Pos;
        if (t >= Duration) return samples[^1].Pos;
        int lo = 0, hi = samples.Count - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) / 2;
            if (samples[mid].TimeSec <= t) lo = mid; else hi = mid;
        }
        var a = samples[lo]; var b = samples[hi];
        double span = b.TimeSec - a.TimeSec;
        double f = span < 1e-12 ? 1 : (t - a.TimeSec) / span;
        return new Point3D(a.Pos.X + (b.Pos.X - a.Pos.X) * f, a.Pos.Y + (b.Pos.Y - a.Pos.Y) * f, a.Pos.Z + (b.Pos.Z - a.Pos.Z) * f);
    }

    /// <summary>Số thứ tự phần tử PathItem đang chạy tại thời điểm t.</summary>
    public int LineAt(double t)
    {
        if (samples.Count == 0) return 0;
        int lo = 0, hi = samples.Count - 1;
        while (lo < hi)
        {
            int mid = (lo + hi) / 2;
            if (samples[mid].TimeSec < t) lo = mid + 1; else hi = mid;
        }
        return samples[lo].Line;
    }
}
