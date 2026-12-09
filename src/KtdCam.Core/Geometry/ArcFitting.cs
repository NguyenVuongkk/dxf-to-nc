namespace KtdCam.Core.Geometry;

/// <summary>Kết quả khớp đường tròn.</summary>
public readonly record struct CircleFitResult(Point2D Center, double Radius, bool Ok);

/// <summary>Khớp cung từ chuỗi điểm (Kasa + hiệu chỉnh Gauss-Newton, tham lam, biarc dự phòng).</summary>
public static class ArcFitting
{
    public const double DefaultMaxRadius = 5000;

    // ------------------------------------------------------------------ đường tròn

    /// <summary>Khớp đường tròn bình phương tối thiểu đại số (Kasa), tuỳ chọn tinh chỉnh hình học bằng Gauss-Newton.</summary>
    public static CircleFitResult FitCircle(IReadOnlyList<Point2D> pts, int from, int to, bool refine = true)
    {
        var k = Kasa(pts, from, to);
        if (!k.Ok || !refine) return k;
        return Refine(pts, from, to, k);
    }

    public static CircleFitResult FitCircle(IReadOnlyList<Point2D> pts, bool refine = true) =>
        FitCircle(pts, 0, pts.Count - 1, refine);

    private static CircleFitResult Kasa(IReadOnlyList<Point2D> pts, int from, int to)
    {
        int n = to - from + 1;
        if (n < 3) return default;
        double mx = 0, my = 0;
        for (int i = from; i <= to; i++) { mx += pts[i].X; my += pts[i].Y; }
        mx /= n; my /= n;
        double suu = 0, svv = 0, suv = 0, suuu = 0, svvv = 0, suvv = 0, svuu = 0;
        for (int i = from; i <= to; i++)
        {
            double u = pts[i].X - mx, v = pts[i].Y - my;
            double uu = u * u, vv = v * v;
            suu += uu; svv += vv; suv += u * v;
            suuu += uu * u; svvv += vv * v; suvv += u * vv; svuu += v * uu;
        }
        double det = suu * svv - suv * suv;
        if (Math.Abs(det) < 1e-18 * Math.Max(1, suu * svv)) return default;
        double b1 = 0.5 * (suuu + suvv), b2 = 0.5 * (svvv + svuu);
        double uc = (b1 * svv - b2 * suv) / det;
        double vc = (suu * b2 - suv * b1) / det;
        double r2 = uc * uc + vc * vc + (suu + svv) / n;
        if (r2 <= 0 || double.IsNaN(r2)) return default;
        return new CircleFitResult(new Point2D(mx + uc, my + vc), Math.Sqrt(r2), true);
    }

    private static CircleFitResult Refine(IReadOnlyList<Point2D> pts, int from, int to, CircleFitResult start)
    {
        double cx = start.Center.X, cy = start.Center.Y, r = start.Radius;
        for (int it = 0; it < 10; it++)
        {
            double a11 = 0, a12 = 0, a13 = 0, a22 = 0, a23 = 0, a33 = 0, g1 = 0, g2 = 0, g3 = 0;
            for (int i = from; i <= to; i++)
            {
                double dx = pts[i].X - cx, dy = pts[i].Y - cy;
                double d = Math.Sqrt(dx * dx + dy * dy);
                if (d < 1e-15) continue;
                double j1 = -dx / d, j2 = -dy / d, j3 = -1, res = d - r;
                a11 += j1 * j1; a12 += j1 * j2; a13 += j1 * j3;
                a22 += j2 * j2; a23 += j2 * j3; a33 += j3 * j3;
                g1 += j1 * res; g2 += j2 * res; g3 += j3 * res;
            }
            double det = a11 * (a22 * a33 - a23 * a23) - a12 * (a12 * a33 - a23 * a13) + a13 * (a12 * a23 - a22 * a13);
            if (Math.Abs(det) < 1e-20) break;
            double s1 = -(g1 * (a22 * a33 - a23 * a23) - a12 * (g2 * a33 - a23 * g3) + a13 * (g2 * a23 - a22 * g3)) / det;
            double s2 = -(a11 * (g2 * a33 - a23 * g3) - g1 * (a12 * a33 - a23 * a13) + a13 * (a12 * g3 - g2 * a13)) / det;
            double s3 = -(a11 * (a22 * g3 - g2 * a23) - a12 * (a12 * g3 - g2 * a13) + g1 * (a12 * a23 - a22 * a13)) / det;
            cx += s1; cy += s2; r += s3;
            if (Math.Abs(s1) + Math.Abs(s2) + Math.Abs(s3) < 1e-13) break;
        }
        if (r <= 0 || double.IsNaN(r) || double.IsNaN(cx)) return start;
        return new CircleFitResult(new Point2D(cx, cy), r, true);
    }

    // ------------------------------------------------------------------ khoảng cách điểm - đoạn

    /// <summary>Khoảng cách từ điểm tới Segment (đoạn thẳng hoặc cung, tính tới điểm gần nhất trên đoạn).</summary>
    public static double DistanceToSegment(Point2D p, Segment s)
    {
        if (s.Kind == SegmentKind.Line)
        {
            var d = GeoMath.Sub(s.End, s.Start);
            double l2 = GeoMath.Dot(d, d);
            if (l2 < Tol.Eps) return GeoMath.Dist(p, s.Start);
            double t = Math.Clamp(GeoMath.Dot(GeoMath.Sub(p, s.Start), d) / l2, 0, 1);
            return GeoMath.Dist(p, GeoMath.Lerp(s.Start, s.End, t));
        }
        double r = SegmentOps.Radius(s), sw = Math.Abs(SegmentOps.Sweep(s));
        double a = GeoMath.AngleOf(GeoMath.Sub(p, s.Center));
        double rel = s.Ccw ? GeoMath.NormalizeAngle(a - SegmentOps.StartAngle(s)) : GeoMath.NormalizeAngle(SegmentOps.StartAngle(s) - a);
        if (rel <= sw) return Math.Abs(GeoMath.Dist(p, s.Center) - r);
        return Math.Min(GeoMath.Dist(p, s.Start), GeoMath.Dist(p, s.End));
    }

    // ------------------------------------------------------------------ biarc

    /// <summary>
    /// Biarc nối P0 (tiếp tuyến t0) tới P1 (tiếp tuyến t1) — 2 cung tiếp tuyến nhau tại điểm nối.
    /// Trả danh sách 1–2 Segment (suy biến thành Line khi cần); null nếu không dựng được.
    /// </summary>
    public static List<Segment>? Biarc(Point2D p0, Point2D t0, Point2D p1, Point2D t1)
    {
        t0 = GeoMath.Normalize(t0); t1 = GeoMath.Normalize(t1);
        if (t0 == default || t1 == default) return null;
        var v = GeoMath.Sub(p1, p0);
        double vv = GeoMath.Dot(v, v);
        if (vv < Tol.Eps) return null;
        var t = GeoMath.Add(t0, t1);
        double vt = GeoMath.Dot(v, t);
        double k = 2 * (1 - GeoMath.Dot(t0, t1));
        double d;
        if (k < 1e-12)
        {
            if (Math.Abs(vt) < 1e-12) return null;
            d = vv / (2 * vt);
        }
        else
        {
            double disc = vt * vt + k * vv;
            if (disc < 0) return null;
            d = (-vt + Math.Sqrt(disc)) / k;
        }
        if (d <= 0 || double.IsNaN(d)) return null;
        var joint = GeoMath.Mul(GeoMath.Add(GeoMath.Add(p0, p1), GeoMath.Mul(GeoMath.Sub(t0, t1), d)), 0.5);

        var a1 = ArcFromTangent(p0, t0, joint);
        var a2 = ArcFromTangent(p1, GeoMath.Mul(t1, -1), joint); // dựng ngược từ P1 rồi đảo chiều
        if (a1 == null || a2 == null) return null;
        return new List<Segment> { a1, SegmentOps.Reverse(a2) };
    }

    /// <summary>Cung (hoặc Line) từ A với tiếp tuyến tA tới B.</summary>
    private static Segment? ArcFromTangent(Point2D a, Point2D tA, Point2D b)
    {
        var chord = GeoMath.Sub(b, a);
        var n = GeoMath.Perp(tA);
        double vn = GeoMath.Dot(chord, n);
        double len2 = GeoMath.Dot(chord, chord);
        if (len2 < Tol.Eps) return null;
        if (Math.Abs(vn) < 1e-12 * Math.Sqrt(len2)) return SegmentOps.Line(a, b);
        double r = len2 / (2 * vn); // có dấu: >0 → tâm bên trái → CCW
        var center = GeoMath.Add(a, GeoMath.Mul(n, r));
        return SegmentOps.Arc(a, b, center, r > 0);
    }

    // ------------------------------------------------------------------ khớp cung tham lam

    private const int ArcPatience = 12;
    private const double CornerRad = 25.0 * Math.PI / 180.0;

    /// <summary>
    /// Khớp chuỗi điểm thành Contour gồm Line/Arc. Tham lam: tại mỗi điểm đầu chọn đoạn thẳng hoặc cung dài nhất mà mọi
    /// điểm lệch ≤ tol (và dây cung giữa 2 điểm lệch ≤ tol), mỗi cung ≤ 180° và R ≤ maxRadius; không khớp được → Line.
    /// Cung đủ dài mà 1 cung không bao nổi → thử biarc giữa 2 tiếp tuyến. Chuỗi kín (đầu≡cuối trong Tol.Chain) có thể được
    /// quay điểm bắt đầu về góc nhọn đầu tiên (&gt;25°).
    /// </summary>
    public static Contour FitArcs(IReadOnlyList<Point2D> input, double tol = Tol.ArcFit, double maxRadius = DefaultMaxRadius,
        string id = "fit", string layer = "")
    {
        var pts = new List<Point2D>(input.Count);
        foreach (var p in input)
            if (pts.Count == 0 || GeoMath.Dist(pts[^1], p) > Tol.Eps) pts.Add(p);

        if (pts.Count < 2) return new Contour(id, Array.Empty<Segment>(), false, layer);

        bool closed = pts.Count >= 4 && GeoMath.Dist(pts[0], pts[^1]) <= Tol.Chain;
        if (closed)
        {
            pts[^1] = pts[0];
            pts = RotateToCorner(pts);
        }

        if (closed)
        {
            var full = TryFullCircle(pts, tol, maxRadius);
            if (full != null) return new Contour(id, full, true, layer);
        }

        var wins = new List<(int A, int B)>();
        var segs = Greedy(pts, tol, maxRadius, out int firstEnd, wins);
        if (closed && segs.Count >= 2 && firstEnd > 0 && firstEnd < pts.Count - 1)
        {
            // điểm bắt đầu ban đầu có thể nằm giữa cung/đoạn: chạy lại từ điểm nối thật (cuối đoạn đầu tiên)
            var rot = new List<Point2D>(pts.Count);
            int m = pts.Count - 1;
            for (int k = 0; k < m; k++) rot.Add(pts[(firstEnd + k) % m]);
            rot.Add(rot[0]);
            pts = rot;
            wins = new List<(int A, int B)>();
            segs = Greedy(pts, tol, maxRadius, out _, wins);
        }

        segs = RefinePrimitives(pts, segs, wins, closed, tol);
        segs = SmoothG1(pts, segs, wins, tol, maxRadius);
        segs = AbsorbTinyLines(segs, tol, closed);
        if (closed) segs = MergeWrapArcs(segs, tol);
        return new Contour(id, segs, closed, layer);
    }

    private static List<Segment> Greedy(List<Point2D> pts, double tol, double maxRadius, out int firstEnd, List<(int A, int B)> wins)
    {
        firstEnd = -1;
        var segs = new List<Segment>();
        int n = pts.Count, i = 0;
        while (i < n - 1)
        {
            int jl = LineReach(pts, i, tol);
            int ja = ArcReach(pts, i, tol, maxRadius, out Segment? arc);
            int jb = -1;
            List<Segment>? bi = null;
            int arcSpan = ja < 0 ? 0 : ja - i;
            int minBi = Math.Max(8, arcSpan + arcSpan / 2 + 1);
            if (n - 1 - i >= minBi && jl - i < minBi)
                jb = BiarcReach(pts, i, minBi, tol, maxRadius, out bi);

            if (jb > 0 && SingleCircleCovers(pts, i, jb, tol, maxRadius)) jb = -1; // cung tròn >180°: tách cung, không dùng biarc
            if (jb > 0 && bi != null && jb > ja && jb > jl)
            {
                segs.AddRange(bi);
                foreach (var _ in bi) wins.Add((-1, -1));
                i = jb;
                if (firstEnd < 0) firstEnd = i;
            }
            else if (ja > jl && arc != null)
            {
                segs.Add(arc);
                wins.Add((i, ja));
                i = ja;
                if (firstEnd < 0) firstEnd = i;
            }
            else
            {
                segs.Add(SegmentOps.Line(pts[i], pts[jl]));
                wins.Add((i, jl));
                i = jl;
                if (firstEnd < 0) firstEnd = i;
            }
        }

        return segs;
    }

    /// <summary>Một đường tròn duy nhất phủ mọi điểm i..j trong tol (không xét giới hạn 180°).</summary>
    private static bool SingleCircleCovers(List<Point2D> pts, int i, int j, double tol, double maxRadius)
    {
        var fit = Kasa(pts, i, j);
        if (!fit.Ok || fit.Radius > maxRadius) return false;
        for (int k = i; k <= j; k++)
            if (Math.Abs(GeoMath.Dist(pts[k], fit.Center) - fit.Radius) > tol) return false;
        return true;
    }

    /// <summary>Chuỗi kín nằm trọn trên một đường tròn → tách 2 nửa cung (hợp đồng: không có cung 360° trong 1 Segment).</summary>
    private static List<Segment>? TryFullCircle(List<Point2D> pts, double tol, double maxRadius)
    {
        int last = pts.Count - 2; // bỏ điểm đóng trùng điểm đầu
        if (last < 5) return null;
        var fit = FitCircle(pts, 0, last, refine: true);
        if (!fit.Ok || fit.Radius > maxRadius) return null;
        double sweep = 0;
        for (int k = 0; k <= last; k++)
        {
            if (Math.Abs(GeoMath.Dist(pts[k], fit.Center) - fit.Radius) > tol) return null;
            var a = GeoMath.Sub(pts[k], fit.Center);
            var b = GeoMath.Sub(pts[k == last ? 0 : k + 1], fit.Center);
            sweep += GeoMath.WrapPi(GeoMath.AngleOf(b) - GeoMath.AngleOf(a));
        }
        if (Math.Abs(Math.Abs(sweep) - GeoMath.TwoPi) > 1e-6) return null; // phải quấn đúng 1 vòng
        var s0 = GeoMath.Add(fit.Center, GeoMath.Mul(GeoMath.Normalize(GeoMath.Sub(pts[0], fit.Center)), fit.Radius));
        var m0 = GeoMath.Sub(GeoMath.Mul(fit.Center, 2), s0);
        bool ccw = sweep > 0;
        return new List<Segment> { SegmentOps.Arc(s0, m0, fit.Center, ccw), SegmentOps.Arc(m0, s0, fit.Center, ccw) };
    }

    private static List<Point2D> RotateToCorner(List<Point2D> pts)
    {
        int n = pts.Count - 1; // đỉnh phân biệt 0..n-1
        double best = CornerRad;
        int bi = -1;
        for (int i = 0; i < n; i++)
        {
            var prev = pts[(i + n - 1) % n];
            var next = pts[(i + 1) % n];
            var d1 = GeoMath.Sub(pts[i], prev);
            var d2 = GeoMath.Sub(next, pts[i]);
            double turn = Math.Abs(Math.Atan2(GeoMath.Cross(d1, d2), GeoMath.Dot(d1, d2)));
            if (turn > best) { best = turn; bi = i; }
        }
        if (bi <= 0) return pts;
        var res = new List<Point2D>(pts.Count);
        for (int k = 0; k < n; k++) res.Add(pts[(bi + k) % n]);
        res.Add(res[0]);
        return res;
    }

    /// <summary>Điểm cuối xa nhất j sao cho đoạn thẳng Pi→Pj phủ mọi điểm trung gian trong tol (tối thiểu i+1).</summary>
    private static int LineReach(List<Point2D> pts, int i, double tol)
    {
        int best = i + 1;
        for (int j = i + 2; j < pts.Count; j++)
        {
            var d = GeoMath.Sub(pts[j], pts[i]);
            double l2 = GeoMath.Dot(d, d);
            if (l2 < Tol.Eps) break;
            double len = Math.Sqrt(l2);
            bool ok = true;
            for (int k = i + 1; k < j; k++)
            {
                var w = GeoMath.Sub(pts[k], pts[i]);
                double along = GeoMath.Dot(w, d) / len;
                double perp = Math.Abs(GeoMath.Cross(d, w)) / len;
                if (perp > tol || along < -tol || along > len + tol) { ok = false; break; }
            }
            if (!ok) break;
            best = j;
        }
        return best;
    }

    /// <summary>Điểm cuối xa nhất j (≥ i+3) mà một cung khớp mọi điểm; -1 nếu không có.</summary>
    private static int ArcReach(List<Point2D> pts, int i, double tol, double maxRadius, out Segment? arc)
    {
        arc = null;
        int best = -1, fails = 0;
        for (int j = i + 3; j < pts.Count; j++)
        {
            if (TryArc(pts, i, j, tol, maxRadius, out var seg))
            {
                best = j; arc = seg; fails = 0;
            }
            else if (++fails > ArcPatience) break; // cửa sổ ngắn có nhiễu có thể khớp xấu, cửa sổ dài hơn lại khớp được
        }
        return best;
    }

    private static bool TryArc(List<Point2D> pts, int i, int j, double tol, double maxRadius, out Segment? seg)
    {
        seg = null;
        var fit = Kasa(pts, i, j);
        if (!fit.Ok) return false;
        var s = pts[i]; var e = pts[j];
        var chord = GeoMath.Sub(e, s);
        double c = GeoMath.Length(chord);
        if (c < Tol.Eps) return false;
        var mid = GeoMath.Mid(s, e);
        var nrm = GeoMath.Perp(GeoMath.Mul(chord, 1.0 / c));
        double sOff = GeoMath.Dot(GeoMath.Sub(fit.Center, mid), nrm);
        var center = GeoMath.Add(mid, GeoMath.Mul(nrm, sOff));
        double r = Math.Sqrt(sOff * sOff + c * c / 4);
        if (r > maxRadius || r < 1e-6) return false;

        double total = 0, prevAng = GeoMath.AngleOf(GeoMath.Sub(s, center));
        int sign = 0;
        for (int k = i; k <= j; k++)
        {
            if (Math.Abs(GeoMath.Dist(pts[k], center) - r) > tol) return false;
            if (k == i) continue;
            double ang = GeoMath.AngleOf(GeoMath.Sub(pts[k], center));
            double step = GeoMath.WrapPi(ang - prevAng);
            prevAng = ang;
            if (Math.Abs(step) > 1e-12)
            {
                int sg = step > 0 ? 1 : -1;
                if (sign == 0) sign = sg; else if (sg != sign) return false;
            }
            total += step;
            double chordK = GeoMath.Dist(pts[k - 1], pts[k]);
            if (chordK > 2 * r) return false;
            double sag = r - Math.Sqrt(Math.Max(0, r * r - chordK * chordK / 4));
            if (sag > tol) return false;
        }
        if (sign == 0 || Math.Abs(total) > Math.PI + 1e-9) return false;
        seg = SegmentOps.Arc(s, e, center, total > 0);
        return true;
    }

    private static int BiarcReach(List<Point2D> pts, int i, int minJ, double tol, double maxRadius, out List<Segment>? best)
    {
        best = null;
        int bestJ = -1;
        for (int j = i + minJ; j < pts.Count; j++)
        {
            var t0 = TangentAtStart(pts, i);
            var t1 = TangentAtEnd(pts, j);
            var segs = Biarc(pts[i], t0, pts[j], t1);
            if (segs == null || !BiarcValid(segs, pts, i, j, tol, maxRadius)) break;
            best = segs; bestJ = j;
        }
        return bestJ;
    }

    private static bool BiarcValid(List<Segment> segs, List<Point2D> pts, int i, int j, double tol, double maxRadius)
    {
        foreach (var s in segs)
        {
            if (s.Kind == SegmentKind.Arc)
            {
                double r = SegmentOps.Radius(s);
                if (r > maxRadius || Math.Abs(SegmentOps.Sweep(s)) > Math.PI + 1e-9) return false;
            }
        }
        for (int k = i; k <= j; k++)
        {
            double dmin = double.MaxValue;
            foreach (var s in segs) dmin = Math.Min(dmin, DistanceToSegment(pts[k], s));
            if (dmin > tol) return false;
        }
        return true;
    }

    /// <summary>Ngưỡng gãy tiếp tuyến tại điểm nối (≈ 0.34°) coi là mất G1 trên đường cong tự do.</summary>
    public const double G1TolRad = 0.006;

    /// <summary>
    /// Đường cong tự do: hai cung Kasa liền kề có thể gãy tiếp tuyến tại điểm nối (vệt "răng cưa" để lại trên thành chi tiết).
    /// Với mỗi điểm nối không phải góc thật (đa giác gốc rẽ &lt; 25°) mà tiếp tuyến gãy &gt; <see cref="G1TolRad"/>, thay cặp đoạn
    /// bằng một biarc đi qua cùng 2 đầu mút, giữ tiếp tuyến đầu/cuối (nên không phá G1 với đoạn kề) — chỉ khi mọi điểm dữ liệu
    /// trong 2 cửa sổ vẫn lệch ≤ tol, bán kính ≤ maxRadius và mỗi cung ≤ 180°.
    /// </summary>
    private static List<Segment> SmoothG1(List<Point2D> pts, List<Segment> segs, List<(int A, int B)> wins, double tol, double maxRadius)
    {
        if (segs.Count < 2 || wins.Count != segs.Count) return segs;
        var res = new List<Segment>(segs);
        var w = new List<(int A, int B)>(wins);
        int k = 0;
        while (k < res.Count - 1)
        {
            var (a0, b0) = w[k]; var (a1, b1) = w[k + 1];
            bool arcInvolved = res[k].Kind == SegmentKind.Arc || res[k + 1].Kind == SegmentKind.Arc;
            if (a0 < 0 || a1 < 0 || !arcInvolved || b0 <= 0 || b0 >= pts.Count - 1) { k++; continue; }
            var tEnd = SegmentOps.TangentAt(res[k], 1);
            var tStart = SegmentOps.TangentAt(res[k + 1], 0);
            double jump = Math.Abs(Math.Atan2(GeoMath.Cross(tEnd, tStart), GeoMath.Dot(tEnd, tStart)));
            if (jump <= G1TolRad) { k++; continue; }
            var d1 = GeoMath.Sub(pts[b0], pts[b0 - 1]);
            var d2 = GeoMath.Sub(pts[b0 + 1], pts[b0]);
            double turn = Math.Abs(Math.Atan2(GeoMath.Cross(d1, d2), GeoMath.Dot(d1, d2)));
            if (turn > CornerRad) { k++; continue; }                        // góc thật: giữ nguyên
            // đầu: giữ tiếp tuyến cuối đoạn trước (xích G1) rồi tới tiếp tuyến của chính đoạn; cuối: tiếp tuyến dữ liệu rồi của đoạn
            var starts = new List<Point2D>();
            if (k > 0) starts.Add(SegmentOps.TangentAt(res[k - 1], 1));
            starts.Add(SegmentOps.TangentAt(res[k], 0));
            if (b0 - a0 >= 2) starts.Add(TangentAtStart(pts, a0));
            var ends = new List<Point2D> { SegmentOps.TangentAt(res[k + 1], 1) };
            if (b1 - a1 >= 2 && b1 >= 2) ends.Add(TangentAtEnd(pts, b1));
            List<Segment>? bi = null;
            foreach (var ts in starts)
            {
                foreach (var te in ends)
                {
                    var cand = Biarc(res[k].Start, ts, res[k + 1].End, te);
                    if (cand != null && BiarcValid(cand, pts, a0, b1, tol, maxRadius)) { bi = cand; break; }
                }
                if (bi != null) break;
            }
            if (bi == null) { k++; continue; }
            res.RemoveRange(k, 2); res.InsertRange(k, bi);
            w.RemoveRange(k, 2); w.InsertRange(k, bi.Select(_ => (-1, -1)));
            k += bi.Count;
        }
        return res;
    }

    private static Point2D TangentAtStart(List<Point2D> pts, int i)
    {
        var d1 = GeoMath.Sub(pts[i + 1], pts[i]);
        var d2 = GeoMath.Sub(pts[i + 2], pts[i + 1]);
        double alpha = Math.Atan2(GeoMath.Cross(d1, d2), GeoMath.Dot(d1, d2));
        return GeoMath.Rotate(GeoMath.Normalize(d1), -alpha / 2);
    }

    private static Point2D TangentAtEnd(List<Point2D> pts, int j)
    {
        var d1 = GeoMath.Sub(pts[j - 1], pts[j - 2]);
        var d2 = GeoMath.Sub(pts[j], pts[j - 1]);
        double alpha = Math.Atan2(GeoMath.Cross(d1, d2), GeoMath.Dot(d1, d2));
        return GeoMath.Rotate(GeoMath.Normalize(d2), alpha / 2);
    }

    /// <summary>
    /// Đoạn thẳng rất ngắn (≤ 10·tol) đứng ngay sau một cung (thừa do giới hạn 180°/chia cung) được nuốt vào cung đó
    /// nếu điểm cuối của nó vẫn nằm trên đường tròn của cung trong tol.
    /// </summary>
    private static List<Segment> AbsorbTinyLines(List<Segment> segs, double tol, bool closed)
    {
        var res = new List<Segment>(segs);
        for (int k = 1; k < res.Count; k++)
        {
            var ln = res[k]; var prev = res[k - 1];
            if (ln.Kind != SegmentKind.Line || prev.Kind != SegmentKind.Arc) continue;
            if (SegmentOps.Length(ln) > 10 * tol) continue;
            if (Math.Abs(GeoMath.Dist(ln.End, prev.Center) - SegmentOps.Radius(prev)) > tol) continue;
            res[k - 1] = SegmentOps.Arc(prev.Start, ln.End, prev.Center, prev.Ccw);
            res.RemoveAt(k);
            k--;
        }
        return res;
    }

    // ------------------------------------------------------------------ tinh chỉnh nguyên thuỷ + điểm nối

    private readonly record struct Prim(bool IsLine, Point2D P, Point2D Dir, Point2D C, double R, bool Ccw);

    private static Prim FromSegment(Segment s) => s.Kind == SegmentKind.Line
        ? new Prim(true, s.Start, GeoMath.Normalize(GeoMath.Sub(s.End, s.Start)), default, 0, true)
        : new Prim(false, default, default, s.Center, SegmentOps.Radius(s), s.Ccw);

    /// <summary>
    /// Khớp lại từng Line (TLS) / Arc (Kasa+GN) trên cửa sổ điểm đã cắt bớt đầu cuối bị "lấn" bởi nguyên thuỷ kề,
    /// rồi tính lại điểm nối: Line∩Line = giao điểm, Line–Arc / Arc–Arc tiếp tuyến = tiếp điểm. Nếu kết quả làm sai lệch
    /// điểm dữ liệu &gt; tol thì giữ nguyên bản chưa tinh chỉnh.
    /// </summary>
    private static List<Segment> RefinePrimitives(List<Point2D> pts, List<Segment> segs, List<(int A, int B)> wins, bool closed, double tol)
    {
        int n = segs.Count;
        if (n == 0) return segs;
        var prim = new Prim[n];
        // pha 1: cung (chính xác nhờ GN + cắt đầu cuối)
        for (int k = 0; k < n; k++)
        {
            var (a, b) = wins[k];
            var fallback = FromSegment(segs[k]);
            prim[k] = a >= 0 && segs[k].Kind == SegmentKind.Arc ? (FitArcPrim(pts, a, b, segs[k].Ccw, tol) ?? fallback) : fallback;
        }
        // pha 2: đoạn thẳng — bỏ phần đầu/cuối giáp cung (điểm cung bị "lấn" vào trong dung sai) rồi TLS
        for (int k = 0; k < n; k++)
        {
            var (a, b) = wins[k];
            if (a < 0 || segs[k].Kind != SegmentKind.Line) continue;
            int pk = closed ? (k - 1 + n) % n : k - 1, nk = closed ? (k + 1) % n : k + 1;
            Point2D? cPrev = pk >= 0 && segs[pk].Kind == SegmentKind.Arc ? prim[pk].C : null;
            Point2D? cNext = nk < n && segs[nk].Kind == SegmentKind.Arc ? prim[nk].C : null;
            prim[k] = FitLinePrim(pts, a, b, cPrev, cNext) ?? prim[k];
        }

        var J = new Point2D[n + 1];
        for (int k = 0; k <= n; k++)
        {
            if (k == 0 && !closed) J[0] = ProjectOnPrim(prim[0], segs[0].Start);
            else if (k == n && !closed) J[n] = ProjectOnPrim(prim[n - 1], segs[n - 1].End);
            else if (k == n) J[n] = J[0];
            else
            {
                int pa = (k - 1 + n) % n;
                J[k] = Junction(prim[pa], prim[k], segs[k].Start, tol);
            }
        }

        var res = new List<Segment>(n);
        for (int k = 0; k < n; k++)
        {
            if (GeoMath.Dist(J[k], J[k + 1]) < Tol.Eps) return segs;
            res.Add(prim[k].IsLine ? SegmentOps.Line(J[k], J[k + 1]) : ResnapArc(J[k], J[k + 1], prim[k].C, prim[k].Ccw));
        }
        // kiểm tra: mọi điểm trong cửa sổ vẫn lệch ≤ tol (+ chút) so với đoạn mới
        for (int k = 0; k < n; k++)
        {
            var (a, b) = wins[k];
            if (a < 0) continue;
            var prevSeg = res[closed ? (k - 1 + n) % n : Math.Max(k - 1, 0)];
            var nextSeg = res[closed ? (k + 1) % n : Math.Min(k + 1, n - 1)];
            for (int q = a; q <= b; q++)
            {
                double dmin = Math.Min(DistanceToSegment(pts[q], res[k]), Math.Min(DistanceToSegment(pts[q], prevSeg), DistanceToSegment(pts[q], nextSeg)));
                if (dmin > tol * 1.05) return segs;
            }
            if (res[k].Kind == SegmentKind.Arc && Math.Sign(SegmentOps.Sweep(res[k])) != (segs[k].Ccw ? 1 : -1)) return segs;
        }
        return res;
    }

    private static Prim? FitLinePrim(List<Point2D> pts, int a, int b, Point2D? cPrev, Point2D? cNext)
    {
        var p0 = pts[a];
        var d0 = GeoMath.Normalize(GeoMath.Sub(pts[b], p0));
        if (d0 == default) return null;
        // giữ các điểm nằm trong khoảng giữa 2 chân tiếp tuyến (hình chiếu tâm cung kề lên đường thẳng thô)
        double tMin = cPrev is { } cp ? GeoMath.Dot(GeoMath.Sub(cp, p0), d0) - 0.01 : double.NegativeInfinity;
        double tMax = cNext is { } cn ? GeoMath.Dot(GeoMath.Sub(cn, p0), d0) + 0.01 : double.PositiveInfinity;
        var kept = new List<Point2D>();
        for (int i = a; i <= b; i++)
        {
            double t = GeoMath.Dot(GeoMath.Sub(pts[i], p0), d0);
            if (t >= tMin && t <= tMax) kept.Add(pts[i]);
        }
        if (kept.Count < 2 || GeoMath.Dist(kept[0], kept[^1]) < 1e-3) return null;
        int cnt = kept.Count;
        double mx = kept.Average(q => q.X), my = kept.Average(q => q.Y);
        double sxx = 0, syy = 0, sxy = 0;
        foreach (var q in kept)
        {
            double dx = q.X - mx, dy = q.Y - my;
            sxx += dx * dx; syy += dy * dy; sxy += dx * dy;
        }
        double ang = 0.5 * Math.Atan2(2 * sxy, sxx - syy);
        var dir = new Point2D(Math.Cos(ang), Math.Sin(ang));
        if (GeoMath.Dot(dir, d0) < 0) dir = GeoMath.Mul(dir, -1);
        return cnt >= 2 ? new Prim(true, new Point2D(mx, my), dir, default, 0, true) : null;
    }

    private static Prim? FitArcPrim(List<Point2D> pts, int a, int b, bool ccw, double tol)
    {
        int lo = a, hi = b;
        Prim? last = null;
        for (int round = 0; round < 4; round++)
        {
            if (hi - lo + 1 < 4) break;
            var fit = FitCircle(pts, lo, hi, refine: true);
            if (!fit.Ok) break;
            last = new Prim(false, default, default, fit.Center, fit.Radius, ccw);
            double lim = 0.1 * tol;
            int nlo = lo, nhi = hi;
            while (nhi - nlo + 1 > 4 && Math.Abs(GeoMath.Dist(pts[nlo], fit.Center) - fit.Radius) > lim) nlo++;
            while (nhi - nlo + 1 > 4 && Math.Abs(GeoMath.Dist(pts[nhi], fit.Center) - fit.Radius) > lim) nhi--;
            if (nlo == lo && nhi == hi) break;
            lo = nlo; hi = nhi;
        }
        return last;
    }

    private static Point2D ProjectOnPrim(Prim p, Point2D pt)
    {
        if (p.IsLine) return GeoMath.Add(p.P, GeoMath.Mul(p.Dir, GeoMath.Dot(GeoMath.Sub(pt, p.P), p.Dir)));
        var v = GeoMath.Normalize(GeoMath.Sub(pt, p.C));
        return v == default ? pt : GeoMath.Add(p.C, GeoMath.Mul(v, p.R));
    }

    private static Point2D Junction(Prim a, Prim b, Point2D old, double tol)
    {
        if (a.IsLine && b.IsLine)
        {
            double den = GeoMath.Cross(a.Dir, b.Dir);
            if (Math.Abs(den) < 1e-9) return old;
            double t = GeoMath.Cross(GeoMath.Sub(b.P, a.P), b.Dir) / den;
            return GeoMath.Add(a.P, GeoMath.Mul(a.Dir, t));
        }
        if (a.IsLine != b.IsLine)
        {
            var line = a.IsLine ? a : b; var arc = a.IsLine ? b : a;
            double signed = GeoMath.Cross(line.Dir, GeoMath.Sub(arc.C, line.P));
            double along = GeoMath.Dot(GeoMath.Sub(arc.C, line.P), line.Dir);
            var foot = GeoMath.Add(line.P, GeoMath.Mul(line.Dir, along));
            if (Math.Abs(Math.Abs(signed) - arc.R) <= tol) return foot;               // tiếp tuyến
            double h2 = arc.R * arc.R - signed * signed;
            if (h2 < 0) return old;
            double h = Math.Sqrt(h2);
            var p1 = GeoMath.Add(foot, GeoMath.Mul(line.Dir, h));
            var p2 = GeoMath.Sub(foot, GeoMath.Mul(line.Dir, h));
            return GeoMath.Dist(p1, old) <= GeoMath.Dist(p2, old) ? p1 : p2;
        }
        {
            var c1 = a.C; var c2 = b.C;
            double d = GeoMath.Dist(c1, c2);
            if (d < Tol.Eps) return old;
            var u = GeoMath.Mul(GeoMath.Sub(c2, c1), 1.0 / d);
            bool external = Math.Abs(d - (a.R + b.R)) <= tol, internalT = Math.Abs(d - Math.Abs(a.R - b.R)) <= tol;
            if (external || internalT)
            {
                var q1 = GeoMath.Add(c1, GeoMath.Mul(u, a.R));
                var q2 = GeoMath.Sub(c1, GeoMath.Mul(u, a.R));
                return GeoMath.Dist(q1, old) <= GeoMath.Dist(q2, old) ? q1 : q2;
            }
            double aa = (a.R * a.R - b.R * b.R + d * d) / (2 * d);
            double h2 = a.R * a.R - aa * aa;
            if (h2 < 0) return old;
            double h = Math.Sqrt(h2);
            var m = GeoMath.Add(c1, GeoMath.Mul(u, aa));
            var perp = GeoMath.Perp(u);
            var r1 = GeoMath.Add(m, GeoMath.Mul(perp, h));
            var r2 = GeoMath.Sub(m, GeoMath.Mul(perp, h));
            return GeoMath.Dist(r1, old) <= GeoMath.Dist(r2, old) ? r1 : r2;
        }
    }

    /// <summary>Giữ cung cách đều 2 đầu: chiếu tâm lên trung trực của dây cung.</summary>
    private static Segment ResnapArc(Point2D s, Point2D e, Point2D center, bool ccw)
    {
        var chord = GeoMath.Sub(e, s);
        double c = GeoMath.Length(chord);
        if (c < Tol.Eps) return SegmentOps.Arc(s, e, center, ccw);
        var mid = GeoMath.Mid(s, e);
        var nrm = GeoMath.Perp(GeoMath.Mul(chord, 1.0 / c));
        double off = GeoMath.Dot(GeoMath.Sub(center, mid), nrm);
        return SegmentOps.Arc(s, e, GeoMath.Add(mid, GeoMath.Mul(nrm, off)), ccw);
    }

    /// <summary>Gộp cung cuối với cung đầu nếu cùng đường tròn (do điểm bắt đầu nằm giữa cung) và tổng ≤ 180°.</summary>
    private static List<Segment> MergeWrapArcs(List<Segment> segs, double tol)
    {
        if (segs.Count < 2) return segs;
        var a = segs[^1]; var b = segs[0];
        if (a.Kind != SegmentKind.Arc || b.Kind != SegmentKind.Arc || a.Ccw != b.Ccw) return segs;
        double ra = SegmentOps.Radius(a), rb = SegmentOps.Radius(b);
        if (GeoMath.Dist(a.Center, b.Center) > tol * 0.5 || Math.Abs(ra - rb) > tol * 0.5) return segs;
        if (Math.Abs(SegmentOps.Sweep(a)) + Math.Abs(SegmentOps.Sweep(b)) > Math.PI) return segs;
        var merged = SegmentOps.Arc(a.Start, b.End, GeoMath.Mid(a.Center, b.Center), a.Ccw);
        var res = new List<Segment> { merged };
        for (int k = 1; k < segs.Count - 1; k++) res.Add(segs[k]);
        return res;
    }
}
