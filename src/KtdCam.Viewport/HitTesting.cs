using KtdCam.Core.Geometry;

namespace KtdCam.Viewport;

/// <summary>Lưới đều (uniform grid) trên các đoạn của thực thể chọn được; truy vấn gần nhất theo bán kính world.</summary>
public sealed class SpatialGrid
{
    private readonly Scene _scene;
    private readonly Dictionary<long, List<int>> _cells = new();
    private readonly double _cell;

    public SpatialGrid(Scene scene, double? cellSize = null)
    {
        _scene = scene;
        int n = 0;
        foreach (var e in scene.Entities) if (e.Selectable) n += e.Count;
        double w = Math.Max(scene.Max.X - scene.Min.X, 1), h = Math.Max(scene.Max.Y - scene.Min.Y, 1);
        _cell = cellSize ?? Math.Max(0.5, Math.Sqrt(w * h / Math.Max(1, n)) * 2);
        for (int i = 0; i < scene.Segs.Count; i++)
        {
            var s = scene.Segs[i];
            if (!scene.Entities[s.Entity].Selectable) continue;
            int cx0 = Cx(Math.Min(s.X1, s.X2)), cx1 = Cx(Math.Max(s.X1, s.X2));
            int cy0 = Cx(Math.Min(s.Y1, s.Y2)), cy1 = Cx(Math.Max(s.Y1, s.Y2));
            for (int x = cx0; x <= cx1; x++)
                for (int y = cy0; y <= cy1; y++)
                {
                    long k = Key(x, y);
                    if (!_cells.TryGetValue(k, out var l)) _cells[k] = l = new List<int>();
                    l.Add(i);
                }
        }
    }

    private int Cx(double v) => (int)Math.Floor(v / _cell);
    private static long Key(int x, int y) => ((long)x << 32) ^ (uint)y;

    public static double DistToSeg(double px, double py, in Seg s)
    {
        double dx = s.X2 - s.X1, dy = s.Y2 - s.Y1, l2 = dx * dx + dy * dy;
        double t = l2 < 1e-18 ? 0 : Math.Clamp(((px - s.X1) * dx + (py - s.Y1) * dy) / l2, 0, 1);
        double qx = s.X1 + t * dx - px, qy = s.Y1 + t * dy - py;
        return Math.Sqrt(qx * qx + qy * qy);
    }

    /// <summary>Thực thể gần nhất trong bán kính (mm); -1 nếu không có.</summary>
    public int Nearest(Point2D p, double radius, out double dist)
    {
        int best = -1; dist = double.MaxValue;
        int x0 = Cx(p.X - radius), x1 = Cx(p.X + radius), y0 = Cx(p.Y - radius), y1 = Cx(p.Y + radius);
        var seen = new HashSet<int>();
        for (int x = x0; x <= x1; x++)
            for (int y = y0; y <= y1; y++)
                if (_cells.TryGetValue(Key(x, y), out var l))
                    foreach (int i in l)
                    {
                        if (!seen.Add(i)) continue;
                        var s = _scene.Segs[i];
                        double d = DistToSeg(p.X, p.Y, s);
                        if (d <= radius && d < dist) { dist = d; best = s.Entity; }
                    }
        return best;
    }

    /// <summary>Các thực thể có đoạn chạm hình chữ nhật (world).</summary>
    public HashSet<int> InRect(Point2D a, Point2D b)
    {
        double xl = Math.Min(a.X, b.X), xh = Math.Max(a.X, b.X), yl = Math.Min(a.Y, b.Y), yh = Math.Max(a.Y, b.Y);
        var res = new HashSet<int>(); var seen = new HashSet<int>();
        for (int x = Cx(xl); x <= Cx(xh); x++)
            for (int y = Cx(yl); y <= Cx(yh); y++)
                if (_cells.TryGetValue(Key(x, y), out var l))
                    foreach (int i in l)
                    {
                        if (!seen.Add(i)) continue;
                        var s = _scene.Segs[i];
                        if (SegTouchesRect(s, xl, yl, xh, yh)) res.Add(s.Entity);
                    }
        return res;
    }

    private static bool SegTouchesRect(in Seg s, double xl, double yl, double xh, double yh)
    {
        double t0 = 0, t1 = 1, dx = s.X2 - s.X1, dy = s.Y2 - s.Y1;
        bool Clip(double p, double q)
        {
            if (Math.Abs(p) < 1e-15) return q >= 0;
            double r = q / p;
            if (p < 0) { if (r > t1) return false; if (r > t0) t0 = r; }
            else { if (r < t0) return false; if (r < t1) t1 = r; }
            return true;
        }
        return Clip(-dx, s.X1 - xl) && Clip(dx, xh - s.X1) && Clip(-dy, s.Y1 - yl) && Clip(dy, yh - s.Y1);
    }
}

/// <summary>Trạng thái chọn + thao tác chuột (đơn / Ctrl đa chọn / khung) — không phụ thuộc UI.</summary>
public sealed class SelectionController
{
    public const double PickRadiusPx = 5;
    private readonly SpatialGrid _grid;
    public HashSet<int> Selected { get; } = new();
    public event Action? Changed;

    public SelectionController(SpatialGrid grid) => _grid = grid;

    public int Pick(ViewTransform v, Point2D screen) =>
        _grid.Nearest(v.ToWorld(screen), PickRadiusPx / v.Scale, out _);

    public void Click(ViewTransform v, Point2D screen, bool ctrl)
    {
        int hit = Pick(v, screen);
        if (hit < 0) { if (!ctrl && Selected.Count > 0) { Selected.Clear(); Changed?.Invoke(); } return; }
        if (ctrl) { if (!Selected.Remove(hit)) Selected.Add(hit); }
        else { Selected.Clear(); Selected.Add(hit); }
        Changed?.Invoke();
    }

    public void Box(ViewTransform v, Point2D s1, Point2D s2, bool ctrl)
    {
        var hits = _grid.InRect(v.ToWorld(s1), v.ToWorld(s2));
        if (!ctrl) Selected.Clear();
        foreach (var h in hits) Selected.Add(h);
        Changed?.Invoke();
    }

    public void Clear() { if (Selected.Count > 0) { Selected.Clear(); Changed?.Invoke(); } }
}
