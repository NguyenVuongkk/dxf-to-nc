using KtdCam.Core.Geometry;

namespace KtdCam.App.ViewModels;

/// <summary>
/// Ma trận chuyển đổi tọa độ thế giới CNC (mm, Y hướng lên) ↔ màn hình pixel (Y hướng xuống, có hỗ trợ DPI) cho Viewport 2D (T18).
/// </summary>
public sealed class ViewportCamera
{
    public double ScalePxPerMm { get; private set; } = 3.0;
    public double OffsetX { get; private set; } = 100.0;
    public double OffsetY { get; private set; } = 500.0;
    public double ViewportWidth { get; set; } = 1000.0;
    public double ViewportHeight { get; set; } = 700.0;
    public double DpiScale { get; set; } = 1.0;

    public Point2D WorldToScreen(Point2D world) => new(
        world.X * ScalePxPerMm + OffsetX,
        OffsetY - world.Y * ScalePxPerMm);

    public Point2D ScreenToWorld(Point2D screen) => new(
        (screen.X - OffsetX) / ScalePxPerMm,
        (OffsetY - screen.Y) / ScalePxPerMm);

    /// <summary>
    /// Phóng to/thu nhỏ quanh vị trí con trỏ chuột (giữ nguyên điểm thế giới dưới con trỏ).
    /// </summary>
    public void ZoomAt(Point2D screenCursor, double zoomFactor)
    {
        var worldBefore = ScreenToWorld(screenCursor);
        ScalePxPerMm = Math.Clamp(ScalePxPerMm * zoomFactor, 0.05, 500.0);
        OffsetX = screenCursor.X - worldBefore.X * ScalePxPerMm;
        OffsetY = screenCursor.Y + worldBefore.Y * ScalePxPerMm;
    }

    public void Pan(double deltaScreenX, double deltaScreenY)
    {
        OffsetX += deltaScreenX;
        OffsetY += deltaScreenY;
    }

    public void FitBounds(GeometryOps.BBox2D bounds, double marginPx = 32.0)
    {
        if (!bounds.IsValid)
        {
            return;
        }

        double availW = Math.Max(50.0, ViewportWidth - 2.0 * marginPx);
        double availH = Math.Max(50.0, ViewportHeight - 2.0 * marginPx);
        double sx = bounds.Width > Tol.Eps ? availW / bounds.Width : 3.0;
        double sy = bounds.Height > Tol.Eps ? availH / bounds.Height : 3.0;

        ScalePxPerMm = Math.Clamp(Math.Min(sx, sy), 0.05, 200.0);
        var center = bounds.Center;
        OffsetX = ViewportWidth * 0.5 - center.X * ScalePxPerMm;
        OffsetY = ViewportHeight * 0.5 + center.Y * ScalePxPerMm;
    }

    public void CenterOn(Point2D worldPoint, double? targetScale = null)
    {
        if (targetScale is > 0)
        {
            ScalePxPerMm = Math.Clamp(targetScale.Value, 0.05, 500.0);
        }

        OffsetX = ViewportWidth * 0.5 - worldPoint.X * ScalePxPerMm;
        OffsetY = ViewportHeight * 0.5 + worldPoint.Y * ScalePxPerMm;
    }

    public GeometryOps.BBox2D GetVisibleWorldBounds()
    {
        var tl = ScreenToWorld(new Point2D(0, 0));
        var br = ScreenToWorld(new Point2D(ViewportWidth, ViewportHeight));
        return new GeometryOps.BBox2D(
            Math.Min(tl.X, br.X),
            Math.Min(tl.Y, br.Y),
            Math.Max(tl.X, br.X),
            Math.Max(tl.Y, br.Y));
    }
}

public readonly record struct RenderEdge(string SourceId, Point2D A, Point2D B, string Layer);

/// <summary>
/// Lưới không gian đồng đều (Uniform Grid) phục vụ hit-test chính xác trong 5 px, chọn khung và lọc LOD (bỏ đoạn &lt; 0.5 px)
/// đạt hiệu năng ≥ 30 fps với 300.000 đoạn (T18).
/// </summary>
public sealed class SpatialGridHitTester
{
    private readonly List<RenderEdge> _edges = [];
    private float[] _ax = [];
    private float[] _ay = [];
    private float[] _bx = [];
    private float[] _by = [];
    private float[] _lenSq = [];
    private readonly Dictionary<long, List<int>> _cells = [];
    private double _cellSize = 10.0;
    private GeometryOps.BBox2D _bounds;

    public int EdgeCount => _edges.Count;

    public GeometryOps.BBox2D Bounds => _bounds;

    public RenderEdge GetEdge(int index) => _edges[index];

    public void Build(IReadOnlyList<Contour> contours, IReadOnlyList<CircleFeature> circles)
    {
        var flat = new List<RenderEdge>();
        foreach (var c in contours)
        {
            var pts = GeometryOps.Flatten(c, 0.05);
            int segCount = c.IsClosed ? pts.Count : pts.Count - 1;
            for (int i = 0; i < segCount; i++)
            {
                var a = pts[i];
                var b = pts[(i + 1) % pts.Count];
                if (GeometryOps.Distance(a, b) > Tol.Eps)
                {
                    flat.Add(new RenderEdge(c.Id, a, b, c.Layer));
                }
            }
        }

        foreach (var cir in circles)
        {
            const int n = 32;
            for (int i = 0; i < n; i++)
            {
                double a0 = 2.0 * Math.PI * i / n;
                double a1 = 2.0 * Math.PI * (i + 1) / n;
                flat.Add(new RenderEdge(
                    cir.Id,
                    new Point2D(cir.Center.X + cir.Radius * Math.Cos(a0), cir.Center.Y + cir.Radius * Math.Sin(a0)),
                    new Point2D(cir.Center.X + cir.Radius * Math.Cos(a1), cir.Center.Y + cir.Radius * Math.Sin(a1)),
                    cir.Layer));
            }
        }

        BuildFromEdges(flat);
    }

    public void BuildFromEdges(IReadOnlyList<RenderEdge> edges)
    {
        _edges.Clear();
        _cells.Clear();
        int n = edges.Count;
        _edges.Capacity = Math.Max(_edges.Capacity, n);

        _ax = new float[n];
        _ay = new float[n];
        _bx = new float[n];
        _by = new float[n];
        _lenSq = new float[n];

        if (n == 0)
        {
            _bounds = new GeometryOps.BBox2D(0, 0, 0, 0);
            return;
        }

        double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
        for (int i = 0; i < n; i++)
        {
            var e = edges[i];
            _edges.Add(e);
            float ax = (float)e.A.X;
            float ay = (float)e.A.Y;
            float bx = (float)e.B.X;
            float by = (float)e.B.Y;
            _ax[i] = ax;
            _ay[i] = ay;
            _bx[i] = bx;
            _by[i] = by;
            float dx = bx - ax;
            float dy = by - ay;
            _lenSq[i] = dx * dx + dy * dy;

            if (ax < minX) minX = ax;
            if (bx < minX) minX = bx;
            if (ax > maxX) maxX = ax;
            if (bx > maxX) maxX = bx;
            if (ay < minY) minY = ay;
            if (by < minY) minY = by;
            if (ay > maxY) maxY = ay;
            if (by > maxY) maxY = by;
        }

        _bounds = new GeometryOps.BBox2D(minX, minY, maxX, maxY);
        double area = Math.Max(1.0, _bounds.Width * _bounds.Height);
        _cellSize = Math.Clamp(Math.Sqrt(area / Math.Max(16.0, n / 24.0)), 1.0, 200.0);

        for (int i = 0; i < n; i++)
        {
            float ax = _ax[i], bx = _bx[i], ay = _ay[i], by = _by[i];
            int gx0 = CellCoord(ax < bx ? ax : bx);
            int gx1 = CellCoord(ax > bx ? ax : bx);
            int gy0 = CellCoord(ay < by ? ay : by);
            int gy1 = CellCoord(ay > by ? ay : by);

            for (int gx = gx0; gx <= gx1; gx++)
            {
                for (int gy = gy0; gy <= gy1; gy++)
                {
                    long key = PackCell(gx, gy);
                    if (!_cells.TryGetValue(key, out var bucket))
                    {
                        bucket = new List<int>(8);
                        _cells[key] = bucket;
                    }

                    bucket.Add(i);
                }
            }
        }
    }

    /// <summary>
    /// Hit-test tìm SourceId gần nhất trong bán kính tolerancePx (mặc định 5 px).
    /// </summary>
    public string? HitTest(Point2D screenPt, ViewportCamera camera, double tolerancePx = 5.0)
    {
        if (_edges.Count == 0)
        {
            return null;
        }

        var worldPt = camera.ScreenToWorld(screenPt);
        double worldTol = (tolerancePx * Math.Max(1.0, camera.DpiScale)) / Math.Max(1e-6, camera.ScalePxPerMm);

        int gx0 = CellCoord(worldPt.X - worldTol);
        int gx1 = CellCoord(worldPt.X + worldTol);
        int gy0 = CellCoord(worldPt.Y - worldTol);
        int gy1 = CellCoord(worldPt.Y + worldTol);

        string? bestId = null;
        double bestDist = worldTol;

        for (int gx = gx0; gx <= gx1; gx++)
        {
            for (int gy = gy0; gy <= gy1; gy++)
            {
                if (!_cells.TryGetValue(PackCell(gx, gy), out var bucket))
                {
                    continue;
                }

                for (int k = 0; k < bucket.Count; k++)
                {
                    var e = _edges[bucket[k]];
                    double d = GeometryOps.PointToSegmentDistance(worldPt, e.A, e.B);
                    if (d <= bestDist)
                    {
                        bestDist = d;
                        bestId = e.SourceId;
                    }
                }
            }
        }

        return bestId;
    }

    /// <summary>
    /// Chọn khung (marquee box selection): trả về toàn bộ SourceId nằm trong hoặc chạm khung chọn.
    /// </summary>
    public IReadOnlySet<string> SelectInBox(Point2D screenA, Point2D screenB, ViewportCamera camera)
    {
        var wA = camera.ScreenToWorld(screenA);
        var wB = camera.ScreenToWorld(screenB);
        double minX = Math.Min(wA.X, wB.X);
        double maxX = Math.Max(wA.X, wB.X);
        double minY = Math.Min(wA.Y, wB.Y);
        double maxY = Math.Max(wA.Y, wB.Y);

        var hits = new HashSet<string>(StringComparer.Ordinal);
        int gx0 = CellCoord(minX);
        int gx1 = CellCoord(maxX);
        int gy0 = CellCoord(minY);
        int gy1 = CellCoord(maxY);

        for (int gx = gx0; gx <= gx1; gx++)
        {
            for (int gy = gy0; gy <= gy1; gy++)
            {
                if (!_cells.TryGetValue(PackCell(gx, gy), out var bucket))
                {
                    continue;
                }

                for (int k = 0; k < bucket.Count; k++)
                {
                    int idx = bucket[k];
                    float ax = _ax[idx], bx = _bx[idx], ay = _ay[idx], by = _by[idx];
                    if ((ax >= minX || bx >= minX) && (ax <= maxX || bx <= maxX) &&
                        (ay >= minY || by >= minY) && (ay <= maxY || by <= maxY))
                    {
                        hits.Add(_edges[idx].SourceId);
                    }
                }
            }
        }

        return hits;
    }

    /// <summary>
    /// Lọc frustum + LOD siêu nhanh trên mảng SoA phẳng (không cấp phát bộ nhớ):
    /// bỏ đoạn có độ dài trên màn hình &lt; minScreenPx (0.5 px), trả về số đoạn hiển thị vào mảng chỉ số outputIndices.
    /// </summary>
    public int CollectVisibleLodIndices(ViewportCamera camera, int[] outputIndices, double minScreenPx = 0.5)
    {
        var vis = camera.GetVisibleWorldBounds();
        float minX = (float)vis.MinX;
        float maxX = (float)vis.MaxX;
        float minY = (float)vis.MinY;
        float maxY = (float)vis.MaxY;
        float minWorldLenSq = (float)Math.Pow(minScreenPx / Math.Max(1e-6, camera.ScalePxPerMm), 2);

        float[] axArr = _ax;
        float[] ayArr = _ay;
        float[] bxArr = _bx;
        float[] byArr = _by;
        float[] lenSqArr = _lenSq;
        int n = axArr.Length;
        int limit = outputIndices.Length;
        int count = 0;

        for (int i = 0; i < n; i++)
        {
            if (lenSqArr[i] < minWorldLenSq)
            {
                continue;
            }

            float ax = axArr[i];
            float bx = bxArr[i];
            if ((ax < minX && bx < minX) || (ax > maxX && bx > maxX))
            {
                continue;
            }

            float ay = ayArr[i];
            float by = byArr[i];
            if ((ay < minY && by < minY) || (ay > maxY && by > maxY))
            {
                continue;
            }

            if (count < limit)
            {
                outputIndices[count] = i;
            }

            count++;
        }

        return count;
    }

    /// <summary>
    /// Lọc frustum + LOD trả về danh sách RenderEdge (dùng cho bước ghi cache SKPicture).
    /// </summary>
    public int CollectVisibleLodEdges(ViewportCamera camera, List<RenderEdge> output, double minScreenPx = 0.5)
    {
        output.Clear();
        int[] indices = new int[_edges.Count];
        int count = CollectVisibleLodIndices(camera, indices, minScreenPx);
        int copyCount = Math.Min(count, indices.Length);
        output.Capacity = Math.Max(output.Capacity, copyCount);
        for (int i = 0; i < copyCount; i++)
        {
            output.Add(_edges[indices[i]]);
        }

        return count;
    }

    private int CellCoord(double v) => (int)Math.Floor(v / _cellSize);

    private static long PackCell(int gx, int gy) => ((long)gx << 32) ^ (uint)gy;
}
