using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Điểm xa biên nhất bên trong vùng (pole of inaccessibility, thuật toán chia lưới ưu tiên kiểu polylabel) —
/// luôn nằm TRONG vùng kể cả khi vùng không lồi (lưỡi liềm, chữ L, chữ U, có đảo), khác với trọng tâm có thể rơi ra ngoài.
/// </summary>
public static class InscribedCircle
{
    private readonly record struct Cell(double X, double Y, double H, double D, double Max);

    /// <summary>Tâm và bán kính đường tròn nội tiếp lớn nhất (sai số ≤ precision). Region rỗng → (default, 0).</summary>
    public static (Point2D Center, double Radius) Find(Region region, double precision = 0.01, double flatten = 0.01)
    {
        var rings = new List<List<Point2D>> { ContourOps.Flatten(region.Outer, flatten) };
        foreach (var i in region.Islands) rings.Add(ContourOps.Flatten(i, flatten));
        if (rings[0].Count < 3) return (default, 0);

        double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
        foreach (var p in rings[0]) { minX = Math.Min(minX, p.X); minY = Math.Min(minY, p.Y); maxX = Math.Max(maxX, p.X); maxY = Math.Max(maxY, p.Y); }
        double w = maxX - minX, h = maxY - minY, size = Math.Min(w, h);
        if (size <= 0) return (new Point2D(minX, minY), 0);

        double half = size / 2;
        var queue = new PriorityQueue<Cell, double>();
        for (double x = minX; x < maxX; x += size)
            for (double y = minY; y < maxY; y += size)
                Push(queue, rings, x + half, y + half, half);

        var best = Make(rings, (minX + maxX) / 2, (minY + maxY) / 2, 0);
        int guard = 0;
        while (queue.Count > 0 && guard++ < 200000)
        {
            var c = queue.Dequeue();
            if (c.D > best.D) best = c;
            if (c.Max - best.D <= precision) continue;
            double hh = c.H / 2;
            Push(queue, rings, c.X - hh, c.Y - hh, hh); Push(queue, rings, c.X + hh, c.Y - hh, hh);
            Push(queue, rings, c.X - hh, c.Y + hh, hh); Push(queue, rings, c.X + hh, c.Y + hh, hh);
        }
        return (new Point2D(best.X, best.Y), Math.Max(0, best.D));
    }

    private static void Push(PriorityQueue<Cell, double> q, List<List<Point2D>> rings, double x, double y, double h)
    {
        var c = Make(rings, x, y, h);
        q.Enqueue(c, -c.Max);
    }

    private static Cell Make(List<List<Point2D>> rings, double x, double y, double h)
    {
        double d = SignedDistance(rings, x, y);
        return new Cell(x, y, h, d, d + h * Math.Sqrt(2));
    }

    /// <summary>Khoảng cách có dấu tới biên: dương = trong vùng (even-odd trên mọi vòng).</summary>
    private static double SignedDistance(List<List<Point2D>> rings, double x, double y)
    {
        bool inside = false;
        double minSq = double.MaxValue;
        foreach (var ring in rings)
        {
            for (int i = 0, j = ring.Count - 1; i < ring.Count; j = i++)
            {
                var a = ring[i]; var b = ring[j];
                if ((a.Y > y) != (b.Y > y) && x < (b.X - a.X) * (y - a.Y) / (b.Y - a.Y) + a.X) inside = !inside;
                minSq = Math.Min(minSq, SegDistSq(x, y, a, b));
            }
        }
        double d = Math.Sqrt(minSq);
        return inside ? d : -d;
    }

    private static double SegDistSq(double px, double py, Point2D a, Point2D b)
    {
        double dx = b.X - a.X, dy = b.Y - a.Y;
        double l2 = dx * dx + dy * dy;
        double t = l2 < 1e-18 ? 0 : Math.Clamp(((px - a.X) * dx + (py - a.Y) * dy) / l2, 0, 1);
        double ex = a.X + t * dx - px, ey = a.Y + t * dy - py;
        return ex * ex + ey * ey;
    }
}
