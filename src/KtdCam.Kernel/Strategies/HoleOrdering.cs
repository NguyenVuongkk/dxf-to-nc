using KtdCam.Core.Geometry;

namespace KtdCam.Kernel.Strategies;

/// <summary>
/// Sắp thứ tự lỗ tối ưu bằng Nearest-Neighbour từ điểm gốc + cải thiện cục bộ 2-opt
/// (đạt hiệu năng &lt; 1 giây cho ≤ 2000 lỗ).
/// </summary>
public static class HoleOrdering
{
    public static IReadOnlyList<int> OptimizeIndices(IReadOnlyList<Point2D> points, Point2D start = default)
    {
        int n = points.Count;
        if (n == 0)
        {
            return [];
        }

        if (n == 1)
        {
            return [0];
        }

        // 1. Nearest-Neighbour từ điểm xuất phát
        var order = new int[n];
        var visited = new bool[n];
        double curX = start.X;
        double curY = start.Y;

        for (int step = 0; step < n; step++)
        {
            int best = -1;
            double bestDistSq = double.PositiveInfinity;
            for (int i = 0; i < n; i++)
            {
                if (visited[i])
                {
                    continue;
                }

                double dx = points[i].X - curX;
                double dy = points[i].Y - curY;
                double dSq = dx * dx + dy * dy;
                if (dSq < bestDistSq)
                {
                    bestDistSq = dSq;
                    best = i;
                }
            }

            order[step] = best;
            visited[best] = true;
            curX = points[best].X;
            curY = points[best].Y;
        }

        // 2. Cải thiện bằng 2-opt trên đường đi mở (tính cả đoạn từ start -> order[0])
        int maxPasses = n > 500 ? 15 : 80;
        int windowLimit = n > 500 ? 64 : n;

        for (int pass = 0; pass < maxPasses; pass++)
        {
            bool improved = false;

            for (int i = 0; i < n - 1; i++)
            {
                Point2D prev = i == 0 ? start : points[order[i - 1]];
                Point2D pi = points[order[i]];
                double dPrevPi = Dist(prev, pi);

                int jMax = Math.Min(n - 1, i + windowLimit);
                for (int j = i + 1; j <= jMax; j++)
                {
                    Point2D pj = points[order[j]];
                    double oldCost = dPrevPi;
                    double newCost = Dist(prev, pj);

                    if (j + 1 < n)
                    {
                        Point2D next = points[order[j + 1]];
                        oldCost += Dist(pj, next);
                        newCost += Dist(pi, next);
                    }

                    if (newCost + 1e-9 < oldCost)
                    {
                        Array.Reverse(order, i, j - i + 1);
                        pi = points[order[i]];
                        dPrevPi = Dist(prev, pi);
                        improved = true;
                    }
                }
            }

            if (!improved)
            {
                break;
            }
        }

        return order;
    }

    public static IReadOnlyList<Point2D> Optimize(IReadOnlyList<Point2D> points, Point2D start = default)
    {
        var indices = OptimizeIndices(points, start);
        var result = new Point2D[indices.Count];
        for (int i = 0; i < indices.Count; i++)
        {
            result[i] = points[indices[i]];
        }

        return result;
    }

    public static double TotalPathLength(IReadOnlyList<Point2D> points, Point2D start = default)
    {
        if (points.Count == 0)
        {
            return 0.0;
        }

        double total = Dist(start, points[0]);
        for (int i = 1; i < points.Count; i++)
        {
            total += Dist(points[i - 1], points[i]);
        }

        return total;
    }

    private static double Dist(Point2D a, Point2D b) => double.Hypot(b.X - a.X, b.Y - a.Y);
}
