using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Sim;

/// <summary>
/// Bung DrillCycle (G81/G82/G83/G73) thành các bước chuyển động Move cụ thể cho backplot và ước tính thời gian.
/// </summary>
public static class DrillCycleExpander
{
    public sealed record ExpandedStep(MoveType Type, Point3D End, double Feed, double DwellSec = 0);

    public static IReadOnlyList<ExpandedStep> Expand(
        DrillCycle cycle,
        Point3D startPos,
        SimulationOptions options)
    {
        var steps = new List<ExpandedStep>();
        double currentZ = startPos.Z;

        foreach (var hole in cycle.Holes)
        {
            // Đảm bảo ở cao độ an toàn InitialZ trước khi chạy nhanh XY
            double safeZ = Math.Max(currentZ, cycle.InitialZ);
            if (Math.Abs(currentZ - safeZ) > Tol.Eps)
            {
                steps.Add(new ExpandedStep(MoveType.Rapid, new Point3D(startPos.X, startPos.Y, safeZ), 0));
                currentZ = safeZ;
            }

            // Chạy nhanh tới tâm lỗ ở InitialZ
            steps.Add(new ExpandedStep(MoveType.Rapid, new Point3D(hole.X, hole.Y, safeZ), 0));

            // Hạ nhanh xuống mặt RPlane
            if (Math.Abs(safeZ - cycle.RPlane) > Tol.Eps)
            {
                steps.Add(new ExpandedStep(MoveType.Rapid, new Point3D(hole.X, hole.Y, cycle.RPlane), 0));
            }

            switch (cycle.Type)
            {
                case DrillCycleType.G81:
                    steps.Add(new ExpandedStep(MoveType.Linear, new Point3D(hole.X, hole.Y, cycle.ZBottom), cycle.Feed));
                    break;

                case DrillCycleType.G82:
                    steps.Add(new ExpandedStep(MoveType.Linear, new Point3D(hole.X, hole.Y, cycle.ZBottom), cycle.Feed, Math.Max(0, cycle.DwellSec)));
                    break;

                case DrillCycleType.G83:
                case DrillCycleType.G73:
                    ExpandPecking(cycle, hole, options, steps);
                    break;
            }

            // Nhấc dao về InitialZ (G98 mặc định)
            steps.Add(new ExpandedStep(MoveType.Rapid, new Point3D(hole.X, hole.Y, cycle.InitialZ), 0));
            currentZ = cycle.InitialZ;
            startPos = new Point3D(hole.X, hole.Y, currentZ);
        }

        return steps;
    }

    private static void ExpandPecking(
        DrillCycle cycle,
        Point2D hole,
        SimulationOptions options,
        List<ExpandedStep> steps)
    {
        double peck = cycle.Peck > Tol.Eps ? cycle.Peck : Math.Abs(cycle.RPlane - cycle.ZBottom);
        double totalDepth = cycle.RPlane - cycle.ZBottom;
        if (totalDepth <= Tol.Eps)
        {
            steps.Add(new ExpandedStep(MoveType.Linear, new Point3D(hole.X, hole.Y, cycle.ZBottom), cycle.Feed));
            return;
        }

        double currentDepthZ = cycle.RPlane;
        bool isFirstPeck = true;
        double chipRetract = Math.Max(0.1, options.ChipBreakRetractMm);
        double approachClearance = Math.Max(0.1, options.PeckApproachClearanceMm);

        while (currentDepthZ > cycle.ZBottom + Tol.Eps)
        {
            double nextZ = Math.Max(cycle.ZBottom, currentDepthZ - peck);

            if (!isFirstPeck)
            {
                if (cycle.Type == DrillCycleType.G83)
                {
                    // G83: chạy nhanh xuống ngay trên đáy lần khoan trước
                    double approachZ = Math.Min(cycle.RPlane, currentDepthZ + approachClearance);
                    steps.Add(new ExpandedStep(MoveType.Rapid, new Point3D(hole.X, hole.Y, approachZ), 0));
                }
            }

            steps.Add(new ExpandedStep(MoveType.Linear, new Point3D(hole.X, hole.Y, nextZ), cycle.Feed));
            currentDepthZ = nextZ;
            isFirstPeck = false;

            if (currentDepthZ > cycle.ZBottom + Tol.Eps)
            {
                if (cycle.Type == DrillCycleType.G83)
                {
                    // Rút hẳn lên RPlane thoát phoi
                    steps.Add(new ExpandedStep(MoveType.Rapid, new Point3D(hole.X, hole.Y, cycle.RPlane), 0));
                }
                else
                {
                    // G73: bẻ phoi rút nhẹ
                    double retractZ = Math.Min(cycle.RPlane, currentDepthZ + chipRetract);
                    steps.Add(new ExpandedStep(MoveType.Rapid, new Point3D(hole.X, hole.Y, retractZ), 0));
                }
            }
        }
    }
}
