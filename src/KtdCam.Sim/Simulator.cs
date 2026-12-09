using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Sim;

/// <summary>
/// Bộ mô phỏng backplot theo thời gian và ước tính thời gian/chi phí từ mô hình Toolpath nội bộ.
/// </summary>
public sealed class Simulator : ISimulator
{
    private readonly SimulationOptions _options;

    public Simulator(SimulationOptions? options = null)
    {
        _options = options ?? new SimulationOptions();
    }

    public IReadOnlyList<SimSample> Build(IReadOnlyList<Toolpath> paths, MachineConfig m)
    {
        var result = SimulateInternal(paths, m);
        return result.Samples;
    }

    public double TotalTimeSec(IReadOnlyList<Toolpath> paths, MachineConfig m)
    {
        var result = SimulateInternal(paths, m);
        return result.TotalSec;
    }

    public ProductionEstimate EstimateProduction(
        IReadOnlyList<Toolpath> paths,
        MachineConfig m,
        int quantity,
        SimulationOptions? overrideOptions = null)
    {
        var opts = overrideOptions ?? _options;
        int qty = Math.Max(1, quantity);
        var sim = SimulateInternal(paths, m, opts);

        double cyclePerPart = sim.TotalSec;
        double totalSec = (cyclePerPart + opts.SetupLoadTimePerPartSec) * qty;
        double totalHours = totalSec / 3600.0;
        double cost = totalHours * opts.MachineHourlyRate;

        return new ProductionEstimate(
            CuttingTimePerPartSec: sim.CuttingSec,
            RapidTimePerPartSec: sim.RapidSec,
            ToolChangeTimePerPartSec: sim.ToolChangeSec,
            CycleTimePerPartSec: cyclePerPart,
            Quantity: qty,
            SetupLoadTimePerPartSec: opts.SetupLoadTimePerPartSec,
            TotalTimeSec: totalSec,
            MachineHourlyRate: opts.MachineHourlyRate,
            EstimatedCost: Math.Round(cost, 2));
    }

    private sealed record InternalSimResult(
        IReadOnlyList<SimSample> Samples,
        double CuttingSec,
        double RapidSec,
        double ToolChangeSec)
    {
        public double TotalSec => CuttingSec + RapidSec + ToolChangeSec;
    }

    private InternalSimResult SimulateInternal(
        IReadOnlyList<Toolpath> paths,
        MachineConfig m,
        SimulationOptions? overrideOptions = null)
    {
        var opts = overrideOptions ?? _options;
        var samples = new List<SimSample>();

        double timeSec = 0.0;
        double cuttingSec = 0.0;
        double rapidSec = 0.0;
        double toolChangeSec = 0.0;
        int line = 0;
        int? lastTool = null;

        foreach (var tp in paths)
        {
            if (lastTool is not null && lastTool.Value != tp.ToolNumber)
            {
                double tc = Math.Max(0, opts.ToolChangeTimeSec);
                timeSec += tc;
                toolChangeSec += tc;
            }

            lastTool = tp.ToolNumber;
            Point3D cur = tp.Start;
            if (samples.Count == 0)
            {
                samples.Add(new SimSample(timeSec, cur, MoveType.Rapid, line));
            }

            double modalFeed = Math.Min(m.MaxFeed > 0 ? m.MaxFeed : 1000, 1000);

            foreach (var item in tp.Items)
            {
                line++;
                switch (item)
                {
                    case PathComment:
                        break;

                    case Move move:
                        if (move.Feed > Tol.Eps)
                        {
                            modalFeed = m.MaxFeed > 0 ? Math.Min(move.Feed, m.MaxFeed) : move.Feed;
                        }

                        if (move.Type == MoveType.Rapid)
                        {
                            double dt = EmitLinearSamples(samples, cur, move.End, MoveType.Rapid, 0, m, opts, timeSec, line);
                            timeSec += dt;
                            rapidSec += dt;
                        }
                        else if (move.Type == MoveType.Linear)
                        {
                            double dt = EmitLinearSamples(samples, cur, move.End, MoveType.Linear, modalFeed, m, opts, timeSec, line);
                            timeSec += dt;
                            cuttingSec += dt;
                        }
                        else
                        {
                            double dt = EmitArcSamples(samples, cur, move, modalFeed, m, opts, timeSec, line);
                            timeSec += dt;
                            cuttingSec += dt;
                        }

                        cur = move.End;
                        break;

                    case DrillCycle drill:
                        var expanded = DrillCycleExpander.Expand(drill, cur, opts);
                        foreach (var step in expanded)
                        {
                            double feed = step.Feed > Tol.Eps ? step.Feed : modalFeed;
                            double dt = EmitLinearSamples(samples, cur, step.End, step.Type, feed, m, opts, timeSec, line);
                            timeSec += dt;
                            if (step.Type == MoveType.Rapid)
                            {
                                rapidSec += dt;
                            }
                            else
                            {
                                cuttingSec += dt;
                            }

                            cur = step.End;
                            if (step.DwellSec > Tol.Eps)
                            {
                                timeSec += step.DwellSec;
                                cuttingSec += step.DwellSec;
                                samples.Add(new SimSample(timeSec, cur, MoveType.Linear, line));
                            }
                        }

                        break;
                }
            }
        }

        return new InternalSimResult(samples, cuttingSec, rapidSec, toolChangeSec);
    }

    private static double EmitLinearSamples(
        List<SimSample> samples,
        Point3D start,
        Point3D end,
        MoveType type,
        double feedMmPerMin,
        MachineConfig m,
        SimulationOptions opts,
        double startTime,
        int line)
    {
        double dx = end.X - start.X;
        double dy = end.Y - start.Y;
        double dz = end.Z - start.Z;
        double distXY = double.Hypot(dx, dy);
        double distZ = Math.Abs(dz);
        double dist3D = Math.Sqrt(dx * dx + dy * dy + dz * dz);

        if (dist3D <= Tol.Eps)
        {
            return 0.0;
        }

        double dt = type == MoveType.Rapid
            ? MotionKinematics.RapidTimeSec(distXY, distZ, m.RapidXY, m.RapidZ, m.AccelMmS2)
            : MotionKinematics.TrapezoidalTimeSec(dist3D, feedMmPerMin, m.AccelMmS2);

        double stepSec = Math.Max(0.005, opts.SampleStepSec);
        int steps = Math.Max(1, (int)Math.Ceiling(dt / stepSec));

        for (int i = 1; i <= steps; i++)
        {
            double elapsed = dt * i / steps;
            double frac = type == MoveType.Rapid
                ? (double)i / steps
                : MotionKinematics.NormalizedProgress(elapsed, dist3D, feedMmPerMin, m.AccelMmS2);

            var pos = new Point3D(
                start.X + dx * frac,
                start.Y + dy * frac,
                start.Z + dz * frac);
            samples.Add(new SimSample(startTime + elapsed, pos, type, line));
        }

        return dt;
    }

    private static double EmitArcSamples(
        List<SimSample> samples,
        Point3D start,
        Move move,
        double feedMmPerMin,
        MachineConfig m,
        SimulationOptions opts,
        double startTime,
        int line)
    {
        if (move.Center is null)
        {
            return EmitLinearSamples(samples, start, move.End, MoveType.Linear, feedMmPerMin, m, opts, startTime, line);
        }

        var c = move.Center.Value;
        double r = double.Hypot(start.X - c.X, start.Y - c.Y);
        if (r <= Tol.Eps)
        {
            return EmitLinearSamples(samples, start, move.End, MoveType.Linear, feedMmPerMin, m, opts, startTime, line);
        }

        double a0 = Math.Atan2(start.Y - c.Y, start.X - c.X);
        double a1 = Math.Atan2(move.End.Y - c.Y, move.End.X - c.X);
        bool ccw = move.Type == MoveType.ArcCCW;

        double sweep = ccw ? a1 - a0 : a0 - a1;
        while (sweep <= Tol.Eps)
        {
            sweep += 2.0 * Math.PI;
        }

        while (sweep > 2.0 * Math.PI + 1e-6)
        {
            sweep -= 2.0 * Math.PI;
        }

        double arcXY = r * sweep;
        double dz = move.End.Z - start.Z;
        double length3D = double.Hypot(arcXY, dz);
        double dt = MotionKinematics.TrapezoidalTimeSec(length3D, feedMmPerMin, m.AccelMmS2);

        double stepSec = Math.Max(0.005, opts.SampleStepSec);
        int stepsByTime = Math.Max(1, (int)Math.Ceiling(dt / stepSec));
        double maxAngleRad = Math.Clamp(opts.MaxArcStepDeg, 1.0, 45.0) * Math.PI / 180.0;
        int stepsByAngle = Math.Max(1, (int)Math.Ceiling(sweep / maxAngleRad));
        int steps = Math.Max(stepsByTime, stepsByAngle);

        double dirSign = ccw ? 1.0 : -1.0;

        for (int i = 1; i <= steps; i++)
        {
            double elapsed = dt * i / steps;
            double frac = MotionKinematics.NormalizedProgress(elapsed, length3D, feedMmPerMin, m.AccelMmS2);
            double angle = a0 + dirSign * sweep * frac;
            var pos = i == steps
                ? move.End
                : new Point3D(
                    c.X + r * Math.Cos(angle),
                    c.Y + r * Math.Sin(angle),
                    start.Z + dz * frac);

            samples.Add(new SimSample(startTime + elapsed, pos, move.Type, line));
        }

        return dt;
    }
}
