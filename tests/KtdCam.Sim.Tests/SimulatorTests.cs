using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using Xunit;

namespace KtdCam.Sim.Tests;

public sealed class SimulatorTests
{
    private static MachineConfig DefaultMachine(double accel = 500) => new(
        MaxRpm: 12000,
        MaxFeed: 5000,
        RapidXY: 24000,
        RapidZ: 15000,
        AccelMmS2: accel,
        SafeZ: 50,
        Decimals: 3,
        ArcsAsIJ: true,
        MaxArcRadius: 5000,
        ToolChangeNeedsZHome: true);

    [Fact]
    public void Acceptance_Linear100mm_F600_Accel500_MatchesTrapezoidalTimeWithin1Pct()
    {
        var sim = new Simulator(new SimulationOptions(SampleStepSec: 0.1, ToolChangeTimeSec: 0, SetupLoadTimePerPartSec: 0));
        var tp = new Toolpath(
            "OP1", "S1", 1, 8000, true,
            new Point3D(0, 0, -2),
            [new Move(MoveType.Linear, new Point3D(100, 0, -2), null, 600)]);

        double totalSec = sim.TotalTimeSec([tp], DefaultMachine(accel: 500));

        // L=100, v=10 mm/s, a=500 mm/s² -> t = 100/10 + 10/500 = 10.02 s
        Assert.InRange(totalSec, 10.02 * 0.99, 10.02 * 1.01);
        Assert.Equal(10.02, totalSec, precision: 6);
    }

    [Fact]
    public void Acceptance_Quantity10_ScalesTotalTimeAndCostBy10()
    {
        var opts = new SimulationOptions(
            SampleStepSec: 0.1,
            ToolChangeTimeSec: 0,
            SetupLoadTimePerPartSec: 30,
            MachineHourlyRate: 360000);
        var sim = new Simulator(opts);
        var tp = new Toolpath(
            "OP1", "S1", 1, 8000, true,
            new Point3D(0, 0, -2),
            [new Move(MoveType.Linear, new Point3D(100, 0, -2), null, 600)]);

        var est1 = sim.EstimateProduction([tp], DefaultMachine(accel: 500), quantity: 1);
        var est10 = sim.EstimateProduction([tp], DefaultMachine(accel: 500), quantity: 10);

        Assert.Equal(est1.TotalTimeSec * 10.0, est10.TotalTimeSec, precision: 6);
        Assert.Equal(est1.EstimatedCost * 10.0, est10.EstimatedCost, precision: 1);
        Assert.Equal("00:06", est10.FormattedTotal); // (10.02 + 30) * 10 = 400.2s = 6m 40s -> 00:06
    }

    [Fact]
    public void ArcAndHelix_DiscretizesAlongRadiusAndZ()
    {
        var sim = new Simulator(new SimulationOptions(SampleStepSec: 0.05, MaxArcStepDeg: 15));
        var tp = new Toolpath(
            "OP_HELIX", "S1", 1, 8000, true,
            new Point3D(10, 0, 0),
            [new Move(MoveType.ArcCCW, new Point3D(-10, 0, -2), new Point2D(0, 0), 600)]);

        var samples = sim.Build([tp], DefaultMachine(accel: 500));

        Assert.True(samples.Count >= 12);
        foreach (var s in samples)
        {
            double r = double.Hypot(s.Pos.X, s.Pos.Y);
            Assert.InRange(r, 9.999, 10.001);
        }

        Assert.Equal(-2.0, samples[^1].Pos.Z, precision: 6);
        Assert.Equal(-10.0, samples[^1].Pos.X, precision: 6);
    }

    [Fact]
    public void DrillCycle_G83_ExpandsIntoPecksAndRetracts()
    {
        var sim = new Simulator(new SimulationOptions(SampleStepSec: 0.1));
        var cycle = new DrillCycle(
            DrillCycleType.G83,
            [new Point2D(10, 10), new Point2D(30, 10)],
            ZBottom: -6.0,
            RPlane: 2.0,
            InitialZ: 20.0,
            Peck: 2.0,
            DwellSec: 0,
            Feed: 300);

        var tp = new Toolpath("OP_DRILL", "S1", 9, 4000, true, new Point3D(0, 0, 20), [cycle]);
        var samples = sim.Build([tp], DefaultMachine());

        // Must reach ZBottom = -6 at both holes and retract to InitialZ = 20
        Assert.Contains(samples, s => Math.Abs(s.Pos.X - 10) < 1e-6 && Math.Abs(s.Pos.Z + 6.0) < 1e-6);
        Assert.Contains(samples, s => Math.Abs(s.Pos.X - 30) < 1e-6 && Math.Abs(s.Pos.Z + 6.0) < 1e-6);
        Assert.Equal(20.0, samples[^1].Pos.Z, precision: 6);
        Assert.True(sim.TotalTimeSec([tp], DefaultMachine()) > 2.0);
    }

    [Fact]
    public void ToolChange_AddsConfiguredTimeBetweenDifferentTools()
    {
        var sim = new Simulator(new SimulationOptions(ToolChangeTimeSec: 15.0));
        var tp1 = new Toolpath("OP1", "S1", 1, 8000, true, new Point3D(0, 0, 50), []);
        var tp2 = new Toolpath("OP2", "S1", 2, 8000, true, new Point3D(0, 0, 50), []);

        double t = sim.TotalTimeSec([tp1, tp2], DefaultMachine());
        Assert.Equal(15.0, t, precision: 6);
    }
}
