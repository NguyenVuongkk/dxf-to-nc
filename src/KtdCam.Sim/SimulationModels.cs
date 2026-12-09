namespace KtdCam.Sim;

/// <summary>
/// Tùy chọn mô phỏng backplot và ước tính thời gian/chi phí gia công.
/// </summary>
public sealed record SimulationOptions(
    double SampleStepSec = 0.05,
    double MaxArcStepDeg = 15.0,
    double ToolChangeTimeSec = 12.0,
    double SetupLoadTimePerPartSec = 60.0,
    double MachineHourlyRate = 250000.0,
    double ChipBreakRetractMm = 1.0,
    double PeckApproachClearanceMm = 0.5);

/// <summary>
/// Kết quả ước tính thời gian và chi phí sản xuất theo số lượng chi tiết.
/// </summary>
public sealed record ProductionEstimate(
    double CuttingTimePerPartSec,
    double RapidTimePerPartSec,
    double ToolChangeTimePerPartSec,
    double CycleTimePerPartSec,
    int Quantity,
    double SetupLoadTimePerPartSec,
    double TotalTimeSec,
    double MachineHourlyRate,
    double EstimatedCost)
{
    public string FormattedPerPart => FormatHoursMinutesSeconds(CycleTimePerPartSec);

    public string FormattedTotal => FormatHoursMinutes(TotalTimeSec);

    public static string FormatHoursMinutes(double totalSeconds)
    {
        var ts = TimeSpan.FromSeconds(Math.Max(0, totalSeconds));
        int totalHours = (int)Math.Floor(ts.TotalHours);
        return $"{totalHours:00}:{ts.Minutes:00}";
    }

    public static string FormatHoursMinutesSeconds(double totalSeconds)
    {
        var ts = TimeSpan.FromSeconds(Math.Max(0, totalSeconds));
        int totalHours = (int)Math.Floor(ts.TotalHours);
        return $"{totalHours:00}:{ts.Minutes:00}:{ts.Seconds:00}";
    }
}
