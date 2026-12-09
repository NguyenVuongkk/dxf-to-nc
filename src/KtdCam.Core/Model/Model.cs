using KtdCam.Core.Geometry;

namespace KtdCam.Core.Model;

public enum Severity { Info, Warning, Error }

public sealed record Issue(Severity Severity, string Code, string MessageVi, Point2D? At = null, string? SourceId = null);

public enum ToolType { FlatEndMill, BallEndMill, Drill, SpotDrill, ChamferMill, FaceMill }

public sealed record Tool(int Number, string Name, ToolType Type, double Diameter, int Flutes, double FluteLength,
    double CornerRadius = 0, double TipAngleDeg = 0, int H = 0, int D = 0);

public enum OpKind { Facing, Contour, PocketOffset, PocketZigzag, Drill, HelixBore, Chamfer }
public enum ContourSide { Inside, Outside, On }
public enum CutDirection { Climb, Conventional }
public enum EntryMode { Plunge, Ramp, Helix }
public enum DrillCycleType { G81, G82, G83, G73 }

public sealed record CutParams(double Depth, double StepDown, double StockXY, double StockZ, double FeedXY, double FeedZ,
    double Rpm, double ClearanceZ, double RetractZ, CutDirection Dir);

public abstract record StrategyParams;
public sealed record ContourParams(ContourSide Side, double LeadRadius, double OvercutZ, int TabCount, double TabWidth, double TabHeight, bool FinishPass) : StrategyParams;
public sealed record PocketParams(double StepoverPct, double ZigAngleDeg, EntryMode Entry, double RampAngleDeg, double HelixRadius, bool FinishWall) : StrategyParams;
public sealed record DrillParams(DrillCycleType Cycle, double Peck, double DwellSec, double MinDia, double MaxDia, bool HelixIfNoDrill) : StrategyParams;
public sealed record FacingParams(double Margin, double StepoverPct, bool OneWay, double AngleDeg) : StrategyParams;
public sealed record ChamferParams(double Size, double TipOffset) : StrategyParams;

public sealed record Operation(string Id, string Name, OpKind Kind, string SetupId, int ToolNumber,
    IReadOnlyList<string> GeometryIds, CutParams Cut, StrategyParams Params, bool Enabled = true);

public enum FlipAxis { None, AboutX, AboutY }
public enum OriginMode { LowerLeftOf91, CenterOf91, LocatingPin }

public sealed record Setup(string Id, string Name, string Wcs, FlipAxis Flip, OriginMode Origin, double StockThickness, double FaceAllowance);
public sealed record PartFrame(Point2D Min, Point2D Max, Point2D? PinA, Point2D? PinB);

public sealed record JobInput(string DxfPath, int Quantity, string MaterialId, double PartThickness, double StockMarginXY,
    OriginMode Origin, FlipAxis Flip);

public sealed record MachineConfig(double MaxRpm, double MaxFeed, double RapidXY, double RapidZ, double AccelMmS2,
    double SafeZ, int Decimals, bool ArcsAsIJ, double MaxArcRadius, bool ToolChangeNeedsZHome);

public sealed record CamJob(JobInput Input, PartFrame Frame, IReadOnlyList<Setup> Setups, IReadOnlyList<Operation> Operations,
    IReadOnlyList<Contour> Geometry, IReadOnlyList<CircleFeature> Circles, IReadOnlyList<Issue> Issues);

// ---- Kiểu dùng chung do T04/T05/T19 hoàn thiện; T01 cung cấp bản tối thiểu để solution biên dịch được. ----

/// <summary>Thư viện dao (hoàn thiện ở T05).</summary>
public sealed record ToolLibrary(IReadOnlyList<Tool> Tools)
{
    public Tool? Find(int number) => Tools.FirstOrDefault(t => t.Number == number);
}

/// <summary>Bộ quy tắc tự động KTD (T04). Các trường sau OutlineTabCount có giá trị mặc định.</summary>
public sealed record RuleSet(IReadOnlyList<double> StandardDepths, double OvercutZ, double LegendFilterMargin, double OutlineSkin, int OutlineTabCount,
    double DrillMatchTol = 0.02, double PocketStepoverPct = 45, double WidthFactor = 0.8, double OutlineMaxDia = 6,
    double FaceAllowance = 0.2, double Rpm = 8000, double FeedXY = 800, double FeedZ = 300, double ClearanceZ = 50, double RetractZ = 5,
    double StepDownPerDia = 0.3, double FpcStockXY = 0.1, double FpcStockZ = 0.03, double TabWidth = 3, double TabHeight = 0.5,
    double LocatingTol = 0.03)
{
    public static RuleSet Default { get; } = new(new[] { 0.3, 0.5, 0.8, 1.0, 1.5, 2.0, 3.0 }, 0.3, 0.0, 0.2, 0);
}

/// <summary>Dự án lưu .ktdcam (hoàn thiện ở T19).</summary>
public sealed record CamProject(int SchemaVersion, JobInput Input, CamJob? Job, ToolLibrary Tools, string DxfHash);
