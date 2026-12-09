using System.Text.Json.Serialization;
using KtdCam.Core.Geometry;

namespace KtdCam.Core.Model;

public enum Severity
{
    Info,
    Warning,
    Error,
}

public sealed record Issue(
    Severity Severity,
    string Code,
    string MessageVi,
    Point2D? At = null,
    string? SourceId = null);

public enum ToolType
{
    FlatEndMill,
    BallEndMill,
    Drill,
    SpotDrill,
    ChamferMill,
    FaceMill,
}

public sealed record Tool(
    int Number,
    string Name,
    ToolType Type,
    double Diameter,
    int Flutes,
    double FluteLength,
    double CornerRadius = 0,
    double TipAngleDeg = 0,
    int H = 0,
    int D = 0);

public enum OpKind
{
    Facing,
    Contour,
    PocketOffset,
    PocketZigzag,
    Drill,
    HelixBore,
    Chamfer,
}

public enum ContourSide
{
    Inside,
    Outside,
    On,
}

public enum CutDirection
{
    Climb,
    Conventional,
}

public enum EntryMode
{
    Plunge,
    Ramp,
    Helix,
}

public enum DrillCycleType
{
    G81,
    G82,
    G83,
    G73,
}

public sealed record CutParams(
    double Depth,
    double StepDown,
    double StockXY,
    double StockZ,
    double FeedXY,
    double FeedZ,
    double Rpm,
    double ClearanceZ,
    double RetractZ,
    CutDirection Dir);

[JsonPolymorphic(TypeDiscriminatorPropertyName = "$type")]
[JsonDerivedType(typeof(ContourParams), "contour")]
[JsonDerivedType(typeof(PocketParams), "pocket")]
[JsonDerivedType(typeof(DrillParams), "drill")]
[JsonDerivedType(typeof(FacingParams), "facing")]
[JsonDerivedType(typeof(ChamferParams), "chamfer")]
public abstract record StrategyParams;

public sealed record ContourParams(
    ContourSide Side,
    double LeadRadius,
    double OvercutZ,
    int TabCount,
    double TabWidth,
    double TabHeight,
    bool FinishPass) : StrategyParams;

public sealed record PocketParams(
    double StepoverPct,
    double ZigAngleDeg,
    EntryMode Entry,
    double RampAngleDeg,
    double HelixRadius,
    bool FinishWall) : StrategyParams;

public sealed record DrillParams(
    DrillCycleType Cycle,
    double Peck,
    double DwellSec,
    double MinDia,
    double MaxDia,
    bool HelixIfNoDrill) : StrategyParams;

public sealed record FacingParams(
    double Margin,
    double StepoverPct,
    bool OneWay,
    double AngleDeg) : StrategyParams;

public sealed record ChamferParams(
    double Size,
    double TipOffset) : StrategyParams;

public sealed record Operation(
    string Id,
    string Name,
    OpKind Kind,
    string SetupId,
    int ToolNumber,
    IReadOnlyList<string> GeometryIds,
    CutParams Cut,
    StrategyParams Params,
    bool Enabled = true);

public enum FlipAxis
{
    None,
    AboutX,
    AboutY,
}

public enum OriginMode
{
    LowerLeftOf91,
    CenterOf91,
    LocatingPin,
}

public sealed record Setup(
    string Id,
    string Name,
    string Wcs,
    FlipAxis Flip,
    OriginMode Origin,
    double StockThickness,
    double FaceAllowance);

public sealed record PartFrame(
    Point2D Min,
    Point2D Max,
    Point2D? PinA,
    Point2D? PinB);

public sealed record JobInput(
    string DxfPath,
    int Quantity,
    string MaterialId,
    double PartThickness,
    double StockMarginXY,
    OriginMode Origin,
    FlipAxis Flip);

public sealed record MachineConfig(
    double MaxRpm,
    double MaxFeed,
    double RapidXY,
    double RapidZ,
    double AccelMmS2,
    double SafeZ,
    int Decimals,
    bool ArcsAsIJ,
    double MaxArcRadius,
    bool ToolChangeNeedsZHome);

public sealed record CamJob(
    JobInput Input,
    PartFrame Frame,
    IReadOnlyList<Setup> Setups,
    IReadOnlyList<Operation> Operations,
    IReadOnlyList<Contour> Geometry,
    IReadOnlyList<CircleFeature> Circles,
    IReadOnlyList<Issue> Issues);
