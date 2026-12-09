using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.Core.Toolpaths;

// Arc có End.Z ≠ Z đầu = xoắn ốc (helix)
public enum MoveType
{
    Rapid,
    Linear,
    ArcCW,
    ArcCCW,
}

public abstract record PathItem;

// Center tuyệt đối
public sealed record Move(
    MoveType Type,
    Point3D End,
    Point2D? Center = null,
    double Feed = 0) : PathItem;

public sealed record DrillCycle(
    DrillCycleType Type,
    IReadOnlyList<Point2D> Holes,
    double ZBottom,
    double RPlane,
    double InitialZ,
    double Peck,
    double DwellSec,
    double Feed) : PathItem;

public sealed record PathComment(string Text) : PathItem;

public sealed record Toolpath(
    string OperationId,
    string SetupId,
    int ToolNumber,
    double Rpm,
    bool Coolant,
    Point3D Start,
    IReadOnlyList<PathItem> Items);
