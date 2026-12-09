namespace KtdCam.Core.Geometry;

public readonly record struct Point2D(double X, double Y);

public readonly record struct Point3D(double X, double Y, double Z);

public enum SegmentKind
{
    Line,
    Arc,
}

// Arc: Center + Ccw; R = |Start-Center|; không có cung 360° trong 1 Segment (tách 2 nửa).
public sealed record Segment(
    SegmentKind Kind,
    Point2D Start,
    Point2D End,
    Point2D Center = default,
    bool Ccw = true);

public sealed record Contour(
    string Id,
    IReadOnlyList<Segment> Segments,
    bool IsClosed,
    string Layer);

public sealed record Region(
    Contour Outer,
    IReadOnlyList<Contour> Islands);

public sealed record CircleFeature(
    string Id,
    Point2D Center,
    double Radius,
    string Layer);

public static class Tol
{
    public const double Eps = 1e-9;
    public const double Chain = 0.006;
    public const double Flatten = 0.002;
    public const double ArcFit = 0.005;
    public const double PostRound = 0.001;
    public const double ArcRadiusCheck = 0.002;
}
