using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Core.Abstractions;

public sealed record DxfImportOptions(
    double ChainTol,
    IReadOnlySet<string> IgnoreLayers,
    bool ClipToOutline91);

public sealed record DxfImportResult(
    IReadOnlyList<Contour> Contours,
    IReadOnlyList<CircleFeature> Circles,
    IReadOnlyList<string> Texts,
    IReadOnlyList<Issue> Issues,
    string DxfVersion,
    int InsUnits);

public interface IDxfImporter
{
    DxfImportResult Import(string path, DxfImportOptions options);
}

public interface IAutoPlanner
{
    CamJob Plan(DxfImportResult dxf, JobInput input, ToolLibrary tools, RuleSet rules);
}

public enum BoolOp
{
    Union,
    Difference,
    Intersection,
    Xor,
}

public interface IGeometryKernel
{
    IReadOnlyList<Region> BuildRegions(IReadOnlyList<Contour> closed);

    // delta<0 = co vào
    IReadOnlyList<Region> Offset(IReadOnlyList<Region> regions, double delta);

    IReadOnlyList<Region> Boolean(BoolOp op, IReadOnlyList<Region> a, IReadOnlyList<Region> b);

    IReadOnlyList<IReadOnlyList<Point2D>> ClipOpen(
        IReadOnlyList<IReadOnlyList<Point2D>> lines,
        IReadOnlyList<Region> inside);

    double Area(IReadOnlyList<Region> regions);
}

public sealed record StrategyInput(
    Operation Op,
    Tool Tool,
    Setup Setup,
    IReadOnlyList<Contour> Geometry,
    IReadOnlyList<CircleFeature> Circles,
    MachineConfig Machine);

public sealed record StrategyResult(
    Toolpath Path,
    IReadOnlyList<Issue> Issues);

public interface IToolpathStrategy
{
    OpKind Kind { get; }

    StrategyResult Generate(StrategyInput input);
}

public interface ISetupTransform
{
    Contour ToSetup(Contour c, Setup s, PartFrame f);

    CircleFeature ToSetup(CircleFeature c, Setup s, PartFrame f);
}

public interface ILinker
{
    IReadOnlyList<Toolpath> Optimize(IReadOnlyList<Toolpath> paths, MachineConfig m);
}

public sealed record PostOptions(
    int ProgramNumber,
    string ProgramName,
    bool UseG43,
    bool UseCutterComp,
    int Decimals,
    string FileExtension);

public sealed record PostOutput(
    string Text,
    IReadOnlyList<Issue> Issues);

public interface IPostProcessor
{
    PostOutput Post(
        CamJob job,
        Setup setup,
        IReadOnlyList<Toolpath> paths,
        ToolLibrary tools,
        MachineConfig m,
        PostOptions o);
}

public interface IGcodeValidator
{
    IReadOnlyList<Issue> Validate(string gcode, MachineConfig m);
}

public sealed record SimSample(
    double TimeSec,
    Point3D Pos,
    MoveType Type,
    int Line);

public interface ISimulator
{
    IReadOnlyList<SimSample> Build(IReadOnlyList<Toolpath> paths, MachineConfig m);

    double TotalTimeSec(IReadOnlyList<Toolpath> paths, MachineConfig m);
}

public interface IProjectStore
{
    void Save(string path, CamProject p);

    CamProject Load(string path);
}
