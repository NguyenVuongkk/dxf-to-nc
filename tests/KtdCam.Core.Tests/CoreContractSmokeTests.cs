using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using Xunit;

namespace KtdCam.Core.Tests;

public sealed class CoreContractSmokeTests
{
    [Fact]
    public void Tolerances_MatchContractValues()
    {
        Assert.Equal(1e-9, Tol.Eps);
        Assert.Equal(0.006, Tol.Chain);
        Assert.Equal(0.002, Tol.Flatten);
        Assert.Equal(0.005, Tol.ArcFit);
        Assert.Equal(0.001, Tol.PostRound);
        Assert.Equal(0.002, Tol.ArcRadiusCheck);
    }

    [Fact]
    public void CoreAssembly_DoesNotReferenceWpfOrSkiaSharp()
    {
        var refs = typeof(Point2D).Assembly.GetReferencedAssemblies();
        Assert.DoesNotContain(refs, r => r.Name is not null &&
            (r.Name.Contains("Presentation", StringComparison.OrdinalIgnoreCase) ||
             r.Name.Contains("WindowsBase", StringComparison.OrdinalIgnoreCase) ||
             r.Name.Contains("SkiaSharp", StringComparison.OrdinalIgnoreCase)));
    }

    [Fact]
    public void ToolpathAndModelRecords_ConstructCleanly()
    {
        var tool = new Tool(1, "EM D6", ToolType.FlatEndMill, 6.0, 3, 18.0);
        var move = new Move(MoveType.Linear, new Point3D(10, 20, -2), null, 800);
        var tp = new Toolpath("OP1", "S1", tool.Number, 8000, true, new Point3D(0, 0, 50), [move]);

        Assert.Equal("OP1", tp.OperationId);
        Assert.Single(tp.Items);
    }
}
