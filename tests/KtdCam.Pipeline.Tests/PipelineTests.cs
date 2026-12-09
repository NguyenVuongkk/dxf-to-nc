using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Pipeline;
using KtdCam.Planning;
using Microsoft.Extensions.DependencyInjection;
using Xunit;

namespace KtdCam.Pipeline.Tests;

public class PipelineTests
{
    private static Contour Rect(string id, string layer, double x0, double y0, double x1, double y1, double r = 0)
    {
        var c = new Contour(id, new[]
        {
            SegmentOps.Line(new(x0, y0), new(x1, y0)), SegmentOps.Line(new(x1, y0), new(x1, y1)),
            SegmentOps.Line(new(x1, y1), new(x0, y1)), SegmentOps.Line(new(x0, y1), new(x0, y0)),
        }, true, layer);
        return r > 0 ? Fillet.FilletPoly(c, r) with { Id = id, Layer = layer } : c;
    }

    private static readonly ToolLibrary Tools = new(new[]
    {
        new Tool(1, "EM2", ToolType.FlatEndMill, 2, 2, 8), new Tool(2, "EM3", ToolType.FlatEndMill, 3, 2, 10), new Tool(3, "EM6", ToolType.FlatEndMill, 6, 3, 20),
    });
    private static readonly MachineConfig M = new(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);
    private static readonly RuleSet Rules = RuleSet.Default with { FaceAllowance = 0 };
    private static readonly JobInput In = new("x.dxf", 1, "A6061", 3, 2, OriginMode.LowerLeftOf91, FlipAxis.AboutY);

    private static DxfImportResult Dxf(params Contour[] cs) => new(cs, Array.Empty<CircleFeature>(), Array.Empty<string>(), Array.Empty<Issue>(), "AC1027", 4);

    private static CamPipeline Pipe() =>
        new ServiceCollection().AddKtdCam().BuildServiceProvider().GetRequiredService<CamPipeline>();

    private static DxfImportResult Sample() => Dxf(Rect("o", "91", 0, 0, 100, 60), Rect("p1", "F0.5", 10, 10, 40, 30, 1),
        Rect("t1", "THR", 60, 20, 75, 35, 2), Rect("p2", "B1.0", 10, 35, 40, 55, 1));

    [Fact]
    public void ToanLuong_2ChuongTrinh_G54_G55_ValidatorKhongLoi()
    {
        var pipe = Pipe();
        var job = pipe.Plan(Sample(), In, Tools, Rules);
        Assert.DoesNotContain(job.Issues, i => i.Severity == Severity.Error);
        Assert.Equal(2, job.Setups.Count);
        var r = pipe.Generate(job, Tools, M);
        Assert.DoesNotContain(r.Issues, i => i.Severity == Severity.Error);
        Assert.True(r.CanExport);
        Assert.Equal(2, r.Programs.Count);
        Assert.Contains("O0001", r.Programs[0].Text); Assert.Contains("G54", r.Programs[0].Text);
        Assert.Contains("O0002", r.Programs[1].Text); Assert.Contains("G55", r.Programs[1].Text);
        Assert.EndsWith("M30\r\n%\r\n", r.Programs[0].Text);
        Assert.Empty(Linker.CheckRapids(r.Toolpaths, 5));
        var last = job.Operations.Last(o => o.SetupId == "S1");
        Assert.Equal(OpKind.Contour, last.Kind);
        Assert.Equal(ContourSide.Outside, ((ContourParams)last.Params).Side);
    }

    [Fact]
    public void ThieuChienLuoc_BaoLoi_VaChanXuat()
    {
        var sp = new ServiceCollection().AddKtdCam().BuildServiceProvider();
        var withoutFacing = sp.GetServices<IToolpathStrategy>().Where(s => s.Kind != OpKind.Facing);
        var pipe = new CamPipeline(
            sp.GetRequiredService<IAutoPlanner>(),
            sp.GetRequiredService<ISetupTransform>(),
            withoutFacing,
            sp.GetRequiredService<IPostProcessor>(),
            sp.GetRequiredService<IGcodeValidator>(),
            sp.GetService<ISimulator>());
        var job = pipe.Plan(Sample(), In, Tools, Rules with { FaceAllowance = 0.2 });     // có Facing nhưng cố ý bỏ chiến lược Facing
        var r = pipe.Generate(job, Tools, M);
        Assert.Contains(r.Issues, i => i.Code == "NO_STRATEGY" && i.Severity == Severity.Error);
        Assert.False(r.CanExport);
    }

    [Fact]
    public void DayDu7ChienLuoc_CoFacing_XuatThanhCong()
    {
        var sp = new ServiceCollection().AddKtdCam().BuildServiceProvider();
        var kinds = sp.GetServices<IToolpathStrategy>().Select(s => s.Kind).ToHashSet();
        Assert.Equal(7, kinds.Count);
        foreach (OpKind k in Enum.GetValues<OpKind>()) Assert.Contains(k, kinds);

        var pipe = sp.GetRequiredService<CamPipeline>();
        var job = pipe.Plan(Sample(), In, Tools, Rules with { FaceAllowance = 0.2 });
        var r = pipe.Generate(job, Tools, M);
        Assert.DoesNotContain(r.Issues, i => i.Severity == Severity.Error);
        Assert.True(r.CanExport);
        Assert.True(r.EstimatedSeconds is > 0);
    }

    [Fact]
    public void KhongCo91_ChanXuat()
    {
        var pipe = Pipe();
        var job = pipe.Plan(Dxf(Rect("p1", "F0.5", 10, 10, 40, 30, 1)), In, Tools, Rules);
        var r = pipe.Generate(job, Tools, M);
        Assert.False(r.CanExport);
        Assert.Contains(r.Issues, i => i.Code == "NO_OUTLINE");
    }

    [Fact]
    public void ThuCong_GanNguyenCong_RoiSinhLai()
    {
        var pipe = Pipe();
        var job = pipe.Plan(Dxf(Rect("o", "91", 0, 0, 100, 60), Rect("x", "NOTE", 20, 20, 50, 40, 1)), In, Tools, Rules);
        Assert.DoesNotContain(job.Operations, o => o.GeometryIds.Contains("x"));
        var cut = new CutParams(1, 1, 0, 0, 800, 300, 8000, 50, 5, CutDirection.Climb);
        var job2 = ManualPlanner.Assign(job, new[] { "x" }, OpKind.PocketOffset, 1, "S1", cut, new PocketParams(45, 0, EntryMode.Helix, 3, 0.8, false));
        Assert.Single(job2.Operations, o => o.GeometryIds.Contains("x"));
        // gán lại cùng hình/loại → thay thế, không nhân đôi
        var job3 = ManualPlanner.Assign(job2, new[] { "x" }, OpKind.PocketOffset, 2, "S1", cut, new PocketParams(45, 0, EntryMode.Helix, 3, 0.8, false));
        Assert.Single(job3.Operations, o => o.GeometryIds.Contains("x"));
        Assert.Throws<ArgumentException>(() => ManualPlanner.Assign(job, new[] { "nope" }, OpKind.PocketOffset, 1, "S1", cut, new PocketParams(45, 0, EntryMode.Helix, 3, 0.8, false)));
        var r = pipe.Generate(job3, Tools, M);
        Assert.True(r.CanExport, string.Join("; ", r.Issues.Where(i => i.Severity == Severity.Error).Select(i => i.Code)));
        Assert.Contains(r.Toolpaths, p => p.OperationId == job3.Operations.First(o => o.GeometryIds.Contains("x")).Id);
    }
}
