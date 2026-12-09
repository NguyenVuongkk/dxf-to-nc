using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Kernel;
using KtdCam.Planning;
using Xunit;

namespace KtdCam.Planning.Tests;

public class KtdAutoPlannerTests
{
    private static readonly KtdAutoPlanner P = new(new Clipper2Kernel());

    private static Contour Rect(string id, string layer, double x0, double y0, double x1, double y1, double r = 0)
    {
        var c = new Contour(id, new[]
        {
            SegmentOps.Line(new(x0, y0), new(x1, y0)), SegmentOps.Line(new(x1, y0), new(x1, y1)),
            SegmentOps.Line(new(x1, y1), new(x0, y1)), SegmentOps.Line(new(x0, y1), new(x0, y0)),
        }, true, layer);
        return r > 0 ? Fillet.FilletPoly(c, r) with { Id = id, Layer = layer } : c;
    }

    private static Contour Open(string id, string layer, params (double x, double y)[] p) =>
        new(id, p.Zip(p.Skip(1), (a, b) => SegmentOps.Line(new(a.x, a.y), new(b.x, b.y))).ToList(), false, layer);

    private static ToolLibrary Lib() => new(new[]
    {
        new Tool(1, "EM2", ToolType.FlatEndMill, 2, 2, 8), new Tool(2, "EM3", ToolType.FlatEndMill, 3, 2, 10), new Tool(3, "EM6", ToolType.FlatEndMill, 6, 3, 20),
        new Tool(4, "CH90", ToolType.ChamferMill, 6, 2, 5, 0, 90), new Tool(5, "DR3.4", ToolType.Drill, 3.4, 2, 20),
    });

    private static JobInput In(double t = 3, FlipAxis flip = FlipAxis.AboutY) => new("x.dxf", 1, "A6061", t, 2, OriginMode.LowerLeftOf91, flip);

    private static DxfImportResult Dxf(IEnumerable<Contour> cs, IEnumerable<CircleFeature>? circles = null, params string[] texts) =>
        new(cs.ToList(), (circles ?? Array.Empty<CircleFeature>()).ToList(), texts, Array.Empty<Issue>(), "AC1027", 4);

    private static Contour Outline() => Rect("o", "91", 0, 0, 100, 60);

    [Fact]
    public void F05_Hoc30x20R1_PocketS1_Sau05_DaoD2()
    {
        var job = P.Plan(Dxf(new[] { Outline(), Rect("p", "F0.5", 20, 20, 50, 40, 1) }), In(), Lib(), RuleSet.Default);
        var op = Assert.Single(job.Operations, o => o.Kind == OpKind.PocketOffset);
        Assert.Equal("S1", op.SetupId);
        Assert.Equal(0.5, op.Cut.Depth, 6);
        Assert.Equal(1, op.ToolNumber);   // Ø2
        Assert.DoesNotContain(job.Issues, i => i.Severity == Severity.Error);
    }

    [Fact]
    public void B30_RayHo_1PocketOpenStep_S2()
    {
        var rail = Open("r", "B3.0", (-4, 14), (0, 10), (100, 10), (104, 14));
        var job = P.Plan(Dxf(new[] { Outline(), rail }), In(), Lib(), RuleSet.Default);
        var op = Assert.Single(job.Operations, o => o.Kind == OpKind.PocketOffset);
        Assert.Equal("S2", op.SetupId);
        Assert.Contains("OPEN_STEP", op.Name);
        Assert.Contains(job.Setups, s => s.Id == "S2" && s.Wcs == "G55");
        // vùng bậc kéo ra ngoài 91
        var step = job.Geometry.Single(g => g.Id == op.GeometryIds[0]);
        var (mn, _) = ContourOps.BBox(step);
        Assert.True(mn.Y < -0.5);
    }

    [Fact]
    public void F0682_CanhBaoOddDepth()
    {
        var job = P.Plan(Dxf(new[] { Outline(), Rect("p", "F0.682", 20, 20, 50, 40, 1) }), In(), Lib(), RuleSet.Default);
        Assert.Contains(job.Issues, i => i.Code == "ODD_DEPTH" && i.Severity == Severity.Warning);
    }

    [Fact]
    public void ThrC05_D5_HelixBore_Va2Chamfer()
    {
        var c = new CircleFeature("c1", new(50, 30), 2.5, "THR-C0.5");
        var job = P.Plan(Dxf(new[] { Outline() }, new[] { c }), In(), Lib(), RuleSet.Default);
        var bore = Assert.Single(job.Operations, o => o.Kind == OpKind.HelixBore);
        Assert.Equal(3.3, bore.Cut.Depth, 6);
        var ch = job.Operations.Where(o => o.Kind == OpKind.Chamfer).ToList();
        Assert.Equal(2, ch.Count);
        Assert.Contains(ch, o => o.SetupId == "S1");
        Assert.Contains(ch, o => o.SetupId == "S2");
    }

    [Fact]
    public void LoDinhVi_DanhDauPin_VaKhoanMoi()
    {
        var a = new CircleFeature("a", new(10, 30), 1.7, "DINH VI Ø3.4");
        var b = new CircleFeature("b", new(90, 30), 1.7, "Ø3.4");
        var job = P.Plan(Dxf(new[] { Outline() }, new[] { b, a }), In(), Lib(), RuleSet.Default);
        Assert.Equal(new Point2D(10, 30), job.Frame.PinA);
        Assert.Equal(new Point2D(90, 30), job.Frame.PinB);
        Assert.Equal(2, job.Operations.Count(o => o.Kind == OpKind.HelixBore));
    }

    [Fact]
    public void KhongCoDoDay_BaoLoi_VaDocTuText()
    {
        var job = P.Plan(Dxf(new[] { Outline() }), In(0), Lib(), RuleSet.Default);
        Assert.Contains(job.Issues, i => i.Code == "NO_THICKNESS" && i.Severity == Severity.Error);
        var job2 = P.Plan(Dxf(new[] { Outline() }, null, "JIG 220x160x3.0"), In(0), Lib(), RuleSet.Default);
        Assert.DoesNotContain(job2.Issues, i => i.Code == "NO_THICKNESS");
        var outline = Assert.Single(job2.Operations, o => o.Kind == OpKind.Contour);
        Assert.Equal(2.8, outline.Cut.Depth, 6);          // chừa da 0.2
    }

    [Fact]
    public void KhongCo91_BaoLoi()
    {
        var job = P.Plan(Dxf(new[] { Rect("p", "F0.5", 20, 20, 50, 40, 1) }), In(), Lib(), RuleSet.Default);
        Assert.Contains(job.Issues, i => i.Code == "NO_OUTLINE");
        Assert.Empty(job.Operations);
    }

    [Fact]
    public void GocNhon_KhongCoDaoVua_CanhBaoDeXuatBoGoc_KhongSuaHinh()
    {
        var job = P.Plan(Dxf(new[] { Outline(), Rect("p", "F0.5", 20, 20, 50, 40) }), In(), Lib(), RuleSet.Default);
        Assert.Contains(job.Issues, i => i.Code == "NO_TOOL_FITS");
        Assert.Equal(1, job.Operations.Single(o => o.Kind == OpKind.PocketOffset).ToolNumber);
    }

    [Fact]
    public void SapXepOp_Facing_Dau_Bien91_Cuoi_S1()
    {
        var job = P.Plan(Dxf(new[] { Outline(), Rect("p", "F0.5", 20, 20, 50, 40, 1) }), In(), Lib(), RuleSet.Default);
        Assert.Equal(OpKind.Facing, job.Operations[0].Kind);
        Assert.Equal(OpKind.Contour, job.Operations[^1].Kind);
        Assert.Equal(ContourSide.Outside, ((ContourParams)job.Operations[^1].Params).Side);
    }

    [Fact]
    public void FpcPocket_FinishWall_Stock()
    {
        var job = P.Plan(Dxf(new[] { Outline(), Rect("p", "F0.5-FPC", 20, 20, 50, 40, 1) }), In(), Lib(), RuleSet.Default);
        var op = job.Operations.Single(o => o.Kind == OpKind.PocketOffset);
        Assert.True(((PocketParams)op.Params).FinishWall);
        Assert.Equal(0.1, op.Cut.StockXY, 6);
        Assert.Equal(0.03, op.Cut.StockZ, 6);
    }

    [Fact]
    public void RuleSetJson_KhuVong()
    {
        var r = RuleSetJson.Parse(RuleSetJson.ToJson(RuleSet.Default));
        Assert.Equal(RuleSet.Default.OvercutZ, r.OvercutZ);
        var issues = new List<Issue>();
        RuleSetJson.Parse("{ bad", issues);
        Assert.Contains(issues, i => i.Code == "RULESET_JSON");
    }
}
