using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Kernel;
using KtdCam.Planning;
using Xunit;

namespace KtdCam.Planning.Tests;

/// <summary>T04 – RuleSet đọc/ghi %APPDATA%\KtdCam\rules.json và nhận diện tên layer FPC linh hoạt.</summary>
public sealed class RuleSetStoreTests : IDisposable
{
    private readonly string _dir = Path.Combine(Path.GetTempPath(), "ktdcam-test-" + Guid.NewGuid().ToString("N"));

    public void Dispose() { try { Directory.Delete(_dir, true); } catch (IOException) { } }

    [Fact]
    public void DuongDanMacDinh_NamTrongAppData_KtdCam_RulesJson()
    {
        var p = RuleSetStore.DefaultPath;
        Assert.EndsWith(Path.Combine("KtdCam", "rules.json"), p);
        Assert.StartsWith(Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), p);
    }

    [Fact]
    public void ThieuFile_TraMacDinh_KhongLoi()
    {
        var issues = new List<Issue>();
        var r = new RuleSetStore(Path.Combine(_dir, "none.json")).Load(issues);
        Assert.Empty(issues);
        Assert.Equal(RuleSet.Default.OvercutZ, r.OvercutZ);
    }

    [Fact]
    public void GhiRoiDoc_KhuVong_VaTaoThuMuc()
    {
        var store = new RuleSetStore(Path.Combine(_dir, "sub", "rules.json"));
        var custom = RuleSet.Default with { OvercutZ = 0.45, Rpm = 12000, FpcStockXY = 0.15, StandardDepths = new[] { 0.4, 0.6, 1.2 } };
        store.Save(custom);
        Assert.True(File.Exists(store.FilePath));
        Assert.False(File.Exists(store.FilePath + ".tmp"));
        var issues = new List<Issue>();
        var back = store.Load(issues);
        Assert.Empty(issues);
        Assert.Equal(0.45, back.OvercutZ, 9);
        Assert.Equal(12000, back.Rpm, 9);
        Assert.Equal(0.15, back.FpcStockXY, 9);
        Assert.Equal(new[] { 0.4, 0.6, 1.2 }, back.StandardDepths);
    }

    [Fact]
    public void JsonHong_VeMacDinh_KemIssueTiengViet()
    {
        Directory.CreateDirectory(_dir);
        var path = Path.Combine(_dir, "bad.json");
        File.WriteAllText(path, "{ not json");
        var issues = new List<Issue>();
        var r = new RuleSetStore(path).Load(issues);
        Assert.Equal(RuleSet.Default.Rpm, r.Rpm);
        Assert.Contains(issues, i => i.Code == "RULESET_JSON" && i.Severity == Severity.Error);
    }

    [Fact]
    public void GiaTriVoLy_BiTuChoi_KhiLuuVaKhiDoc()
    {
        var bad = RuleSet.Default with { Rpm = -5, ClearanceZ = 3, RetractZ = 5, StandardDepths = Array.Empty<double>() };
        var v = RuleSetStore.Validate(bad);
        Assert.Contains(v, i => i.MessageVi.Contains("Rpm"));
        Assert.Contains(v, i => i.MessageVi.Contains("ClearanceZ"));
        Assert.Contains(v, i => i.MessageVi.Contains("StandardDepths"));
        var store = new RuleSetStore(Path.Combine(_dir, "r.json"));
        Assert.Throws<ArgumentException>(() => store.Save(bad));
        Assert.False(File.Exists(store.FilePath));

        Directory.CreateDirectory(_dir);
        File.WriteAllText(store.FilePath, RuleSetJson.ToJson(bad));
        var issues = new List<Issue>();
        var r = store.Load(issues);
        Assert.Equal(RuleSet.Default.Rpm, r.Rpm);
        Assert.Contains(issues, i => i.Code == "RULESET_INVALID");
    }

    [Fact]
    public void JsonThieTruong_DungGiaTriMacDinhChoTruongThieu()
    {
        Directory.CreateDirectory(_dir);
        var path = Path.Combine(_dir, "partial.json");
        File.WriteAllText(path, RuleSetJson.ToJson(RuleSet.Default).Replace("\"Rpm\": 8000", "\"Rpm\": 9000"));
        var r = new RuleSetStore(path).Load();
        Assert.Equal(9000, r.Rpm, 9);
    }

    // ---------------------------------------------------------------- nhận diện FPC

    private static readonly KtdAutoPlanner P = new(new Clipper2Kernel());

    private static Contour Rect(string layer, double x0, double y0, double x1, double y1) => new("p", new[]
    {
        SegmentOps.Line(new(x0, y0), new(x1, y0)), SegmentOps.Line(new(x1, y0), new(x1, y1)),
        SegmentOps.Line(new(x1, y1), new(x0, y1)), SegmentOps.Line(new(x0, y1), new(x0, y0)),
    }, true, layer);

    private static ToolLibrary Lib() => new(new[]
    {
        new Tool(1, "EM2", ToolType.FlatEndMill, 2, 2, 8), new Tool(3, "EM6", ToolType.FlatEndMill, 6, 3, 20),
    });

    [Theory]
    [InlineData("F0.5-FPC", 0.5)]
    [InlineData("F0.5_FPC", 0.5)]
    [InlineData("F0.5 FPC", 0.5)]
    [InlineData("f0,5-fpc", 0.5)]
    [InlineData("FPC-F0.5", 0.5)]
    [InlineData("B0.8-FPC", 0.8)]
    [InlineData("F1.0-C0.3-FPC", 1.0)]
    public void TenLayerFpc_NhieuKieuViet_DeuNhanDienLaHocFpc(string layer, double depth)
    {
        var outline = Rect("91", 0, 0, 100, 60);
        var job = P.Plan(new DxfImportResult(new[] { outline, Rect(layer, 20, 20, 50, 40) }, Array.Empty<CircleFeature>(), Array.Empty<string>(),
            Array.Empty<Issue>(), "AC1027", 4),
            new JobInput("x.dxf", 1, "A6061", 3, 2, OriginMode.LowerLeftOf91, FlipAxis.AboutY), Lib(), RuleSet.Default);
        var op = job.Operations.First(o => o.Kind == OpKind.PocketOffset);
        Assert.True(((PocketParams)op.Params).FinishWall, layer);
        Assert.Equal(0.1, op.Cut.StockXY, 6);
        Assert.Equal(depth, op.Cut.Depth, 6);
    }

    [Theory]
    [InlineData("F0.5-FP")]
    [InlineData("F0.5-FPCX")]
    [InlineData("FPC")]
    public void TenLayerKhongPhaiFpc_KhongNhanDienFpc(string layer)
    {
        var outline = Rect("91", 0, 0, 100, 60);
        var job = P.Plan(new DxfImportResult(new[] { outline, Rect(layer, 20, 20, 50, 40) }, Array.Empty<CircleFeature>(), Array.Empty<string>(),
            Array.Empty<Issue>(), "AC1027", 4),
            new JobInput("x.dxf", 1, "A6061", 3, 2, OriginMode.LowerLeftOf91, FlipAxis.AboutY), Lib(), RuleSet.Default);
        Assert.DoesNotContain(job.Operations, o => o.Params is PocketParams { FinishWall: true });
    }
}
