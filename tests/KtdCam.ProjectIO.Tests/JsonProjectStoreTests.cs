using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.ProjectIO;
using Xunit;

namespace KtdCam.ProjectIO.Tests;

public sealed class JsonProjectStoreTests : IDisposable
{
    private readonly string _dir = Path.Combine(Path.GetTempPath(), "ktdcam-pio-" + Guid.NewGuid().ToString("N"));
    public void Dispose() { try { Directory.Delete(_dir, true); } catch (IOException) { } }

    private static CamProject Sample()
    {
        var input = new JobInput("a.dxf", 2, "A6061", 3, 2, OriginMode.LocatingPin, FlipAxis.AboutX);
        var outline = new Contour("o", new[]
        {
            SegmentOps.Line(new(0, 0), new(100, 0)), SegmentOps.Arc(new(100, 0), new(110, 10), new(100, 10), true),
            SegmentOps.Line(new(110, 10), new(110, 60)), SegmentOps.Line(new(110, 60), new(0, 60)), SegmentOps.Line(new(0, 60), new(0, 0)),
        }, true, "91");
        var cut = new CutParams(1.5, 0.5, 0.1, 0.03, 800, 300, 8000, 50, 5, CutDirection.Conventional);
        var ops = new Operation[]
        {
            new("OP01", "c", OpKind.Contour, "S1", 3, new[] { "o" }, cut, new ContourParams(ContourSide.Outside, 3, 0.3, 4, 3, 0.5, true)),
            new("OP02", "p", OpKind.PocketOffset, "S2", 1, new[] { "o" }, cut, new PocketParams(45, 0, EntryMode.Helix, 3, 1.2, true), false),
            new("OP03", "d", OpKind.Drill, "S1", 5, new[] { "h1" }, cut, new DrillParams(DrillCycleType.G83, 1, 0.5, 2, 4, true)),
            new("OP04", "f", OpKind.Facing, "S1", 3, new[] { "o" }, cut, new FacingParams(1, 60, true, 0)),
            new("OP05", "v", OpKind.Chamfer, "S1", 4, new[] { "o" }, cut, new ChamferParams(0.3, 0.1)),
        };
        var job = new CamJob(input, new PartFrame(new(0, 0), new(110, 60), new(5, 5), null),
            new[] { new Setup("S1", "Mặt trước", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 3, 0.2) }, ops, new[] { outline },
            new[] { new CircleFeature("h1", new(50, 30), 1.7, "THR") },
            new[] { new Issue(Severity.Warning, "X", "Cảnh báo tiếng Việt có dấu: đường kính Ø3", new Point2D(1, 2), "o") });
        return new CamProject(1, input, job, new ToolLibrary(new[] { new Tool(1, "EM2", ToolType.FlatEndMill, 2, 2, 8, H: 11, D: 21) }), "abc123");
    }

    [Fact]
    public void KhuVong_GiuNguyenMoiTruong_KeCaStrategyParamsDaHinh()
    {
        var store = new JsonProjectStore();
        var path = Path.Combine(_dir, "x", "job.ktdcam");
        var p = Sample();
        store.Save(path, p);
        Assert.False(File.Exists(path + ".tmp"));
        var back = store.Load(path);

        Assert.Equal(p.SchemaVersion, back.SchemaVersion);
        Assert.Equal(p.DxfHash, back.DxfHash);
        Assert.Equal(p.Input, back.Input);
        Assert.Equal(11, back.Tools.Find(1)!.H);
        var ops = back.Job!.Operations;
        Assert.Equal(5, ops.Count);
        Assert.IsType<ContourParams>(ops[0].Params);
        Assert.Equal(p.Job!.Operations[0].Params, ops[0].Params);
        Assert.Equal(p.Job.Operations[1].Params, ops[1].Params);
        Assert.False(ops[1].Enabled);
        Assert.Equal(p.Job.Operations[2].Params, ops[2].Params);
        Assert.Equal(p.Job.Operations[3].Params, ops[3].Params);
        Assert.Equal(p.Job.Operations[4].Params, ops[4].Params);
        Assert.Equal(CutDirection.Conventional, ops[0].Cut.Dir);
        // hình học
        var o = back.Job.Geometry.Single();
        Assert.Equal(p.Job.Geometry[0].Segments.Count, o.Segments.Count);
        Assert.Equal(p.Job.Geometry[0].Segments[1], o.Segments[1]);
        Assert.Equal(SegmentKind.Arc, o.Segments[1].Kind);
        Assert.Equal(p.Job.Circles[0], back.Job.Circles[0]);
        Assert.Equal(p.Job.Frame.PinA, back.Job.Frame.PinA);
        Assert.Equal("Cảnh báo tiếng Việt có dấu: đường kính Ø3", back.Job.Issues[0].MessageVi);
    }

    [Fact]
    public void SchemaMoiHon_BiTuChoiBangTiengViet()
    {
        Directory.CreateDirectory(_dir);
        var path = Path.Combine(_dir, "new.ktdcam");
        File.WriteAllText(path, "{ \"SchemaVersion\": 99 }");
        var ex = Assert.Throws<InvalidDataException>(() => new JsonProjectStore().Load(path));
        Assert.Contains("SchemaVersion 99", ex.Message);
    }

    [Fact]
    public void TepHong_VaTypeSai_NemInvalidDataException()
    {
        Directory.CreateDirectory(_dir);
        var path = Path.Combine(_dir, "bad.ktdcam");
        File.WriteAllText(path, "{ not json");
        Assert.Throws<InvalidDataException>(() => new JsonProjectStore().Load(path));
        var store = new JsonProjectStore();
        store.Save(path, Sample());
        File.WriteAllText(path, File.ReadAllText(path).Replace("\"$type\": \"Contour\"", "\"$type\": \"Khong\""));
        Assert.Throws<InvalidDataException>(() => store.Load(path));
    }
}
