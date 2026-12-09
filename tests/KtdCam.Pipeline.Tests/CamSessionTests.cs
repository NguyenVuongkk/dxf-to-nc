using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Pipeline;
using KtdCam.Sim;
using Microsoft.Extensions.DependencyInjection;
using Xunit;

namespace KtdCam.Pipeline.Tests;

public sealed class CamSessionTests : IDisposable
{
    private readonly string _dir = Path.Combine(Path.GetTempPath(), "ktdcam-ses-" + Guid.NewGuid().ToString("N"));
    public void Dispose() { try { Directory.Delete(_dir, true); } catch (IOException) { } }

    private static Contour Rect(string id, string layer, double x0, double y0, double x1, double y1) => new(id, new[]
    {
        SegmentOps.Line(new(x0, y0), new(x1, y0)), SegmentOps.Line(new(x1, y0), new(x1, y1)),
        SegmentOps.Line(new(x1, y1), new(x0, y1)), SegmentOps.Line(new(x0, y1), new(x0, y0)),
    }, true, layer);

    private static readonly ToolLibrary Tools = new(new[]
    {
        new Tool(1, "EM2", ToolType.FlatEndMill, 2, 2, 8), new Tool(3, "EM6", ToolType.FlatEndMill, 6, 3, 20, H: 13),
    });
    private static readonly MachineConfig M = new(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);

    private static (CamSession S, ServiceProvider P) Make()
    {
        var sp = new ServiceCollection().AddKtdCam().BuildServiceProvider();
        return (new CamSession(sp.GetRequiredService<CamPipeline>(), sp.GetRequiredService<IProjectStore>(), sp.GetRequiredService<ISimulator>(), Tools, M), sp);
    }

    private static CamJob EmptyJob()
    {
        var input = new JobInput("x.dxf", 1, "A6061", 3, 2, OriginMode.LowerLeftOf91, FlipAxis.AboutY);
        var outline = Rect("o", "91", 0, 0, 100, 60);
        return new CamJob(input, new PartFrame(new(0, 0), new(100, 60), null, null),
            new[] { new Setup("S1", "Mặt trước", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 3, 0), new Setup("S2", "Mặt sau", "G55", FlipAxis.AboutY, OriginMode.LowerLeftOf91, 3, 0) },
            Array.Empty<Operation>(), new[] { outline, Rect("p", "F0.5", 10, 10, 40, 30) }, Array.Empty<CircleFeature>(), Array.Empty<Issue>());
    }

    private static CutParams Cut() => new(0.5, 0.5, 0, 0, 800, 300, 8000, 50, 5, CutDirection.Climb);

    [Fact]
    public void GanThuCong_TuHinhDangChon_SinhToolpathVaGcode_UndoRedo()
    {
        var (s, _) = Make();
        s.SetJob(EmptyJob());
        Assert.Empty(s.Result!.Toolpaths);
        var r = s.AssignManual(new[] { "p" }, OpKind.PocketOffset, 1, "S1", Cut(), new PocketParams(45, 0, EntryMode.Helix, 3, 0.8, false));
        Assert.DoesNotContain(r.Issues, i => i.Severity == Severity.Error);
        Assert.Single(r.Programs);
        Assert.Contains("G54", r.Programs[0].Text);
        Assert.NotEmpty(s.Samples);
        Assert.True(s.CanUndo);
        Assert.Single(s.Job!.Operations);

        Assert.True(s.Undo());
        Assert.Empty(s.Job!.Operations);
        Assert.Empty(s.Result!.Toolpaths);
        Assert.True(s.CanRedo);
        Assert.True(s.Redo());
        Assert.Single(s.Job!.Operations);
        Assert.False(s.CanRedo);
    }

    [Fact]
    public void GanThuCong_KhongChonHinh_HoacHinhKhongTonTai_BaoLoiRoRang()
    {
        var (s, _) = Make();
        s.SetJob(EmptyJob());
        Assert.Throws<ArgumentException>(() => s.AssignManual(Array.Empty<string>(), OpKind.PocketOffset, 1, "S1", Cut(), new PocketParams(45, 0, EntryMode.Helix, 3, 0.8, false)));
        Assert.Throws<ArgumentException>(() => s.AssignManual(new[] { "khong-co" }, OpKind.PocketOffset, 1, "S1", Cut(), new PocketParams(45, 0, EntryMode.Helix, 3, 0.8, false)));
        Assert.False(s.CanUndo);                 // lệnh thất bại không được làm bẩn lịch sử
    }

    [Fact]
    public void GanLaiCungHinh_ThayThe_KhongNhanDoi()
    {
        var (s, _) = Make();
        s.SetJob(EmptyJob());
        s.AssignManual(new[] { "p" }, OpKind.PocketOffset, 1, "S1", Cut(), new PocketParams(45, 0, EntryMode.Helix, 3, 0.8, false));
        s.AssignManual(new[] { "p" }, OpKind.PocketOffset, 1, "S1", Cut() with { Depth = 1 }, new PocketParams(45, 0, EntryMode.Helix, 3, 0.8, false));
        Assert.Single(s.Job!.Operations);
        Assert.Equal(1, s.Job.Operations[0].Cut.Depth);
    }

    [Fact]
    public void LuuMoRoiKhuVong_VaBackplotTheoSetup()
    {
        var (s, _) = Make();
        s.SetJob(EmptyJob());
        s.AssignManual(new[] { "p" }, OpKind.PocketOffset, 1, "S1", Cut(), new PocketParams(45, 0, EntryMode.Helix, 3, 0.8, false));
        var path = Path.Combine(_dir, "t.ktdcam");
        s.Save(path);
        Assert.Equal(path, s.FilePath);

        var (s2, _) = Make();
        s2.Open(path);
        Assert.Single(s2.Job!.Operations);
        Assert.Equal(s.Job!.Operations[0].GeometryIds, s2.Job.Operations[0].GeometryIds);
        Assert.Equal(s.Job.Operations[0], s2.Job.Operations[0] with { GeometryIds = s.Job.Operations[0].GeometryIds });
        Assert.Equal(s.Result!.Programs[0].Text, s2.Result!.Programs[0].Text);        // cùng G-code sau khi mở lại
        Assert.NotEmpty(s2.SamplesOf("S1"));
        Assert.Empty(s2.SamplesOf("S2"));
    }

    [Fact]
    public void DaoCoHKhacT_PipelineKhongBaoLoiTH_ValidatorMacDinhThiBao()
    {
        var (s, _) = Make();
        s.SetJob(EmptyJob());
        var r = s.AssignManual(new[] { "p" }, OpKind.PocketOffset, 3, "S1", Cut(), new PocketParams(45, 0, EntryMode.Helix, 3, 0.8, false));
        Assert.Contains("G43 H13", r.Programs[0].Text);
        Assert.DoesNotContain(r.Issues, i => i.Code == "T_H_MISMATCH");
        // validator không có bản đồ: H13 ≠ T03 phải bị bắt
        var raw = new KtdCam.Post.FanucValidator().Validate(r.Programs[0].Text, M);
        Assert.Contains(raw, i => i.Code == "T_H_MISMATCH");
    }

    [Fact]
    public void Undo_Redo_LichSuGioiHan_VaThrowKhiRong()
    {
        var h = new UndoRedoHistory<int>(3);
        for (int i = 1; i <= 5; i++) h.Push(i);
        Assert.Equal(3, h.UndoCount);
        Assert.Equal(5, h.Undo(6));
        Assert.Equal(4, h.Undo(5));
        Assert.Equal(3, h.Undo(4));
        Assert.Throws<InvalidOperationException>(() => h.Undo(3));
        Assert.Equal(4, h.Redo(3));
    }
}
