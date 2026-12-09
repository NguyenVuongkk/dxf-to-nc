using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Sim;
using Xunit;

namespace KtdCam.Sim.Tests;

public class SimpleSimulatorTests
{
    // gia tốc 500 mm/s²; rapid 6000 mm/min (100 mm/s)
    private static readonly MachineConfig M = new(10000, 3000, 6000, 6000, 500, 50, 3, true, 5000, true);

    private static Toolpath Tp(params PathItem[] items) => new("OP", "S1", 1, 8000, true, new Point3D(0, 0, 50), items);

    [Fact]
    public void DuongThang100mm_F600_GiaTocKhongDoi_ThoiGianHinhThang()
    {
        // v = 10 mm/s, quãng tăng+giảm = v²/a = 0.2 mm → t = 100/10 + 10/500 = 10.02 s
        var p = Tp(new Move(MoveType.Linear, new Point3D(100, 0, 50), null, 600));
        Assert.Equal(10.02, new SimpleSimulator().TotalTimeSec(new[] { p }, M), 6);
    }

    [Fact]
    public void QuangRatNgan_ProfileTamGiac()
    {
        // 0.1 mm < v²/a = 0.2 mm → t = 2·sqrt(0.1/500)
        var p = Tp(new Move(MoveType.Linear, new Point3D(0.1, 0, 50), null, 600));
        Assert.Equal(2 * Math.Sqrt(0.1 / 500), new SimpleSimulator().TotalTimeSec(new[] { p }, M), 9);
    }

    [Fact]
    public void Rapid_DungRapidXYvaRapidZ_LayNhanhNhat_KhongPhaiChieuDai()
    {
        // XY 200 mm @100 mm/s: 200/100 + 100/500 = 2.2 s ; Z 50 mm: 50/100+0.2 = 0.7 s → lấy lớn hơn
        var p = Tp(new Move(MoveType.Rapid, new Point3D(200, 0, 0)));
        Assert.Equal(2.2, new SimpleSimulator().TotalTimeSec(new[] { p }, M), 6);
    }

    [Fact]
    public void FeedVuotMaxFeed_BiKep()
    {
        var m = M with { MaxFeed = 300 };
        var p = Tp(new Move(MoveType.Linear, new Point3D(100, 0, 50), null, 9000));
        // v = 5 mm/s: 100/5 + 5/500 = 20.01
        Assert.Equal(20.01, new SimpleSimulator().TotalTimeSec(new[] { p }, m), 6);
    }

    [Fact]
    public void CungNuaVong_ChieuDaiPiR_VaMauNamTrenCung()
    {
        var p = Tp(new Move(MoveType.ArcCCW, new Point3D(-10, 0, 50), new Point2D(0, 0), 600));
        // điểm đầu mặc định (0,0,50) sai: đặt cung bắt đầu từ (10,0)
        var q = new Toolpath("OP", "S1", 1, 8000, true, new Point3D(10, 0, 50), p.Items);
        var s = new SimpleSimulator().Build(new[] { q }, M);
        Assert.All(s.Skip(1), x => Assert.Equal(10, Math.Sqrt(x.Pos.X * x.Pos.X + x.Pos.Y * x.Pos.Y), 3));
        Assert.True(s.Skip(1).All(x => x.Pos.Y >= -1e-9), "CCW từ (10,0) sang (-10,0) đi nửa trên");
        double len = Math.PI * 10;
        Assert.Equal(len / 10 + 10 / 500.0, s[^1].TimeSec, 6);
    }

    [Fact]
    public void CungXoan_ZNoiSuyTuyenTinh()
    {
        var q = new Toolpath("OP", "S1", 1, 8000, true, new Point3D(10, 0, 0), new PathItem[]
        {
            new Move(MoveType.ArcCCW, new Point3D(-10, 0, -2), new Point2D(0, 0), 600),
        });
        var s = new SimpleSimulator().Build(new[] { q }, M);
        Assert.Equal(-2, s[^1].Pos.Z, 9);
        var mid = s[s.Count / 2];
        Assert.InRange(mid.Pos.Z, -2, 0);
        // Z đơn điệu giảm
        for (int i = 1; i < s.Count; i++) Assert.True(s[i].Pos.Z <= s[i - 1].Pos.Z + 1e-9);
    }

    [Fact]
    public void ChuTrinhKhoan_DiXuongDayVaLenLai_CoDwell()
    {
        var dc = new DrillCycle(DrillCycleType.G82, new[] { new Point2D(10, 0) }, -5, 2, 5, 0, 1.5, 120);
        var s = new SimpleSimulator().Build(new[] { Tp(dc) }, M);
        Assert.Contains(s, x => x.Pos.Z == -5 && x.Pos.X == 10);
        Assert.Equal(5, s[^1].Pos.Z, 9);
        // đầu: rapid XY 10 mm: 10/100+0.2 → ... chỉ kiểm dwell có mặt trong tổng
        Assert.True(s[^1].TimeSec > 1.5);
    }

    [Fact]
    public void DoiDao_CongThemThoiGianDoiDao_VaThoiGianTangDan()
    {
        var a = new Toolpath("A", "S1", 1, 8000, true, new Point3D(0, 0, 50), new PathItem[] { new Move(MoveType.Linear, new Point3D(10, 0, 50), null, 600) });
        var b = a with { OperationId = "B", ToolNumber = 2 };
        var one = new SimpleSimulator().TotalTimeSec(new[] { a, a with { OperationId = "A2" } }, M);
        var two = new SimpleSimulator().TotalTimeSec(new[] { a, b }, M);
        Assert.Equal(5, two - one, 9);
        var s = new SimpleSimulator().Build(new[] { a, b }, M);
        for (int i = 1; i < s.Count; i++) Assert.True(s[i].TimeSec >= s[i - 1].TimeSec);
    }

    [Fact]
    public void Playback_NoiSuy_VaKepNgoaiKhoang()
    {
        var p = Tp(new Move(MoveType.Linear, new Point3D(100, 0, 50), null, 600));
        var pb = new Playback(new SimpleSimulator().Build(new[] { p }, M));
        Assert.Equal(10.02, pb.Duration, 6);
        Assert.Equal(0, pb.PositionAt(-5).X, 9);
        Assert.Equal(100, pb.PositionAt(99).X, 9);
        Assert.InRange(pb.PositionAt(pb.Duration / 2).X, 49, 51);
        Assert.Equal(1, pb.LineAt(5));
        Assert.Equal(default, new Playback(Array.Empty<SimSample>()).PositionAt(1));
    }
}
