using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel.Strategies;
using Xunit;

namespace KtdCam.Kernel.Tests;

public class ContourStrategyTests
{
    private static readonly Clipper2Kernel K = new();

    private static Contour RectR(double w, double h, double r)
    {
        var rect = new Contour("rect", new[]
        {
            SegmentOps.Line(new(0, 0), new(w, 0)), SegmentOps.Line(new(w, 0), new(w, h)),
            SegmentOps.Line(new(w, h), new(0, h)), SegmentOps.Line(new(0, h), new(0, 0)),
        }, true, "91");
        return r > 0 ? Fillet.FilletPoly(rect, r) : rect;
    }

    private static Contour Circle(double cx, double cy, double r) => new("hole", new[]
    {
        SegmentOps.Arc(new(cx + r, cy), new(cx - r, cy), new(cx, cy), true),
        SegmentOps.Arc(new(cx - r, cy), new(cx + r, cy), new(cx, cy), true),
    }, true, "THR");

    private static StrategyInput Input(Contour c, ContourParams p, double depth = 2, double step = 2, double stock = 0,
        CutDirection dir = CutDirection.Climb, double toolDia = 6)
    {
        var tool = new Tool(1, "EM6", ToolType.FlatEndMill, toolDia, 3, 20);
        var cut = new CutParams(depth, step, stock, 0, 800, 300, 8000, 50, 5, dir);
        var op = new Operation("OP1", "Contour", OpKind.Contour, "S1", 1, new[] { c.Id }, cut, p);
        var setup = new Setup("S1", "MAT TRUOC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5, 0);
        var m = new MachineConfig(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);
        return new StrategyInput(op, tool, setup, new[] { c }, Array.Empty<CircleFeature>(), m);
    }

    private static void AssertMove(PathItem item, MoveType type, double x, double y, double z, double? cx = null, double? cy = null, double? feed = null)
    {
        var m = Assert.IsType<Move>(item);
        Assert.Equal(type, m.Type);
        Assert.Equal(x, m.End.X, 2); Assert.Equal(y, m.End.Y, 2); Assert.Equal(z, m.End.Z, 6);
        if (cx != null) { Assert.NotNull(m.Center); Assert.Equal(cx.Value, m.Center!.Value.X, 2); Assert.Equal(cy!.Value, m.Center.Value.Y, 2); }
        if (feed != null) Assert.Equal(feed.Value, m.Feed, 6);
    }

    // chuỗi Move đúng như G-code kỳ vọng trong đặc tả T07
    [Fact]
    public void Outside_ChuNhat40x20R5_DaoD6_Climb_KhopGcodeKyVong()
    {
        var s = new ContourStrategy(K);
        var r = s.Generate(Input(RectR(40, 20, 5), new ContourParams(ContourSide.Outside, 3, 0, 0, 0, 0, false)));
        Assert.DoesNotContain(r.Issues, i => i.Severity == Severity.Error);
        var it = r.Path.Items;
        Assert.Equal(15, it.Count);
        AssertMove(it[0], MoveType.Rapid, 23, -6, 50);
        AssertMove(it[1], MoveType.Rapid, 23, -6, 5);
        AssertMove(it[2], MoveType.Linear, 23, -6, -2, feed: 300);
        AssertMove(it[3], MoveType.ArcCCW, 20, -3, -2, 20, -6, 800);
        AssertMove(it[4], MoveType.Linear, 5, -3, -2);
        AssertMove(it[5], MoveType.ArcCW, -3, 5, -2, 5, 5);
        AssertMove(it[6], MoveType.Linear, -3, 15, -2);
        AssertMove(it[7], MoveType.ArcCW, 5, 23, -2, 5, 15);
        AssertMove(it[8], MoveType.Linear, 35, 23, -2);
        AssertMove(it[9], MoveType.ArcCW, 43, 15, -2, 35, 15);
        AssertMove(it[10], MoveType.Linear, 43, 5, -2);
        AssertMove(it[11], MoveType.ArcCW, 35, -3, -2, 35, 5);
        AssertMove(it[12], MoveType.Linear, 20, -3, -2);
        AssertMove(it[13], MoveType.ArcCCW, 17, -6, -2, 20, -6);
        AssertMove(it[14], MoveType.Rapid, 17, -6, 5);
    }

    [Fact]
    public void Outside_MoiDiemTamDaoCachBienGeQBanKinhDao()
    {
        var part = RectR(40, 20, 5);
        var r = new ContourStrategy(K).Generate(Input(part, new ContourParams(ContourSide.Outside, 3, 0, 0, 0, 0, false)));
        foreach (var m in r.Path.Items.OfType<Move>().Where(m => m.Type != MoveType.Rapid))
        {
            double dist = part.Segments.Min(sg => ArcFitting.DistanceToSegment(new Point2D(m.End.X, m.End.Y), sg));
            Assert.True(dist >= 3 - 0.001, $"điểm ({m.End.X:F3},{m.End.Y:F3}) cách biên {dist:F4} < 3");
        }
    }

    [Fact]
    public void Inside_LoTron20_DaoD6_QuyDaoTamR7_CCW()
    {
        var r = new ContourStrategy(K).Generate(Input(Circle(50, 30, 10), new ContourParams(ContourSide.Inside, 2, 0, 0, 0, 0, false)));
        Assert.DoesNotContain(r.Issues, i => i.Severity == Severity.Error);
        var arcs = r.Path.Items.OfType<Move>().Where(m => m.Type is MoveType.ArcCW or MoveType.ArcCCW).ToList();
        Assert.NotEmpty(arcs);
        // các cung của vòng chính: tâm (50,30), R7, CCW
        var main = arcs.Where(a => a.Center is { } c && Math.Abs(c.X - 50) < 0.01 && Math.Abs(c.Y - 30) < 0.01).ToList();
        Assert.True(main.Count >= 2);
        Assert.All(main, a =>
        {
            Assert.Equal(MoveType.ArcCCW, a.Type);
            Assert.Equal(7, Math.Sqrt(Math.Pow(a.End.X - 50, 2) + Math.Pow(a.End.Y - 30, 2)), 2);
        });
        // lead nằm phía lỗ: mọi điểm cách tâm lỗ ≤ 7 + 0.001
        foreach (var m in r.Path.Items.OfType<Move>().Where(m => m.Type != MoveType.Rapid))
            Assert.True(Math.Sqrt(Math.Pow(m.End.X - 50, 2) + Math.Pow(m.End.Y - 30, 2)) <= 7.001);
    }

    [Fact]
    public void Thr_Dày5_Overcut03_LopCuoiZ_Am5Phay3()
    {
        var r = new ContourStrategy(K).Generate(Input(RectR(40, 20, 3), new ContourParams(ContourSide.Outside, 3, 0.3, 0, 0, 0, false), depth: 5, step: 5));
        var zs = r.Path.Items.OfType<Move>().Where(m => m.Type == MoveType.Linear).Select(m => m.End.Z).Distinct().ToList();
        Assert.Contains(-5.3, zs.Select(z => Math.Round(z, 6)));
        Assert.DoesNotContain(zs, z => z < -5.3 - 1e-9);
    }

    [Fact]
    public void NhieuLop_ChiaDeu_KhongNhacDaoKhiLienTiep()
    {
        var r = new ContourStrategy(K).Generate(Input(RectR(40, 20, 3), new ContourParams(ContourSide.Outside, 3, 0, 0, 0, 0, false), depth: 6, step: 2));
        var cutZ = r.Path.Items.OfType<Move>().Where(m => m.Type == MoveType.Linear).Select(m => Math.Round(m.End.Z, 6)).Distinct().OrderDescending().ToList();
        Assert.Equal(new[] { -2.0, -4.0, -6.0 }, cutZ);
        // chỉ 2 Rapid ở đầu + 1 Rapid cuối; giữa các lớp không Rapid
        Assert.Equal(3, r.Path.Items.OfType<Move>().Count(m => m.Type == MoveType.Rapid));
    }

    [Fact]
    public void Tab_ChiOLopSauHonT_TruChieuCaoTab()
    {
        var p = new ContourParams(ContourSide.Outside, 3, 0, 2, 4, 1, false);
        var r = new ContourStrategy(K).Generate(Input(RectR(60, 30, 3), p, depth: 3, step: 1));
        var moves = r.Path.Items.OfType<Move>().ToList();
        // tab cao: Z = -3 + 1 = -2; xuất hiện trong lớp cuối (-3) 2 lần
        int tabCrossings = 0;
        for (int i = 1; i < moves.Count; i++)
            if (Math.Abs(moves[i].End.Z - (-2)) < 1e-9 && Math.Abs(moves[i - 1].End.Z - (-3)) < 1e-9 && moves[i].Type == MoveType.Linear
                && Math.Abs(moves[i].End.X - moves[i - 1].End.X) < 1e-9 && Math.Abs(moves[i].End.Y - moves[i - 1].End.Y) < 1e-9) tabCrossings++;
        Assert.Equal(2, tabCrossings);
        // lớp Z=-1 và -2 không có đoạn nào nhô lên cao hơn lớp đó
        Assert.DoesNotContain(moves.SkipWhile(m => m.End.Z > -1.5), m => m.End.Z > -1 + 1e-9 && m.Type != MoveType.Rapid);
    }

    [Fact]
    public void FinishPass_ThemVongStockXY0_ODoSauCuoi()
    {
        var part = RectR(40, 20, 3);
        var r = new ContourStrategy(K).Generate(Input(part, new ContourParams(ContourSide.Outside, 3, 0, 0, 0, 0, true), depth: 2, step: 2, stock: 0.2));
        var last = r.Path.Items.OfType<Move>().Where(m => m.Type == MoveType.Linear && Math.Abs(m.End.Z - (-2)) < 1e-9).ToList();
        double minDist = last.Min(m => part.Segments.Min(sg => ArcFitting.DistanceToSegment(new Point2D(m.End.X, m.End.Y), sg)));
        Assert.Equal(3.0, minDist, 2); // vòng tinh: tâm dao đúng 3 = R dao
    }

    [Fact]
    public void Conventional_DaoChieu_Outside_CCW()
    {
        var r = new ContourStrategy(K).Generate(Input(RectR(40, 20, 5), new ContourParams(ContourSide.Outside, 3, 0, 0, 0, 0, false), dir: CutDirection.Conventional));
        var arcs = r.Path.Items.OfType<Move>().Where(m => m.Center is { } c && Math.Abs(SegmentOps.Radius(SegmentOps.Arc(new(m.End.X, m.End.Y), new(m.End.X, m.End.Y), c, true)) - 8) < 0.01).ToList();
        Assert.NotEmpty(arcs);
        Assert.All(arcs, a => Assert.Equal(MoveType.ArcCCW, a.Type));
    }

    [Fact]
    public void DaoQuaLon_BaoLoiTrongRong()
    {
        var r = new ContourStrategy(K).Generate(Input(Circle(0, 0, 2), new ContourParams(ContourSide.Inside, 1, 0, 0, 0, 0, false)));
        Assert.Contains(r.Issues, i => i.Code == "TOOL_TOO_BIG" && i.Severity == Severity.Error);
        Assert.Empty(r.Path.Items);
    }

    [Fact]
    public void ContourHo_ChayTrenDuong_CoCanhBao()
    {
        var open = new Contour("o", new[] { SegmentOps.Line(new(0, 0), new(30, 0)) }, false, "B3.0");
        var r = new ContourStrategy(K).Generate(Input(open, new ContourParams(ContourSide.Outside, 3, 0, 0, 0, 0, false)));
        Assert.Contains(r.Issues, i => i.Code == "OPEN_CONTOUR_ON");
        Assert.Contains(r.Path.Items.OfType<Move>(), m => m.Type == MoveType.Linear && Math.Abs(m.End.X - 30) < 1e-9);
    }
}
