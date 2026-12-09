using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel.Strategies;
using Xunit;

namespace KtdCam.Kernel.Tests;

/// <summary>T07 – chuyển lớp Z bằng ramp xoắn trên cung vào dao, nhiều tab trên cạnh thẳng dài.</summary>
public class ContourStrategyT07Tests
{
    private static readonly Clipper2Kernel K = new();

    private static Contour Rect(double w, double h) => new("rect", new[]
    {
        SegmentOps.Line(new(0, 0), new(w, 0)), SegmentOps.Line(new(w, 0), new(w, h)),
        SegmentOps.Line(new(w, h), new(0, h)), SegmentOps.Line(new(0, h), new(0, 0)),
    }, true, "91");

    /// <summary>Hình chữ D: 1 cạnh thẳng dài 60 + nửa cung R30 — chỉ có đúng 1 cạnh thẳng.</summary>
    private static Contour DShape() => new("d", new[]
    {
        SegmentOps.Line(new(0, 0), new(60, 0)),
        SegmentOps.Arc(new(60, 0), new(0, 0), new(30, 0), true),
    }, true, "91");

    private static StrategyInput Input(Contour c, ContourParams p, double depth, double step, ContourSide side = ContourSide.Outside)
    {
        var tool = new Tool(1, "EM6", ToolType.FlatEndMill, 6, 3, 20);
        var cut = new CutParams(depth, step, 0, 0, 800, 300, 8000, 50, 5, CutDirection.Climb);
        var op = new Operation("OP1", "Contour", OpKind.Contour, "S1", 1, new[] { c.Id }, cut, p with { Side = side });
        var setup = new Setup("S1", "S", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5, 0);
        var m = new MachineConfig(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);
        return new StrategyInput(op, tool, setup, new[] { c }, Array.Empty<CircleFeature>(), m);
    }

    [Fact]
    public void ChuyenLop_BangRampXoanTrenCungVao_KhongHaThangDung()
    {
        // sâu 3, bước 1 → 3 lớp; lead R3
        var r = new ContourStrategy(K).Generate(Input(Rect(40, 20), new ContourParams(ContourSide.Outside, 3, 0, 0, 0, 0, false), 3, 1));
        Assert.DoesNotContain(r.Issues, i => i.Severity == Severity.Error);
        var moves = r.Path.Items.OfType<Move>().ToList();
        // chỉ 1 lần hạ thẳng đứng (lớp đầu); lớp 2, 3 hạ bằng cung xoắn
        int verticalPlunges = 0;
        for (int i = 1; i < moves.Count; i++)
            if (moves[i].Type == MoveType.Linear && moves[i - 1].End.X == moves[i].End.X && moves[i - 1].End.Y == moves[i].End.Y && moves[i].End.Z < moves[i - 1].End.Z)
                verticalPlunges++;
        Assert.Equal(1, verticalPlunges);
        // cung xoắn: mỗi cung xoắn đi từ Z lớp trước tới Z lớp sau (−1→−2, −2→−3)
        var helical = new List<(double Z0, double Z1)>();
        for (int i = 1; i < moves.Count; i++)
            if (moves[i].Type is MoveType.ArcCCW or MoveType.ArcCW && Math.Abs(moves[i].End.Z - moves[i - 1].End.Z) > 1e-9)
                helical.Add((moves[i - 1].End.Z, moves[i].End.Z));
        Assert.Equal(new[] { (-1.0, -2.0), (-2.0, -3.0) }, helical.Select(h => (Math.Round(h.Z0, 6), Math.Round(h.Z1, 6))).ToArray());
        // độ dốc ramp ≤ MaxRampDeg: quãng cung R3 × 90° = 4.712 mm, tụt 1 mm → 12°
        Assert.True(Math.Atan2(1, 3 * Math.PI / 2) * 180 / Math.PI <= ContourStrategy.MaxRampDeg);
        // đường dao kết thúc đúng độ sâu và không có nước nào xuống dưới -3
        Assert.All(moves, m => Assert.True(m.End.Z >= -3 - 1e-9));
    }

    [Fact]
    public void BuocLopQuaSau_RampQuaDoc_QuayVeHaThangDung()
    {
        // lead R1 → cung 1.57 mm, tụt 3 mm = 62° > MaxRampDeg → hạ thẳng đứng như cũ
        var r = new ContourStrategy(K).Generate(Input(Rect(40, 20), new ContourParams(ContourSide.Outside, 1, 0, 0, 0, 0, false), 6, 3));
        var moves = r.Path.Items.OfType<Move>().ToList();
        int helical = 0;
        for (int i = 1; i < moves.Count; i++)
            if (moves[i].Type is MoveType.ArcCCW or MoveType.ArcCW && Math.Abs(moves[i].End.Z - moves[i - 1].End.Z) > 1e-9) helical++;
        Assert.Equal(0, helical);
    }

    [Fact]
    public void MotCanhThang_BaTab_ChiaDeuTrenCanhDo()
    {
        var p = new ContourParams(ContourSide.Outside, 0, 0, 3, 4, 0.5, false);
        var r = new ContourStrategy(K).Generate(Input(DShape(), p, 2, 2));
        Assert.DoesNotContain(r.Issues, i => i.Code == "TAB_NO_ROOM");
        // độ sâu cắt −2 → vùng tab ở Z = −2 + 0.5 = −1.5
        var tabTops = r.Path.Items.OfType<Move>().Where(m => m.Type == MoveType.Linear && Math.Abs(m.End.Z + 1.5) < 1e-9).ToList();
        // mỗi tab có 2 điểm ở Z tab (lên rồi đi ngang): 3 tab → 6 nước tới Z tab? chỉ đếm điểm hạ-lên: nước lên Z tab (FeedZ)
        var rises = tabTops.Where(m => m.Feed == 300).ToList();
        Assert.Equal(3, rises.Count);
        // cả 3 tab nằm trên cạnh thẳng (offset y = −3, dao Ø6) và cách nhau ≥ 2·TabWidth, trong khoảng x ∈ [0, 60]
        Assert.All(rises, m => { Assert.Equal(-3, m.End.Y, 1); Assert.InRange(m.End.X, 0, 60); });
        var xs = rises.Select(m => m.End.X).OrderBy(x => x).ToList();
        Assert.True(xs[1] - xs[0] >= 2 * 4 - 1e-9 && xs[2] - xs[1] >= 2 * 4 - 1e-9, "tab cách nhau ≥ 2·TabWidth");
    }

    [Fact]
    public void QuaItCanhThang_TabDuKhongDatDuoc_ConCanhBao()
    {
        // vòng tròn thuần: không có cạnh thẳng nào → mọi tab đều TAB_NO_ROOM (hành vi cũ giữ nguyên)
        var circle = new Contour("c", new[]
        {
            SegmentOps.Arc(new(20, 10), new(0, 10), new(10, 10), true), SegmentOps.Arc(new(0, 10), new(20, 10), new(10, 10), true),
        }, true, "91");
        var r = new ContourStrategy(K).Generate(Input(circle, new ContourParams(ContourSide.Outside, 0, 0, 2, 4, 0.5, false), 2, 2));
        Assert.Equal(2, r.Issues.Count(i => i.Code == "TAB_NO_ROOM"));
    }
}
