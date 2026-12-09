using System.Globalization;
using System.Text;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel.Strategies;
using Xunit;

namespace KtdCam.Kernel.Tests;

public class PocketOffsetStrategyTests
{
    private static readonly Clipper2Kernel K = new();

    private static Contour Poly(string id, params (double x, double y)[] p)
    {
        var s = new List<Segment>();
        for (int i = 0; i < p.Length; i++)
        {
            var a = p[i]; var b = p[(i + 1) % p.Length];
            s.Add(SegmentOps.Line(new(a.x, a.y), new(b.x, b.y)));
        }
        return new Contour(id, s, true, "91");
    }

    private static Contour Circle(string id, double cx, double cy, double r) => new(id, new[]
    {
        SegmentOps.Arc(new(cx + r, cy), new(cx - r, cy), new(cx, cy), true),
        SegmentOps.Arc(new(cx - r, cy), new(cx + r, cy), new(cx, cy), true),
    }, true, "THR");

    private static StrategyResult Run(IReadOnlyList<Contour> geo, double depth = 3, double step = 1.5, double stepPct = 50,
        EntryMode entry = EntryMode.Helix, bool finish = false, double stockXY = 0)
    {
        var tool = new Tool(1, "EM6", ToolType.FlatEndMill, 6, 3, 20);
        var cut = new CutParams(depth, step, stockXY, 0, 800, 300, 8000, 50, 5, CutDirection.Climb);
        var op = new Operation("OP1", "Pocket", OpKind.PocketOffset, "S1", 1, geo.Select(g => g.Id).ToList(), cut,
            new PocketParams(stepPct, 0, entry, 3, 2.5, finish));
        var setup = new Setup("S1", "MAT TRUOC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5, 0);
        var m = new MachineConfig(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);
        return new PocketOffsetStrategy(K).Generate(new StrategyInput(op, tool, setup, geo, Array.Empty<CircleFeature>(), m));
    }

    private static IEnumerable<Move> Cuts(StrategyResult r) =>
        r.Path.Items.OfType<Move>().Where(m => m.Type != MoveType.Rapid);

    private static void Svg(string name, StrategyResult r, params Contour[] geo)
    {
        var sb = new StringBuilder();
        var ci = CultureInfo.InvariantCulture;
        sb.Append("<svg xmlns='http://www.w3.org/2000/svg' viewBox='-5 -5 110 70' transform='scale(1,-1)'>");
        foreach (var g in geo)
        {
            var pts = ContourOps.Flatten(g, 0.05);
            sb.Append("<polyline fill='none' stroke='#888' points='").Append(string.Join(' ', pts.Select(p => $"{p.X.ToString(ci)},{p.Y.ToString(ci)}"))).Append("'/>");
        }
        var cur = new Point2D(0, 0); var line = new List<string>();
        foreach (var it in r.Path.Items)
        {
            if (it is not Move m) continue;
            if (m.Type == MoveType.Rapid) { cur = new(m.End.X, m.End.Y); continue; }
            if (m.Type == MoveType.Linear) line.Add($"M{cur.X.ToString(ci)},{cur.Y.ToString(ci)}L{m.End.X.ToString(ci)},{m.End.Y.ToString(ci)}");
            else
            {
                var seg = SegmentOps.Arc(cur, new(m.End.X, m.End.Y), m.Center!.Value, m.Type == MoveType.ArcCCW);
                var pts = ContourOps.Flatten(new Contour("a", new[] { seg }, false, "x"), 0.05);
                line.Add("M" + string.Join('L', pts.Select(p => $"{p.X.ToString(ci)},{p.Y.ToString(ci)}")));
            }
            cur = new(m.End.X, m.End.Y);
        }
        sb.Append("<path fill='none' stroke='#c00' stroke-width='0.2' d='").Append(string.Join(' ', line)).Append("'/></svg>");
        var dir = Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "docs", "mau");
        try { Directory.CreateDirectory(dir); File.WriteAllText(Path.Combine(dir, name), sb.ToString()); } catch { }
    }

    [Fact]
    public void Hoc100x60_DaoNgang_DaoD20_2Lop_VongNgoai94x54()
    {
        var outer = Poly("o", (0, 0), (100, 0), (100, 60), (0, 60));
        var isl = Circle("i", 50, 30, 10);
        var r = Run(new[] { outer, isl });
        Svg("T08-pocket.svg", r, outer, isl);
        Assert.DoesNotContain(r.Issues, i => i.Severity == Severity.Error);
        var cuts = Cuts(r).ToList();
        Assert.Equal(-3, cuts.Min(m => m.End.Z), 6);
        Assert.Contains(cuts, m => Math.Abs(m.End.Z + 1.5) < 1e-6);
        // vòng ngoài cùng: tới biên 3 mm
        Assert.Equal(97, cuts.Max(m => m.End.X), 2);
        Assert.Equal(3, cuts.Min(m => m.End.X), 2);
        Assert.Equal(57, cuts.Max(m => m.End.Y), 2);
        // né đảo: không điểm cắt nào trong R13 quanh tâm đảo
        var pts = cuts.Where(m => m.Type == MoveType.Linear).Select(m => m.End);
        Assert.All(pts, p => Assert.True(Math.Sqrt((p.X - 50) * (p.X - 50) + (p.Y - 30) * (p.Y - 30)) >= 13 - 1e-3));
    }

    [Fact]
    public void KhongChuaVatLieuSot()
    {
        var outer = Poly("o", (0, 0), (100, 0), (100, 60), (0, 60));
        var isl = Circle("i", 50, 30, 10);
        var r = Run(new[] { outer, isl });
        Assert.DoesNotContain(r.Issues, i => i.Code == "REST_MATERIAL");
    }

    [Fact]
    public void DaoQuaLon_BaoLoi()
    {
        var r = Run(new[] { Poly("o", (0, 0), (5, 0), (5, 5), (0, 5)) });
        Assert.Contains(r.Issues, i => i.Code == "TOOL_TOO_BIG");
    }

    [Fact]
    public void ChuU_TachNhanh_KhongNoiXuyenThanh()
    {
        var u = Poly("u", (0, 0), (40, 0), (40, 30), (28, 30), (28, 10), (12, 10), (12, 30), (0, 30));
        var r = Run(new[] { u });
        Svg("T08-pocket-U.svg", r, u);
        Assert.DoesNotContain(r.Issues, i => i.Severity == Severity.Error);
        // mọi đoạn cắt nằm trong vùng tâm dao hợp lệ (cách biên ≥ 3)
        var reg = K.BuildRegions(new[] { u });
        var valid = K.Offset(reg, -3 + 0.01);
        Assert.True(K.Area(valid) > 0);
        var cur = new Point2D(0, 0);
        foreach (var it in r.Path.Items.OfType<Move>())
        {
            if (it.Type == MoveType.Linear && it.Feed > 0 && it.End.Z < 0)
            {
                var mid = new Point2D((cur.X + it.End.X) / 2, (cur.Y + it.End.Y) / 2);
                Assert.True(valid.Any(v => ContourOps.Contains(v.Outer, mid) && !v.Islands.Any(i => ContourOps.Contains(i, mid))), $"giữa ({mid.X},{mid.Y}) ngoài vùng");
            }
            cur = new(it.End.X, it.End.Y);
        }
    }

    [Fact]
    public void VaoDaoXoanOc_CoCungNghiengZ()
    {
        var r = Run(new[] { Poly("o", (0, 0), (60, 0), (60, 40), (0, 40)) });
        Assert.Contains(r.Path.Items.OfType<Move>(), m => (m.Type == MoveType.ArcCCW || m.Type == MoveType.ArcCW) && m.End.Z < 0 && m.End.Z > -3);
        Assert.DoesNotContain(r.Issues, i => i.Code == "PLUNGE_ENTRY");
    }

    [Fact]
    public void Plunge_CanhBao()
    {
        var r = Run(new[] { Poly("o", (0, 0), (60, 0), (60, 40), (0, 40)) }, entry: EntryMode.Plunge);
        Assert.Contains(r.Issues, i => i.Code == "PLUNGE_ENTRY");
    }

    [Fact]
    public void TinhThanh_CoVongOffsetR()
    {
        var r = Run(new[] { Poly("o", (0, 0), (60, 0), (60, 40), (0, 40)) }, finish: true, stockXY: 0.3);
        Assert.Contains(Cuts(r), m => Math.Abs(m.End.X - 57) < 1e-2);
    }
}
