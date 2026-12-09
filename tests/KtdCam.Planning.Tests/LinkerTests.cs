using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Kernel;
using KtdCam.Kernel.Strategies;
using KtdCam.Planning;
using Xunit;

namespace KtdCam.Planning.Tests;

public class LinkerTests
{
    private static readonly MachineConfig M = new(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);

    private static Contour Rect(string id, double x, double y, double w, double h) => new(id, new[]
    {
        SegmentOps.Line(new(x, y), new(x + w, y)), SegmentOps.Line(new(x + w, y), new(x + w, y + h)),
        SegmentOps.Line(new(x + w, y + h), new(x, y + h)), SegmentOps.Line(new(x, y + h), new(x, y)),
    }, true, "F1");

    private static Toolpath Pocket(string id, int tool, double x, double y, double dia = 6)
    {
        var t = new Tool(tool, "EM", ToolType.FlatEndMill, dia, 3, 20);
        var cut = new CutParams(1, 1, 0, 0, 800, 300, 8000, 50, 5, CutDirection.Climb);
        var op = new Operation(id, id, OpKind.PocketOffset, "S1", tool, new[] { id }, cut, new PocketParams(50, 0, EntryMode.Helix, 3, 2.4, false));
        var setup = new Setup("S1", "S1", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5, 0);
        return new PocketOffsetStrategy(new Clipper2Kernel()).Generate(new StrategyInput(op, t, setup, new[] { Rect(id, x, y, 20, 14) }, Array.Empty<CircleFeature>(), M)).Path;
    }

    [Fact]
    public void MuoiHoc_NgauNhien_RapidGiamItNhat20Phan_Tram()
    {
        var rnd = new Random(12345);
        var paths = Enumerable.Range(0, 10).Select(i => Pocket($"P{i}", 1, rnd.NextDouble() * 280, rnd.NextDouble() * 180)).ToList();
        var kinds = paths.ToDictionary(p => p.OperationId, _ => OpKind.PocketOffset);
        var opt = new Linker(new LinkerContext(kinds)).Optimize(paths, M);
        Assert.Equal(10, opt.Count);
        Assert.Equal(paths.Select(p => p.OperationId).OrderBy(x => x), opt.Select(p => p.OperationId).OrderBy(x => x));
        double before = Linker.RapidLength(paths), after = Linker.RapidLength(opt);
        Assert.True(after <= 0.8 * before, $"trước {before:0.#}, sau {after:0.#}");
        Assert.Empty(Linker.CheckRapids(opt, 5));
    }

    [Fact]
    public void ThuTuNguyenCong_Facing_Hoc_Khoan_Vat_Contour_GomTheoDao()
    {
        Toolpath Tp(string id, int tool) => new(id, "S1", tool, 8000, true, new Point3D(0, 0, 50), new PathItem[] { new Move(MoveType.Rapid, new Point3D(0, 0, 50)) });
        var paths = new[] { Tp("C", 3), Tp("K", 5), Tp("H1", 2), Tp("F", 4), Tp("V", 6), Tp("H2", 1), Tp("H3", 2) };
        var kinds = new Dictionary<string, OpKind>
        {
            ["C"] = OpKind.Contour, ["K"] = OpKind.Drill, ["H1"] = OpKind.PocketOffset, ["F"] = OpKind.Facing,
            ["V"] = OpKind.Chamfer, ["H2"] = OpKind.PocketOffset, ["H3"] = OpKind.PocketOffset,
        };
        var dia = new Dictionary<int, double> { [1] = 2, [2] = 6 };
        var o = new Linker(new LinkerContext(kinds, dia)).Optimize(paths, M).Select(p => p.OperationId).ToList();
        Assert.Equal(new[] { "F", "H1", "H3", "H2", "K", "V", "C" }, o);   // dao Ø6 trước Ø2, cùng dao gom liền nhau
    }

    [Fact]
    public void RapidThap_BiBat()
    {
        var bad = new Toolpath("X", "S1", 1, 8000, true, new Point3D(0, 0, 50), new PathItem[]
        {
            new Move(MoveType.Rapid, new Point3D(0, 0, 50)), new Move(MoveType.Rapid, new Point3D(10, 0, -1)),
        });
        Assert.Single(Linker.CheckRapids(new[] { bad }, 5));
    }

    [Fact]
    public void KhongDoiNoiDungTungToolpath()
    {
        var p = Pocket("P0", 1, 10, 10);
        var o = new Linker().Optimize(new[] { p }, M);
        Assert.Same(p, o[0]);
    }
}
