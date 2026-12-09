using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Planning;
using Xunit;

namespace KtdCam.Planning.Tests;

/// <summary>T14 – bất biến Rapid Z với Move lẫn DrillCycle và nối G01 không nhấc dao trong vùng đã cắt.</summary>
public class LinkerSafetyTests
{
    private static readonly MachineConfig M = new(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);
    private static Move Rap(double x, double y, double z) => new(MoveType.Rapid, new Point3D(x, y, z));
    private static Move Lin(double x, double y, double z, double f) => new(MoveType.Linear, new Point3D(x, y, z), null, f);

    private static Toolpath Tp(string id, params PathItem[] items) => new(id, "S1", 1, 8000, true, new Point3D(0, 0, 50), items);

    [Fact]
    public void DrillCycle_MatKhoiDauThap_BiBat()
    {
        var dc = new DrillCycle(DrillCycleType.G81, new[] { new Point2D(10, 10), new Point2D(20, 10) }, -6, 2, 3, 0, 0, 100);
        var r = Linker.CheckRapids(new[] { Tp("K", Rap(10, 10, 50), dc) }, 5);
        Assert.Contains(r, i => i.Code == "DRILL_INITIAL_LOW");
    }

    [Fact]
    public void DrillCycle_RTrenInitial_VaDayTrenR_BiBat()
    {
        var a = new DrillCycle(DrillCycleType.G81, new[] { new Point2D(10, 10) }, -6, 8, 5, 0, 0, 100);
        Assert.Contains(Linker.CheckRapids(new[] { Tp("K", a) }, 5), i => i.Code == "DRILL_R_ABOVE_INITIAL");
        var b = new DrillCycle(DrillCycleType.G81, new[] { new Point2D(10, 10) }, 3, 2, 5, 0, 0, 100);
        Assert.Contains(Linker.CheckRapids(new[] { Tp("K", b) }, 5), i => i.Code == "DRILL_Z_ABOVE_R");
    }

    [Fact]
    public void DrillCycle_HopLe_KhongLoi_RapidNgangThapSauKhoanBiBat()
    {
        var dc = new DrillCycle(DrillCycleType.G81, new[] { new Point2D(10, 10), new Point2D(20, 10) }, -6, 2, 5, 0, 0, 100);
        var ok = Linker.CheckRapids(new[] { Tp("K", dc, Rap(60, 10, 5)) }, 5);
        Assert.Empty(ok);
        var bad = Linker.CheckRapids(new[] { Tp("K", dc, Rap(60, 10, 3)) }, 5);
        Assert.Contains(bad, i => i.Code == "RAPID_LOW");
    }

    // ---------------------------------------------------------------- nối G01 không nhấc dao

    /// <summary>Hốc 30x30 (10..40) cắt bằng zigzag bước 2.5 ở Z-2, rồi lui.</summary>
    private static Toolpath ZigPocket(string id, int tool = 1, double zPlunge = -2)
    {
        var items = new List<PathItem> { Rap(10, 10, 50), Rap(10, 10, 5), Lin(10, 10, zPlunge, 300) };
        bool right = true;
        for (double y = 10; y <= 40.001; y += 2.5)
        {
            if (y > 10) items.Add(Lin(right ? 10 : 40, y, zPlunge, 800));
            items.Add(Lin(right ? 40 : 10, y, zPlunge, 800));
            right = !right;
        }
        var last = (Move)items[^1];
        items.Add(Rap(last.End.X, last.End.Y, 5));
        return new Toolpath(id, "S1", tool, 8000, true, new Point3D(10, 10, 50), items);
    }

    private static Toolpath Next(string id, double x, double y, double zPlunge = -2) => new(id, "S1", 1, 8000, true, new Point3D(x, y, 50), new PathItem[]
    {
        Rap(x, y, 50), Rap(x, y, 5), Lin(x, y, zPlunge, 300), Lin(x + 5, y, zPlunge, 800), Rap(x + 5, y, 5),
    });

    private static IReadOnlyList<Toolpath> Run(Toolpath a, Toolpath b, OpKind kb = OpKind.PocketOffset)
    {
        var ctx = new LinkerContext(new Dictionary<string, OpKind> { [a.OperationId] = OpKind.PocketOffset, [b.OperationId] = kb },
            new Dictionary<int, double> { [1] = 6 });
        return new Linker(ctx).Optimize(new[] { a, b }, M);
    }

    [Fact]
    public void VungNamTrongVungDaCat_NoiG01KhongNhacDao()
    {
        var o = Run(ZigPocket("A"), Next("B", 25, 25));
        // A mất Rapid lui cuối; B bắt đầu bằng G01 thẳng tới (25,25,-2) với feed XY 800
        Assert.IsType<Move>(o[0].Items[^1]);
        Assert.Equal(MoveType.Linear, ((Move)o[0].Items[^1]).Type);
        var first = Assert.IsType<Move>(o[1].Items[0]);
        Assert.Equal(MoveType.Linear, first.Type);
        Assert.Equal(new Point3D(25, 25, -2), first.End);
        Assert.Equal(800, first.Feed);
        Assert.Equal(3, o[1].Items.Count);        // G01 nối + nước cắt + Rapid lui
        Assert.Empty(Linker.CheckRapids(o, 5));
    }

    [Fact]
    public void DiemVaoNgoaiVungDaCat_VanNhacDao()
    {
        var a = ZigPocket("A"); var b = Next("B", 80, 25);
        var o = Run(a, b);
        Assert.Same(a, o[0]); Assert.Same(b, o[1]);
    }

    [Fact]
    public void ChordCatMepVung_DiaDaoLoRaNgoai_VanNhacDao()
    {
        // điểm vào (41.5,25) — tâm nằm ngoài vùng 10..40 nhưng gần; đĩa dao Ø6 vượt biên vùng đã cắt (vùng quét tới 43 nhưng chỉ ±3 quanh hàng 10..40)
        var a = ZigPocket("A"); var b = Next("B", 47, 25);
        var o = Run(a, b);
        Assert.Same(b, o[1]);
    }

    [Fact]
    public void KhacDoSauHatDao_VanNhacDao()
    {
        var a = ZigPocket("A"); var b = Next("B", 25, 25, zPlunge: -3);
        Assert.Same(b, Run(a, b)[1]);
    }

    [Fact]
    public void ContourKhongBaoGioDuocNoi()
    {
        var a = ZigPocket("A"); var b = Next("B", 25, 25);
        Assert.Same(b, Run(a, b, OpKind.Contour)[1]);
    }
}
