using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using Xunit;

namespace KtdCam.Planning.Tests;

public sealed class LinkerTests
{
    private static MachineConfig Machine() => new(12000, 5000, 24000, 15000, 800, 50, 3, true, 5000, true);

    [Fact]
    public void Acceptance_10RandomPocketsFixedSeed_ReducesRapidDistanceByAtLeast20Pct_AndEnforcesSafeRapidZ()
    {
        var rng = new Random(202612);
        var paths = new List<Toolpath>();
        for (int i = 0; i < 10; i++)
        {
            double x = rng.NextDouble() * 300.0;
            double y = rng.NextDouble() * 200.0;
            // Cố tình chèn 1 lệnh Rapid Z âm ở hốc 0 để kiểm tra Linker tự động vá an toàn
            var items = new List<PathItem>
            {
                new Move(MoveType.Rapid, new Point3D(x, y, 50)),
                new Move(MoveType.Rapid, new Point3D(x, y, i == 0 ? -1.0 : 2.0)),
                new Move(MoveType.Linear, new Point3D(x + 10, y, -2.0), null, 800),
                new Move(MoveType.Rapid, new Point3D(x + 10, y, 2.0)),
            };
            paths.Add(new Toolpath($"OP_{i}", "S1", 3, 10000, true, new Point3D(x, y, 50), items));
        }

        double beforeRapid = Linker.TotalRapidDistance(paths);

        var linker = new Linker();
        var optimized = linker.Optimize(paths, Machine());
        double afterRapid = Linker.TotalRapidDistance(optimized);

        double reduction = (beforeRapid - afterRapid) / beforeRapid;
        Assert.True(reduction >= 0.20, $"Tỷ lệ giảm rapid chỉ đạt {reduction * 100:0.#}% (< 20%)");

        // Kiểm tra tự động bất biến an toàn: mọi Rapid đều có Z >= RetractZ (2.0)
        foreach (var tp in optimized)
        {
            Point3D cur = tp.Start;
            foreach (var item in tp.Items.OfType<Move>())
            {
                if (item.Type == MoveType.Rapid)
                {
                    bool pureZUp = GeometryOps.Distance(new Point2D(cur.X, cur.Y), new Point2D(item.End.X, item.End.Y)) <= Tol.Eps
                                   && item.End.Z > cur.Z;
                    if (!pureZUp)
                    {
                        Assert.True(item.End.Z >= Linker.DefaultRetractZ - Tol.Eps,
                            $"Phát hiện Rapid ở Z={item.End.Z} < RetractZ={Linker.DefaultRetractZ}");
                    }
                }

                cur = item.End;
            }
        }
    }
}
