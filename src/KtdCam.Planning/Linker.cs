using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Planning;

/// <summary>
/// Bộ sắp thứ tự và tối ưu nhấc dao (T14):
/// - Thứ tự chuẩn trong mỗi setup: Facing → hốc thô (dao lớn→nhỏ) → khoan/xoắn → tinh → chamfer → contour 91 cuối.
/// - Gom theo số dao giảm thay dao; trong cùng nhóm sắp Nearest-Neighbour tối ưu quãng chạy nhanh G00.
/// - Quy tắc an toàn Z: không bao giờ có lệnh G00 hạ Z xuống dưới RetractZ; mọi di chuyển ngang G00 đều ở Z ≥ RetractZ; giữa các nguyên công nhấc lên ClearanceZ.
/// </summary>
public sealed class Linker : ILinker
{
    public const double DefaultRetractZ = 2.0;

    /// <summary>
    /// Tối ưu danh sách toolpath khi chỉ biết Toolpath và MachineConfig (theo giao diện ILinker).
    /// Gom theo SetupId -> theo ToolNumber (giảm thay dao) -> sắp Nearest-Neighbour trong cùng dao -> chuẩn hóa an toàn Rapid Z.
    /// </summary>
    public IReadOnlyList<Toolpath> Optimize(IReadOnlyList<Toolpath> paths, MachineConfig m)
    {
        return OptimizeWithMetadata(paths, operations: null, tools: null, m);
    }

    /// <summary>
    /// Tối ưu đầy đủ có thông tin Operation và ToolLibrary để phân hạng đúng:
    /// Facing → Pocket thô (dao lớn→nhỏ) → Drill/HelixBore → Contour/Finish → Chamfer → Contour 91 cuối.
    /// </summary>
    public IReadOnlyList<Toolpath> OptimizeWithMetadata(
        IReadOnlyList<Toolpath> paths,
        IReadOnlyList<Operation>? operations,
        ToolLibrary? tools,
        MachineConfig m,
        double minRetractZ = DefaultRetractZ)
    {
        if (paths.Count == 0)
        {
            return [];
        }

        var opMap = operations?.ToDictionary(o => o.Id, StringComparer.Ordinal);
        double safeZ = m.SafeZ > 0 ? m.SafeZ : 50.0;
        double retractZ = Math.Max(0.5, minRetractZ);

        var result = new List<Toolpath>(paths.Count);

        // Giữ nguyên thứ tự các Setup (S1 rồi S2)
        var bySetup = paths.GroupBy(p => p.SetupId);
        foreach (var setupGroup in bySetup)
        {
            var items = setupGroup.ToList();
            var ordered = OrderWithinSetup(items, opMap, tools);

            Point2D? prevEndXY = null;
            for (int i = 0; i < ordered.Count; i++)
            {
                var tp = ordered[i];
                double opRetract = opMap is not null && opMap.TryGetValue(tp.OperationId, out var op) && op.Cut.RetractZ > 0
                    ? op.Cut.RetractZ
                    : retractZ;
                double opClearance = opMap is not null && opMap.TryGetValue(tp.OperationId, out var op2) && op2.Cut.ClearanceZ > 0
                    ? op2.Cut.ClearanceZ
                    : safeZ;

                bool sameToolAsPrev = i > 0 && ordered[i - 1].ToolNumber == tp.ToolNumber;
                bool sameToolAsNext = i + 1 < ordered.Count && ordered[i + 1].ToolNumber == tp.ToolNumber;

                var sanitized = SanitizeRapidSafety(tp, opRetract, opClearance, sameToolAsPrev, sameToolAsNext, prevEndXY);
                result.Add(sanitized);
                prevEndXY = GetEndXY(sanitized);
            }
        }

        return result;
    }

    /// <summary>
    /// Tính tổng chiều dài quãng chạy nhanh (G00) XY+Z giữa các nguyên công và bên trong toolpath (hữu ích cho kiểm thử giảm ≥ 20%).
    /// </summary>
    public static double TotalRapidDistance(IReadOnlyList<Toolpath> paths)
    {
        double total = 0.0;
        Point3D? prevEnd = null;

        foreach (var tp in paths)
        {
            if (prevEnd is { } p)
            {
                total += Dist3D(p, tp.Start);
            }

            Point3D cur = tp.Start;
            foreach (var item in tp.Items)
            {
                if (item is Move m)
                {
                    if (m.Type == MoveType.Rapid)
                    {
                        total += Dist3D(cur, m.End);
                    }

                    cur = m.End;
                }
                else if (item is DrillCycle d && d.Holes.Count > 0)
                {
                    foreach (var h in d.Holes)
                    {
                        var next = new Point3D(h.X, h.Y, d.InitialZ);
                        total += Dist3D(cur, next);
                        cur = next;
                    }
                }
            }

            prevEnd = cur;
        }

        return total;
    }

    private static List<Toolpath> OrderWithinSetup(
        List<Toolpath> items,
        Dictionary<string, Operation>? opMap,
        ToolLibrary? tools)
    {
        var grouped = items
            .GroupBy(tp => (Phase: GetPhaseRank(tp, opMap), Tool: tp.ToolNumber))
            .OrderBy(g => g.Key.Phase)
            .ThenByDescending(g => tools?.FindByNumber(g.Key.Tool)?.Diameter ?? 0.0)
            .ThenBy(g => g.Key.Tool)
            .ToList();

        var ordered = new List<Toolpath>(items.Count);
        Point2D curXY = new(0, 0);

        foreach (var group in grouped)
        {
            var pool = group.ToList();
            var groupOrder = new List<Toolpath>(pool.Count);
            Point2D cursor = curXY;

            // 1. Nearest-Neighbour
            while (pool.Count > 0)
            {
                int bestIdx = 0;
                double bestDist = double.PositiveInfinity;
                for (int i = 0; i < pool.Count; i++)
                {
                    double d = GeometryOps.Distance(cursor, GetStartXY(pool[i]));
                    if (d < bestDist)
                    {
                        bestDist = d;
                        bestIdx = i;
                    }
                }

                var chosen = pool[bestIdx];
                pool.RemoveAt(bestIdx);
                groupOrder.Add(chosen);
                cursor = GetEndXY(chosen);
            }

            // 2. Cải thiện 2-opt trên danh sách toolpath trong cùng nhóm dao
            bool improved = true;
            for (int pass = 0; pass < 40 && improved && groupOrder.Count >= 3; pass++)
            {
                improved = false;
                for (int i = 0; i < groupOrder.Count - 1; i++)
                {
                    Point2D prevPt = i == 0 ? curXY : GetEndXY(groupOrder[i - 1]);
                    for (int j = i + 1; j < groupOrder.Count; j++)
                    {
                        double oldCost = GeometryOps.Distance(prevPt, GetStartXY(groupOrder[i]));
                        double newCost = GeometryOps.Distance(prevPt, GetStartXY(groupOrder[j]));
                        if (j + 1 < groupOrder.Count)
                        {
                            var nextStart = GetStartXY(groupOrder[j + 1]);
                            oldCost += GeometryOps.Distance(GetEndXY(groupOrder[j]), nextStart);
                            newCost += GeometryOps.Distance(GetEndXY(groupOrder[i]), nextStart);
                        }

                        if (newCost + 1e-6 < oldCost)
                        {
                            groupOrder.Reverse(i, j - i + 1);
                            improved = true;
                        }
                    }
                }
            }

            ordered.AddRange(groupOrder);
            if (groupOrder.Count > 0)
            {
                curXY = GetEndXY(groupOrder[^1]);
            }
        }

        return ordered;
    }

    private static int GetPhaseRank(Toolpath tp, Dictionary<string, Operation>? opMap)
    {
        if (opMap is null || !opMap.TryGetValue(tp.OperationId, out var op))
        {
            return 1;
        }

        if (op.Kind == OpKind.Facing) return 0;
        if (op.Kind is OpKind.PocketOffset or OpKind.PocketZigzag) return 1;
        if (op.Kind is OpKind.Drill or OpKind.HelixBore) return 2;
        if (op.Kind == OpKind.Chamfer) return 4;
        if (op.Kind == OpKind.Contour)
        {
            if (op.Name.Contains("91", StringComparison.OrdinalIgnoreCase) ||
                op.GeometryIds.Any(id => id.Contains("91", StringComparison.OrdinalIgnoreCase)))
            {
                return 5;
            }

            return 3;
        }

        return 3;
    }

    /// <summary>
    /// Chuẩn hóa bảo đảm an toàn G00:
    /// - Mọi lệnh Rapid phải có Z ≥ RetractZ (trừ Rapid thuần Z đi lên thoát khỏi phôi).
    /// - Giữa các vùng cùng dao giữ ở RetractZ để tiết kiệm thời gian chạy không; chuyển dao hoặc kết thúc setup mới nhấc lên ClearanceZ.
    /// </summary>
    private static Toolpath SanitizeRapidSafety(
        Toolpath tp,
        double retractZ,
        double clearanceZ,
        bool sameToolAsPrev,
        bool sameToolAsNext,
        Point2D? prevEndXY)
    {
        double safeClearance = Math.Max(clearanceZ, retractZ + 1.0);
        double entryZ = sameToolAsPrev ? retractZ : safeClearance;
        double exitZ = sameToolAsNext ? retractZ : safeClearance;

        var fixedItems = new List<PathItem>(tp.Items.Count + 4);
        var startPt = new Point3D(tp.Start.X, tp.Start.Y, entryZ);
        Point3D cur = startPt;
        double lastFeed = 300.0;

        for (int idx = 0; idx < tp.Items.Count; idx++)
        {
            var item = tp.Items[idx];
            if (item is not Move m)
            {
                fixedItems.Add(item);
                if (item is DrillCycle d && d.Holes.Count > 0)
                {
                    var lastH = d.Holes[^1];
                    cur = new Point3D(lastH.X, lastH.Y, Math.Max(d.InitialZ, retractZ));
                }

                continue;
            }

            if (m.Feed > Tol.Eps)
            {
                lastFeed = m.Feed;
            }

            if (m.Type != MoveType.Rapid)
            {
                fixedItems.Add(m);
                cur = m.End;
                continue;
            }

            // Nếu cùng dao với nguyên công trước và đây là lệnh Rapid đầu tiên lên ClearanceZ thừa -> hạ xuống RetractZ
            if (sameToolAsPrev && idx == 0 && m.End.Z > retractZ + Tol.Eps)
            {
                var optimizedStart = new Move(MoveType.Rapid, new Point3D(m.End.X, m.End.Y, retractZ));
                fixedItems.Add(optimizedStart);
                cur = optimizedStart.End;
                continue;
            }

            bool xyMoved = GeometryOps.Distance(new Point2D(cur.X, cur.Y), new Point2D(m.End.X, m.End.Y)) > Tol.Eps;
            bool pureZUp = !xyMoved && m.End.Z > cur.Z;

            if (pureZUp)
            {
                double targetZ = Math.Max(m.End.Z, retractZ);
                if (sameToolAsNext && idx == tp.Items.Count - 1)
                {
                    targetZ = retractZ;
                }

                var up = new Move(MoveType.Rapid, new Point3D(cur.X, cur.Y, targetZ));
                fixedItems.Add(up);
                cur = up.End;
                continue;
            }

            if (xyMoved && cur.Z < retractZ - Tol.Eps)
            {
                var lift = new Move(MoveType.Rapid, new Point3D(cur.X, cur.Y, retractZ));
                fixedItems.Add(lift);
                cur = lift.End;
            }

            if (m.End.Z < retractZ - Tol.Eps)
            {
                var toRetract = new Move(MoveType.Rapid, new Point3D(m.End.X, m.End.Y, retractZ));
                fixedItems.Add(toRetract);
                var plunge = new Move(MoveType.Linear, m.End, null, Math.Min(lastFeed, 300.0));
                fixedItems.Add(plunge);
                cur = m.End;
            }
            else
            {
                fixedItems.Add(m);
                cur = m.End;
            }
        }

        if (cur.Z < exitZ - Tol.Eps)
        {
            fixedItems.Add(new Move(MoveType.Rapid, new Point3D(cur.X, cur.Y, exitZ)));
        }

        _ = prevEndXY;
        return tp with { Start = startPt, Items = fixedItems };
    }

    private static Point2D GetStartXY(Toolpath tp)
    {
        foreach (var item in tp.Items)
        {
            if (item is Move m) return new Point2D(m.End.X, m.End.Y);
            if (item is DrillCycle d && d.Holes.Count > 0) return d.Holes[0];
        }

        return new Point2D(tp.Start.X, tp.Start.Y);
    }

    private static Point2D GetEndXY(Toolpath tp)
    {
        for (int i = tp.Items.Count - 1; i >= 0; i--)
        {
            if (tp.Items[i] is Move m) return new Point2D(m.End.X, m.End.Y);
            if (tp.Items[i] is DrillCycle d && d.Holes.Count > 0) return d.Holes[^1];
        }

        return new Point2D(tp.Start.X, tp.Start.Y);
    }

    private static double Dist3D(Point3D a, Point3D b)
    {
        double dx = b.X - a.X;
        double dy = b.Y - a.Y;
        double dz = b.Z - a.Z;
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }
}
