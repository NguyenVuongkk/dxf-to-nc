using System.Globalization;
using System.Text.RegularExpressions;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Tooling;

namespace KtdCam.Rules;

/// <summary>
/// Bộ lập trình tự động theo quy tắc chuẩn KTD (T04):
/// - Phân tích tên layer: F{d}(-C{n}), B{d}(-C{n}), THR(-C{n}), 91, lỗ định vị (định vị / Ø3.4 / Ø3.2 / PIN).
/// - Xử lý BẪY 2 (contour hở B3.0 chạy suốt chiều dài thò ngoài 91 -> cắt theo 91 + mở rộng 1×D dao thành "OPEN_STEP").
/// - Xử lý BẪY 3 (gốc phôi theo OriginMode: LowerLeftOf91 / CenterOf91 / LocatingPin).
/// - Tự tìm độ dày T từ Text dạng "220x160x5.0" nếu JobInput.PartThickness <= 0.
/// - Chọn dao lớn nhất thỏa Ø ≤ 2·R_góc_trong và Ø ≤ 0.8·Bề_rộng_hốc; cảnh báo không tự sửa hình.
/// - Cảnh báo độ sâu lẻ bất thường (ODD_DEPTH), góc trong < R dao, chuỗi hở, độ sâu ≥ T, hốc FPC (FinishWall + StockXY 0.1 + StockZ 0.03).
/// </summary>
public sealed partial class KtdAutoPlanner : IAutoPlanner
{
    private readonly MaterialTable _materials;
    private readonly MachineConfig _machine;
    private readonly CuttingDataCalculator _cutCalc = new();

    public KtdAutoPlanner(MaterialTable? materials = null, MachineConfig? machine = null)
    {
        _materials = materials ?? DefaultToolingData.CreateDefaultMaterialTable();
        _machine = machine ?? DefaultToolingData.CreateDefaultMachineConfig();
    }

    [GeneratedRegex(@"^(F|B)(\d+(?:\.\d+)?)(?:-C(\d+(?:\.\d+)?))?$", RegexOptions.IgnoreCase)]
    private static partial Regex SideDepthLayerRegex();

    [GeneratedRegex(@"^THR(?:-C(\d+(?:\.\d+)?))?$", RegexOptions.IgnoreCase)]
    private static partial Regex ThroughLayerRegex();

    [GeneratedRegex(@"(\d+(?:\.\d+)?)\s*[xX×]\s*(\d+(?:\.\d+)?)\s*[xX×]\s*(\d+(?:\.\d+)?)")]
    private static partial Regex StockSizeTextRegex();

    public CamJob Plan(DxfImportResult dxf, JobInput input, ToolLibrary tools, RuleSet rules)
    {
        var issues = new List<Issue>(dxf.Issues);
        var contours = new List<Contour>(dxf.Contours);
        var circles = new List<CircleFeature>(dxf.Circles);
        var operations = new List<Operation>();
        int opSeq = 0;

        // 1. Xác định đường bao 91 & PartFrame (Min/Max/PinA/PinB)
        var outline91 = contours.FirstOrDefault(c =>
            string.Equals(c.Layer, "91", StringComparison.OrdinalIgnoreCase) && c.IsClosed);

        GeometryOps.BBox2D frameBox = outline91 is not null
            ? GeometryOps.ContourBBox(outline91)
            : ComputeCombinedBBox(contours, circles);

        if (outline91 is null)
        {
            issues.Add(new Issue(Severity.Error, "PLAN_MISSING_91",
                "Không có đường bao kín trên layer '91' để lập kế hoạch cắt biên dạng và xác định gốc phôi."));
        }

        // Tìm lỗ định vị PinA / PinB
        var locatingPins = circles.Where(c => IsLocatingPinLayer(c.Layer, rules)).ToList();
        Point2D? pinA = locatingPins.Count > 0 ? locatingPins[0].Center : null;
        Point2D? pinB = locatingPins.Count > 1 ? locatingPins[1].Center : null;
        var partFrame = new PartFrame(
            frameBox.IsValid ? frameBox.Min : new Point2D(0, 0),
            frameBox.IsValid ? frameBox.Max : new Point2D(0, 0),
            pinA,
            pinB);

        if (input.Origin == OriginMode.LocatingPin && pinA is null)
        {
            issues.Add(new Issue(Severity.Warning, "LOCATING_PIN_MISSING",
                "Chế độ gốc phôi là LocatingPin nhưng không tìm thấy lỗ định vị trên bản vẽ; tạm dùng góc dưới-trái 91."));
        }

        // 2. Xác định độ dày chi tiết T (từ JobInput hoặc phân tích Text "220x160x5.0")
        double thickness = ResolvePartThickness(input.PartThickness, dxf.Texts, issues);
        double faceAllow = Math.Max(0.0, rules.DefaultFaceAllowance);

        // 3. Tạo 2 Setup (S1 MẶT TRƯỚC G54; S2 MẶT SAU G55 nếu có B hoặc THR-C)
        bool hasBackFeatures = contours.Any(c => IsBackLayer(c.Layer) || IsThroughWithChamfer(c.Layer)) ||
                               circles.Any(c => IsBackLayer(c.Layer) || IsThroughWithChamfer(c.Layer));

        var s1 = new Setup("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, input.Origin, thickness + 2 * faceAllow, faceAllow);
        var s2 = new Setup("S2", "MẶT SAU", "G55",
            input.Flip == FlipAxis.None ? FlipAxis.AboutX : input.Flip,
            input.Origin, thickness + faceAllow, faceAllow);
        var setups = hasBackFeatures ? new List<Setup> { s1, s2 } : new List<Setup> { s1 };

        // 4. Nguyên công Khỏa mặt (Facing) cho S1 (và S2 nếu có mặt sau)
        if (outline91 is not null && faceAllow > Tol.Eps)
        {
            var faceTool = PickLargestTool(tools, ToolType.FaceMill) ?? PickLargestTool(tools, ToolType.FlatEndMill);
            if (faceTool is not null)
            {
                var cut = BuildCutParams(input.MaterialId, faceTool, faceAllow, faceAllow, 0, 0, issues);
                operations.Add(new Operation(
                    $"OP_{++opSeq:00}", "Khỏa mặt trước", OpKind.Facing, s1.Id, faceTool.Number,
                    [outline91.Id], cut, new FacingParams(Math.Max(input.StockMarginXY, 5.0), 70.0, false, 0.0)));

                if (hasBackFeatures)
                {
                    operations.Add(new Operation(
                        $"OP_{++opSeq:00}", "Khỏa mặt sau", OpKind.Facing, s2.Id, faceTool.Number,
                        [outline91.Id], cut, new FacingParams(Math.Max(input.StockMarginXY, 5.0), 70.0, false, 0.0)));
                }
            }
        }

        var chamferTool = PickLargestTool(tools, ToolType.ChamferMill);
        var flatEndMills = tools.FindByType(ToolType.FlatEndMill).OrderByDescending(t => t.Diameter).ToList();
        var drills = tools.FindByType(ToolType.Drill);

        // 5. Xử lý tất cả Contour (F{d}, B{d}, THR, 91)
        var addedContours = new List<Contour>();
        foreach (var c in contours)
        {
            if (string.Equals(c.Layer, "91", StringComparison.OrdinalIgnoreCase))
            {
                continue; // 91 xử lý riêng ở cuối S1
            }

            var sideMatch = SideDepthLayerRegex().Match(c.Layer.Trim());
            if (sideMatch.Success)
            {
                bool isFront = sideMatch.Groups[1].Value.Equals("F", StringComparison.OrdinalIgnoreCase);
                string setupId = isFront ? s1.Id : s2.Id;
                double depth = double.Parse(sideMatch.Groups[2].Value, CultureInfo.InvariantCulture);
                double? chamferSize = sideMatch.Groups[3].Success
                    ? double.Parse(sideMatch.Groups[3].Value, CultureInfo.InvariantCulture)
                    : null;

                CheckDepthRules(c.Layer, depth, thickness, rules, c.Id, c.Segments.FirstOrDefault()?.Start, issues);

                // BẪY 2: Contour hở chạy ngang qua 91 (vd B3.0 ray hở 2 đầu thò ngoài 91) -> đóng vùng thành OPEN_STEP
                if (!c.IsClosed)
                {
                    var stepTool = SelectBestEndMillForOpenStep(flatEndMills, c) ?? flatEndMills.FirstOrDefault();
                    if (stepTool is null)
                    {
                        issues.Add(new Issue(Severity.Error, "NO_FLAT_ENDMILL",
                            $"Không có dao phay ngón phẳng nào để gia công bậc hở '{c.Layer}'.", SourceId: c.Id));
                        continue;
                    }

                    var closedStep = BuildOpenStepRegionContour(c, frameBox, stepTool.Diameter);
                    addedContours.Add(closedStep);
                    var cut = BuildCutParams(input.MaterialId, stepTool, depth, Math.Min(depth, stepTool.Diameter * 0.5), 0.05, 0.0, issues);
                    operations.Add(new Operation(
                        $"OP_{++opSeq:00}",
                        $"OPEN_STEP {c.Layer}",
                        OpKind.PocketZigzag,
                        setupId,
                        stepTool.Number,
                        [closedStep.Id],
                        cut,
                        new PocketParams(50.0, 0.0, EntryMode.Ramp, 3.0, 0.0, FinishWall: true)));
                    continue;
                }

                // Hốc kín F{d} / B{d}
                var tool = SelectToolForPocket(c, flatEndMills, issues);
                if (tool is null)
                {
                    continue;
                }

                bool isFpc = IsFpcPrecisionPocket(c, depth);
                double stockXY = isFpc ? 0.1 : 0.05;
                double stockZ = isFpc ? 0.03 : 0.0;
                var cutParams = BuildCutParams(input.MaterialId, tool, depth, Math.Min(depth, tool.Diameter * 0.5), stockXY, stockZ, issues);
                operations.Add(new Operation(
                    $"OP_{++opSeq:00}",
                    $"Hốc {c.Layer}",
                    OpKind.PocketOffset,
                    setupId,
                    tool.Number,
                    [c.Id],
                    cutParams,
                    new PocketParams(50.0, 0.0, EntryMode.Helix, 3.0, tool.Diameter * 0.35, FinishWall: true)));

                if (chamferSize is > 0 && chamferTool is not null)
                {
                    var chCut = BuildCutParams(input.MaterialId, chamferTool, chamferSize.Value, chamferSize.Value, 0, 0, issues);
                    operations.Add(new Operation(
                        $"OP_{++opSeq:00}",
                        $"Vát C{chamferSize.Value:0.##} ({c.Layer})",
                        OpKind.Chamfer,
                        setupId,
                        chamferTool.Number,
                        [c.Id],
                        chCut,
                        new ChamferParams(chamferSize.Value, 0.3)));
                }

                continue;
            }

            var thrMatch = ThroughLayerRegex().Match(c.Layer.Trim());
            if (thrMatch.Success && c.IsClosed)
            {
                double? chamferSize = thrMatch.Groups[1].Success
                    ? double.Parse(thrMatch.Groups[1].Value, CultureInfo.InvariantCulture)
                    : null;

                var tool = SelectToolForPocket(c, flatEndMills, issues);
                if (tool is not null)
                {
                    double overcut = rules.DefaultOvercutZ;
                    var cut = BuildCutParams(input.MaterialId, tool, thickness, Math.Min(thickness, tool.Diameter * 0.5), 0.05, 0, issues);
                    operations.Add(new Operation(
                        $"OP_{++opSeq:00}",
                        $"Cắt thủng {c.Layer}",
                        OpKind.Contour,
                        s1.Id,
                        tool.Number,
                        [c.Id],
                        cut,
                        new ContourParams(ContourSide.Inside, Math.Min(2.0, tool.Diameter * 0.5), overcut, 0, 0, 0, FinishPass: true)));
                }

                if (chamferSize is > 0 && chamferTool is not null)
                {
                    var chCut = BuildCutParams(input.MaterialId, chamferTool, chamferSize.Value, chamferSize.Value, 0, 0, issues);
                    // THR-C: vát mép ở CẢ 2 mặt (S1 và S2)
                    operations.Add(new Operation(
                        $"OP_{++opSeq:00}", $"Vát C{chamferSize.Value:0.##} mặt trước ({c.Layer})",
                        OpKind.Chamfer, s1.Id, chamferTool.Number, [c.Id], chCut, new ChamferParams(chamferSize.Value, 0.3)));
                    operations.Add(new Operation(
                        $"OP_{++opSeq:00}", $"Vát C{chamferSize.Value:0.##} mặt sau ({c.Layer})",
                        OpKind.Chamfer, s2.Id, chamferTool.Number, [c.Id], chCut, new ChamferParams(chamferSize.Value, 0.3)));
                }
            }
        }

        contours.AddRange(addedContours);

        // 6. Xử lý các lỗ tròn (CircleFeature): gom theo (Layer, Đường kính gần nhau)
        var circleGroups = circles.GroupBy(c => (Layer: c.Layer.Trim(), DiaKey: Math.Round(c.Radius * 2.0, 2)));
        foreach (var group in circleGroups)
        {
            string layer = group.Key.Layer;
            double holeDia = group.Key.DiaKey;
            var ids = group.Select(c => c.Id).ToList();

            string setupId = s1.Id;
            double depth = thickness;
            double? chamferSize = null;
            bool isThrough = false;

            var sideMatch = SideDepthLayerRegex().Match(layer);
            var thrMatch = ThroughLayerRegex().Match(layer);

            if (sideMatch.Success)
            {
                setupId = sideMatch.Groups[1].Value.Equals("F", StringComparison.OrdinalIgnoreCase) ? s1.Id : s2.Id;
                depth = double.Parse(sideMatch.Groups[2].Value, CultureInfo.InvariantCulture);
                if (sideMatch.Groups[3].Success)
                {
                    chamferSize = double.Parse(sideMatch.Groups[3].Value, CultureInfo.InvariantCulture);
                }

                CheckDepthRules(layer, depth, thickness, rules, ids[0], group.First().Center, issues);
            }
            else if (thrMatch.Success)
            {
                isThrough = true;
                depth = thickness + rules.DefaultOvercutZ;
                if (thrMatch.Groups[1].Success)
                {
                    chamferSize = double.Parse(thrMatch.Groups[1].Value, CultureInfo.InvariantCulture);
                }
            }
            else if (IsLocatingPinLayer(layer, rules))
            {
                isThrough = true;
                depth = thickness + rules.DefaultOvercutZ;
            }

            bool isPin = IsLocatingPinLayer(layer, rules);
            var matchedDrill = drills.FirstOrDefault(d => Math.Abs(d.Diameter - holeDia) <= 0.02);

            if (matchedDrill is not null && !isPin)
            {
                var cut = BuildCutParams(input.MaterialId, matchedDrill, depth, Math.Min(depth, matchedDrill.Diameter * 0.5), 0, 0, issues);
                operations.Add(new Operation(
                    $"OP_{++opSeq:00}",
                    $"Khoan Ø{holeDia:0.##} ({layer})",
                    OpKind.Drill,
                    setupId,
                    matchedDrill.Number,
                    ids,
                    cut,
                    new DrillParams(DrillCycleType.G83, Math.Max(1.0, matchedDrill.Diameter * 0.5), 0, holeDia - 0.05, holeDia + 0.05, true)));
            }
            else
            {
                // Lỗ định vị hoặc không có mũi khoan khớp ±0.02 -> HelixBore với dao Ø < 0.8 * Ølỗ
                var helixTool = flatEndMills.FirstOrDefault(t => t.Diameter < 0.8 * holeDia)
                                ?? flatEndMills.FirstOrDefault(t => t.Diameter < holeDia - 0.2);

                if (matchedDrill is not null && isPin)
                {
                    // Khoan mồi trước cho lỗ định vị rồi phay tinh xoắn
                    var drillCut = BuildCutParams(input.MaterialId, matchedDrill, depth, Math.Min(depth, 1.5), 0, 0, issues);
                    operations.Add(new Operation(
                        $"OP_{++opSeq:00}",
                        $"Khoan định vị Ø{holeDia:0.##} ({layer})",
                        OpKind.Drill,
                        setupId,
                        matchedDrill.Number,
                        ids,
                        drillCut,
                        new DrillParams(DrillCycleType.G83, 1.5, 0, holeDia - 0.05, holeDia + 0.05, true)));
                }
                else if (helixTool is not null)
                {
                    double stockXY = isPin ? 0.05 : 0.0;
                    var cut = BuildCutParams(input.MaterialId, helixTool, depth, Math.Min(1.0, helixTool.Diameter * 0.25), stockXY, 0, issues);
                    operations.Add(new Operation(
                        $"OP_{++opSeq:00}",
                        $"Phay lỗ xoắn Ø{holeDia:0.##} ({layer})",
                        OpKind.HelixBore,
                        setupId,
                        helixTool.Number,
                        ids,
                        cut,
                        new DrillParams(DrillCycleType.G81, 0, 0, holeDia - 0.05, holeDia + 0.05, true)));
                }
                else
                {
                    issues.Add(new Issue(Severity.Warning, "NO_TOOL_FOR_HOLE",
                        $"Không tìm thấy mũi khoan khớp (±0.02 mm) hoặc dao phay ngón < 0.8×Ø cho lỗ Ø{holeDia:0.##} ({layer}).",
                        At: group.First().Center, SourceId: ids[0]));
                }
            }

            if (chamferSize is > 0 && chamferTool is not null)
            {
                var chCut = BuildCutParams(input.MaterialId, chamferTool, chamferSize.Value, chamferSize.Value, 0, 0, issues);
                operations.Add(new Operation(
                    $"OP_{++opSeq:00}",
                    $"Vát lỗ C{chamferSize.Value:0.##} mặt trước ({layer})",
                    OpKind.Chamfer,
                    isThrough ? s1.Id : setupId,
                    chamferTool.Number,
                    ids,
                    chCut,
                    new ChamferParams(chamferSize.Value, 0.3)));

                if (isThrough)
                {
                    // THR-C: vát cả mặt sau trên S2
                    operations.Add(new Operation(
                        $"OP_{++opSeq:00}",
                        $"Vát lỗ C{chamferSize.Value:0.##} mặt sau ({layer})",
                        OpKind.Chamfer,
                        s2.Id,
                        chamferTool.Number,
                        ids,
                        chCut,
                        new ChamferParams(chamferSize.Value, 0.3)));
                }
            }
        }

        // 7. Cắt đường bao 91 cuối cùng trên Setup 1 (kèm cầu giữ Tabs hoặc chừa da 0.2 mm để không rơi phôi trước Setup 2)
        if (outline91 is not null)
        {
            var outlineTool = flatEndMills.FirstOrDefault(t => t.Diameter <= 6.0) ?? flatEndMills.FirstOrDefault();
            if (outlineTool is not null)
            {
                double cutDepth = rules.UseTabsForOutline91
                    ? thickness
                    : Math.Max(0.2, thickness - rules.DefaultLeaveSkinZ);
                double overcut = rules.UseTabsForOutline91 ? rules.DefaultOvercutZ : 0.0;
                int tabCount = rules.UseTabsForOutline91 ? rules.DefaultTabCount : 0;

                var cut = BuildCutParams(input.MaterialId, outlineTool, cutDepth, Math.Min(cutDepth, outlineTool.Diameter * 0.5), 0.1, 0, issues);
                operations.Add(new Operation(
                    $"OP_{++opSeq:00}",
                    "Cắt đường bao 91",
                    OpKind.Contour,
                    s1.Id,
                    outlineTool.Number,
                    [outline91.Id],
                    cut,
                    new ContourParams(
                        ContourSide.Outside,
                        LeadRadius: Math.Min(3.0, outlineTool.Diameter * 0.5),
                        OvercutZ: overcut,
                        TabCount: tabCount,
                        TabWidth: rules.DefaultTabWidth,
                        TabHeight: rules.DefaultTabHeight,
                        FinishPass: true)));
            }
        }

        return new CamJob(input, partFrame, setups, operations, contours, circles, issues);
    }

    private Tool? SelectToolForPocket(Contour c, List<Tool> flatEndMillsDesc, List<Issue> issues)
    {
        if (flatEndMillsDesc.Count == 0)
        {
            issues.Add(new Issue(Severity.Error, "NO_FLAT_ENDMILL",
                $"Thư viện dao không có dao phay ngón phẳng (FlatEndMill) để gia công hốc '{c.Id}'.", SourceId: c.Id));
            return null;
        }

        var bb = GeometryOps.ContourBBox(c);
        double minWidth = Math.Min(bb.Width, bb.Height);
        double minCornerR = GeometryOps.MinInternalCornerRadius(c);

        double maxDiaByWidth = 0.8 * minWidth;
        double maxDiaByCorner = double.IsInfinity(minCornerR) ? double.PositiveInfinity : 2.0 * minCornerR;
        double maxAllowedDia = Math.Min(maxDiaByWidth, maxDiaByCorner);

        // Nếu hốc có góc vuông (minCornerR == 0) -> vẫn cảnh báo và đề xuất bo góc / khấc góc (square_notches), KHÔNG tự sửa hình
        if (minCornerR <= Tol.Chain)
        {
            var fallback = flatEndMillsDesc.FirstOrDefault(t => t.Diameter <= maxDiaByWidth + Tol.Chain)
                           ?? flatEndMillsDesc[^1];
            issues.Add(new Issue(
                Severity.Warning,
                "CORNER_SHARP_NEEDS_NOTCH",
                $"Hốc '{c.Id}' ({c.Layer}) có góc trong nhọn (R=0 < R dao {fallback.Diameter * 0.5:0.##}); đề xuất bo góc hoặc tạo khấc góc (square_notches). Phần mềm KHÔNG tự sửa hình.",
                At: c.Segments.FirstOrDefault()?.Start,
                SourceId: c.Id));
            return fallback;
        }

        var best = flatEndMillsDesc.FirstOrDefault(t => t.Diameter <= maxAllowedDia + 0.01);
        if (best is not null)
        {
            return best;
        }

        var smallest = flatEndMillsDesc[^1];
        issues.Add(new Issue(
            Severity.Warning,
            "CORNER_TOO_TIGHT",
            $"Không có dao nào thỏa Ø ≤ 2×R_góc ({2 * minCornerR:0.##}) và ≤ 0.8×rộng ({maxDiaByWidth:0.##}) cho hốc '{c.Id}' ({c.Layer}); tạm chọn dao nhỏ nhất Ø{smallest.Diameter:0.##} và đề xuất bo góc/khấc góc (square_notches).",
            At: c.Segments.FirstOrDefault()?.Start,
            SourceId: c.Id));
        return smallest;
    }

    /// <summary>
    /// BẪY 2: Đóng contour bậc hở (ví dụ B3.0 chạy ngang qua 91, 2 đầu thò ngoài 91) thành vùng kín cắt theo biên 91 + mở rộng 1×D dao ra ngoài.
    /// </summary>
    private static Contour BuildOpenStepRegionContour(Contour openContour, GeometryOps.BBox2D box91, double toolDia)
    {
        var pts = GeometryOps.Flatten(openContour, 0.05);
        var bb = GeometryOps.ContourBBox(openContour);
        double ext = Math.Max(toolDia, 2.0);

        if (!box91.IsValid || pts.Count < 2)
        {
            // Fallback dùng bbox mở rộng
            return MakeRectContour($"{openContour.Id}_OPEN_STEP", openContour.Layer,
                bb.MinX - ext, bb.MinY, bb.Width + 2 * ext, Math.Max(bb.Height, toolDia));
        }

        // Xác định vùng hở nằm theo chiều ngang (X xuyên qua 91) hay dọc (Y xuyên qua 91)
        bool horizontalRail = (bb.MinX <= box91.MinX + 1.0 && bb.MaxX >= box91.MaxX - 1.0) || bb.Width >= bb.Height;
        if (horizontalRail)
        {
            double x0 = box91.MinX - ext;
            double x1 = box91.MaxX + ext;
            // Chọn vùng từ nét ray tới biên trên hoặc biên dưới gần hơn của 91 (hoặc bề rộng bbox của chính ray nếu ray có 2 cạnh song song)
            double yMin = Math.Clamp(bb.MinY, box91.MinY, box91.MaxY);
            double yMax = Math.Clamp(bb.MaxY, box91.MinY, box91.MaxY);
            if (yMax - yMin < toolDia)
            {
                double midY = 0.5 * (yMin + yMax);
                if (midY - box91.MinY < box91.MaxY - midY)
                {
                    yMin = box91.MinY - ext;
                }
                else
                {
                    yMax = box91.MaxY + ext;
                }
            }

            return MakeRectContour($"{openContour.Id}_OPEN_STEP", openContour.Layer, x0, yMin, x1 - x0, yMax - yMin);
        }
        else
        {
            double y0 = box91.MinY - ext;
            double y1 = box91.MaxY + ext;
            double xMin = Math.Clamp(bb.MinX, box91.MinX, box91.MaxX);
            double xMax = Math.Clamp(bb.MaxX, box91.MinX, box91.MaxX);
            if (xMax - xMin < toolDia)
            {
                double midX = 0.5 * (xMin + xMax);
                if (midX - box91.MinX < box91.MaxX - midX)
                {
                    xMin = box91.MinX - ext;
                }
                else
                {
                    xMax = box91.MaxX + ext;
                }
            }

            return MakeRectContour($"{openContour.Id}_OPEN_STEP", openContour.Layer, xMin, y0, xMax - xMin, y1 - y0);
        }
    }

    private CutParams BuildCutParams(
        string materialId,
        Tool tool,
        double depth,
        double fallbackStepDown,
        double stockXY,
        double stockZ,
        List<Issue> issues)
    {
        var calc = _cutCalc.Calculate(materialId, tool, _materials, _machine);
        issues.AddRange(calc.Issues);

        double rpm = calc.Rpm > 0 ? calc.Rpm : Math.Min(8000, _machine.MaxRpm);
        double feedXY = calc.FeedXY > 0 ? calc.FeedXY : 800;
        double feedZ = calc.FeedZ > 0 ? calc.FeedZ : 250;
        double stepDown = calc.StepDown > 0 ? Math.Min(depth, calc.StepDown) : Math.Max(0.1, fallbackStepDown);

        return new CutParams(
            Depth: depth,
            StepDown: stepDown,
            StockXY: stockXY,
            StockZ: stockZ,
            FeedXY: feedXY,
            FeedZ: feedZ,
            Rpm: rpm,
            ClearanceZ: _machine.SafeZ > 0 ? _machine.SafeZ : 50.0,
            RetractZ: 2.0,
            Dir: CutDirection.Climb);
    }

    private static double ResolvePartThickness(double inputThickness, IReadOnlyList<string> texts, List<Issue> issues)
    {
        if (inputThickness > Tol.Eps)
        {
            return inputThickness;
        }

        foreach (string t in texts)
        {
            var m = StockSizeTextRegex().Match(t);
            if (m.Success &&
                double.TryParse(m.Groups[3].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out double parsedT) &&
                parsedT > 0.1 && parsedT < 200.0)
            {
                issues.Add(new Issue(Severity.Info, "THICKNESS_FROM_TEXT",
                    $"Đã tự nhận diện độ dày phôi T = {parsedT:0.##} mm từ chữ trên bản vẽ ('{m.Value}')."));
                return parsedT;
            }
        }

        issues.Add(new Issue(Severity.Error, "THICKNESS_MISSING",
            "Không có độ dày chi tiết (JobInput.PartThickness = 0) và không tìm thấy chuỗi kích thước dạng 'LxWxT' trong bản vẽ DXF."));
        return 5.0;
    }

    private static void CheckDepthRules(
        string layer,
        double depth,
        double thickness,
        RuleSet rules,
        string sourceId,
        Point2D? at,
        List<Issue> issues)
    {
        // Cảnh báo độ sâu lẻ bất thường (>1 chữ số thập phân hoặc không nằm trong StandardDepths)
        bool hasMoreThanOneDecimal = Math.Abs(depth * 10.0 - Math.Round(depth * 10.0)) > 1e-4;
        bool inStandard = rules.StandardDepths.Any(sd => Math.Abs(sd - depth) <= 1e-4);
        if (hasMoreThanOneDecimal && !inStandard)
        {
            issues.Add(new Issue(
                Severity.Warning,
                "ODD_DEPTH",
                $"Độ sâu layer '{layer}' ({depth:0.###} mm) có hơn 1 chữ số thập phân bất thường; hãy xác nhận lại bản vẽ.",
                At: at,
                SourceId: sourceId));
        }

        if (thickness > Tol.Eps && depth >= thickness - Tol.Chain)
        {
            issues.Add(new Issue(
                Severity.Warning,
                "DEPTH_EXCEEDS_THICKNESS",
                $"Độ sâu layer '{layer}' ({depth:0.###} mm) ≥ độ dày chi tiết T ({thickness:0.###} mm); nên dùng layer THR nếu cắt thủng.",
                At: at,
                SourceId: sourceId));
        }
    }

    private static bool IsFpcPrecisionPocket(Contour c, double depth) =>
        c.Layer.Contains("FPC", StringComparison.OrdinalIgnoreCase) || (depth <= 1.0 && GeometryOps.ContourBBox(c).Width <= 60.0);

    private static bool IsLocatingPinLayer(string layer, RuleSet rules) =>
        rules.LocatingPinKeywords.Any(kw => layer.Contains(kw, StringComparison.OrdinalIgnoreCase));

    private static bool IsBackLayer(string layer) =>
        layer.Trim().StartsWith("B", StringComparison.OrdinalIgnoreCase) &&
        SideDepthLayerRegex().IsMatch(layer.Trim());

    private static bool IsThroughWithChamfer(string layer) =>
        ThroughLayerRegex().Match(layer.Trim()) is { Success: true } m && m.Groups[1].Success;

    private static Tool? PickLargestTool(ToolLibrary tools, ToolType type) =>
        tools.FindByType(type).OrderByDescending(t => t.Diameter).FirstOrDefault();

    private static Tool? SelectBestEndMillForOpenStep(List<Tool> flatEndMillsDesc, Contour openContour)
    {
        var bb = GeometryOps.ContourBBox(openContour);
        double minDim = Math.Min(bb.Width, bb.Height);
        if (minDim > 1.0)
        {
            return flatEndMillsDesc.FirstOrDefault(t => t.Diameter <= Math.Max(6.0, minDim)) ?? flatEndMillsDesc.FirstOrDefault();
        }

        return flatEndMillsDesc.FirstOrDefault(t => t.Diameter <= 6.0) ?? flatEndMillsDesc.FirstOrDefault();
    }

    private static Contour MakeRectContour(string id, string layer, double x0, double y0, double w, double h) => new(
        id,
        [
            new(SegmentKind.Line, new Point2D(x0, y0), new Point2D(x0 + w, y0)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0), new Point2D(x0 + w, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0 + w, y0 + h), new Point2D(x0, y0 + h)),
            new(SegmentKind.Line, new Point2D(x0, y0 + h), new Point2D(x0, y0)),
        ],
        IsClosed: true,
        layer);

    private static GeometryOps.BBox2D ComputeCombinedBBox(List<Contour> contours, List<CircleFeature> circles)
    {
        double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
        foreach (var c in contours)
        {
            var b = GeometryOps.ContourBBox(c);
            if (!b.IsValid) continue;
            minX = Math.Min(minX, b.MinX);
            minY = Math.Min(minY, b.MinY);
            maxX = Math.Max(maxX, b.MaxX);
            maxY = Math.Max(maxY, b.MaxY);
        }

        foreach (var cir in circles)
        {
            minX = Math.Min(minX, cir.Center.X - cir.Radius);
            minY = Math.Min(minY, cir.Center.Y - cir.Radius);
            maxX = Math.Max(maxX, cir.Center.X + cir.Radius);
            maxY = Math.Max(maxY, cir.Center.Y + cir.Radius);
        }

        return new GeometryOps.BBox2D(minX, minY, maxX, maxY);
    }
}
