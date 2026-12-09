using KtdCam.Core.Model;

namespace KtdCam.Tooling;

public sealed record CuttingDataResult(
    double Rpm,
    double FeedXY,
    double FeedZ,
    double StepDown,
    double StepoverPct,
    bool Coolant,
    IReadOnlyList<Issue> Issues);

/// <summary>
/// Tính toán tốc độ trục chính S, bước tiến F và bước tiến đâm dao F_plunge, kẹp theo giới hạn máy.
/// </summary>
public sealed class CuttingDataCalculator
{
    public CuttingDataResult Calculate(
        double vc,
        double fz,
        double plungeFactor,
        Tool tool,
        MachineConfig machine,
        double stepDownRatio = 0.5,
        double stepoverPct = 50.0,
        bool coolant = true)
    {
        var issues = new List<Issue>();

        if (tool.Diameter <= 0)
        {
            issues.Add(new Issue(Severity.Error, "TOOL_INVALID_DIA",
                $"Đường kính dao T{tool.Number} ({tool.Name}) phải lớn hơn 0 mm.", SourceId: $"T{tool.Number}"));
            return new CuttingDataResult(0, 0, 0, 0, stepoverPct, coolant, issues);
        }

        if (tool.Flutes <= 0)
        {
            issues.Add(new Issue(Severity.Error, "TOOL_INVALID_FLUTES",
                $"Số me cắt của dao T{tool.Number} ({tool.Name}) phải lớn hơn 0.", SourceId: $"T{tool.Number}"));
            return new CuttingDataResult(0, 0, 0, 0, stepoverPct, coolant, issues);
        }

        if (vc <= 0 || fz <= 0)
        {
            issues.Add(new Issue(Severity.Error, "CUT_INVALID_PARAMS",
                $"Chế độ cắt không hợp lệ (Vc={vc}, fz={fz}). Giá trị phải dương.", SourceId: $"T{tool.Number}"));
            return new CuttingDataResult(0, 0, 0, 0, stepoverPct, coolant, issues);
        }

        // S = Vc * 1000 / (pi * D)
        double rawRpm = vc * 1000.0 / (Math.PI * tool.Diameter);
        double rpm = rawRpm;
        if (machine.MaxRpm > 0 && rpm > machine.MaxRpm)
        {
            rpm = machine.MaxRpm;
            issues.Add(new Issue(
                Severity.Info,
                "RPM_CLAMPED",
                $"Tốc độ trục chính tính được {rawRpm:F0} vòng/phút vượt giới hạn máy {machine.MaxRpm:F0}, đã kẹp về {rpm:F0} vòng/phút.",
                SourceId: $"T{tool.Number}"));
        }

        // F = fz * z * S (tính theo S thực tế sau khi kẹp)
        double rawFeed = fz * tool.Flutes * rpm;
        double feedXY = rawFeed;
        if (machine.MaxFeed > 0 && feedXY > machine.MaxFeed)
        {
            feedXY = machine.MaxFeed;
            issues.Add(new Issue(
                Severity.Info,
                "FEED_CLAMPED",
                $"Bước tiến cắt tính được {rawFeed:F1} mm/phút vượt giới hạn máy {machine.MaxFeed:F1}, đã kẹp về {feedXY:F1} mm/phút.",
                SourceId: $"T{tool.Number}"));
        }

        double k = plungeFactor > 0 ? plungeFactor : 0.3;
        double feedZ = k * feedXY;
        if (machine.MaxFeed > 0 && feedZ > machine.MaxFeed)
        {
            feedZ = machine.MaxFeed;
            issues.Add(new Issue(
                Severity.Info,
                "FEEDZ_CLAMPED",
                $"Bước tiến hạ dao Z đã được kẹp về giới hạn máy {feedZ:F1} mm/phút.",
                SourceId: $"T{tool.Number}"));
        }

        double stepDown = Math.Max(0.1, tool.Diameter * (stepDownRatio > 0 ? stepDownRatio : 0.5));
        return new CuttingDataResult(
            Rpm: Math.Round(rpm, 2),
            FeedXY: Math.Round(feedXY, 2),
            FeedZ: Math.Round(feedZ, 2),
            StepDown: Math.Round(stepDown, 3),
            StepoverPct: stepoverPct,
            Coolant: coolant,
            Issues: issues);
    }

    public CuttingDataResult Calculate(
        string materialId,
        Tool tool,
        MaterialTable table,
        MachineConfig machine)
    {
        var material = table.FindById(materialId);
        if (material is null)
        {
            return new CuttingDataResult(0, 0, 0, 0, 50, true,
            [
                new Issue(Severity.Error, "MATERIAL_NOT_FOUND",
                    $"Không tìm thấy vật liệu '{materialId}' trong bảng chế độ cắt.", SourceId: materialId),
            ]);
        }

        var cond = material.FindCondition(tool.Type, tool.Diameter);
        if (cond is null)
        {
            return new CuttingDataResult(0, 0, 0, 0, 50, true,
            [
                new Issue(Severity.Warning, "CUT_CONDITION_MISSING",
                    $"Không có chế độ cắt cho vật liệu '{material.NameVi}', loại dao {tool.Type}, Ø{tool.Diameter:0.###} mm.",
                    SourceId: $"T{tool.Number}"),
            ]);
        }

        return Calculate(
            cond.Vc,
            cond.Fz,
            cond.PlungeFactor,
            tool,
            machine,
            cond.StepDownRatio,
            cond.StepoverPct,
            cond.Coolant);
    }
}
