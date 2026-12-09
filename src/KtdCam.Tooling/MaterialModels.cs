using KtdCam.Core.Model;

namespace KtdCam.Tooling;

/// <summary>
/// Quy tắc chế độ cắt khởi điểm theo loại dao và dải đường kính cho một vật liệu.
/// </summary>
public sealed record CuttingConditionEntry(
    ToolType ToolType,
    double MinDia,
    double MaxDia,
    double Vc,
    double Fz,
    double PlungeFactor,
    double StepDownRatio,
    double StepoverPct,
    bool Coolant);

/// <summary>
/// Thông số gia công cho một loại vật liệu (A6061, Bakelite, FR4, Durostone...).
/// </summary>
public sealed record MaterialSpec(
    string Id,
    string NameVi,
    string Note,
    IReadOnlyList<CuttingConditionEntry> Conditions)
{
    public CuttingConditionEntry? FindCondition(ToolType toolType, double diameter) =>
        Conditions.FirstOrDefault(c =>
            c.ToolType == toolType &&
            diameter >= c.MinDia - 1e-6 &&
            diameter <= c.MaxDia + 1e-6);
}

/// <summary>
/// Bảng vật liệu và chế độ cắt khởi điểm.
/// </summary>
public sealed record MaterialTable(
    string Note,
    IReadOnlyList<MaterialSpec> Materials)
{
    public MaterialSpec? FindById(string materialId) =>
        Materials.FirstOrDefault(m =>
            string.Equals(m.Id, materialId, StringComparison.OrdinalIgnoreCase));
}
