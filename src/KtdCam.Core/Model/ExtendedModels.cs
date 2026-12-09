namespace KtdCam.Core.Model;

/// <summary>
/// Thư viện dao (định nghĩa theo T05, đặt trong KtdCam.Core.Model theo hợp đồng).
/// </summary>
public sealed record ToolLibrary(
    string Name,
    IReadOnlyList<Tool> Tools,
    string? Note = null)
{
    public Tool? FindByNumber(int number) =>
        Tools.FirstOrDefault(t => t.Number == number);

    public IReadOnlyList<Tool> FindByType(ToolType type) =>
        Tools.Where(t => t.Type == type).OrderBy(t => t.Diameter).ToList();
}

/// <summary>
/// Bộ quy tắc tự động KTD (khung cơ sở đặt trong KtdCam.Core.Model để T04 sử dụng/mở rộng).
/// </summary>
public sealed record RuleSet(
    string Version,
    double DefaultOvercutZ,
    double DefaultTabWidth,
    double DefaultTabHeight,
    int DefaultTabCount,
    double DefaultLeaveSkinZ,
    bool UseTabsForOutline91,
    double DefaultFaceAllowance,
    IReadOnlyList<double> StandardDepths,
    IReadOnlyList<string> LocatingPinKeywords,
    string? Note = null)
{
    public static RuleSet CreateDefault() => new(
        Version: "1.0",
        DefaultOvercutZ: 0.3,
        DefaultTabWidth: 4.0,
        DefaultTabHeight: 0.5,
        DefaultTabCount: 4,
        DefaultLeaveSkinZ: 0.2,
        UseTabsForOutline91: true,
        DefaultFaceAllowance: 0.2,
        StandardDepths: [0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0, 1.2, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 5.0],
        LocatingPinKeywords: ["định vị", "dinh vi", "Ø3.4", "Ø3.2", "PIN"],
        Note: "Bộ quy tắc KTD mặc định (T01/T04).");
}

/// <summary>
/// Dự án CAM lưu xuống tệp .ktdcam (định nghĩa theo T19, đặt trong KtdCam.Core.Model theo hợp đồng).
/// </summary>
public sealed record CamProject(
    int SchemaVersion,
    string DxfSha256Hash,
    JobInput Input,
    CamJob Job,
    ToolLibrary ToolsSnapshot,
    DateTimeOffset SavedAtUtc = default);
