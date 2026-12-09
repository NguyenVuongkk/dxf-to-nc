using System.Globalization;
using System.Resources;

namespace KtdCam.App.Resources;

/// <summary>
/// Truy cập chuỗi giao diện tiếng Việt từ Resources.vi.resx / Resources.resx.
/// </summary>
public static class UiStrings
{
    private static readonly ResourceManager Rm = new("KtdCam.App.Resources.Resources", typeof(UiStrings).Assembly);
    private static readonly CultureInfo ViCulture = new("vi-VN");

    private static string Get(string key, string fallback) =>
        Rm.GetString(key, ViCulture) ?? fallback;

    public static string AppTitle => Get("AppTitle", "KTD-CAM 2.5D — Lập trình phay Fanuc 3 trục");
    public static string BtnOpenDxf => Get("BtnOpenDxf", "Mở DXF");
    public static string BtnAutoProgram => Get("BtnAutoProgram", "Tự động lập trình");
    public static string BtnExportGcode => Get("BtnExportGcode", "Xuất G-code");
    public static string BtnCancel => Get("BtnCancel", "Hủy");
    public static string BtnApply => Get("BtnApply", "Áp dụng thông số");
    public static string LblQuantity => Get("LblQuantity", "Số lượng:");
    public static string LblMaterial => Get("LblMaterial", "Vật liệu:");
    public static string LblThickness => Get("LblThickness", "Độ dày (mm):");
    public static string TabSetups => Get("TabSetups", "Gá & Nguyên công");
    public static string TabTools => Get("TabTools", "Thư viện dao");
    public static string PanelProperties => Get("PanelProperties", "Thông số nguyên công");
    public static string PanelIssues => Get("PanelIssues", "Cảnh báo & Lỗi (bấm để phóng tới tọa độ)");
    public static string ColSeverity => Get("ColSeverity", "Mức độ");
    public static string ColCode => Get("ColCode", "Mã");
    public static string ColMessage => Get("ColMessage", "Nội dung");
    public static string ColCoord => Get("ColCoord", "Tọa độ");
    public static string ViewportPlaceholder => Get("ViewportPlaceholder", "Vùng hiển thị Viewport 2D SkiaSharp (chỗ gắn ViewportControl của T18)");
}
