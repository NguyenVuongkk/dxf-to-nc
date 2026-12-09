using KtdCam.Core.Model;

namespace KtdCam.Tooling;

/// <summary>
/// Tạo dữ liệu mặc định cho bảng dao, bảng vật liệu và cấu hình máy Fanuc 3 trục.
/// </summary>
public static class DefaultToolingData
{
    public const string StartingValuesDisclaimerVi =
        "LƯU Ý: Các thông số chế độ cắt dưới đây chỉ là giá trị khởi điểm tham khảo; cần xác nhận và hiệu chỉnh với nhà cung cấp dao và tình trạng máy thực tế trước khi gia công.";

    public static ToolLibrary CreateDefaultToolLibrary() => new(
        Name: "Thư viện dao KTD mặc định",
        Note: StartingValuesDisclaimerVi,
        Tools:
        [
            new Tool(1, "Face Mill D50 Z5", ToolType.FaceMill, 50.0, 5, 10.0, 0.4, 0, 1, 1),
            new Tool(2, "Flat EM D10 Z3", ToolType.FlatEndMill, 10.0, 3, 25.0, 0, 0, 2, 2),
            new Tool(3, "Flat EM D6 Z3", ToolType.FlatEndMill, 6.0, 3, 18.0, 0, 0, 3, 3),
            new Tool(4, "Flat EM D4 Z3", ToolType.FlatEndMill, 4.0, 3, 12.0, 0, 0, 4, 4),
            new Tool(5, "Flat EM D3 Z3", ToolType.FlatEndMill, 3.0, 3, 10.0, 0, 0, 5, 5),
            new Tool(6, "Flat EM D2 Z2", ToolType.FlatEndMill, 2.0, 2, 6.0, 0, 0, 6, 6),
            new Tool(7, "Flat EM D1 Z2", ToolType.FlatEndMill, 1.0, 2, 4.0, 0, 0, 7, 7),
            new Tool(8, "Spot Drill D6 90deg", ToolType.SpotDrill, 6.0, 2, 15.0, 0, 90.0, 8, 8),
            new Tool(9, "Drill D3.2 HSS/Carbide", ToolType.Drill, 3.2, 2, 30.0, 0, 118.0, 9, 9),
            new Tool(10, "Drill D3.4 HSS/Carbide", ToolType.Drill, 3.4, 2, 30.0, 0, 118.0, 10, 10),
            new Tool(11, "Drill D4.2 HSS/Carbide", ToolType.Drill, 4.2, 2, 35.0, 0, 118.0, 11, 11),
            new Tool(12, "Drill D5.0 HSS/Carbide", ToolType.Drill, 5.0, 2, 40.0, 0, 118.0, 12, 12),
            new Tool(13, "Chamfer Mill D6 90deg", ToolType.ChamferMill, 6.0, 2, 12.0, 0, 90.0, 13, 13),
            new Tool(14, "Ball EM D3 Z2", ToolType.BallEndMill, 3.0, 2, 10.0, 1.5, 0, 14, 14),
        ]);

    public static MaterialTable CreateDefaultMaterialTable() => new(
        Note: StartingValuesDisclaimerVi,
        Materials:
        [
            new MaterialSpec(
                Id: "A6061",
                NameVi: "Nhôm A6061",
                Note: "Dùng dầu tưới nguội hoặc phun sương; tránh dính phoi nhôm. Giá trị khởi điểm, cần xác nhận với nhà cung cấp dao.",
                Conditions:
                [
                    new(ToolType.FlatEndMill, 0.5, 2.5, 140, 0.015, 0.25, 0.35, 45, true),
                    new(ToolType.FlatEndMill, 2.5, 5.5, 180, 0.025, 0.30, 0.50, 50, true),
                    new(ToolType.FlatEndMill, 5.5, 12.5, 200, 0.040, 0.30, 0.50, 50, true),
                    new(ToolType.BallEndMill, 1.0, 8.0, 180, 0.025, 0.30, 0.25, 25, true),
                    new(ToolType.FaceMill, 20.0, 80.0, 280, 0.080, 0.25, 0.05, 70, true),
                    new(ToolType.Drill, 1.0, 5.0, 80, 0.040, 1.00, 0.50, 100, true),
                    new(ToolType.Drill, 5.0, 12.0, 90, 0.060, 1.00, 0.50, 100, true),
                    new(ToolType.SpotDrill, 2.0, 12.0, 80, 0.040, 1.00, 0.50, 100, true),
                    new(ToolType.ChamferMill, 2.0, 12.0, 160, 0.030, 0.30, 0.50, 50, true),
                ]),
            new MaterialSpec(
                Id: "Bakelite",
                NameVi: "Nhựa Bakelite (Phíp cam/đen)",
                Note: "Gia công khô hoặc hút bụi mạnh; tránh nhiệt quá cao gây cháy cạnh. Giá trị khởi điểm, cần xác nhận với nhà cung cấp dao.",
                Conditions:
                [
                    new(ToolType.FlatEndMill, 0.5, 2.5, 160, 0.025, 0.35, 0.50, 55, false),
                    new(ToolType.FlatEndMill, 2.5, 5.5, 200, 0.040, 0.35, 0.60, 60, false),
                    new(ToolType.FlatEndMill, 5.5, 12.5, 220, 0.060, 0.35, 0.60, 60, false),
                    new(ToolType.BallEndMill, 1.0, 8.0, 180, 0.030, 0.35, 0.30, 30, false),
                    new(ToolType.FaceMill, 20.0, 80.0, 300, 0.090, 0.30, 0.05, 75, false),
                    new(ToolType.Drill, 1.0, 12.0, 70, 0.050, 1.00, 0.50, 100, false),
                    new(ToolType.SpotDrill, 2.0, 12.0, 70, 0.045, 1.00, 0.50, 100, false),
                    new(ToolType.ChamferMill, 2.0, 12.0, 180, 0.040, 0.35, 0.50, 50, false),
                ]),
            new MaterialSpec(
                Id: "FR4",
                NameVi: "Nhựa sợi thủy tinh FR4",
                Note: "Mài mòn dao rất nhanh (nên dùng dao phủ kim cương/PCD), bắt buộc hút bụi hoặc tưới nguội. Giá trị khởi điểm, cần xác nhận với nhà cung cấp dao.",
                Conditions:
                [
                    new(ToolType.FlatEndMill, 0.5, 2.5, 90, 0.015, 0.25, 0.40, 45, true),
                    new(ToolType.FlatEndMill, 2.5, 5.5, 120, 0.025, 0.25, 0.50, 50, true),
                    new(ToolType.FlatEndMill, 5.5, 12.5, 140, 0.035, 0.25, 0.50, 50, true),
                    new(ToolType.BallEndMill, 1.0, 8.0, 110, 0.020, 0.25, 0.25, 25, true),
                    new(ToolType.FaceMill, 20.0, 80.0, 160, 0.050, 0.25, 0.04, 65, true),
                    new(ToolType.Drill, 1.0, 12.0, 50, 0.035, 1.00, 0.40, 100, true),
                    new(ToolType.SpotDrill, 2.0, 12.0, 55, 0.035, 1.00, 0.40, 100, true),
                    new(ToolType.ChamferMill, 2.0, 12.0, 110, 0.025, 0.25, 0.50, 50, true),
                ]),
            new MaterialSpec(
                Id: "Durostone",
                NameVi: "Durostone (Jig hàn SMT chịu nhiệt)",
                Note: "Vật liệu composite sợi thủy tinh chịu nhiệt; mài mòn dao cao, nên hút bụi hoặc tưới nguội. Giá trị khởi điểm, cần xác nhận với nhà cung cấp dao.",
                Conditions:
                [
                    new(ToolType.FlatEndMill, 0.5, 2.5, 85, 0.015, 0.25, 0.35, 45, true),
                    new(ToolType.FlatEndMill, 2.5, 5.5, 110, 0.025, 0.25, 0.45, 50, true),
                    new(ToolType.FlatEndMill, 5.5, 12.5, 130, 0.035, 0.25, 0.45, 50, true),
                    new(ToolType.BallEndMill, 1.0, 8.0, 100, 0.020, 0.25, 0.25, 25, true),
                    new(ToolType.FaceMill, 20.0, 80.0, 150, 0.045, 0.25, 0.04, 65, true),
                    new(ToolType.Drill, 1.0, 12.0, 45, 0.030, 1.00, 0.40, 100, true),
                    new(ToolType.SpotDrill, 2.0, 12.0, 50, 0.030, 1.00, 0.40, 100, true),
                    new(ToolType.ChamferMill, 2.0, 12.0, 100, 0.025, 0.25, 0.50, 50, true),
                ]),
        ]);

    public static MachineConfig CreateDefaultMachineConfig() => new(
        MaxRpm: 12000,
        MaxFeed: 5000,
        RapidXY: 24000,
        RapidZ: 15000,
        AccelMmS2: 800,
        SafeZ: 50.0,
        Decimals: 3,
        ArcsAsIJ: true,
        MaxArcRadius: 5000.0,
        ToolChangeNeedsZHome: true);
}
