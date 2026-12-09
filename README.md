# KTD-CAM 2.5D

Phần mềm CAM 2.5D viết trên **.NET 10 / C# / WPF**, chuyển đổi bản vẽ **DXF** sang **G-code Fanuc 3 trục** (hỗ trợ gia công 2 mặt G54/G55, 7 chiến lược cắt, mô phỏng 3D & backplot, đóng gói file `.exe` đơn).

## Cấu trúc Solution (`KtdCam.slnx`)

| Module (`src/`) | Nội dung | Tác vụ |
|---|---|---|
| `KtdCam.Core` | Hợp đồng chung v1, kiểu hình học 2D/3D, `ArcFitting`, `Fillet`, `Contour`, `Toolpath` | T01, T02 |
| `KtdCam.Dxf` | Import DXF (`netDxf`), nối chuỗi contour, lọc layer `91`, fit cung từ Ellipse/Spline | T03 |
| `KtdCam.Tooling` | Thư viện dao, bảng vật liệu (`Vc`, `fz`), cấu hình máy (`%APPDATA%\KtdCam\`), tính `RPM`/`Feed` | T05 |
| `KtdCam.Kernel` | Bao đóng Clipper2 (hỗ trợ cung tròn) & 7 chiến lược: `Contour`, `PocketOffset`, `PocketZigzag`, `Drill`, `HelixBore`, `Facing`, `Chamfer` | T06–T12 |
| `KtdCam.Planning` | Biến đổi gá 2 mặt G54/G55 (`SetupTransform`), luật tự động layer KTD (`KtdAutoPlanner`), tối ưu liên kết đường dao (`Linker`) | T04, T13, T14 |
| `KtdCam.Post` | Bộ xuất G-code Fanuc (`FanucPost`) & kiểm định an toàn (`FanucValidator`) | T15 |
| `KtdCam.Sim` | Mô phỏng backplot & tính thời gian gia công hình thang + chu trình khoan (`Simulator`, `SimpleSimulator`) | T16 |
| `KtdCam.ProjectIO` | Lưu/mở file dự án `.ktdcam` (JSON, kiểm tra thay đổi DXF bằng SHA-256) | T19 |
| `KtdCam.Viewport` | Lõi dựng hình 2D/3D SkiaSharp, pan/zoom/orbit, chọn hình bằng chuột, đường dao & con trỏ mô phỏng | T17, T18 |
| `KtdCam.Pipeline` | DI (`AddKtdCam`), điều phối toàn luồng `CamPipeline`, `CamSession`, gán nguyên công thủ công `ManualPlanner` | T20 |
| `KtdCam.App` | Ứng dụng WPF (`net10.0-windows`) | T17–T20 |

## Build & Kiểm thử

Yêu cầu **.NET 10 SDK**:

```bash
dotnet build KtdCam.slnx
dotnet test KtdCam.slnx --no-build
```

- Toàn bộ thư viện và test chạy được trên cả **Windows** và **Linux** (nhờ `EnableWindowsTargeting=true`).
- Ứng dụng giao diện WPF (`src/KtdCam.App`) chạy trực tiếp trên **Windows 10/11 x64**.

## Đóng gói `KtdCam.exe` (Windows)

Xem chi tiết tại [docs/PACKAGING.md](docs/PACKAGING.md) hoặc chạy PowerShell trên Windows:

```powershell
.\scripts\publish.ps1
```

Hoặc đóng gói bộ cài có tự cập nhật Velopack:

```powershell
.\scripts\pack-velopack.ps1 -Version 1.0.0
```
