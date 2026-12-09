# KTD-CAM 2.5D (.NET 10, WPF, G-code Fanuc 3 trục)

Phần mềm CAM phay 2.5D hoàn chỉnh cho jig/carrier SMT (`A6061`, `Bakelite`, `FR4`, `Durostone`), đọc bản vẽ DXF 2 mặt và xuất G-code chuẩn Fanuc 0i-MF/31i-B 3 trục (`O0001` G54 mặt trước + `O0002` G55 mặt sau).

## Yêu cầu build & test
- **.NET 10 SDK** (`10.0.x`).
- Quản lý phiên bản NuGet tập trung qua [`Directory.Packages.props`](Directory.Packages.props) (Central Package Management).
- Bật `<Nullable>enable</Nullable>`, `<ImplicitUsings>enable</ImplicitUsings>`, `<TreatWarningsAsErrors>true</TreatWarningsAsErrors>` trong [`Directory.Build.props`](Directory.Build.props).

```bash
dotnet build KtdCam.sln
dotnet test KtdCam.sln
```

## Kiến trúc Solution (đủ 22 tác vụ T01–T22)
```text
KtdCam.sln
├─ src/KtdCam.Core        (net10.0) Hợp đồng + hình học + làm phẳng cung + khớp cung Kasa/Biarc [T01, T02]
├─ src/KtdCam.Dxf         (net10.0) NetDxfImporter (netDxf 3.0.1), nối chuỗi, lọc vùng 91 [T03]
├─ src/KtdCam.Rules       (net10.0) KtdAutoPlanner: quy tắc layer KTD, B3.0 OPEN_STEP, chọn dao, cảnh báo [T04]
├─ src/KtdCam.Tooling     (net10.0) Bảng dao, vật liệu/chế độ cắt, cấu hình máy JSON [T05]
├─ src/KtdCam.Kernel      (net10.0) Clipper2Kernel (#1122 guard) [T06] + Contour/PocketOffset/ZigZag/Drill/HelixBore/Facing/Chamfer [T07–T12]
├─ src/KtdCam.Planning    (net10.0) SetupTransform gá 2 mặt G54/G55 [T13] + Linker tối ưu nhấc dao & an toàn Z [T14]
├─ src/KtdCam.Post        (net10.0) FanucPost (dấu chấm, I/J & R, PS0020 guard) + FanucValidator [T15]
├─ src/KtdCam.Sim         (net10.0) Backplot theo thời gian & ước tính thời gian/chi phí [T16]
├─ src/KtdCam.ProjectIO   (net10.0) Lưu/mở .ktdcam JSON đa hình & UndoStack [T19]
├─ src/KtdCam.App         (net10.0-windows10.0.19041.0) WPF MVVM 3 vùng [T17] + SkiaSharp Viewport [T18] + Pipeline DI [T20] + Publish [T22]
└─ tests/KtdCam.*.Tests   (xUnit) + KtdCam.Golden.Tests [T21]
```

## Đóng gói phát hành (Windows x64)
Xem hướng dẫn chi tiết tại [`docs/PACKAGING.md`](docs/PACKAGING.md) và script [`scripts/publish.ps1`](scripts/publish.ps1).
