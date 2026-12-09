# Hướng dẫn Đóng gói & Triển khai Offline (T22)

## 1. Yêu cầu môi trường đóng gói
- Windows 10/11 x64 có cài **.NET 10 SDK** (`10.0.x`).
- Không cần cài .NET Runtime trên máy xưởng chạy thực tế (ứng dụng đóng gói dạng `SelfContained`).

## 2. Đóng gói 1 tệp `.exe` duy nhất
Chạy lệnh PowerShell tại thư mục gốc repository:

```powershell
.\scripts\publish.ps1
```

Script thực hiện:
- Biên dịch `src/KtdCam.App/KtdCam.App.csproj` với `RuntimeIdentifier=win-x64`, `SelfContained=true`, `PublishSingleFile=true`, `IncludeNativeLibrariesForSelfExtract=true` (gộp `wpfgfx_cor3`, `PresentationNative_cor3`, `libSkiaSharp` vào trong `.exe`), `EnableCompressionInSingleFile=true`, `PublishReadyToRun=true`, `DebugType=none`.
- **Tuyệt đối không bật `PublishTrimmed` hoặc `PublishAot`** (WPF không hỗ trợ trimming — SDK báo `NETSDK1168`).
- Tự động kiểm tra thư mục `publish\win-x64` chỉ chứa **duy nhất 1 tệp `KtdCam.exe`**.

## 3. Tạo bộ cài 1 lần bấm bằng Velopack (tùy chọn)
```powershell
dotnet tool install -g vpk
.\scripts\pack-velopack.ps1 -Version 1.0.0
```
Nếu xưởng có chứng chỉ ký số Code Signing (`.pfx`), truyền tham số `-SignParams` để ký số `KtdCam.exe` và bộ cài nhằm tránh Windows SmartScreen / antivirus báo nhầm khi ứng dụng giải nén thư viện native vào `%TEMP%` ở lần chạy đầu tiên.

## 4. Hành vi lần chạy đầu trên máy xưởng sạch (offline)
- Chép `KtdCam.exe` (hoặc bộ cài Velopack) sang máy Windows 10/11 không mạng, không cài .NET.
- Lần khởi động đầu tiên tự giải nén native library vào `%TEMP%` (thời gian khởi động mục tiêu < 10 giây) và tự sinh 3 tệp cấu hình mặc định tại `%APPDATA%\KtdCam\`:
  - `tools.json` — bảng dao mẫu
  - `materials.json` — bảng chế độ cắt khởi điểm cho `A6061`, `Bakelite`, `FR4`, `Durostone`
  - `machine.json` — cấu hình máy Fanuc 3 trục
- **An toàn xưởng**: Trước khi chạy thật, xác nhận lại bảng dao và chế độ cắt với dao thực tế trên máy; chạy khô (dry-run) với Z-shift +50 mm, rapid override 25%, single-block cho chương trình đầu tiên.
