<#
.SYNOPSIS
    Đóng gói KTD-CAM 2.5D thành 1 tệp KtdCam.exe độc lập (self-contained single-file, win-x64, KHÔNG trimming).
.EXAMPLE
    .\scripts\publish.ps1
    .\scripts\publish.ps1 -OutputDir ".\publish\win-x64"
#>
[CmdletBinding()]
param(
    [string]$OutputDir = ".\publish\win-x64",
    [string]$Configuration = "Release"
)

$ErrorActionPreference = "Stop"
$RepoRoot = Resolve-Path (Join-Path $PSScriptRoot "..")
$AppProj = Join-Path $RepoRoot "src\KtdCam.App\KtdCam.App.csproj"
$FullOut = if ([System.IO.Path]::IsPathRooted($OutputDir)) { $OutputDir } else { Join-Path $RepoRoot $OutputDir }

if (Test-Path $FullOut) {
    Remove-Item -Recurse -Force $FullOut
}

Write-Host "==> Đang build và publish đơn file KtdCam.exe (win-x64, SelfContained, ReadyToRun, KHÔNG PublishTrimmed)..." -ForegroundColor Cyan
dotnet publish $AppProj `
    -c $Configuration `
    -r win-x64 `
    --self-contained true `
    -p:PublishSingleFile=true `
    -p:IncludeNativeLibrariesForSelfExtract=true `
    -p:EnableCompressionInSingleFile=true `
    -p:PublishReadyToRun=true `
    -p:DebugType=none `
    -p:DebugSymbols=false `
    -o $FullOut

if ($LASTEXITCODE -ne 0) {
    throw "dotnet publish thất bại với mã lỗi $LASTEXITCODE"
}

$files = Get-ChildItem -Path $FullOut -File
Write-Host "==> Danh sách tệp trong thư mục publish ($FullOut):" -ForegroundColor Green
$files | ForEach-Object { Write-Host ("  - {0} ({1:N1} MB)" -f $_.Name, ($_.Length / 1MB)) }

$exeFiles = $files | Where-Object { $_.Extension -eq ".exe" }
if ($files.Count -ne 1 -or $exeFiles.Count -ne 1) {
    throw "Kiểm tra thất bại: thư mục publish phải chứa ĐÚNG 1 tệp .exe (hiện có $($files.Count) tệp)."
}

Write-Host "==> THÀNH CÔNG: Đã tạo đúng 1 tệp thực thi duy nhất: $($exeFiles[0].FullName)" -ForegroundColor Green
Write-Host "    Khi chạy lần đầu trên máy Windows sạch, cấu hình mặc định (tools.json, materials.json, machine.json) sẽ tự tạo tại %APPDATA%\KtdCam\" -ForegroundColor Yellow
