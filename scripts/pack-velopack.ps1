<#
.SYNOPSIS
    Tạo bộ cài Windows 1-click bằng Velopack (vpk pack) từ thư mục đã publish (T22).
.NOTES
    Yêu cầu cài công cụ: dotnet tool install -g vpk
    Nếu có chứng chỉ ký số (.pfx), truyền -SignParams để giảm cảnh báo nhầm từ antivirus.
#>
[CmdletBinding()]
param(
    [string]$Version = "1.0.0",
    [string]$PublishDir = ".\publish\win-x64",
    [string]$ReleaseDir = ".\publish\releases",
    [string]$SignParams = ""
)

$ErrorActionPreference = "Stop"
$RepoRoot = Resolve-Path (Join-Path $PSScriptRoot "..")
$FullPub = if ([System.IO.Path]::IsPathRooted($PublishDir)) { $PublishDir } else { Join-Path $RepoRoot $PublishDir }
$FullRel = if ([System.IO.Path]::IsPathRooted($ReleaseDir)) { $ReleaseDir } else { Join-Path $RepoRoot $ReleaseDir }

if (-not (Test-Path $FullPub)) {
    & (Join-Path $PSScriptRoot "publish.ps1") -OutputDir $FullPub
}

if (-not (Get-Command vpk -ErrorAction SilentlyContinue)) {
    throw "Chưa cài công cụ Velopack CLI (vpk). Hãy chạy: dotnet tool install -g vpk"
}

$argsList = @(
    "pack",
    "--packId", "KtdCam",
    "--packVersion", $Version,
    "--packDir", $FullPub,
    "--mainExe", "KtdCam.exe",
    "--outputDir", $FullRel,
    "--packTitle", "KTD-CAM 2.5D"
)

if (-not [string]::IsNullOrWhiteSpace($SignParams)) {
    $argsList += @("--signParams", $SignParams)
}

Write-Host "==> Đang đóng gói bộ cài Velopack v$Version..." -ForegroundColor Cyan
& vpk @argsList
if ($LASTEXITCODE -ne 0) {
    throw "vpk pack thất bại với mã lỗi $LASTEXITCODE"
}

Write-Host "==> Đã tạo bộ cài Velopack tại: $FullRel" -ForegroundColor Green
