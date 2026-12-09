using System.Security.Cryptography;

namespace KtdCam.ProjectIO;

/// <summary>
/// Tính mã băm SHA-256 của tệp DXF gốc để phát hiện thay đổi bản vẽ khi mở lại dự án .ktdcam.
/// </summary>
public static class DxfHasher
{
    public static string ComputeFileSha256(string filePath)
    {
        if (string.IsNullOrWhiteSpace(filePath) || !File.Exists(filePath))
        {
            return string.Empty;
        }

        using var stream = File.OpenRead(filePath);
        byte[] hash = SHA256.HashData(stream);
        return Convert.ToHexString(hash);
    }
}
