using System.Text.RegularExpressions;

namespace KtdCam.Golden.Tests;

/// <summary>
/// Bộ so sánh golden-file cho chương trình G-code (.nc) của T21:
/// tự bỏ các dòng ngày giờ/metadata thay đổi theo lần chạy, và hỗ trợ cập nhật golden có chủ đích qua biến môi trường UPDATE_GOLDEN=1.
/// </summary>
public static partial class GoldenFileComparer
{
    public const string UpdateEnvVar = "UPDATE_GOLDEN";

    public sealed record ComparisonResult(bool IsMatch, string DiffSummary);

    [GeneratedRegex(@"^\(.*(DATE|TIME|GENERATED|NGAY|GIO).*\)$", RegexOptions.IgnoreCase)]
    private static partial Regex TimestampCommentRegex();

    public static IReadOnlyList<string> NormalizeGcodeLines(string gcode)
    {
        var normalized = new List<string>();
        using var reader = new StringReader(gcode ?? string.Empty);
        while (reader.ReadLine() is { } rawLine)
        {
            string trimmed = rawLine.TrimEnd();
            if (TimestampCommentRegex().IsMatch(trimmed.Trim()))
            {
                continue;
            }

            normalized.Add(trimmed);
        }

        return normalized;
    }

    public static ComparisonResult CompareOrUpdate(string goldenPath, string actualGcode)
    {
        bool shouldUpdate = string.Equals(
            Environment.GetEnvironmentVariable(UpdateEnvVar),
            "1",
            StringComparison.Ordinal);

        if (shouldUpdate)
        {
            string? dir = Path.GetDirectoryName(goldenPath);
            if (!string.IsNullOrWhiteSpace(dir))
            {
                Directory.CreateDirectory(dir);
            }

            File.WriteAllText(goldenPath, actualGcode);
            return new ComparisonResult(true, $"Đã cập nhật tệp golden: {goldenPath}");
        }

        if (!File.Exists(goldenPath))
        {
            return new ComparisonResult(false,
                $"Chưa có tệp golden '{goldenPath}'. Chạy với {UpdateEnvVar}=1 để khởi tạo golden có chủ đích.");
        }

        var expectedLines = NormalizeGcodeLines(File.ReadAllText(goldenPath));
        var actualLines = NormalizeGcodeLines(actualGcode);

        int max = Math.Max(expectedLines.Count, actualLines.Count);
        for (int i = 0; i < max; i++)
        {
            string exp = i < expectedLines.Count ? expectedLines[i] : "<EOF>";
            string act = i < actualLines.Count ? actualLines[i] : "<EOF>";
            if (!string.Equals(exp, act, StringComparison.Ordinal))
            {
                return new ComparisonResult(false,
                    $"Khác biệt tại dòng {i + 1}:\n  Kỳ vọng: {exp}\n  Thực tế: {act}");
            }
        }

        return new ComparisonResult(true, "Khớp 100% với tệp golden.");
    }
}
