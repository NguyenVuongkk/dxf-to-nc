using System.Text;
using System.Text.Encodings.Web;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Text.Json.Serialization;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Model;

namespace KtdCam.ProjectIO;

public sealed record ProjectLoadResult(CamProject? Project, IReadOnlyList<Issue> Issues)
{
    public bool IsSuccess => Project is not null && !Issues.Any(i => i.Severity == Severity.Error);
}

/// <summary>
/// Đọc/ghi tệp dự án .ktdcam (JSON UTF-8, đa hình StrategyParams bằng [JsonDerivedType]),
/// kiểm tra phiên bản schema và đối chiếu hash SHA-256 tệp DXF.
/// </summary>
public sealed class JsonProjectStore : IProjectStore
{
    public const int CurrentSchemaVersion = 1;

    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        WriteIndented = true,
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        Encoder = JavaScriptEncoder.UnsafeRelaxedJsonEscaping,
        Converters = { new JsonStringEnumConverter() },
    };

    public void Save(string path, CamProject p)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(path);
        ArgumentNullException.ThrowIfNull(p);

        string? dir = Path.GetDirectoryName(path);
        if (!string.IsNullOrWhiteSpace(dir))
        {
            Directory.CreateDirectory(dir);
        }

        var normalized = p with
        {
            SchemaVersion = CurrentSchemaVersion,
            SavedAtUtc = p.SavedAtUtc == default ? DateTimeOffset.UtcNow : p.SavedAtUtc,
        };

        string json = JsonSerializer.Serialize(normalized, JsonOptions);
        File.WriteAllText(path, json, new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
    }

    public CamProject Load(string path)
    {
        var result = LoadWithValidation(path);
        if (result.Project is null)
        {
            string msg = result.Issues.FirstOrDefault()?.MessageVi
                ?? $"Không thể đọc tệp dự án '{path}'.";
            throw new InvalidDataException(msg);
        }

        return result.Project;
    }

    public ProjectLoadResult LoadWithValidation(string path)
    {
        var issues = new List<Issue>();

        if (string.IsNullOrWhiteSpace(path) || !File.Exists(path))
        {
            issues.Add(new Issue(Severity.Error, "PROJECT_FILE_MISSING",
                $"Không tìm thấy tệp dự án: '{path}'.", SourceId: path));
            return new ProjectLoadResult(null, issues);
        }

        string json = File.ReadAllText(path, Encoding.UTF8);
        JsonNode? root;
        try
        {
            root = JsonNode.Parse(json);
        }
        catch (JsonException ex)
        {
            long line = (ex.LineNumber ?? 0) + 1;
            issues.Add(new Issue(Severity.Error, "PROJECT_JSON_SYNTAX",
                $"Tệp dự án bị lỗi cú pháp JSON tại dòng {line}: {ex.Message}", SourceId: path));
            return new ProjectLoadResult(null, issues);
        }

        if (root is not JsonObject obj)
        {
            issues.Add(new Issue(Severity.Error, "PROJECT_JSON_INVALID",
                $"Tệp dự án '{Path.GetFileName(path)}' không có cấu trúc JSON hợp lệ.", SourceId: path));
            return new ProjectLoadResult(null, issues);
        }

        int schemaVersion = ReadSchemaVersion(obj);
        if (schemaVersion > CurrentSchemaVersion)
        {
            issues.Add(new Issue(Severity.Error, "PROJECT_SCHEMA_UNSUPPORTED",
                $"Tệp dự án dùng phiên bản schema v{schemaVersion}, cao hơn phiên bản phần mềm hỗ trợ (v{CurrentSchemaVersion}). Hãy cập nhật phần mềm.",
                SourceId: path));
            return new ProjectLoadResult(null, issues);
        }

        if (schemaVersion < CurrentSchemaVersion)
        {
            if (!TryMigrateLegacySchema(obj, schemaVersion, issues, path))
            {
                return new ProjectLoadResult(null, issues);
            }

            json = obj.ToJsonString(JsonOptions);
        }

        CamProject? project;
        try
        {
            project = JsonSerializer.Deserialize<CamProject>(json, JsonOptions);
        }
        catch (Exception ex) when (ex is JsonException or NotSupportedException)
        {
            issues.Add(new Issue(Severity.Error, "PROJECT_DESERIALIZE_FAILED",
                $"Không thể giải mã dữ liệu dự án '{Path.GetFileName(path)}': {ex.Message}", SourceId: path));
            return new ProjectLoadResult(null, issues);
        }

        if (project is null)
        {
            issues.Add(new Issue(Severity.Error, "PROJECT_EMPTY",
                $"Dữ liệu dự án '{Path.GetFileName(path)}' rỗng.", SourceId: path));
            return new ProjectLoadResult(null, issues);
        }

        VerifyDxfHash(project, issues);
        return new ProjectLoadResult(project, issues);
    }

    private static int ReadSchemaVersion(JsonObject obj)
    {
        foreach (var kvp in obj)
        {
            if (string.Equals(kvp.Key, "schemaVersion", StringComparison.OrdinalIgnoreCase) &&
                kvp.Value is JsonValue val &&
                val.TryGetValue<int>(out int version))
            {
                return version;
            }
        }

        return 0;
    }

    private static bool TryMigrateLegacySchema(JsonObject obj, int fromVersion, List<Issue> issues, string path)
    {
        if (fromVersion == 0)
        {
            // Schema v0 (bản nháp trước v1): bổ sung schemaVersion = 1 và đảm bảo dxfSha256Hash tồn tại
            obj["schemaVersion"] = CurrentSchemaVersion;
            if (!obj.ContainsKey("dxfSha256Hash"))
            {
                obj["dxfSha256Hash"] = string.Empty;
            }

            issues.Add(new Issue(Severity.Info, "PROJECT_SCHEMA_MIGRATED",
                $"Đã nâng cấp tự động tệp dự án từ schema v0 lên v{CurrentSchemaVersion}.",
                SourceId: path));
            return true;
        }

        issues.Add(new Issue(Severity.Error, "PROJECT_SCHEMA_TOO_OLD",
            $"Không hỗ trợ nâng cấp tệp dự án từ phiên bản schema v{fromVersion} lên v{CurrentSchemaVersion}.",
            SourceId: path));
        return false;
    }

    private static void VerifyDxfHash(CamProject project, List<Issue> issues)
    {
        string dxfPath = project.Input.DxfPath;
        if (string.IsNullOrWhiteSpace(dxfPath))
        {
            return;
        }

        if (!File.Exists(dxfPath))
        {
            issues.Add(new Issue(Severity.Warning, "DXF_SOURCE_MISSING",
                $"Không tìm thấy tệp DXF gốc '{dxfPath}'. Dữ liệu hình học trong dự án vẫn được giữ nguyên.",
                SourceId: dxfPath));
            return;
        }

        if (string.IsNullOrWhiteSpace(project.DxfSha256Hash))
        {
            return;
        }

        string currentHash = DxfHasher.ComputeFileSha256(dxfPath);
        if (!string.Equals(currentHash, project.DxfSha256Hash, StringComparison.OrdinalIgnoreCase))
        {
            issues.Add(new Issue(Severity.Warning, "DXF_HASH_MISMATCH",
                $"Tệp DXF gốc '{Path.GetFileName(dxfPath)}' đã bị thay đổi kể từ lúc lưu dự án. Hãy kiểm tra và nạp lại bản vẽ nếu cần.",
                SourceId: dxfPath));
        }
    }
}
