using System.Text.Json;
using KtdCam.Core.Model;

namespace KtdCam.Planning;

/// <summary>Đọc/ghi RuleSet dạng JSON (thiếu trường → dùng mặc định).</summary>
public static class RuleSetJson
{
    private static readonly JsonSerializerOptions Opt = new() { WriteIndented = true, PropertyNameCaseInsensitive = true };

    public static string ToJson(RuleSet r) => JsonSerializer.Serialize(r, Opt);

    public static RuleSet Parse(string json, List<Issue>? issues = null)
    {
        try { return JsonSerializer.Deserialize<RuleSet>(json, Opt) ?? RuleSet.Default; }
        catch (JsonException ex)
        {
            issues?.Add(new Issue(Severity.Error, "RULESET_JSON", $"RuleSet JSON hỏng tại dòng {(ex.LineNumber ?? 0) + 1}: {ex.Message}"));
            return RuleSet.Default;
        }
    }
}
