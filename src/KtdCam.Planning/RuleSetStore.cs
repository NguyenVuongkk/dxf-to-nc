using KtdCam.Core.Model;

namespace KtdCam.Planning;

/// <summary>
/// Lưu/đọc <see cref="RuleSet"/> ở <c>%APPDATA%\KtdCam\rules.json</c> (đường dẫn truyền được để test). Thiếu file → mặc định (không lỗi);
/// JSON hỏng hoặc giá trị vô lý → mặc định kèm Issue Error tiếng Việt; ghi file qua tệp tạm rồi thay thế để không để lại file nửa chừng.
/// </summary>
public sealed class RuleSetStore(string? filePath = null)
{
    public static string DefaultPath => Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), "KtdCam", "rules.json");

    public string FilePath { get; } = filePath ?? DefaultPath;

    public RuleSet Load(List<Issue>? issues = null)
    {
        if (!File.Exists(FilePath)) return RuleSet.Default;
        string json;
        try { json = File.ReadAllText(FilePath); }
        catch (IOException ex)
        {
            issues?.Add(new Issue(Severity.Error, "RULESET_READ", $"Không đọc được {FilePath}: {ex.Message}"));
            return RuleSet.Default;
        }
        catch (UnauthorizedAccessException ex)
        {
            issues?.Add(new Issue(Severity.Error, "RULESET_READ", $"Không có quyền đọc {FilePath}: {ex.Message}"));
            return RuleSet.Default;
        }
        var local = new List<Issue>();
        var rules = RuleSetJson.Parse(json, local);
        if (local.Count == 0) local.AddRange(Validate(rules));
        if (local.Count > 0)
        {
            issues?.AddRange(local);
            return RuleSet.Default;
        }
        return rules;
    }

    /// <summary>Ghi RuleSet (đã kiểm hợp lệ). Ném <see cref="ArgumentException"/> nếu giá trị vô lý.</summary>
    public void Save(RuleSet rules)
    {
        var bad = Validate(rules);
        if (bad.Count > 0) throw new ArgumentException("RuleSet không hợp lệ: " + string.Join("; ", bad.Select(i => i.MessageVi)), nameof(rules));
        string dir = Path.GetDirectoryName(Path.GetFullPath(FilePath))!;
        Directory.CreateDirectory(dir);
        string tmp = FilePath + ".tmp";
        File.WriteAllText(tmp, RuleSetJson.ToJson(rules));
        File.Move(tmp, FilePath, overwrite: true);
    }

    public static IReadOnlyList<Issue> Validate(RuleSet r)
    {
        var l = new List<Issue>();
        void Bad(string field, string why) => l.Add(new Issue(Severity.Error, "RULESET_INVALID", $"RuleSet.{field}: {why}."));
        if (r.StandardDepths == null || r.StandardDepths.Count == 0) Bad(nameof(r.StandardDepths), "danh sách độ sâu chuẩn rỗng");
        else if (r.StandardDepths.Any(d => !(d > 0))) Bad(nameof(r.StandardDepths), "mọi độ sâu phải > 0");
        if (r.OvercutZ < 0) Bad(nameof(r.OvercutZ), "phải ≥ 0");
        if (r.OutlineSkin < 0) Bad(nameof(r.OutlineSkin), "phải ≥ 0");
        if (r.OutlineTabCount < 0) Bad(nameof(r.OutlineTabCount), "phải ≥ 0");
        if (r.DrillMatchTol < 0) Bad(nameof(r.DrillMatchTol), "phải ≥ 0");
        if (!(r.PocketStepoverPct > 0 && r.PocketStepoverPct <= 100)) Bad(nameof(r.PocketStepoverPct), "phải trong (0, 100]");
        if (!(r.WidthFactor > 0 && r.WidthFactor <= 1)) Bad(nameof(r.WidthFactor), "phải trong (0, 1]");
        if (!(r.OutlineMaxDia > 0)) Bad(nameof(r.OutlineMaxDia), "phải > 0");
        if (r.FaceAllowance < 0) Bad(nameof(r.FaceAllowance), "phải ≥ 0");
        if (!(r.Rpm > 0)) Bad(nameof(r.Rpm), "phải > 0");
        if (!(r.FeedXY > 0)) Bad(nameof(r.FeedXY), "phải > 0");
        if (!(r.FeedZ > 0)) Bad(nameof(r.FeedZ), "phải > 0");
        if (!(r.RetractZ > 0)) Bad(nameof(r.RetractZ), "phải > 0");
        if (!(r.ClearanceZ > r.RetractZ)) Bad(nameof(r.ClearanceZ), "phải lớn hơn RetractZ");
        if (!(r.StepDownPerDia > 0)) Bad(nameof(r.StepDownPerDia), "phải > 0");
        if (r.FpcStockXY < 0 || r.FpcStockZ < 0) Bad("FpcStock", "dư lượng FPC phải ≥ 0");
        if (!(r.TabWidth > 0) || !(r.TabHeight > 0)) Bad("Tab", "bề rộng/chiều cao tab phải > 0");
        if (r.LocatingTol < 0) Bad(nameof(r.LocatingTol), "phải ≥ 0");
        return l;
    }
}
