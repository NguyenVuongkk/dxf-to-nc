using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Planning;
using KtdCam.Post;

namespace KtdCam.Pipeline;

public sealed record NcProgram(string SetupId, int ProgramNumber, string FileName, string Text);

public sealed record PipelineResult(IReadOnlyList<NcProgram> Programs, IReadOnlyList<Toolpath> Toolpaths, double? EstimatedSeconds,
    IReadOnlyList<Issue> Issues)
{
    /// <summary>Chặn xuất G-code khi còn Issue Error hoặc chưa có chương trình nào.</summary>
    public bool CanExport => Programs.Count > 0 && Issues.All(i => i.Severity != Severity.Error);
}

/// <summary>
/// T20 – Luồng: DxfImportResult → AutoPlanner → (SetupTransform → Strategy) mỗi nguyên công → Linker → Post mỗi setup → Validator → Simulator.
/// Thiếu chiến lược cho một OpKind → Issue Error NO_STRATEGY (không đoán, và chặn xuất).
/// </summary>
public sealed class CamPipeline(IAutoPlanner planner, ISetupTransform transform, IEnumerable<IToolpathStrategy> strategies,
    IPostProcessor post, IGcodeValidator validator, ISimulator? simulator = null)
{
    private readonly Dictionary<OpKind, IToolpathStrategy> _strategies = strategies.ToDictionary(s => s.Kind);

    public CamJob Plan(DxfImportResult dxf, JobInput input, ToolLibrary tools, RuleSet rules) => planner.Plan(dxf, input, tools, rules);

    public PipelineResult Generate(CamJob job, ToolLibrary tools, MachineConfig machine, PostOptions? options = null)
    {
        var issues = new List<Issue>(job.Issues);
        var paths = new List<Toolpath>();
        var byId = job.Geometry.ToDictionary(g => g.Id);
        var circles = job.Circles.ToDictionary(c => c.Id);

        foreach (var op in job.Operations.Where(o => o.Enabled))
        {
            var setup = job.Setups.FirstOrDefault(s => s.Id == op.SetupId);
            var tool = tools.Find(op.ToolNumber);
            if (setup == null) { issues.Add(new Issue(Severity.Error, "SETUP_NOT_FOUND", $"Nguyên công {op.Name}: không có setup {op.SetupId}.", null, op.Id)); continue; }
            if (tool == null) { issues.Add(new Issue(Severity.Error, "TOOL_NOT_FOUND", $"Nguyên công {op.Name}: không có dao T{op.ToolNumber}.", null, op.Id)); continue; }
            if (!_strategies.TryGetValue(op.Kind, out var strat))
            {
                issues.Add(new Issue(Severity.Error, "NO_STRATEGY", $"Nguyên công {op.Name}: chưa có chiến lược cho {op.Kind}.", null, op.Id));
                continue;
            }
            var geo = new List<Contour>(); var cir = new List<CircleFeature>();
            foreach (var id in op.GeometryIds)
            {
                if (byId.TryGetValue(id, out var c)) geo.Add(transform.ToSetup(c, setup, job.Frame));
                else if (circles.TryGetValue(id, out var cf)) cir.Add(transform.ToSetup(cf, setup, job.Frame));
                else issues.Add(new Issue(Severity.Error, "GEOMETRY_NOT_FOUND", $"Nguyên công {op.Name}: không thấy hình '{id}'.", null, op.Id));
            }
            StrategyResult r;
            try { r = strat.Generate(new StrategyInput(op, tool, setup, geo, cir, machine)); }
            catch (InvalidOperationException ex)
            {
                issues.Add(new Issue(Severity.Error, "STRATEGY_FAILED", $"Nguyên công {op.Name}: {ex.Message}", null, op.Id));
                continue;
            }
            issues.AddRange(r.Issues);
            paths.Add(r.Path);
        }

        var linked = new Linker(LinkerContext.From(job, tools)).Optimize(paths, machine);
        issues.AddRange(Linker.CheckRapids(linked, linked.Count == 0 ? 0 : MinRetract(job)));

        var programs = new List<NcProgram>();
        int n = 0;
        foreach (var setup in job.Setups)
        {
            var mine = linked.Where(p => p.SetupId == setup.Id).ToList();
            if (mine.Count == 0) continue;
            n++;
            var o = options ?? new PostOptions(n, $"KTD {job.Frame.Max.X - job.Frame.Min.X:0.###}X{job.Frame.Max.Y - job.Frame.Min.Y:0.###}X{setup.StockThickness:0.###} {setup.Name}",
                true, false, machine.Decimals, "nc");
            if (options != null) o = options with { ProgramNumber = n, ProgramName = $"{options.ProgramName} {setup.Name}".Trim() };
            var res = post.Post(job, setup, mine, tools, machine, o);
            issues.AddRange(res.Issues);
            // Fanuc: H thật của từng dao (Tool.H = 0 → H = T) để kiểm khớp T↔H đúng với thư viện dao
            IGcodeValidator v = validator is FanucValidator
                ? new FanucValidator(tools.Tools.ToDictionary(t => t.Number, t => t.H != 0 ? t.H : t.Number))
                : validator;
            issues.AddRange(v.Validate(res.Text, machine));
            programs.Add(new NcProgram(setup.Id, o.ProgramNumber, $"O{o.ProgramNumber:0000}_{setup.Id}.{o.FileExtension.TrimStart('.')}", res.Text));
        }

        double? secs = simulator == null || linked.Count == 0 ? null : simulator.TotalTimeSec(linked, machine);
        return new PipelineResult(programs, linked, secs, Distinct(issues));
    }

    private static double MinRetract(CamJob job) =>
        job.Operations.Count == 0 ? 0 : job.Operations.Min(o => o.Cut.RetractZ);

    private static List<Issue> Distinct(List<Issue> l) => l.Distinct().ToList();
}

/// <summary>Chế độ thủ công: gán nguyên công cho hình đã chọn trong viewport (Id hình lấy từ SelectionChanged).</summary>
public static class ManualPlanner
{
    public static CamJob Assign(CamJob job, IReadOnlyList<string> geometryIds, OpKind kind, int toolNumber, string setupId,
        CutParams cut, StrategyParams prm, string? name = null)
    {
        var known = job.Geometry.Select(g => g.Id).Concat(job.Circles.Select(c => c.Id)).ToHashSet();
        var missing = geometryIds.Where(i => !known.Contains(i)).ToList();
        if (missing.Count > 0) throw new ArgumentException("Không có hình: " + string.Join(", ", missing));
        var ops = job.Operations.ToList();
        int existing = ops.FindIndex(o => o.Kind == kind && o.SetupId == setupId && o.GeometryIds.SequenceEqual(geometryIds));
        string id = existing >= 0 ? ops[existing].Id : $"OP{ops.Count + 1:00}";
        var op = new Operation(id, name ?? $"{kind} thủ công", kind, setupId, toolNumber, geometryIds, cut, prm);
        if (existing >= 0) ops[existing] = op; else ops.Add(op);
        return job with { Operations = ops };
    }

    public static CamJob Remove(CamJob job, string operationId) => job with { Operations = job.Operations.Where(o => o.Id != operationId).ToList() };
}
