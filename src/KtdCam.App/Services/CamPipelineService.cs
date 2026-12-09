using System.IO;
using System.Text;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Dxf;
using KtdCam.Kernel;
using KtdCam.Kernel.Strategies;
using KtdCam.Planning;
using KtdCam.Post;
using KtdCam.Rules;
using KtdCam.Tooling;

namespace KtdCam.App.Services;

/// <summary>
/// Dịch vụ điều phối luồng CAM end-to-end thực tế (T20):
/// Mở DXF (T03 + khớp cung T02) → AutoPlanner (T04) → SetupTransform (T13) →
/// Strategies (T07–T12 trên Clipper2Kernel T06) → Linker (T14) → FanucPost + FanucValidator (T15).
/// Chặn xuất G-code khi có lỗi Severity.Error; hỗ trợ chế độ thủ công chọn hình → gán nguyên công → sinh lại.
/// </summary>
public sealed class CamPipelineService : ICamWorkflowService
{
    private readonly IDxfImporter _dxfImporter;
    private readonly IAutoPlanner _planner;
    private readonly ISetupTransform _setupTransform;
    private readonly IReadOnlyDictionary<OpKind, IToolpathStrategy> _strategies;
    private readonly ILinker _linker;
    private readonly IPostProcessor _postProcessor;
    private readonly IGcodeValidator _validator;
    private readonly MachineConfig _machine;
    private readonly RuleSet _rules;

    public CamPipelineService(
        IDxfImporter dxfImporter,
        IAutoPlanner planner,
        ISetupTransform setupTransform,
        IEnumerable<IToolpathStrategy> strategies,
        ILinker linker,
        IPostProcessor postProcessor,
        IGcodeValidator validator,
        MachineConfig machine,
        RuleSet? rules = null)
    {
        _dxfImporter = dxfImporter;
        _planner = planner;
        _setupTransform = setupTransform;
        _strategies = strategies.ToDictionary(s => s.Kind);
        _linker = linker;
        _postProcessor = postProcessor;
        _validator = validator;
        _machine = machine;
        _rules = rules ?? RuleSet.CreateDefault();
    }

    public static CamPipelineService CreateDefault(MachineConfig? machine = null, MaterialTable? materials = null, RuleSet? rules = null)
    {
        var mach = machine ?? DefaultToolingData.CreateDefaultMachineConfig();
        var mats = materials ?? DefaultToolingData.CreateDefaultMaterialTable();
        var kernel = new Clipper2Kernel(mach.MaxArcRadius);
        var contour = new ContourStrategy(kernel);

        IToolpathStrategy[] strategies =
        [
            new FacingStrategy(),
            contour,
            new PocketOffsetStrategy(kernel),
            new PocketZigzagStrategy(kernel),
            new DrillStrategy(),
            new HelixBoreStrategy(),
            new ChamferStrategy(kernel, contour),
        ];

        var dxfImporter = new NetDxfImporter((pts, tol, layer) =>
            ArcFitter.FitArcs(pts, tol, mach.MaxArcRadius, isClosed: false, layer: layer));

        return new CamPipelineService(
            dxfImporter,
            new KtdAutoPlanner(mats, mach),
            new SetupTransform(),
            strategies,
            new Linker(),
            new FanucPost(),
            new FanucValidator(),
            mach,
            rules);
    }

    public Task<WorkflowAutoPlanResult> AutoProgramAsync(
        JobInput input,
        ToolLibrary tools,
        CancellationToken ct)
    {
        return Task.Run(() =>
        {
            ct.ThrowIfCancellationRequested();

            if (string.IsNullOrWhiteSpace(input.DxfPath) || !File.Exists(input.DxfPath))
            {
                var err = new Issue(Severity.Error, "DXF_NOT_SELECTED",
                    "Chưa chọn tệp DXF hợp lệ để lập trình tự động.", SourceId: input.DxfPath);
                var emptyJob = new CamJob(input, new PartFrame(default, default, null, null), [], [], [], [], [err]);
                return new WorkflowAutoPlanResult(emptyJob, []);
            }

            var dxf = _dxfImporter.Import(input.DxfPath, NetDxfImporter.CreateDefaultOptions());
            ct.ThrowIfCancellationRequested();

            var job = _planner.Plan(dxf, input, tools, _rules);
            ct.ThrowIfCancellationRequested();

            return RegenerateToolpaths(job, tools, ct);
        }, ct);
    }

    /// <summary>
    /// Sinh lại đường chạy dao cho toàn bộ CamJob (dùng cho cả tự động lẫn chế độ thủ công sau khi sửa/thêm nguyên công).
    /// </summary>
    public WorkflowAutoPlanResult RegenerateToolpaths(CamJob job, ToolLibrary tools, CancellationToken ct = default)
    {
        var allIssues = new List<Issue>(job.Issues);
        var allOptimizedPaths = new List<Toolpath>();

        foreach (var setup in job.Setups)
        {
            ct.ThrowIfCancellationRequested();

            // Biến đổi hình học sang tọa độ setup (setup space) TRƯỚC khi sinh đường chạy dao
            var setupContours = job.Geometry
                .Select(c => _setupTransform.ToSetup(c, setup, job.Frame))
                .ToList();
            var setupCircles = job.Circles
                .Select(c => _setupTransform.ToSetup(c, setup, job.Frame))
                .ToList();

            var setupOps = job.Operations
                .Where(o => o.Enabled && string.Equals(o.SetupId, setup.Id, StringComparison.Ordinal))
                .ToList();

            var rawSetupPaths = new List<Toolpath>(setupOps.Count);
            foreach (var op in setupOps)
            {
                ct.ThrowIfCancellationRequested();

                var tool = tools.FindByNumber(op.ToolNumber);
                if (tool is null)
                {
                    allIssues.Add(new Issue(Severity.Error, "TOOL_NOT_FOUND",
                        $"Không tìm thấy dao T{op.ToolNumber} trong thư viện cho nguyên công '{op.Name}'.",
                        SourceId: op.Id));
                    continue;
                }

                if (!_strategies.TryGetValue(op.Kind, out var strategy))
                {
                    allIssues.Add(new Issue(Severity.Error, "STRATEGY_MISSING",
                        $"Chưa đăng ký chiến lược gia công cho loại nguyên công {op.Kind}.",
                        SourceId: op.Id));
                    continue;
                }

                var stratResult = strategy.Generate(new StrategyInput(op, tool, setup, setupContours, setupCircles, _machine));
                allIssues.AddRange(stratResult.Issues);

                if (stratResult.Path.Items.Count > 0)
                {
                    rawSetupPaths.Add(stratResult.Path);
                }
            }

            // Tối ưu thứ tự nguyên công và kiểm soát an toàn Rapid Z
            IReadOnlyList<Toolpath> optimized = _linker is Linker concreteLinker
                ? concreteLinker.OptimizeWithMetadata(rawSetupPaths, setupOps, tools, _machine)
                : _linker.Optimize(rawSetupPaths, _machine);

            allOptimizedPaths.AddRange(optimized);
        }

        var updatedJob = job with { Issues = allIssues };
        return new WorkflowAutoPlanResult(updatedJob, allOptimizedPaths);
    }

    public Task<WorkflowExportResult> ExportGcodeAsync(
        CamJob job,
        IReadOnlyList<Toolpath> toolpaths,
        ToolLibrary tools,
        MachineConfig machine,
        string outputDirectory,
        CancellationToken ct)
    {
        return Task.Run(() =>
        {
            ct.ThrowIfCancellationRequested();
            var issues = new List<Issue>();

            // Chặn xuất G-code khi còn bất kỳ lỗi Severity.Error nào
            if (job.Issues.Any(i => i.Severity == Severity.Error))
            {
                issues.Add(new Issue(Severity.Error, "EXPORT_BLOCKED_BY_ERRORS",
                    "Đã chặn xuất G-code vì còn lỗi nghiêm trọng (Severity.Error) trong dự án. Hãy xử lý toàn bộ lỗi trước khi xuất."));
                return new WorkflowExportResult(false, [], issues);
            }

            Directory.CreateDirectory(outputDirectory);
            var writtenFiles = new List<string>();
            int progIndex = 1;

            foreach (var setup in job.Setups)
            {
                ct.ThrowIfCancellationRequested();
                var setupPaths = toolpaths
                    .Where(p => string.Equals(p.SetupId, setup.Id, StringComparison.Ordinal))
                    .ToList();

                if (setupPaths.Count == 0)
                {
                    progIndex++;
                    continue;
                }

                string progName = $"KTD {Path.GetFileNameWithoutExtension(job.Input.DxfPath)} {setup.Name}";
                var postOpts = new PostOptions(
                    ProgramNumber: progIndex,
                    ProgramName: progName,
                    UseG43: true,
                    UseCutterComp: false,
                    Decimals: machine.Decimals > 0 ? machine.Decimals : 3,
                    FileExtension: ".nc");

                var posted = _postProcessor.Post(job, setup, setupPaths, tools, machine, postOpts);
                issues.AddRange(posted.Issues);

                var validationIssues = _validator.Validate(posted.Text, machine);
                issues.AddRange(validationIssues);

                if (posted.Issues.Any(i => i.Severity == Severity.Error) ||
                    validationIssues.Any(i => i.Severity == Severity.Error))
                {
                    issues.Add(new Issue(Severity.Error, "EXPORT_VALIDATION_FAILED",
                        $"Chương trình O{progIndex:0000} ({setup.Wcs}) không vượt qua bộ kiểm tra FanucValidator; đã hủy ghi tệp để đảm bảo an toàn máy."));
                    return new WorkflowExportResult(false, writtenFiles, issues);
                }

                string fileName = $"O{progIndex:0000}_{setup.Wcs}{postOpts.FileExtension}";
                string fullPath = Path.Combine(outputDirectory, fileName);
                File.WriteAllText(fullPath, posted.Text, Encoding.ASCII);
                writtenFiles.Add(fullPath);

                progIndex++;
            }

            issues.Add(new Issue(Severity.Info, "EXPORT_SUCCESS",
                $"Đã xuất và kiểm tra hợp lệ {writtenFiles.Count} tệp G-code Fanuc tại '{outputDirectory}'."));

            return new WorkflowExportResult(true, writtenFiles, issues);
        }, ct);
    }
}
