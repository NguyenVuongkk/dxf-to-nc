using System.Security.Cryptography;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.Dxf;
using KtdCam.Planning;
using KtdCam.Sim;

namespace KtdCam.Pipeline;

/// <summary>
/// Phiên làm việc (T20, không phụ thuộc WPF để test được): giữ CamJob hiện tại, mở DXF lập trình tự động, Undo/Redo,
/// gán nguyên công thủ công từ hình đang chọn, sinh lại toolpath + G-code (<see cref="RegenerateToolpaths"/>), dựng backplot, lưu/mở .ktdcam.
/// </summary>
public sealed class CamSession(
    CamPipeline pipeline,
    IProjectStore store,
    ISimulator simulator,
    ToolLibrary tools,
    MachineConfig machine,
    IDxfImporter? importer = null)
{
    private readonly UndoRedoHistory<CamJob> _history = new();
    private readonly IDxfImporter _importer = importer ?? new NetDxfImporter();

    public CamJob? Job { get; private set; }
    public ToolLibrary Tools { get; private set; } = tools;
    public MachineConfig Machine { get; } = machine;
    public PipelineResult? Result { get; private set; }
    public IReadOnlyList<SimSample> Samples { get; private set; } = Array.Empty<SimSample>();
    public string DxfHash { get; set; } = "";
    public string? FilePath { get; private set; }

    public bool CanUndo => _history.CanUndo;
    public bool CanRedo => _history.CanRedo;

    /// <summary>Có thay đổi job/toolpath (UI vẽ lại viewport, danh sách nguyên công…).</summary>
    public event Action? Changed;

    public void SetJob(CamJob job)
    {
        _history.Clear();
        Job = job;
        RegenerateToolpaths();
    }

    /// <summary>Mở bản vẽ DXF (T03), tự động lập trình (T04) và sinh toàn bộ toolpath + G-code (T20).</summary>
    public PipelineResult OpenDxf(string dxfPath, JobInput? input = null, RuleSet? rules = null)
    {
        var dxf = _importer.Import(dxfPath, NetDxfImporter.CreateDefaultOptions());
        var jobInput = input ?? new JobInput(dxfPath, 1, "A6061", 0, 5, OriginMode.LowerLeftOf91, FlipAxis.AboutX);
        var activeRules = rules ?? new RuleSetStore().Load();
        var job = pipeline.Plan(dxf, jobInput, Tools, activeRules);

        using (var fs = File.OpenRead(dxfPath))
        {
            DxfHash = Convert.ToHexString(SHA256.HashData(fs));
        }

        FilePath = null;
        _history.Clear();
        Job = job;
        return RegenerateToolpaths();
    }

    /// <summary>Gán nguyên công thủ công cho các hình đã chọn trên viewport rồi sinh lại toolpath.</summary>
    public PipelineResult AssignManual(IReadOnlyList<string> geometryIds, OpKind kind, int toolNumber, string setupId,
        CutParams cut, StrategyParams prm, string? name = null)
    {
        if (Job == null) throw new InvalidOperationException("Chưa có job.");
        if (geometryIds.Count == 0) throw new ArgumentException("Chưa chọn hình nào trên viewport.", nameof(geometryIds));
        var next = ManualPlanner.Assign(Job, geometryIds, kind, toolNumber, setupId, cut, prm, name);
        _history.Push(Job);
        Job = next;
        return RegenerateToolpaths();
    }

    public PipelineResult RemoveOperation(string operationId)
    {
        if (Job == null) throw new InvalidOperationException("Chưa có job.");
        _history.Push(Job);
        Job = ManualPlanner.Remove(Job, operationId);
        return RegenerateToolpaths();
    }

    public PipelineResult RegenerateToolpaths()
    {
        if (Job == null) throw new InvalidOperationException("Chưa có job.");
        Result = pipeline.Generate(Job, Tools, Machine);
        Samples = Result.Toolpaths.Count == 0 ? Array.Empty<SimSample>() : simulator.Build(Result.Toolpaths, Machine);
        Changed?.Invoke();
        return Result;
    }

    public bool Undo()
    {
        if (!CanUndo || Job == null) return false;
        Job = _history.Undo(Job);
        RegenerateToolpaths();
        return true;
    }

    public bool Redo()
    {
        if (!CanRedo || Job == null) return false;
        Job = _history.Redo(Job);
        RegenerateToolpaths();
        return true;
    }

    /// <summary>Toolpath của một setup (mặt trước G54 / mặt sau G55) cho viewport.</summary>
    public IReadOnlyList<Toolpath> PathsOf(string setupId) => Result?.Toolpaths.Where(p => p.SetupId == setupId).ToList() ?? new List<Toolpath>();

    /// <summary>Backplot của một setup: mẫu mô phỏng riêng cho setup đó.</summary>
    public IReadOnlyList<SimSample> SamplesOf(string setupId)
    {
        var p = PathsOf(setupId);
        return p.Count == 0 ? Array.Empty<SimSample>() : simulator.Build(p, Machine);
    }

    public void Save(string path)
    {
        if (Job == null) throw new InvalidOperationException("Chưa có job để lưu.");
        store.Save(path, new CamProject(JsonSchemaVersion, Job.Input, Job, Tools, DxfHash));
        FilePath = path;
    }

    public void Open(string path)
    {
        var p = store.Load(path);
        if (p.Job == null) throw new InvalidDataException("Tệp dự án không chứa job (chưa lập trình).");
        Tools = p.Tools;
        DxfHash = p.DxfHash;
        FilePath = path;
        SetJob(p.Job);
    }

    private const int JsonSchemaVersion = 1;
}
