using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.App.Services;

public sealed record WorkflowAutoPlanResult(
    CamJob Job,
    IReadOnlyList<Toolpath> Toolpaths);

public sealed record WorkflowExportResult(
    bool Succeeded,
    IReadOnlyList<string> OutputFiles,
    IReadOnlyList<Issue> Issues);

/// <summary>
/// Dịch vụ điều phối luồng CAM dùng cho UI MVVM (T17 dùng bản Fake; T20 sẽ nối vào pipeline thật qua DI).
/// </summary>
public interface ICamWorkflowService
{
    Task<WorkflowAutoPlanResult> AutoProgramAsync(
        JobInput input,
        ToolLibrary tools,
        CancellationToken ct);

    Task<WorkflowExportResult> ExportGcodeAsync(
        CamJob job,
        IReadOnlyList<Toolpath> toolpaths,
        ToolLibrary tools,
        MachineConfig machine,
        string outputDirectory,
        CancellationToken ct);
}

/// <summary>
/// Hộp thoại chọn tệp trừu tượng hóa để MainViewModel test được không cần UI WPF.
/// </summary>
public interface IFileDialogService
{
    string? PickOpenDxfFile();

    string? PickExportFolder();
}
