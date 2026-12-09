using System.Collections.ObjectModel;
using System.IO;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using KtdCam.App.Services;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;
using KtdCam.ProjectIO;
using KtdCam.Sim;
using KtdCam.Tooling;

namespace KtdCam.App.ViewModels;

/// <summary>
/// ViewModel chính của ứng dụng KTD-CAM 2.5D (T17): quản lý thanh công cụ, cây Setup/Nguyên công,
/// thư viện dao, PropertyPanel, danh sách Issue bấm-để-zoom, thao tác async có nút Hủy, và ước tính thời gian.
/// </summary>
public sealed partial class MainViewModel : ObservableObject
{
    private readonly ICamWorkflowService _workflow;
    private readonly IFileDialogService _fileDialog;
    private readonly Simulator _simulator;

    private CamJob? _currentJob;
    private IReadOnlyList<Toolpath> _currentToolpaths = [];
    private ToolLibrary _toolLibrary;
    private MachineConfig _machineConfig;

    public UndoStack UndoStack { get; } = new(maxCapacity: 100);

    public ObservableCollection<SetupNodeViewModel> Setups { get; } = [];
    public ObservableCollection<ToolItemViewModel> Tools { get; } = [];
    public ObservableCollection<IssueItemViewModel> Issues { get; } = [];
    public ObservableCollection<string> AvailableMaterials { get; } = ["A6061", "Bakelite", "FR4", "Durostone"];

    [ObservableProperty] private string _dxfPath = string.Empty;
    [ObservableProperty] private int _quantity = 1;
    [ObservableProperty] private string _selectedMaterialId = "A6061";
    [ObservableProperty] private double _partThickness = 5.0;
    [ObservableProperty] private double _stockMarginXY = 5.0;
    [ObservableProperty] private OriginMode _originMode = OriginMode.LowerLeftOf91;
    [ObservableProperty] private FlipAxis _flipAxis = FlipAxis.AboutX;

    [ObservableProperty] private OperationNodeViewModel? _selectedOperation;
    [ObservableProperty] private OperationInspectorViewModel? _inspector;
    [ObservableProperty] private IssueItemViewModel? _selectedIssue;

    [ObservableProperty] private bool _isBusy;
    [ObservableProperty] private string _statusMessage = "Sẵn sàng. Hãy mở tệp DXF hoặc bấm Tự động lập trình.";
    [ObservableProperty] private string _estimatedTimeText = "00:00";
    [ObservableProperty] private string _estimatedCostText = "0 đ";

    public event EventHandler<Point2D>? ZoomToCoordinateRequested;

    public MainViewModel(
        ICamWorkflowService workflow,
        IFileDialogService fileDialog,
        ToolLibrary? initialTools = null,
        MachineConfig? initialMachine = null,
        Simulator? simulator = null)
    {
        _workflow = workflow ?? throw new ArgumentNullException(nameof(workflow));
        _fileDialog = fileDialog ?? throw new ArgumentNullException(nameof(fileDialog));
        _toolLibrary = initialTools ?? DefaultToolingData.CreateDefaultToolLibrary();
        _machineConfig = initialMachine ?? DefaultToolingData.CreateDefaultMachineConfig();
        _simulator = simulator ?? new Simulator();

        RefreshToolList();
    }

    public CamJob? CurrentJob => _currentJob;

    public IReadOnlyList<Toolpath> CurrentToolpaths => _currentToolpaths;

    partial void OnSelectedOperationChanged(OperationNodeViewModel? value)
    {
        Inspector = value is not null ? new OperationInspectorViewModel(value) : null;
    }

    partial void OnSelectedIssueChanged(IssueItemViewModel? value)
    {
        if (value?.Coordinate is { } pt)
        {
            ZoomToCoordinateRequested?.Invoke(this, pt);
        }
    }

    partial void OnQuantityChanged(int value)
    {
        UpdateTimeEstimate();
    }

    [RelayCommand]
    private void OpenDxf()
    {
        string? picked = _fileDialog.PickOpenDxfFile();
        if (!string.IsNullOrWhiteSpace(picked))
        {
            DxfPath = picked;
            StatusMessage = $"Đã chọn bản vẽ: {Path.GetFileName(picked)}";
        }
    }

    [RelayCommand(IncludeCancelCommand = true)]
    private async Task AutoProgramAsync(CancellationToken ct)
    {
        IsBusy = true;
        StatusMessage = "Đang phân tích DXF và lập trình tự động 2 mặt...";
        try
        {
            var input = new JobInput(
                DxfPath,
                Math.Max(1, Quantity),
                SelectedMaterialId,
                PartThickness,
                StockMarginXY,
                OriginMode,
                FlipAxis);

            var result = await _workflow.AutoProgramAsync(input, _toolLibrary, ct);
            ApplyJobResult(result);
            StatusMessage = $"Hoàn tất lập trình tự động: {Setups.Count} gá, {result.Job.Operations.Count} nguyên công.";
        }
        catch (OperationCanceledException)
        {
            StatusMessage = "Đã hủy thao tác lập trình tự động.";
        }
        finally
        {
            IsBusy = false;
        }
    }

    [RelayCommand(IncludeCancelCommand = true)]
    private async Task ExportGcodeAsync(CancellationToken ct)
    {
        if (_currentJob is null)
        {
            StatusMessage = "Chưa có dữ liệu lập trình để xuất G-code.";
            return;
        }

        string? outDir = _fileDialog.PickExportFolder();
        if (string.IsNullOrWhiteSpace(outDir))
        {
            return;
        }

        IsBusy = true;
        StatusMessage = "Đang xuất chương trình G-code Fanuc...";
        try
        {
            var res = await _workflow.ExportGcodeAsync(_currentJob, _currentToolpaths, _toolLibrary, _machineConfig, outDir, ct);
            foreach (var issue in res.Issues)
            {
                Issues.Add(new IssueItemViewModel(issue));
            }

            StatusMessage = res.Succeeded
                ? $"Xuất G-code thành công ({res.OutputFiles.Count} tệp)."
                : "Xuất G-code bị chặn do có lỗi cần xử lý.";
        }
        catch (OperationCanceledException)
        {
            StatusMessage = "Đã hủy thao tác xuất G-code.";
        }
        finally
        {
            IsBusy = false;
        }
    }

    [RelayCommand]
    private void CancelRunningOperation()
    {
        if (AutoProgramCommand.IsRunning)
        {
            AutoProgramCancelCommand.Execute(null);
        }

        if (ExportGcodeCommand.IsRunning)
        {
            ExportGcodeCancelCommand.Execute(null);
        }
    }

    [RelayCommand]
    private void ApplyInspectorChanges()
    {
        if (Inspector is null || SelectedOperation is null)
        {
            return;
        }

        var oldOp = SelectedOperation.Model;
        var newOp = Inspector.ApplyChanges();
        var targetNode = SelectedOperation;

        UndoStack.Execute(new PropertyChangeCommand<Operation>(
            $"Sửa nguyên công {newOp.Name}",
            oldOp,
            newOp,
            op =>
            {
                targetNode.Model = op;
                if (ReferenceEquals(SelectedOperation, targetNode))
                {
                    Inspector = new OperationInspectorViewModel(targetNode);
                }
            }));

        StatusMessage = $"Đã cập nhật thông số nguyên công '{newOp.Name}'.";
    }

    [RelayCommand]
    private void FocusIssue(IssueItemViewModel? issue)
    {
        if (issue?.Coordinate is { } pt)
        {
            SelectedIssue = issue;
            ZoomToCoordinateRequested?.Invoke(this, pt);
            StatusMessage = $"Đã phóng tới vị trí ({pt.X:0.##}, {pt.Y:0.##}) — {issue.Code}.";
        }
    }

    private void ApplyJobResult(WorkflowAutoPlanResult result)
    {
        _currentJob = result.Job;
        _currentToolpaths = result.Toolpaths;

        Setups.Clear();
        foreach (var setup in result.Job.Setups)
        {
            var setupNode = new SetupNodeViewModel(setup);
            foreach (var op in result.Job.Operations.Where(o => o.SetupId == setup.Id))
            {
                setupNode.Operations.Add(new OperationNodeViewModel(op));
            }

            Setups.Add(setupNode);
        }

        Issues.Clear();
        foreach (var issue in result.Job.Issues)
        {
            Issues.Add(new IssueItemViewModel(issue));
        }

        SelectedOperation = Setups.FirstOrDefault()?.Operations.FirstOrDefault();
        UpdateTimeEstimate();
    }

    private void RefreshToolList()
    {
        Tools.Clear();
        foreach (var t in _toolLibrary.Tools)
        {
            Tools.Add(new ToolItemViewModel(t));
        }
    }

    private void UpdateTimeEstimate()
    {
        if (_currentToolpaths.Count == 0)
        {
            EstimatedTimeText = "00:00";
            EstimatedCostText = "0 đ";
            return;
        }

        var est = _simulator.EstimateProduction(_currentToolpaths, _machineConfig, Math.Max(1, Quantity));
        EstimatedTimeText = $"{est.FormattedTotal} ({Quantity} chi tiết)";
        EstimatedCostText = $"{est.EstimatedCost:N0} đ";
    }
}
