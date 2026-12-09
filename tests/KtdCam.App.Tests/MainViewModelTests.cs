using KtdCam.App.Services;
using KtdCam.App.ViewModels;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using Xunit;

namespace KtdCam.App.Tests;

public sealed class MainViewModelTests
{
    private sealed class StubFileDialog(string? openPath = null, string? exportDir = null) : IFileDialogService
    {
        public string? PickOpenDxfFile() => openPath;
        public string? PickExportFolder() => exportDir;
    }

    [Fact]
    public async Task AutoProgramAsync_WithFakeService_PopulatesTwoSetupsAndOperations()
    {
        var vm = new MainViewModel(
            new FakeCamWorkflowService(simulatedDelayMs: 0),
            new StubFileDialog("part.dxf", "/tmp/out"));

        vm.OpenDxfCommand.Execute(null);
        Assert.Equal("part.dxf", vm.DxfPath);

        await vm.AutoProgramCommand.ExecuteAsync(null);

        Assert.Equal(2, vm.Setups.Count);
        Assert.Equal("G54", vm.Setups[0].Setup.Wcs);
        Assert.Equal("G55", vm.Setups[1].Setup.Wcs);
        Assert.True(vm.Setups[0].Operations.Count >= 4);
        Assert.True(vm.Setups[1].Operations.Count >= 2);
        Assert.NotNull(vm.SelectedOperation);
        Assert.NotNull(vm.Inspector);
        Assert.NotEmpty(vm.Issues);
        Assert.NotEmpty(vm.Tools);
    }

    [Fact]
    public async Task SelectingOperations_SwitchesStrategyPropertyPanelByOpKind()
    {
        var vm = new MainViewModel(
            new FakeCamWorkflowService(simulatedDelayMs: 0),
            new StubFileDialog());

        await vm.AutoProgramCommand.ExecuteAsync(null);

        var allOps = vm.Setups.SelectMany(s => s.Operations).ToList();

        vm.SelectedOperation = allOps.First(o => o.Model.Kind == OpKind.Facing);
        Assert.IsType<FacingPropertiesViewModel>(vm.Inspector!.Strategy);

        vm.SelectedOperation = allOps.First(o => o.Model.Kind == OpKind.PocketOffset);
        Assert.IsType<PocketPropertiesViewModel>(vm.Inspector!.Strategy);

        vm.SelectedOperation = allOps.First(o => o.Model.Kind == OpKind.Drill);
        Assert.IsType<DrillPropertiesViewModel>(vm.Inspector!.Strategy);

        vm.SelectedOperation = allOps.First(o => o.Model.Kind == OpKind.Chamfer);
        Assert.IsType<ChamferPropertiesViewModel>(vm.Inspector!.Strategy);

        vm.SelectedOperation = allOps.First(o => o.Model.Kind == OpKind.Contour);
        Assert.IsType<ContourPropertiesViewModel>(vm.Inspector!.Strategy);
    }

    [Fact]
    public async Task SelectingIssue_RaisesZoomToCoordinateRequested()
    {
        var vm = new MainViewModel(
            new FakeCamWorkflowService(simulatedDelayMs: 0),
            new StubFileDialog());

        await vm.AutoProgramCommand.ExecuteAsync(null);

        Point2D? zoomed = null;
        vm.ZoomToCoordinateRequested += (_, pt) => zoomed = pt;

        var issueWithCoord = vm.Issues.First(i => i.Coordinate is not null);
        vm.FocusIssueCommand.Execute(issueWithCoord);

        Assert.Equal(issueWithCoord.Coordinate, zoomed);
    }

    [Fact]
    public async Task ApplyInspectorChanges_PushesUndoableCommand()
    {
        var vm = new MainViewModel(
            new FakeCamWorkflowService(simulatedDelayMs: 0),
            new StubFileDialog());

        await vm.AutoProgramCommand.ExecuteAsync(null);

        var opNode = vm.SelectedOperation!;
        double originalDepth = opNode.Model.Cut.Depth;

        vm.Inspector!.Depth = originalDepth + 1.0;
        vm.ApplyInspectorChangesCommand.Execute(null);

        Assert.Equal(originalDepth + 1.0, opNode.Model.Cut.Depth);
        Assert.True(vm.UndoStack.CanUndo);

        vm.UndoStack.Undo();
        Assert.Equal(originalDepth, opNode.Model.Cut.Depth);

        vm.UndoStack.Redo();
        Assert.Equal(originalDepth + 1.0, opNode.Model.Cut.Depth);
    }

    [Fact]
    public async Task CancelRunningOperation_CancelsLongAsyncAutoProgram()
    {
        var vm = new MainViewModel(
            new FakeCamWorkflowService(simulatedDelayMs: 3000),
            new StubFileDialog());

        var task = vm.AutoProgramCommand.ExecuteAsync(null);
        await Task.Delay(30);
        vm.CancelRunningOperationCommand.Execute(null);
        await task;

        Assert.False(vm.IsBusy);
        Assert.Contains("hủy", vm.StatusMessage, StringComparison.OrdinalIgnoreCase);
    }
}
