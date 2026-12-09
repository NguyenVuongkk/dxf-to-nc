using System.ComponentModel;
using System.Windows;
using KtdCam.App.Controls;
using KtdCam.App.ViewModels;
using KtdCam.Core.Geometry;

namespace KtdCam.App;

public partial class MainWindow : Window
{
    private readonly MainViewModel _viewModel;
    private readonly ViewportControl _viewport;

    public MainWindow(MainViewModel viewModel)
    {
        InitializeComponent();
        _viewModel = viewModel;
        DataContext = _viewModel;

        // Gắn ViewportControl 2D SkiaSharp (T18) vào khung ViewportHost (T17)
        _viewport = new ViewportControl();
        ViewportHost.AttachViewport(_viewport);

        _viewModel.ZoomToCoordinateRequested += OnZoomToCoordinateRequested;
        _viewModel.PropertyChanged += OnViewModelPropertyChanged;
        _viewport.SelectionChanged += OnViewportSelectionChanged;
        Closed += OnClosed;
    }

    private void OnViewModelPropertyChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (e.PropertyName == nameof(MainViewModel.StatusMessage) && _viewModel.CurrentJob is { } job)
        {
            _viewport.SetScene(job.Geometry, job.Circles, _viewModel.CurrentToolpaths);
        }
    }

    private void OnViewportSelectionChanged(object? sender, IReadOnlyCollection<string> selectedIds)
    {
        if (selectedIds.Count > 0)
        {
            _viewModel.StatusMessage = $"Đã chọn {selectedIds.Count} đối tượng trên bản vẽ: {string.Join(", ", selectedIds.Take(5))}";
        }
    }

    private void OnZoomToCoordinateRequested(object? sender, Point2D coordinate)
    {
        ViewportHost.ZoomTo(coordinate);
        _viewport.ZoomTo(coordinate);
    }

    private void SetupTreeView_SelectedItemChanged(object sender, RoutedPropertyChangedEventArgs<object> e)
    {
        if (e.NewValue is OperationNodeViewModel opNode)
        {
            _viewModel.SelectedOperation = opNode;
        }
    }

    private void OnClosed(object? sender, EventArgs e)
    {
        _viewModel.ZoomToCoordinateRequested -= OnZoomToCoordinateRequested;
        _viewModel.PropertyChanged -= OnViewModelPropertyChanged;
        _viewport.SelectionChanged -= OnViewportSelectionChanged;
        _viewport.Dispose();
        Closed -= OnClosed;
    }
}
