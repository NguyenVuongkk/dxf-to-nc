using System.Windows;
using System.Windows.Input;
using KtdCam.App.ViewModels;
using KtdCam.Core.Model;

namespace KtdCam.App;

public partial class MainWindow : Window
{
    private readonly MainViewModel _vm;

    public MainWindow()
    {
        InitializeComponent();
        _vm = MainViewModel.Create(App.Services);
        DataContext = _vm;
        _vm.ShowError = msg => MessageBox.Show(this, msg, "KTD-CAM", MessageBoxButton.OK, MessageBoxImage.Warning);
        _vm.SceneChanged += () => Viewport.SetScene(_vm.BuildScene());
        _vm.ToolPositionChanged += (p, _) => Viewport.SetToolPosition(p);
        Viewport.SelectionChanged += ids => _vm.SetSelection(ids);
        Viewport.SetScene(_vm.BuildScene());
    }

    private void IssueList_MouseDoubleClick(object sender, MouseButtonEventArgs e)
    {
        if (IssueList.SelectedItem is Issue { At: { } at }) Viewport.ZoomTo(at);
    }
}
