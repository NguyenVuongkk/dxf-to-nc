using System.Collections.ObjectModel;
using CommunityToolkit.Mvvm.ComponentModel;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.App.ViewModels;

public sealed partial class SetupNodeViewModel : ObservableObject
{
    public Setup Setup { get; }

    public string Title => $"{Setup.Name} [{Setup.Wcs}]";

    public ObservableCollection<OperationNodeViewModel> Operations { get; } = [];

    public SetupNodeViewModel(Setup setup)
    {
        Setup = setup;
    }
}

public sealed partial class OperationNodeViewModel : ObservableObject
{
    [ObservableProperty]
    private Operation _model;

    [ObservableProperty]
    private bool _isEnabled;

    public OperationNodeViewModel(Operation model)
    {
        _model = model;
        _isEnabled = model.Enabled;
    }

    public string DisplayTitle => $"{Model.Name} (T{Model.ToolNumber} · {Model.Kind})";

    partial void OnIsEnabledChanged(bool value)
    {
        Model = Model with { Enabled = value };
    }

    partial void OnModelChanged(Operation value)
    {
        OnPropertyChanged(nameof(DisplayTitle));
    }
}

public sealed partial class ToolItemViewModel : ObservableObject
{
    public Tool Model { get; }

    public ToolItemViewModel(Tool model)
    {
        Model = model;
    }

    public string DisplayTitle => $"T{Model.Number:00} — {Model.Name} (Ø{Model.Diameter:0.##}, Z{Model.Flutes})";
}

public sealed partial class IssueItemViewModel : ObservableObject
{
    public Issue Model { get; }

    public IssueItemViewModel(Issue model)
    {
        Model = model;
    }

    public Severity Severity => Model.Severity;

    public string SeverityLabel => Model.Severity switch
    {
        Severity.Error => "LỖI",
        Severity.Warning => "CẢNH BÁO",
        _ => "THÔNG TIN",
    };

    public string Code => Model.Code;

    public string MessageVi => Model.MessageVi;

    public Point2D? Coordinate => Model.At;

    public string CoordinateText => Model.At is { } p ? $"({p.X:0.##}, {p.Y:0.##})" : "—";
}
