using CommunityToolkit.Mvvm.ComponentModel;
using KtdCam.Core.Model;

namespace KtdCam.App.ViewModels;

/// <summary>
/// ViewModel cho bảng thuộc tính (PropertyPanel) theo từng OpKind, chọn DataTemplate tương ứng trên WPF.
/// </summary>
public abstract partial class StrategyPropertiesViewModel : ObservableObject
{
    public OpKind Kind { get; }

    protected StrategyPropertiesViewModel(OpKind kind)
    {
        Kind = kind;
    }

    public abstract StrategyParams BuildParams();
}

public sealed partial class FacingPropertiesViewModel : StrategyPropertiesViewModel
{
    [ObservableProperty] private double _margin;
    [ObservableProperty] private double _stepoverPct;
    [ObservableProperty] private bool _oneWay;
    [ObservableProperty] private double _angleDeg;

    public FacingPropertiesViewModel(FacingParams p) : base(OpKind.Facing)
    {
        _margin = p.Margin;
        _stepoverPct = p.StepoverPct;
        _oneWay = p.OneWay;
        _angleDeg = p.AngleDeg;
    }

    public override StrategyParams BuildParams() => new FacingParams(Margin, StepoverPct, OneWay, AngleDeg);
}

public sealed partial class ContourPropertiesViewModel : StrategyPropertiesViewModel
{
    [ObservableProperty] private ContourSide _side;
    [ObservableProperty] private double _leadRadius;
    [ObservableProperty] private double _overcutZ;
    [ObservableProperty] private int _tabCount;
    [ObservableProperty] private double _tabWidth;
    [ObservableProperty] private double _tabHeight;
    [ObservableProperty] private bool _finishPass;

    public ContourPropertiesViewModel(ContourParams p) : base(OpKind.Contour)
    {
        _side = p.Side;
        _leadRadius = p.LeadRadius;
        _overcutZ = p.OvercutZ;
        _tabCount = p.TabCount;
        _tabWidth = p.TabWidth;
        _tabHeight = p.TabHeight;
        _finishPass = p.FinishPass;
    }

    public override StrategyParams BuildParams() =>
        new ContourParams(Side, LeadRadius, OvercutZ, TabCount, TabWidth, TabHeight, FinishPass);
}

public sealed partial class PocketPropertiesViewModel : StrategyPropertiesViewModel
{
    [ObservableProperty] private double _stepoverPct;
    [ObservableProperty] private double _zigAngleDeg;
    [ObservableProperty] private EntryMode _entry;
    [ObservableProperty] private double _rampAngleDeg;
    [ObservableProperty] private double _helixRadius;
    [ObservableProperty] private bool _finishWall;

    public PocketPropertiesViewModel(OpKind kind, PocketParams p) : base(kind)
    {
        _stepoverPct = p.StepoverPct;
        _zigAngleDeg = p.ZigAngleDeg;
        _entry = p.Entry;
        _rampAngleDeg = p.RampAngleDeg;
        _helixRadius = p.HelixRadius;
        _finishWall = p.FinishWall;
    }

    public override StrategyParams BuildParams() =>
        new PocketParams(StepoverPct, ZigAngleDeg, Entry, RampAngleDeg, HelixRadius, FinishWall);
}

public sealed partial class DrillPropertiesViewModel : StrategyPropertiesViewModel
{
    [ObservableProperty] private DrillCycleType _cycle;
    [ObservableProperty] private double _peck;
    [ObservableProperty] private double _dwellSec;
    [ObservableProperty] private double _minDia;
    [ObservableProperty] private double _maxDia;
    [ObservableProperty] private bool _helixIfNoDrill;

    public DrillPropertiesViewModel(OpKind kind, DrillParams p) : base(kind)
    {
        _cycle = p.Cycle;
        _peck = p.Peck;
        _dwellSec = p.DwellSec;
        _minDia = p.MinDia;
        _maxDia = p.MaxDia;
        _helixIfNoDrill = p.HelixIfNoDrill;
    }

    public override StrategyParams BuildParams() =>
        new DrillParams(Cycle, Peck, DwellSec, MinDia, MaxDia, HelixIfNoDrill);
}

public sealed partial class ChamferPropertiesViewModel : StrategyPropertiesViewModel
{
    [ObservableProperty] private double _size;
    [ObservableProperty] private double _tipOffset;

    public ChamferPropertiesViewModel(ChamferParams p) : base(OpKind.Chamfer)
    {
        _size = p.Size;
        _tipOffset = p.TipOffset;
    }

    public override StrategyParams BuildParams() => new ChamferParams(Size, TipOffset);
}

public sealed partial class OperationInspectorViewModel : ObservableObject
{
    private readonly OperationNodeViewModel _node;

    [ObservableProperty] private string _operationName;
    [ObservableProperty] private int _toolNumber;
    [ObservableProperty] private double _depth;
    [ObservableProperty] private double _stepDown;
    [ObservableProperty] private double _stockXY;
    [ObservableProperty] private double _stockZ;
    [ObservableProperty] private double _feedXY;
    [ObservableProperty] private double _feedZ;
    [ObservableProperty] private double _rpm;
    [ObservableProperty] private double _retractZ;
    [ObservableProperty] private double _clearanceZ;
    [ObservableProperty] private CutDirection _cutDirection;

    public StrategyPropertiesViewModel Strategy { get; }

    public OpKind Kind => _node.Model.Kind;

    public OperationInspectorViewModel(OperationNodeViewModel node)
    {
        _node = node;
        var op = node.Model;
        _operationName = op.Name;
        _toolNumber = op.ToolNumber;
        _depth = op.Cut.Depth;
        _stepDown = op.Cut.StepDown;
        _stockXY = op.Cut.StockXY;
        _stockZ = op.Cut.StockZ;
        _feedXY = op.Cut.FeedXY;
        _feedZ = op.Cut.FeedZ;
        _rpm = op.Cut.Rpm;
        _retractZ = op.Cut.RetractZ;
        _clearanceZ = op.Cut.ClearanceZ;
        _cutDirection = op.Cut.Dir;

        Strategy = op.Params switch
        {
            FacingParams fp => new FacingPropertiesViewModel(fp),
            ContourParams cp => new ContourPropertiesViewModel(cp),
            PocketParams pp => new PocketPropertiesViewModel(op.Kind, pp),
            DrillParams dp => new DrillPropertiesViewModel(op.Kind, dp),
            ChamferParams ch => new ChamferPropertiesViewModel(ch),
            _ => new ContourPropertiesViewModel(new ContourParams(ContourSide.Outside, 2, 0, 0, 0, 0, false)),
        };
    }

    public Operation ApplyChanges()
    {
        var updatedCut = new CutParams(
            Depth, StepDown, StockXY, StockZ, FeedXY, FeedZ, Rpm, ClearanceZ, RetractZ, CutDirection);
        var updated = _node.Model with
        {
            Name = OperationName,
            ToolNumber = ToolNumber,
            Cut = updatedCut,
            Params = Strategy.BuildParams(),
        };
        _node.Model = updated;
        return updated;
    }
}
