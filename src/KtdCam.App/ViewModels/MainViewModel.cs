using System.Collections.ObjectModel;
using System.IO;
using System.Windows.Input;
using System.Windows.Threading;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Pipeline;
using KtdCam.Planning;
using KtdCam.Sim;
using KtdCam.Viewport;

namespace KtdCam.App.ViewModels;

/// <summary>
/// T20 – ViewModel cửa sổ chính: Backplot (thanh trượt + Play/Pause), chuyển xem Mặt trước (G54) / Mặt sau (G55), Lưu/Mở .ktdcam,
/// Undo/Redo và gán nguyên công thủ công từ hình đang chọn trên Viewport. Logic nghiệp vụ nằm trong <see cref="CamSession"/> (đã test).
/// </summary>
public sealed class MainViewModel : ObservableObject
{
    public const string FrontSetup = "S1";
    public const string BackSetup = "S2";
    private const double PlaybackSpeedup = 20;       // chạy nhanh 20× so với thời gian thật

    private static readonly MachineConfig DefaultMachine = new(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);

    private readonly CamSession _session;
    private readonly SetupTransform _transform;
    private readonly DispatcherTimer _timer = new() { Interval = TimeSpan.FromMilliseconds(33) };
    private Playback _playback = new(Array.Empty<SimSample>());
    private DateTime _lastTick;

    private string _activeSetup = FrontSetup;
    private double _time;
    private bool _isPlaying;
    private string _status = "Sẵn sàng. Mở dự án .ktdcam để bắt đầu.";
    private IReadOnlyList<string> _selected = Array.Empty<string>();
    private OpKind _manualKind = OpKind.PocketOffset;
    private Tool? _manualTool;
    private double _manualDepth = 1;
    private double _manualStepDown = 1;
    private double _manualFeedXY = 800;
    private double _manualFeedZ = 300;
    private double _manualRpm = 8000;

    public MainViewModel(CamSession session, ISetupTransform transform)
    {
        _session = session;
        _transform = (SetupTransform)transform;
        _session.Changed += OnSessionChanged;
        _timer.Tick += (_, _) => Tick();

        OpenDxfCommand = new RelayCommand(OpenDxf);
        OpenCommand = new RelayCommand(Open);
        SaveCommand = new RelayCommand(Save, () => _session.Job != null);
        UndoCommand = new RelayCommand(() => { _session.Undo(); Status = "Đã hoàn tác."; }, () => _session.CanUndo);
        RedoCommand = new RelayCommand(() => { _session.Redo(); Status = "Đã làm lại."; }, () => _session.CanRedo);
        ShowFrontCommand = new RelayCommand(() => ActiveSetup = FrontSetup);
        ShowBackCommand = new RelayCommand(() => ActiveSetup = BackSetup);
        PlayPauseCommand = new RelayCommand(TogglePlay, () => _playback.Duration > 0);
        AssignCommand = new RelayCommand(AssignManual, () => _session.Job != null && Selected.Count > 0 && ManualTool != null);
        RemoveOperationCommand = new RelayCommand<Operation>(RemoveOperation);
        ExportCommand = new RelayCommand(Export, () => _session.Result?.CanExport == true);
        Tools = new ObservableCollection<Tool>(_session.Tools.Tools);
        _manualTool = Tools.FirstOrDefault();
    }

    public static MainViewModel Create(IServiceProvider sp)
    {
        var tools = sp.GetService(typeof(ToolLibrary)) as ToolLibrary
            ?? KtdCam.Tooling.DefaultToolingData.CreateDefaultToolLibrary();
        var machine = sp.GetService(typeof(MachineConfig)) as MachineConfig ?? DefaultMachine;
        var session = new CamSession(
            sp.GetService(typeof(CamPipeline)) as CamPipeline ?? throw new InvalidOperationException("Thiếu CamPipeline trong DI."),
            sp.GetService(typeof(IProjectStore)) as IProjectStore ?? throw new InvalidOperationException("Thiếu IProjectStore trong DI."),
            sp.GetService(typeof(ISimulator)) as ISimulator ?? throw new InvalidOperationException("Thiếu ISimulator trong DI."),
            tools,
            machine,
            sp.GetService(typeof(IDxfImporter)) as IDxfImporter);
        return new MainViewModel(session, sp.GetService(typeof(ISetupTransform)) as ISetupTransform ?? new SetupTransform());
    }

    // ---------------------------------------------------------------- trạng thái

    public CamSession Session => _session;
    public ObservableCollection<Tool> Tools { get; }
    public ObservableCollection<Issue> Issues { get; } = new();
    public ObservableCollection<Operation> Operations { get; } = new();
    public IReadOnlyList<OpKind> OpKinds { get; } = new[]
    {
        OpKind.PocketOffset, OpKind.PocketZigzag, OpKind.Contour, OpKind.Drill, OpKind.HelixBore, OpKind.Facing, OpKind.Chamfer,
    };

    public string ActiveSetup
    {
        get => _activeSetup;
        set
        {
            if (!SetProperty(ref _activeSetup, value)) return;
            OnPropertyChanged(nameof(ActiveSetupTitle));
            RebuildPlayback();
            SceneChanged?.Invoke();
        }
    }

    public string ActiveSetupTitle => _activeSetup == FrontSetup ? "Mặt trước (G54)" : "Mặt sau (G55)";

    public double Time
    {
        get => _time;
        set
        {
            if (!SetProperty(ref _time, Math.Clamp(value, 0, Math.Max(0, _playback.Duration)))) return;
            OnPropertyChanged(nameof(TimeLabel));
            var p = _playback.PositionAt(_time);
            ToolPositionChanged?.Invoke(_playback.Duration > 0 ? new Point2D(p.X, p.Y) : null, p.Z);
        }
    }

    public double Duration => _playback.Duration;
    public string TimeLabel => $"{TimeSpan.FromSeconds(_time):mm\\:ss} / {TimeSpan.FromSeconds(_playback.Duration):mm\\:ss}";
    public bool IsPlaying { get => _isPlaying; private set => SetProperty(ref _isPlaying, value); }
    public string Status { get => _status; set => SetProperty(ref _status, value); }
    public IReadOnlyList<string> Selected { get => _selected; private set { SetProperty(ref _selected, value); AssignCommand.NotifyCanExecuteChanged(); } }

    public OpKind ManualKind { get => _manualKind; set => SetProperty(ref _manualKind, value); }
    public Tool? ManualTool { get => _manualTool; set { SetProperty(ref _manualTool, value); AssignCommand.NotifyCanExecuteChanged(); } }
    public double ManualDepth { get => _manualDepth; set => SetProperty(ref _manualDepth, value); }
    public double ManualStepDown { get => _manualStepDown; set => SetProperty(ref _manualStepDown, value); }
    public double ManualFeedXY { get => _manualFeedXY; set => SetProperty(ref _manualFeedXY, value); }
    public double ManualFeedZ { get => _manualFeedZ; set => SetProperty(ref _manualFeedZ, value); }
    public double ManualRpm { get => _manualRpm; set => SetProperty(ref _manualRpm, value); }

    /// <summary>Viewport cần dựng lại cảnh.</summary>
    public event Action? SceneChanged;

    /// <summary>Vị trí dao backplot (null = ẩn) và Z hiện tại.</summary>
    public event Action<Point2D?, double>? ToolPositionChanged;

    /// <summary>Hộp thoại hiển thị lỗi cho người dùng (gán bởi cửa sổ).</summary>
    public Action<string>? ShowError { get; set; }

    // ---------------------------------------------------------------- lệnh

    public RelayCommand OpenDxfCommand { get; }
    public RelayCommand OpenCommand { get; }
    public RelayCommand SaveCommand { get; }
    public RelayCommand UndoCommand { get; }
    public RelayCommand RedoCommand { get; }
    public RelayCommand ShowFrontCommand { get; }
    public RelayCommand ShowBackCommand { get; }
    public RelayCommand PlayPauseCommand { get; }
    public RelayCommand AssignCommand { get; }
    public RelayCommand<Operation> RemoveOperationCommand { get; }
    public RelayCommand ExportCommand { get; }

    public void SetSelection(IReadOnlyList<string> ids) => Selected = ids;

    private void OpenDxf()
    {
        var dlg = new Microsoft.Win32.OpenFileDialog { Filter = "Bản vẽ DXF (*.dxf)|*.dxf", Title = "Mở bản vẽ DXF" };
        if (dlg.ShowDialog() != true) return;
        Guard(() =>
        {
            var r = _session.OpenDxf(dlg.FileName);
            Status = $"Đã lập trình {Path.GetFileName(dlg.FileName)}: {r.Programs.Count} chương trình, {r.Issues.Count(i => i.Severity == Severity.Error)} lỗi, {r.Issues.Count(i => i.Severity == Severity.Warning)} cảnh báo.";
        });
    }

    private void Open()
    {
        var dlg = new Microsoft.Win32.OpenFileDialog { Filter = "Dự án KTD-CAM (*.ktdcam)|*.ktdcam", Title = "Mở dự án" };
        if (dlg.ShowDialog() != true) return;
        Guard(() => { _session.Open(dlg.FileName); Status = $"Đã mở {Path.GetFileName(dlg.FileName)}."; });
    }

    private void Save()
    {
        string? path = _session.FilePath;
        if (path == null)
        {
            var dlg = new Microsoft.Win32.SaveFileDialog { Filter = "Dự án KTD-CAM (*.ktdcam)|*.ktdcam", Title = "Lưu dự án", DefaultExt = ".ktdcam" };
            if (dlg.ShowDialog() != true) return;
            path = dlg.FileName;
        }
        Guard(() => { _session.Save(path); Status = $"Đã lưu {Path.GetFileName(path)}."; });
    }

    private void Export()
    {
        if (_session.Result is not { CanExport: true } res) { Status = "Còn lỗi — chưa thể xuất G-code."; return; }
        var dlg = new Microsoft.Win32.OpenFolderDialog { Title = "Chọn thư mục xuất G-code" };
        if (dlg.ShowDialog() != true) return;
        Guard(() =>
        {
            foreach (var p in res.Programs) File.WriteAllText(Path.Combine(dlg.FolderName, p.FileName), p.Text, new System.Text.ASCIIEncoding());
            Status = $"Đã xuất {res.Programs.Count} chương trình vào {dlg.FolderName}.";
        });
    }

    private void AssignManual()
    {
        if (ManualTool is not { } tool || _session.Job == null) return;
        string setup = ActiveSetup;
        var cut = new CutParams(ManualDepth, Math.Max(0.05, ManualStepDown), 0, 0, ManualFeedXY, ManualFeedZ, ManualRpm, 50, 5, CutDirection.Climb);
        StrategyParams prm = ManualKind switch
        {
            OpKind.Contour => new ContourParams(ContourSide.Outside, Math.Min(3, tool.Diameter / 2), 0.3, 0, 3, 0.5, false),
            OpKind.Drill or OpKind.HelixBore => new DrillParams(DrillCycleType.G83, Math.Max(0.5, tool.Diameter / 2), 0, 0, 100, true),
            OpKind.Facing => new FacingParams(5, 70, false, 0),
            OpKind.Chamfer => new ChamferParams(0.5, 0.3),
            OpKind.PocketZigzag => new PocketParams(50, 0, EntryMode.Ramp, 3, 0, true),
            _ => new PocketParams(45, 0, EntryMode.Helix, 3, 0.4 * tool.Diameter, false),
        };
        Guard(() =>
        {
            var r = _session.AssignManual(Selected, ManualKind, tool.Number, setup, cut, prm);
            Status = $"Đã gán {ManualKind} cho {Selected.Count} hình; {r.Issues.Count(i => i.Severity == Severity.Error)} lỗi, {r.Issues.Count(i => i.Severity == Severity.Warning)} cảnh báo.";
        });
    }

    private void RemoveOperation(Operation? op)
    {
        if (op == null) return;
        Guard(() => { _session.RemoveOperation(op.Id); Status = $"Đã xoá nguyên công {op.Name}."; });
    }

    private void Guard(Action a)
    {
        try { a(); }
        catch (Exception ex) when (ex is IOException or InvalidDataException or ArgumentException or InvalidOperationException or UnauthorizedAccessException)
        {
            Status = ex.Message;
            ShowError?.Invoke(ex.Message);
        }
    }

    // ---------------------------------------------------------------- phiên → giao diện

    private void OnSessionChanged()
    {
        Issues.Clear();
        if (_session.Result != null) foreach (var i in _session.Result.Issues) Issues.Add(i);
        Operations.Clear();
        if (_session.Job != null) foreach (var o in _session.Job.Operations) Operations.Add(o);
        RebuildPlayback();
        SceneChanged?.Invoke();
        foreach (var c in new[] { SaveCommand, UndoCommand, RedoCommand, AssignCommand, ExportCommand }) c.NotifyCanExecuteChanged();
    }

    private void RebuildPlayback()
    {
        _timer.Stop(); IsPlaying = false;
        _playback = new Playback(_session.Job == null ? Array.Empty<SimSample>() : _session.SamplesOf(_activeSetup));
        OnPropertyChanged(nameof(Duration));
        Time = 0;
        PlayPauseCommand.NotifyCanExecuteChanged();
    }

    private void TogglePlay()
    {
        if (IsPlaying) { _timer.Stop(); IsPlaying = false; return; }
        if (_time >= _playback.Duration) Time = 0;
        _lastTick = DateTime.UtcNow; _timer.Start(); IsPlaying = true;
    }

    private void Tick()
    {
        var now = DateTime.UtcNow;
        double dt = (now - _lastTick).TotalSeconds * PlaybackSpeedup;
        _lastTick = now;
        Time += dt;
        if (_time >= _playback.Duration) { _timer.Stop(); IsPlaying = false; }
    }

    /// <summary>Cảnh của setup đang xem: hình học đã biến đổi sang "setup space" cùng toolpath của setup đó.</summary>
    public Scene BuildScene()
    {
        var job = _session.Job;
        if (job == null) return SceneBuilder.Build(Array.Empty<Contour>(), Array.Empty<CircleFeature>(), Array.Empty<KtdCam.Core.Toolpaths.Toolpath>());
        var setup = job.Setups.FirstOrDefault(s => s.Id == _activeSetup) ?? job.Setups.FirstOrDefault();
        if (setup == null) return SceneBuilder.Build(job, _session.PathsOf(_activeSetup));
        var geo = job.Geometry.Select(c => _transform.ToSetup(c, setup, job.Frame)).ToList();
        var circles = job.Circles.Select(c => _transform.ToSetup(c, setup, job.Frame)).ToList();
        var a = _transform.ToSetup(job.Frame.Min, setup, job.Frame); var b = _transform.ToSetup(job.Frame.Max, setup, job.Frame);
        var frame = new PartFrame(new Point2D(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y)), new Point2D(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y)), null, null);
        return SceneBuilder.Build(geo, circles, _session.PathsOf(setup.Id), frame, job.Input.StockMarginXY);
    }
}
