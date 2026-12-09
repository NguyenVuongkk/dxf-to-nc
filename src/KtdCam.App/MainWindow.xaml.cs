using System.Globalization;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Pipeline;
using KtdCam.Viewport;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Win32;

namespace KtdCam.App;

public partial class MainWindow : Window
{
    private readonly CamPipeline _pipeline;
    private readonly IDxfImporter _dxfImporter;

    private static readonly ToolLibrary DefaultTools = new(new[]
    {
        new Tool(1, "EM2", ToolType.FlatEndMill, 2, 2, 8),
        new Tool(2, "EM3", ToolType.FlatEndMill, 3, 2, 10),
        new Tool(3, "EM6", ToolType.FlatEndMill, 6, 3, 20),
    });

    private static readonly MachineConfig DefaultMachine = new(10000, 3000, 10000, 10000, 500, 50, 3, true, 5000, true);
    private static readonly RuleSet DefaultRules = RuleSet.Default with { FaceAllowance = 0 };

    private DxfImportResult? _currentDxf;
    private string _currentFileName = "Demo_Jig.dxf";
    private CamJob? _currentJob;
    private PipelineResult? _currentResult;

    public MainWindow()
    {
        InitializeComponent();
        _pipeline = App.Services.GetRequiredService<CamPipeline>();
        _dxfImporter = App.Services.GetRequiredService<IDxfImporter>();

        CmbOrigin.ItemsSource = Enum.GetValues<OriginMode>();
        CmbOrigin.SelectedItem = OriginMode.LowerLeftOf91;

        CmbFlip.ItemsSource = Enum.GetValues<FlipAxis>();
        CmbFlip.SelectedItem = FlipAxis.AboutY;

        Viewport.SelectionChanged += ids =>
        {
            if (ids.Count > 0)
                TxtStatus.Text = $"Đang chọn: {string.Join(", ", ids)}";
        };

        Loaded += (_, _) => LoadDemo();
    }

    private void BtnOpenDxf_Click(object sender, RoutedEventArgs e)
    {
        var dlg = new OpenFileDialog
        {
            Title = "Chọn file DXF",
            Filter = "DXF Files (*.dxf)|*.dxf|All Files (*.*)|*.*"
        };
        if (dlg.ShowDialog() != true) return;

        try
        {
            var opts = new DxfImportOptions(0.05, new HashSet<string>(StringComparer.OrdinalIgnoreCase) { "DEFPOINTS" }, false);
            _currentDxf = _dxfImporter.Import(dlg.FileName, opts);
            _currentFileName = Path.GetFileName(dlg.FileName);
            PlanAndGenerate();
            Viewport.Fit();
        }
        catch (Exception ex)
        {
            MessageBox.Show($"Lỗi khi đọc file DXF:\n{ex.Message}", "Lỗi", MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void BtnLoadDemo_Click(object sender, RoutedEventArgs e) => LoadDemo();

    private void LoadDemo()
    {
        _currentDxf = CreateSampleDxf();
        _currentFileName = "Demo_Jig_SMT.dxf";
        PlanAndGenerate();
        Viewport.Fit();
    }

    private void BtnRunPipeline_Click(object sender, RoutedEventArgs e)
    {
        if (_currentDxf == null)
        {
            MessageBox.Show("Chưa có dữ liệu DXF. Hãy mở file DXF hoặc tải mẫu thử.", "Thông báo", MessageBoxButton.OK, MessageBoxImage.Information);
            return;
        }
        PlanAndGenerate();
    }

    private void BtnFit_Click(object sender, RoutedEventArgs e) => Viewport.Fit();

    private void BtnExportNc_Click(object sender, RoutedEventArgs e)
    {
        if (_currentResult == null || !_currentResult.CanExport) return;

        var dlg = new OpenFolderDialog
        {
            Title = "Chọn thư mục lưu các file G-Code NC"
        };
        if (dlg.ShowDialog() != true) return;

        try
        {
            var saved = new List<string>();
            foreach (var prog in _currentResult.Programs)
            {
                var fullPath = Path.Combine(dlg.FolderName, prog.FileName);
                File.WriteAllText(fullPath, prog.Text);
                saved.Add(prog.FileName);
            }
            MessageBox.Show($"Đã xuất {saved.Count} file NC vào:\n{dlg.FolderName}\n\n• {string.Join("\n• ", saved)}",
                "Xuất NC thành công", MessageBoxButton.OK, MessageBoxImage.Information);
        }
        catch (Exception ex)
        {
            MessageBox.Show($"Lỗi khi lưu file NC:\n{ex.Message}", "Lỗi", MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void BtnCopyNc_Click(object sender, RoutedEventArgs e)
    {
        if (!string.IsNullOrEmpty(TxtGcode.Text))
        {
            Clipboard.SetText(TxtGcode.Text);
            TxtStatus.Text = "Đã copy mã G-Code NC vào clipboard.";
        }
    }

    private void OpCheckBox_Click(object sender, RoutedEventArgs e)
    {
        if (_currentJob == null || sender is not CheckBox cb || cb.Tag is not string opId) return;
        bool isChecked = cb.IsChecked == true;
        var ops = _currentJob.Operations
            .Select(o => o.Id == opId ? o with { Enabled = isChecked } : o)
            .ToList();
        _currentJob = _currentJob with { Operations = ops };
        GenerateOnly();
    }

    private void CmbPrograms_SelectionChanged(object sender, SelectionChangedEventArgs e)
    {
        if (CmbPrograms.SelectedItem is ProgramItem item)
            TxtGcode.Text = item.Program.Text;
        else
            TxtGcode.Text = "";
    }

    private void LstIssues_SelectionChanged(object sender, SelectionChangedEventArgs e)
    {
        if (LstIssues.SelectedItem is IssueItem item && item.Issue.At is { } pt)
            Viewport.ZoomTo(pt, 8);
    }

    private void PlanAndGenerate()
    {
        if (_currentDxf == null) return;

        double thickness = ParseDouble(TxtThickness.Text, 3.0);
        double margin = ParseDouble(TxtMargin.Text, 2.0);
        var origin = CmbOrigin.SelectedItem is OriginMode om ? om : OriginMode.LowerLeftOf91;
        var flip = CmbFlip.SelectedItem is FlipAxis fa ? fa : FlipAxis.AboutY;

        var input = new JobInput(_currentFileName, 1, "A6061", thickness, margin, origin, flip);
        _currentJob = _pipeline.Plan(_currentDxf, input, DefaultTools, DefaultRules);
        GenerateOnly();
    }

    private void GenerateOnly()
    {
        if (_currentJob == null) return;

        _currentResult = _pipeline.Generate(_currentJob, DefaultTools, DefaultMachine);

        // Cập nhật Viewport 2D
        var scene = SceneBuilder.Build(_currentJob, _currentResult.Toolpaths);
        Viewport.SetScene(scene, fit: false);

        // Cập nhật danh sách nguyên công
        LstOperations.ItemsSource = _currentJob.Operations
            .Select(o => new OperationItem(o))
            .ToList();

        // Cập nhật mã G-Code NC
        var progs = _currentResult.Programs
            .Select(p => new ProgramItem(p))
            .ToList();
        CmbPrograms.ItemsSource = progs;
        if (progs.Count > 0)
            CmbPrograms.SelectedIndex = 0;
        else
            TxtGcode.Text = "(Chưa có chương trình NC nào được tạo)";

        // Cập nhật Issues
        var issueItems = _currentResult.Issues.Select(i => new IssueItem(i)).ToList();
        LstIssues.ItemsSource = issueItems;
        TabIssues.Header = $"Cảnh báo / Lỗi ({issueItems.Count})";

        BtnExportNc.IsEnabled = _currentResult.CanExport;

        int errCount = _currentResult.Issues.Count(i => i.Severity == Severity.Error);
        int warnCount = _currentResult.Issues.Count(i => i.Severity == Severity.Warning);
        TxtFileInfo.Text = $"{_currentFileName} | {_currentJob.Geometry.Count} contour, {_currentJob.Circles.Count} lỗ";
        TxtStatus.Text = _currentResult.CanExport
            ? $"Hoàn tất: {_currentResult.Programs.Count} chương trình NC, {_currentJob.Operations.Count(o => o.Enabled)} nguyên công bật. (Cảnh báo: {warnCount})"
            : $"Không thể xuất NC: {errCount} lỗi, {warnCount} cảnh báo. Xem tab 'Cảnh báo / Lỗi'.";
    }

    private static double ParseDouble(string text, double fallback) =>
        double.TryParse(text.Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out double v) && v >= 0
            ? v
            : fallback;

    private static DxfImportResult CreateSampleDxf()
    {
        static Contour Rect(string id, string layer, double x0, double y0, double x1, double y1, double r = 0)
        {
            var c = new Contour(id, new[]
            {
                SegmentOps.Line(new(x0, y0), new(x1, y0)),
                SegmentOps.Line(new(x1, y0), new(x1, y1)),
                SegmentOps.Line(new(x1, y1), new(x0, y1)),
                SegmentOps.Line(new(x0, y1), new(x0, y0)),
            }, true, layer);
            return r > 0 ? Fillet.FilletPoly(c, r) with { Id = id, Layer = layer } : c;
        }

        var contours = new[]
        {
            Rect("outline", "91", 0, 0, 120, 80, 2),
            Rect("pocket_f1", "F0.5", 12, 12, 50, 38, 1.5),
            Rect("pocket_thr", "THR", 65, 20, 95, 55, 2),
            Rect("pocket_b1", "B1.0", 12, 46, 50, 68, 1.5),
        };

        return new DxfImportResult(contours, Array.Empty<CircleFeature>(), Array.Empty<string>(), Array.Empty<Issue>(), "AC1027", 4);
    }

    private sealed class OperationItem(Operation op)
    {
        public string Id => op.Id;
        public bool Enabled => op.Enabled;
        public string Title => $"{op.Id} – {op.Name}";
        public string Subtitle => $"Setup: {op.SetupId} | T{op.ToolNumber} | {op.Kind} | Z={op.Cut.Depth:0.##}mm";
    }

    private sealed class ProgramItem(NcProgram program)
    {
        public NcProgram Program => program;
        public string DisplayName => $"{program.FileName} (Setup {program.SetupId})";
    }

    private sealed class IssueItem(Issue issue)
    {
        public Issue Issue => issue;
        public string Code => issue.Code;
        public string MessageVi => issue.MessageVi;
        public string SeverityBadge => issue.Severity switch
        {
            Severity.Error => "[LỖI]",
            Severity.Warning => "[CẢNH BÁO]",
            _ => "[THÔNG TIN]"
        };
        public Brush BadgeColor => issue.Severity switch
        {
            Severity.Error => Brushes.Crimson,
            Severity.Warning => Brushes.DarkOrange,
            _ => Brushes.SteelBlue
        };
    }
}
