using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using KtdCam.App.ViewModels;
using KtdCam.Core.Geometry;
using KtdCam.Core.Toolpaths;
using SkiaSharp;
using SkiaSharp.Views.Desktop;

namespace KtdCam.App.Controls;

/// <summary>
/// Viewport 2D dùng SkiaSharp SKElement (T18):
/// - Zoom quanh con trỏ, Pan chuột giữa, Fit-to-view, DPI-aware.
/// - Cache SKPicture cho lớp hình học DXF tĩnh; chỉ vẽ lại lớp động (toolpath xanh lá liền, G00 vàng đứt, dao hiện tại, vùng chọn).
/// - LOD bỏ đoạn &lt; 0.5 px, hit-test lưới không gian trong 5 px, chọn đơn / Ctrl đa chọn / khung chọn.
/// </summary>
public partial class ViewportControl : UserControl, IDisposable
{
    private readonly ViewportCamera _camera = new();
    private readonly SpatialGridHitTester _hitTester = new();
    private readonly List<RenderEdge> _visibleEdges = new(4096);
    private readonly HashSet<string> _selectedIds = new(StringComparer.Ordinal);

    private IReadOnlyList<Contour> _contours = [];
    private IReadOnlyList<CircleFeature> _circles = [];
    private IReadOnlyList<Toolpath> _toolpaths = [];
    private Point3D? _currentToolPos;

    private SKPicture? _staticGeometryCache;
    private bool _staticCacheDirty = true;

    private bool _isPanning;
    private bool _isBoxSelecting;
    private Point _lastMouse;
    private Point _boxStart;
    private Point _boxEnd;

    public event EventHandler<IReadOnlyCollection<string>>? SelectionChanged;

    public ViewportControl()
    {
        InitializeComponent();
        SizeChanged += OnViewportSizeChanged;
        Unloaded += (_, _) => Dispose();
    }

    public IReadOnlyCollection<string> SelectedGeometryIds => _selectedIds;

    public void SetScene(
        IReadOnlyList<Contour> contours,
        IReadOnlyList<CircleFeature> circles,
        IReadOnlyList<Toolpath> toolpaths)
    {
        _contours = contours;
        _circles = circles;
        _toolpaths = toolpaths;
        _hitTester.Build(contours, circles);
        InvalidateStaticCache();
        FitAll();
    }

    public void SetToolPosition(Point3D? pos)
    {
        _currentToolPos = pos;
        SkCanvas.InvalidateVisual();
    }

    public void FitAll()
    {
        UpdateCameraMetrics();
        _camera.FitBounds(_hitTester.Bounds);
        InvalidateStaticCache();
        SkCanvas.InvalidateVisual();
    }

    public void ZoomTo(Point2D worldCoord)
    {
        UpdateCameraMetrics();
        _camera.CenterOn(worldCoord, Math.Max(_camera.ScalePxPerMm, 8.0));
        InvalidateStaticCache();
        SkCanvas.InvalidateVisual();
    }

    private void OnViewportSizeChanged(object sender, SizeChangedEventArgs e)
    {
        UpdateCameraMetrics();
        InvalidateStaticCache();
        SkCanvas.InvalidateVisual();
    }

    private void UpdateCameraMetrics()
    {
        var dpi = VisualTreeHelper.GetDpi(this);
        _camera.DpiScale = Math.Max(1.0, dpi.DpiScaleX);
        _camera.ViewportWidth = Math.Max(1.0, ActualWidth * _camera.DpiScale);
        _camera.ViewportHeight = Math.Max(1.0, ActualHeight * _camera.DpiScale);
    }

    private void InvalidateStaticCache()
    {
        _staticCacheDirty = true;
    }

    private void RebuildStaticPicture(int width, int height)
    {
        _staticGeometryCache?.Dispose();
        using var recorder = new SKPictureRecorder();
        var canvas = recorder.BeginRecording(SKRect.Create(0, 0, width, height));

        // Lưới gốc tọa độ
        DrawAxes(canvas, width, height);

        // Vẽ DXF theo màu layer (có LOD bỏ đoạn < 0.5 px)
        _hitTester.CollectVisibleLodEdges(_camera, _visibleEdges, minScreenPx: 0.5);

        using var paint = new SKPaint
        {
            Style = SKPaintStyle.Stroke,
            StrokeWidth = (float)(1.3 * _camera.DpiScale),
            IsAntialias = true,
        };

        string? lastLayer = null;
        foreach (var e in _visibleEdges)
        {
            if (e.Layer != lastLayer)
            {
                paint.Color = GetLayerColor(e.Layer);
                lastLayer = e.Layer;
            }

            var pA = _camera.WorldToScreen(e.A);
            var pB = _camera.WorldToScreen(e.B);
            canvas.DrawLine((float)pA.X, (float)pA.Y, (float)pB.X, (float)pB.Y, paint);
        }

        _staticGeometryCache = recorder.EndRecording();
        _staticCacheDirty = false;
    }

    private void SkCanvas_PaintSurface(object? sender, SKPaintSurfaceEventArgs e)
    {
        var canvas = e.Surface.Canvas;
        int w = e.Info.Width;
        int h = e.Info.Height;
        _camera.ViewportWidth = w;
        _camera.ViewportHeight = h;

        canvas.Clear(new SKColor(0x18, 0x1A, 0x20));

        // 1. Lớp tĩnh được cache bằng SKPicture
        if (_staticCacheDirty || _staticGeometryCache is null)
        {
            RebuildStaticPicture(w, h);
        }

        if (_staticGeometryCache is not null)
        {
            canvas.DrawPicture(_staticGeometryCache);
        }

        // 2. Lớp động: highlight hình được chọn
        if (_selectedIds.Count > 0)
        {
            using var selPaint = new SKPaint
            {
                Color = new SKColor(0x00, 0xE5, 0xFF),
                Style = SKPaintStyle.Stroke,
                StrokeWidth = (float)(2.4 * _camera.DpiScale),
                IsAntialias = true,
            };

            foreach (var edge in _visibleEdges)
            {
                if (!_selectedIds.Contains(edge.SourceId)) continue;
                var a = _camera.WorldToScreen(edge.A);
                var b = _camera.WorldToScreen(edge.B);
                canvas.DrawLine((float)a.X, (float)a.Y, (float)b.X, (float)b.Y, selPaint);
            }
        }

        // 3. Lớp động: Toolpath (cắt xanh lá liền, G00 vàng nét đứt SKPathEffect.CreateDash)
        DrawToolpaths(canvas);

        // 4. Dao hiện tại (khi mô phỏng backplot)
        if (_currentToolPos is { } tp)
        {
            var sp = _camera.WorldToScreen(new Point2D(tp.X, tp.Y));
            using var toolPaint = new SKPaint
            {
                Color = new SKColor(0xFF, 0x52, 0x52),
                Style = SKPaintStyle.StrokeAndFill,
                StrokeWidth = 2f,
                IsAntialias = true,
            };
            canvas.DrawCircle((float)sp.X, (float)sp.Y, (float)(5.0 * _camera.DpiScale), toolPaint);
        }

        // 5. Khung chọn (marquee)
        if (_isBoxSelecting)
        {
            using var boxPaint = new SKPaint
            {
                Color = new SKColor(0x40, 0xC4, 0xFF, 0x55),
                Style = SKPaintStyle.Fill,
            };
            using var boxBorder = new SKPaint
            {
                Color = new SKColor(0x40, 0xC4, 0xFF),
                Style = SKPaintStyle.Stroke,
                StrokeWidth = 1.5f,
            };
            float x0 = (float)(Math.Min(_boxStart.X, _boxEnd.X) * _camera.DpiScale);
            float y0 = (float)(Math.Min(_boxStart.Y, _boxEnd.Y) * _camera.DpiScale);
            float bw = (float)(Math.Abs(_boxEnd.X - _boxStart.X) * _camera.DpiScale);
            float bh = (float)(Math.Abs(_boxEnd.Y - _boxStart.Y) * _camera.DpiScale);
            var rect = SKRect.Create(x0, y0, bw, bh);
            canvas.DrawRect(rect, boxPaint);
            canvas.DrawRect(rect, boxBorder);
        }
    }

    private void DrawToolpaths(SKCanvas canvas)
    {
        if (_toolpaths.Count == 0)
        {
            return;
        }

        using var cutPaint = new SKPaint
        {
            Color = new SKColor(0x4C, 0xAF, 0x50),
            Style = SKPaintStyle.Stroke,
            StrokeWidth = (float)(1.4 * _camera.DpiScale),
            IsAntialias = true,
        };

        using var dash = SKPathEffect.CreateDash([(float)(6.0 * _camera.DpiScale), (float)(4.0 * _camera.DpiScale)], 0f);
        using var rapidPaint = new SKPaint
        {
            Color = new SKColor(0xFF, 0xD5, 0x4F),
            Style = SKPaintStyle.Stroke,
            StrokeWidth = (float)(1.1 * _camera.DpiScale),
            PathEffect = dash,
            IsAntialias = true,
        };

        foreach (var tp in _toolpaths)
        {
            Point2D cur = new(tp.Start.X, tp.Start.Y);
            foreach (var item in tp.Items)
            {
                if (item is Move m)
                {
                    var next = new Point2D(m.End.X, m.End.Y);
                    if (m.Type is MoveType.Rapid or MoveType.Linear)
                    {
                        var a = _camera.WorldToScreen(cur);
                        var b = _camera.WorldToScreen(next);
                        canvas.DrawLine((float)a.X, (float)a.Y, (float)b.X, (float)b.Y,
                            m.Type == MoveType.Rapid ? rapidPaint : cutPaint);
                    }
                    else if (m.Center is { } c)
                    {
                        var seg = new Segment(SegmentKind.Arc, cur, next, c, m.Type == MoveType.ArcCCW);
                        var pts = GeometryOps.Flatten(new Contour("A", [seg], false, ""), 0.05);
                        for (int i = 0; i < pts.Count - 1; i++)
                        {
                            var a = _camera.WorldToScreen(pts[i]);
                            var b = _camera.WorldToScreen(pts[i + 1]);
                            canvas.DrawLine((float)a.X, (float)a.Y, (float)b.X, (float)b.Y, cutPaint);
                        }
                    }

                    cur = next;
                }
                else if (item is DrillCycle d)
                {
                    foreach (var hole in d.Holes)
                    {
                        var a = _camera.WorldToScreen(cur);
                        var b = _camera.WorldToScreen(hole);
                        canvas.DrawLine((float)a.X, (float)a.Y, (float)b.X, (float)b.Y, rapidPaint);
                        canvas.DrawCircle((float)b.X, (float)b.Y, (float)(3.5 * _camera.DpiScale), cutPaint);
                        cur = hole;
                    }
                }
            }
        }
    }

    private void DrawAxes(SKCanvas canvas, int width, int height)
    {
        var origin = _camera.WorldToScreen(new Point2D(0, 0));
        using var axisX = new SKPaint { Color = new SKColor(0xE5, 0x39, 0x35, 0x88), StrokeWidth = 1f };
        using var axisY = new SKPaint { Color = new SKColor(0x43, 0xA0, 0x47, 0x88), StrokeWidth = 1f };
        canvas.DrawLine(0, (float)origin.Y, width, (float)origin.Y, axisX);
        canvas.DrawLine((float)origin.X, 0, (float)origin.X, height, axisY);
    }

    private static SKColor GetLayerColor(string layer)
    {
        if (string.Equals(layer, "91", StringComparison.OrdinalIgnoreCase)) return new SKColor(0xFF, 0xFF, 0xFF);
        if (layer.StartsWith("F", StringComparison.OrdinalIgnoreCase)) return new SKColor(0x42, 0xA5, 0xF5);
        if (layer.StartsWith("B", StringComparison.OrdinalIgnoreCase)) return new SKColor(0xFF, 0xA7, 0x26);
        if (layer.StartsWith("THR", StringComparison.OrdinalIgnoreCase)) return new SKColor(0xEF, 0x53, 0x50);
        return new SKColor(0xB0, 0xBE, 0xC5);
    }

    private void SkCanvas_MouseWheel(object sender, MouseWheelEventArgs e)
    {
        var pos = e.GetPosition(SkCanvas);
        double factor = e.Delta > 0 ? 1.18 : (1.0 / 1.18);
        _camera.ZoomAt(new Point2D(pos.X * _camera.DpiScale, pos.Y * _camera.DpiScale), factor);
        InvalidateStaticCache();
        SkCanvas.InvalidateVisual();
    }

    private void SkCanvas_MouseDown(object sender, MouseButtonEventArgs e)
    {
        var pos = e.GetPosition(SkCanvas);
        _lastMouse = pos;

        if (e.ChangedButton == MouseButton.Middle)
        {
            if (e.ClickCount == 2)
            {
                FitAll();
                return;
            }

            _isPanning = true;
            SkCanvas.CaptureMouse();
        }
        else if (e.ChangedButton == MouseButton.Left)
        {
            if (Keyboard.Modifiers.HasFlag(ModifierKeys.Shift))
            {
                _isBoxSelecting = true;
                _boxStart = pos;
                _boxEnd = pos;
                SkCanvas.CaptureMouse();
            }
            else
            {
                var hit = _hitTester.HitTest(new Point2D(pos.X * _camera.DpiScale, pos.Y * _camera.DpiScale), _camera, tolerancePx: 5.0);
                bool ctrl = Keyboard.Modifiers.HasFlag(ModifierKeys.Control);
                if (!ctrl)
                {
                    _selectedIds.Clear();
                }

                if (hit is not null)
                {
                    if (!_selectedIds.Add(hit) && ctrl)
                    {
                        _selectedIds.Remove(hit);
                    }
                }

                SelectionChanged?.Invoke(this, _selectedIds);
                SkCanvas.InvalidateVisual();
            }
        }
    }

    private void SkCanvas_MouseMove(object sender, MouseEventArgs e)
    {
        var pos = e.GetPosition(SkCanvas);
        var world = _camera.ScreenToWorld(new Point2D(pos.X * _camera.DpiScale, pos.Y * _camera.DpiScale));
        CoordOverlay.Text = $"X: {world.X:0.000}  Y: {world.Y:0.000}";

        if (_isPanning)
        {
            _camera.Pan((pos.X - _lastMouse.X) * _camera.DpiScale, (pos.Y - _lastMouse.Y) * _camera.DpiScale);
            _lastMouse = pos;
            InvalidateStaticCache();
            SkCanvas.InvalidateVisual();
        }
        else if (_isBoxSelecting)
        {
            _boxEnd = pos;
            SkCanvas.InvalidateVisual();
        }
    }

    private void SkCanvas_MouseUp(object sender, MouseButtonEventArgs e)
    {
        if (_isPanning && e.ChangedButton == MouseButton.Middle)
        {
            _isPanning = false;
            SkCanvas.ReleaseMouseCapture();
        }
        else if (_isBoxSelecting && e.ChangedButton == MouseButton.Left)
        {
            _isBoxSelecting = false;
            SkCanvas.ReleaseMouseCapture();
            var hits = _hitTester.SelectInBox(
                new Point2D(_boxStart.X * _camera.DpiScale, _boxStart.Y * _camera.DpiScale),
                new Point2D(_boxEnd.X * _camera.DpiScale, _boxEnd.Y * _camera.DpiScale),
                _camera);

            if (!Keyboard.Modifiers.HasFlag(ModifierKeys.Control))
            {
                _selectedIds.Clear();
            }

            foreach (var id in hits)
            {
                _selectedIds.Add(id);
            }

            SelectionChanged?.Invoke(this, _selectedIds);
            SkCanvas.InvalidateVisual();
        }
    }

    public void Dispose()
    {
        _staticGeometryCache?.Dispose();
        _staticGeometryCache = null;
    }
}
