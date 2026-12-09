using System.Windows;
using System.Windows.Input;
using KtdCam.Core.Geometry;
using KtdCam.Viewport;
using SkiaSharp.Views.Desktop;
using SkiaSharp.Views.WPF;

namespace KtdCam.App.Controls;

/// <summary>
/// Viewport 2D (T18): SKElement (CPU raster, không dùng GL). Chuột: lăn = zoom quanh con trỏ, giữa = pan, trái = chọn / kéo khung,
/// Ctrl = đa chọn, double-click giữa = Fit. Mọi tọa độ chuột quy ra pixel thiết bị theo tỉ lệ surface/ActualWidth (DPI-aware).
/// </summary>
public sealed class ViewportControl : SKElement
{
    private readonly ViewTransform _view = new();
    private Scene? _scene;
    private ScenePainter? _painter;
    private SelectionController? _sel;
    private double _px = 1;
    private Point2D? _panFrom, _boxFrom;
    private bool _fitPending;

    public event Action<IReadOnlyList<string>>? SelectionChanged;

    public ViewportControl() { Focusable = true; ClipToBounds = true; }

    public void SetScene(Scene scene, bool fit = true)
    {
        _painter?.Dispose();
        _scene = scene;
        _painter = new ScenePainter(scene);
        _sel = new SelectionController(new SpatialGrid(scene));
        _sel.Changed += () => { SelectionChanged?.Invoke(_sel.Selected.Select(i => scene.Entities[i].Id).ToList()); InvalidateVisual(); };
        _fitPending = fit;
        InvalidateVisual();
    }

    public void Fit() { _fitPending = true; InvalidateVisual(); }

    /// <summary>Bấm Issue → zoom tới tọa độ world.</summary>
    public void ZoomTo(Point2D world, double scale = 8) { _view.CenterOn(world, scale); InvalidateVisual(); }

    public void SetToolPosition(Point2D? p, double radius = 3)
    {
        if (_painter == null) return;
        _painter.ToolPosition = p; _painter.ToolRadius = radius; InvalidateVisual();
    }

    protected override void OnPaintSurface(SKPaintSurfaceEventArgs e)
    {
        _px = ActualWidth > 0 ? e.Info.Width / ActualWidth : 1;
        _view.Resize(e.Info.Width, e.Info.Height);
        if (_scene == null || _painter == null) { e.Surface.Canvas.Clear(new SkiaSharp.SKColor(24, 26, 30)); return; }
        if (_fitPending) { _view.Fit(_scene.Min, _scene.Max); _fitPending = false; }
        _painter.Paint(e.Surface.Canvas, _view, _sel?.Selected);
    }

    private Point2D Px(MouseEventArgs e) { var p = e.GetPosition(this); return new Point2D(p.X * _px, p.Y * _px); }

    protected override void OnMouseWheel(MouseWheelEventArgs e)
    {
        _view.ZoomAt(Px(e), e.Delta > 0 ? 1.2 : 1 / 1.2);
        InvalidateVisual();
    }

    protected override void OnMouseDown(MouseButtonEventArgs e)
    {
        Focus();
        if (e.ChangedButton == MouseButton.Middle)
        {
            if (e.ClickCount == 2) { Fit(); return; }
            _panFrom = Px(e); CaptureMouse();
        }
        else if (e.ChangedButton == MouseButton.Left) { _boxFrom = Px(e); CaptureMouse(); }
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
        var p = Px(e);
        if (_panFrom is { } f) { _view.PanBy(p.X - f.X, p.Y - f.Y); _panFrom = p; InvalidateVisual(); }
        else if (_boxFrom is { } b && _painter != null)
        {
            if (Math.Abs(p.X - b.X) + Math.Abs(p.Y - b.Y) > 4) { _painter.SelectionBox = (b, p); InvalidateVisual(); }
        }
    }

    protected override void OnMouseUp(MouseButtonEventArgs e)
    {
        var p = Px(e);
        bool ctrl = (Keyboard.Modifiers & ModifierKeys.Control) != 0;
        if (e.ChangedButton == MouseButton.Middle) { _panFrom = null; ReleaseMouseCapture(); }
        else if (e.ChangedButton == MouseButton.Left && _boxFrom is { } b)
        {
            _boxFrom = null; ReleaseMouseCapture();
            if (_painter != null) _painter.SelectionBox = null;
            if (_sel != null)
            {
                if (Math.Abs(p.X - b.X) + Math.Abs(p.Y - b.Y) > 4) _sel.Box(_view, b, p, ctrl);
                else _sel.Click(_view, p, ctrl);
            }
            InvalidateVisual();
        }
    }
}
