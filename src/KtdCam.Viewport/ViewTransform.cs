using KtdCam.Core.Geometry;

namespace KtdCam.Viewport;

/// <summary>Ma trận view world(mm, Y lên) ↔ screen(px, Y xuống). Mọi giá trị màn hình tính bằng pixel thiết bị (đã nhân DPI).</summary>
public sealed class ViewTransform
{
    public const double MinScale = 1e-3, MaxScale = 1e5;

    public double Scale { get; private set; } = 1;       // px / mm
    public double OffsetX { get; private set; }          // vị trí màn hình của world (0,0)
    public double OffsetY { get; private set; }
    public double Width { get; private set; } = 800;
    public double Height { get; private set; } = 600;

    public void Resize(double w, double h) { Width = Math.Max(1, w); Height = Math.Max(1, h); }

    public Point2D ToScreen(Point2D w) => new(OffsetX + Scale * w.X, OffsetY - Scale * w.Y);
    public Point2D ToWorld(Point2D s) => new((s.X - OffsetX) / Scale, (OffsetY - s.Y) / Scale);

    public void PanBy(double dxPx, double dyPx) { OffsetX += dxPx; OffsetY += dyPx; }

    /// <summary>Zoom giữ nguyên điểm world đang nằm dưới con trỏ.</summary>
    public void ZoomAt(Point2D screen, double factor)
    {
        var w = ToWorld(screen);
        Scale = Math.Clamp(Scale * factor, MinScale, MaxScale);
        OffsetX = screen.X - Scale * w.X;
        OffsetY = screen.Y + Scale * w.Y;
    }

    public void Fit(Point2D min, Point2D max, double marginPx = 24)
    {
        double w = Math.Max(max.X - min.X, 1e-6), h = Math.Max(max.Y - min.Y, 1e-6);
        double s = Math.Min((Width - 2 * marginPx) / w, (Height - 2 * marginPx) / h);
        Scale = Math.Clamp(s, MinScale, MaxScale);
        double cx = (min.X + max.X) / 2, cy = (min.Y + max.Y) / 2;
        OffsetX = Width / 2 - Scale * cx;
        OffsetY = Height / 2 + Scale * cy;
    }

    /// <summary>Tâm màn hình về một điểm world (dùng khi bấm Issue → zoom tới).</summary>
    public void CenterOn(Point2D world, double? scale = null)
    {
        if (scale != null) Scale = Math.Clamp(scale.Value, MinScale, MaxScale);
        OffsetX = Width / 2 - Scale * world.X;
        OffsetY = Height / 2 + Scale * world.Y;
    }

    public (Point2D Min, Point2D Max) VisibleWorld()
    {
        var a = ToWorld(new Point2D(0, Height)); var b = ToWorld(new Point2D(Width, 0));
        return (a, b);
    }
}
