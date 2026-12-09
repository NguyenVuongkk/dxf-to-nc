using KtdCam.Core.Geometry;
using SkiaSharp;

namespace KtdCam.Viewport;

/// <summary>
/// Vẽ cảnh bằng SkiaSharp. Lớp tĩnh (hình DXF, phôi, đường dao) ghi vào SKPicture ở tọa độ world, chỉ ghi lại khi zoom lệch quá
/// [0.7×, 1.4×] hoặc vùng nhìn ra khỏi vùng đã ghi; pan chỉ đổi ma trận. Lớp động (chọn, dao, hộp chọn) vẽ lại mỗi khung.
/// LOD: bỏ đoạn ngắn hơn 0.5 px tại thời điểm ghi. Nét 1 px dùng hairline nên không phụ thuộc zoom.
/// </summary>
public sealed class ScenePainter : IDisposable
{
    public const double LodPx = 0.5;
    private readonly Scene _scene;
    private SKPicture? _pic;
    private double _recScale;
    private (double X0, double Y0, double X1, double Y1) _recRect;
    public int RecordCount { get; private set; }
    public int LastDrawnSegments { get; private set; }

    public Point2D? ToolPosition { get; set; }
    public double ToolRadius { get; set; } = 3;
    public (Point2D A, Point2D B)? SelectionBox { get; set; }
    public bool DarkBackground { get; set; } = true;

    public ScenePainter(Scene scene) => _scene = scene;

    public static SKColor LayerColor(string layer)
    {
        if (layer == "91") return new SKColor(235, 235, 235);
        if (layer.StartsWith("THR", StringComparison.OrdinalIgnoreCase)) return new SKColor(255, 90, 90);
        if (layer.StartsWith('F')) return new SKColor(80, 200, 255);
        if (layer.StartsWith('B')) return new SKColor(230, 120, 255);
        var pal = new[] { new SKColor(255, 190, 80), new SKColor(150, 220, 120), new SKColor(200, 160, 255), new SKColor(120, 200, 200) };
        return pal[(uint)layer.GetHashCode() % (uint)pal.Length];
    }

    public void Paint(SKCanvas canvas, ViewTransform v, ISet<int>? selected = null)
    {
        canvas.Clear(DarkBackground ? new SKColor(24, 26, 30) : SKColors.White);
        EnsurePicture(v);
        canvas.Save();
        canvas.Concat(MatrixOf(v));
        if (_pic != null) canvas.DrawPicture(_pic);
        DrawSelection(canvas, v, selected);
        canvas.Restore();
        DrawOverlay(canvas, v);
    }

    public static SKMatrix MatrixOf(ViewTransform v) =>
        SKMatrix.CreateScaleTranslation((float)v.Scale, (float)-v.Scale, (float)v.OffsetX, (float)v.OffsetY);

    private void EnsurePicture(ViewTransform v)
    {
        var (a, b) = v.VisibleWorld();
        bool inside = _pic != null && a.X >= _recRect.X0 && b.X <= _recRect.X1 && a.Y >= _recRect.Y0 && b.Y <= _recRect.Y1;
        double ratio = _recScale > 0 ? v.Scale / _recScale : 0;
        if (_pic != null && inside && ratio > 0.7 && ratio < 1.4) return;
        Record(v);
    }

    private void Record(ViewTransform v)
    {
        var (a, b) = v.VisibleWorld();
        double mx = b.X - a.X, my = b.Y - a.Y;
        _recRect = (a.X - mx, a.Y - my, b.X + mx, b.Y + my);
        _recScale = v.Scale;
        double lodMm = LodPx / v.Scale, lod2 = lodMm * lodMm;
        using var rec = new SKPictureRecorder();
        var c = rec.BeginRecording(new SKRect((float)_recRect.X0, (float)_recRect.Y0, (float)_recRect.X1, (float)_recRect.Y1));

        var paths = new Dictionary<(EntityKind, SKColor), SKPathBuilder>();
        SKPathBuilder Get(EntityKind k, SKColor col)
        {
            if (!paths.TryGetValue((k, col), out var p)) paths[(k, col)] = p = new SKPathBuilder();
            return p;
        }
        int drawn = 0;
        var ents = _scene.Entities;
        foreach (var e in ents)
        {
            var col = e.Kind switch
            {
                EntityKind.Cut => new SKColor(60, 220, 90),
                EntityKind.Rapid => new SKColor(255, 220, 40),
                EntityKind.Stock => new SKColor(110, 110, 120),
                _ => LayerColor(e.Layer),
            };
            SKPathBuilder? path = null; double lx = double.NaN, ly = double.NaN;
            for (int i = e.First; i < e.First + e.Count; i++)
            {
                var s = _scene.Segs[i];
                if (Math.Max(s.X1, s.X2) < _recRect.X0 || Math.Min(s.X1, s.X2) > _recRect.X1 ||
                    Math.Max(s.Y1, s.Y2) < _recRect.Y0 || Math.Min(s.Y1, s.Y2) > _recRect.Y1) { lx = double.NaN; continue; }
                double dx = s.X2 - s.X1, dy = s.Y2 - s.Y1;
                if (dx * dx + dy * dy < lod2) continue;
                path ??= Get(e.Kind, col);
                if (s.X1 != lx || s.Y1 != ly) path.MoveTo((float)s.X1, (float)s.Y1);
                path.LineTo((float)s.X2, (float)s.Y2);
                lx = s.X2; ly = s.Y2; drawn++;
            }
        }
        LastDrawnSegments = drawn;
        foreach (var ((kind, col), path) in paths)
        {
            using var paint = new SKPaint { Style = SKPaintStyle.Stroke, StrokeWidth = 0, IsAntialias = true, Color = col };
            if (kind == EntityKind.Rapid || kind == EntityKind.Stock)
                paint.PathEffect = SKPathEffect.CreateDash(new[] { (float)(5 / v.Scale), (float)(3 / v.Scale) }, 0);
            using var built = path.Detach();
            c.DrawPath(built, paint);
            path.Dispose();
        }
        _pic?.Dispose();
        _pic = rec.EndRecording();
        RecordCount++;
    }

    private void DrawSelection(SKCanvas canvas, ViewTransform v, ISet<int>? selected)
    {
        if (selected == null || selected.Count == 0) return;
        using var paint = new SKPaint { Style = SKPaintStyle.Stroke, StrokeWidth = (float)(2.5 / v.Scale), IsAntialias = true, Color = new SKColor(255, 140, 0) };
        using var path = new SKPathBuilder();
        foreach (int id in selected)
        {
            var e = _scene.Entities[id];
            for (int i = e.First; i < e.First + e.Count; i++)
            {
                var s = _scene.Segs[i];
                path.MoveTo((float)s.X1, (float)s.Y1); path.LineTo((float)s.X2, (float)s.Y2);
            }
        }
        using var built = path.Detach();
        canvas.DrawPath(built, paint);
    }

    private void DrawOverlay(SKCanvas canvas, ViewTransform v)
    {
        using var p = new SKPaint { Style = SKPaintStyle.Stroke, StrokeWidth = 1.5f, IsAntialias = true };
        if (ToolPosition is { } t)
        {
            var s = v.ToScreen(t); float r = (float)Math.Max(4, ToolRadius * v.Scale);
            p.Color = new SKColor(255, 80, 80);
            canvas.DrawCircle((float)s.X, (float)s.Y, r, p);
            canvas.DrawLine((float)s.X - r - 3, (float)s.Y, (float)s.X + r + 3, (float)s.Y, p);
            canvas.DrawLine((float)s.X, (float)s.Y - r - 3, (float)s.X, (float)s.Y + r + 3, p);
        }
        if (SelectionBox is { } bx)
        {
            var r = SKRect.Create((float)Math.Min(bx.A.X, bx.B.X), (float)Math.Min(bx.A.Y, bx.B.Y), (float)Math.Abs(bx.A.X - bx.B.X), (float)Math.Abs(bx.A.Y - bx.B.Y));
            using var fill = new SKPaint { Style = SKPaintStyle.Fill, Color = new SKColor(80, 160, 255, 40) };
            p.Color = new SKColor(80, 160, 255);
            canvas.DrawRect(r, fill); canvas.DrawRect(r, p);
        }
        // gốc tọa độ
        var o = v.ToScreen(new Point2D(0, 0));
        p.Color = new SKColor(255, 80, 80); canvas.DrawLine((float)o.X, (float)o.Y, (float)o.X + 24, (float)o.Y, p);
        p.Color = new SKColor(80, 255, 80); canvas.DrawLine((float)o.X, (float)o.Y, (float)o.X, (float)o.Y - 24, p);
    }

    public void Dispose() => _pic?.Dispose();
}
