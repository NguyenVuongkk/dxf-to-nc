using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.Planning;

/// <summary>
/// Biến đổi hình học "part space" → "setup space" TRƯỚC khi sinh toolpath.
/// Setup không lật: p' = p − gốc. Lật quanh X: (x,y) → (x, −y) rồi tịnh tiến sao cho gốc mới đúng OriginMode trên mặt sau
/// (vd. góc dưới-trái của hình đã lật); lật quanh Y: (x,y) → (−x, y). Phép đối xứng đảo Ccw của mọi cung và — với contour
/// kín — đảo thứ tự đoạn để giữ quy ước Outer CCW / Island CW (strategy tự tính lại phay thuận). Contour hở chỉ đối xứng.
/// </summary>
public sealed class SetupTransform : ISetupTransform
{
    /// <summary>Ma trận part → setup.</summary>
    public Affine2D GetAffine(Setup setup, PartFrame frame)
    {
        var flip = setup.Flip switch
        {
            FlipAxis.AboutX => Affine2D.MirrorAboutX,
            FlipAxis.AboutY => Affine2D.MirrorAboutY,
            _ => Affine2D.Identity,
        };

        // khung và chốt định vị sau khi lật
        var a = flip.Apply(frame.Min);
        var b = flip.Apply(frame.Max);
        var min = new Point2D(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y));
        var max = new Point2D(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y));

        Point2D origin = setup.Origin switch
        {
            OriginMode.LowerLeftOf91 => min,
            OriginMode.CenterOf91 => GeoMath.Mid(min, max),
            OriginMode.LocatingPin => frame.PinA is { } pin
                ? flip.Apply(pin)
                : throw new InvalidOperationException("OriginMode.LocatingPin cần PinA (lỗ định vị) trong PartFrame."),
            _ => min,
        };
        return Affine2D.Translate(-origin.X, -origin.Y).After(flip);
    }

    public Point2D ToSetup(Point2D p, Setup s, PartFrame f) => GetAffine(s, f).Apply(p);

    public Point2D ToPart(Point2D p, Setup s, PartFrame f) => GetAffine(s, f).Invert().Apply(p);

    public Contour ToSetup(Contour c, Setup s, PartFrame f)
    {
        var m = GetAffine(s, f);
        var t = ContourOps.Transform(c, m);
        // đối xứng đảo chiều quét → đảo thứ tự để contour kín giữ nguyên chiều (CCW vẫn CCW)
        return m.Determinant < 0 && c.IsClosed ? ContourOps.Reverse(t) : t;
    }

    public CircleFeature ToSetup(CircleFeature c, Setup s, PartFrame f) => ContourOps.Transform(c, GetAffine(s, f));
}
