using System.Text;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;

namespace KtdCam.Planning;

/// <summary>
/// Biến đổi hình học từ tọa độ bản vẽ ("part space") sang tọa độ gá ("setup space") cho gá 2 mặt G54/G55 (T13).
/// Lật phôi (FlipAxis.AboutX / AboutY) được áp dụng TRƯỚC khi sinh đường chạy dao:
/// đảo Ccw mọi cung và đảo thứ tự đoạn của contour kín để bảo toàn quy ước Outer CCW / Island CW,
/// giúp các chiến lược gia công tính đúng phay thuận ngay từ đầu.
/// </summary>
public sealed class SetupTransform : ISetupTransform
{
    public Point2D ToSetupPoint(Point2D p, Setup s, PartFrame f)
    {
        return s.Flip switch
        {
            FlipAxis.None => TransformNoFlip(p, s.Origin, f),
            FlipAxis.AboutX => TransformFlipAboutX(p, s.Origin, f),
            FlipAxis.AboutY => TransformFlipAboutY(p, s.Origin, f),
            _ => TransformNoFlip(p, s.Origin, f),
        };
    }

    public Point2D InversePoint(Point2D setupPt, Setup s, PartFrame f)
    {
        return s.Flip switch
        {
            FlipAxis.None => InverseNoFlip(setupPt, s.Origin, f),
            FlipAxis.AboutX => InverseFlipAboutX(setupPt, s.Origin, f),
            FlipAxis.AboutY => InverseFlipAboutY(setupPt, s.Origin, f),
            _ => InverseNoFlip(setupPt, s.Origin, f),
        };
    }

    public Contour ToSetup(Contour c, Setup s, PartFrame f)
    {
        bool mirrored = s.Flip != FlipAxis.None;
        var transformed = GeometryOps.Transform(c, p => ToSetupPoint(p, s, f), isMirrored: mirrored);

        // Với contour kín bị lật (mirror), đảo thứ tự đoạn để bảo toàn chiều định hướng (Outer CCW / Island CW)
        if (mirrored && c.IsClosed)
        {
            transformed = GeometryOps.Reverse(transformed);
        }

        return transformed;
    }

    public Contour Inverse(Contour setupContour, Setup s, PartFrame f)
    {
        bool mirrored = s.Flip != FlipAxis.None;
        var working = (mirrored && setupContour.IsClosed)
            ? GeometryOps.Reverse(setupContour)
            : setupContour;

        return GeometryOps.Transform(working, p => InversePoint(p, s, f), isMirrored: mirrored);
    }

    public CircleFeature ToSetup(CircleFeature c, Setup s, PartFrame f) =>
        c with { Center = ToSetupPoint(c.Center, s, f) };

    public CircleFeature Inverse(CircleFeature setupCircle, Setup s, PartFrame f) =>
        setupCircle with { Center = InversePoint(setupCircle.Center, s, f) };

    /// <summary>
    /// Tạo sơ đồ ASCII hướng dẫn người vận hành lật phôi khi chuyển từ G54 sang G55.
    /// </summary>
    public static string BuildOperatorFlipDiagram(Setup setup2, PartFrame frame)
    {
        double w = frame.Max.X - frame.Min.X;
        double h = frame.Max.Y - frame.Min.Y;
        var sb = new StringBuilder();
        sb.AppendLine($"=== HUONG DAN LAT PHOI SANG {setup2.Name} ({setup2.Wcs}) ===");
        sb.AppendLine($"Kich thuoc chi tiet (91): {w:0.##} x {h:0.##} mm | Goc: {setup2.Origin} | Truc lat: {setup2.Flip}");

        if (setup2.Flip == FlipAxis.AboutX)
        {
            sb.AppendLine("  MAT TRUOC (G54)               LAT QUANH TRUC X (TREN <-> DUOI)          MAT SAU (G55)");
            sb.AppendLine("  [C]-----------[D]                                                        [A]-----------[B]");
            sb.AppendLine("   |             |               ====>  Lat ngang 180° quanh X  ====>       |             |");
            sb.AppendLine("  [A]-----------[B]                                                        [C]-----------[D]");
            sb.AppendLine("  (Goc duoi-trai tai A)                                                    (Goc duoi-trai tai C)");
        }
        else if (setup2.Flip == FlipAxis.AboutY)
        {
            sb.AppendLine("  MAT TRUOC (G54)               LAT QUANH TRUC Y (TRAI <-> PHAI)          MAT SAU (G55)");
            sb.AppendLine("  [C]-----------[D]                                                        [D]-----------[C]");
            sb.AppendLine("   |             |               ====>  Lat doc 180° quanh Y    ====>       |             |");
            sb.AppendLine("  [A]-----------[B]                                                        [B]-----------[A]");
            sb.AppendLine("  (Goc duoi-trai tai A)                                                    (Goc duoi-trai tai B)");
        }

        sb.AppendLine("  Z0 = MAT TREN PHOI CUA SETUP HIEN TAI. Kiem tra lai goc bang lo dinh vi truoc khi chay!");
        return sb.ToString();
    }

    private static Point2D ResolveBaseOrigin(OriginMode mode, PartFrame f) => mode switch
    {
        OriginMode.LowerLeftOf91 => f.Min,
        OriginMode.CenterOf91 => new Point2D(0.5 * (f.Min.X + f.Max.X), 0.5 * (f.Min.Y + f.Max.Y)),
        OriginMode.LocatingPin => f.PinA ?? f.Min,
        _ => f.Min,
    };

    private static Point2D TransformNoFlip(Point2D p, OriginMode mode, PartFrame f)
    {
        var o = ResolveBaseOrigin(mode, f);
        return new Point2D(p.X - o.X, p.Y - o.Y);
    }

    private static Point2D InverseNoFlip(Point2D p, OriginMode mode, PartFrame f)
    {
        var o = ResolveBaseOrigin(mode, f);
        return new Point2D(p.X + o.X, p.Y + o.Y);
    }

    private static Point2D TransformFlipAboutX(Point2D p, OriginMode mode, PartFrame f) => mode switch
    {
        // Sau khi lật quanh X, đỉnh y = Max.Y trở thành cạnh dưới (y' = 0), x giữ nguyên từ Min.X
        OriginMode.LowerLeftOf91 => new Point2D(p.X - f.Min.X, f.Max.Y - p.Y),
        OriginMode.CenterOf91 => new Point2D(p.X - 0.5 * (f.Min.X + f.Max.X), -(p.Y - 0.5 * (f.Min.Y + f.Max.Y))),
        OriginMode.LocatingPin => f.PinA is { } pin
            ? new Point2D(p.X - pin.X, -(p.Y - pin.Y))
            : new Point2D(p.X - f.Min.X, f.Max.Y - p.Y),
        _ => new Point2D(p.X - f.Min.X, f.Max.Y - p.Y),
    };

    private static Point2D InverseFlipAboutX(Point2D p, OriginMode mode, PartFrame f) => mode switch
    {
        OriginMode.LowerLeftOf91 => new Point2D(p.X + f.Min.X, f.Max.Y - p.Y),
        OriginMode.CenterOf91 => new Point2D(p.X + 0.5 * (f.Min.X + f.Max.X), 0.5 * (f.Min.Y + f.Max.Y) - p.Y),
        OriginMode.LocatingPin => f.PinA is { } pin
            ? new Point2D(p.X + pin.X, pin.Y - p.Y)
            : new Point2D(p.X + f.Min.X, f.Max.Y - p.Y),
        _ => new Point2D(p.X + f.Min.X, f.Max.Y - p.Y),
    };

    private static Point2D TransformFlipAboutY(Point2D p, OriginMode mode, PartFrame f) => mode switch
    {
        // Sau khi lật quanh Y, cạnh x = Max.X trở thành cạnh trái (x' = 0), y giữ nguyên từ Min.Y
        OriginMode.LowerLeftOf91 => new Point2D(f.Max.X - p.X, p.Y - f.Min.Y),
        OriginMode.CenterOf91 => new Point2D(-(p.X - 0.5 * (f.Min.X + f.Max.X)), p.Y - 0.5 * (f.Min.Y + f.Max.Y)),
        OriginMode.LocatingPin => f.PinA is { } pin
            ? new Point2D(-(p.X - pin.X), p.Y - pin.Y)
            : new Point2D(f.Max.X - p.X, p.Y - f.Min.Y),
        _ => new Point2D(f.Max.X - p.X, p.Y - f.Min.Y),
    };

    private static Point2D InverseFlipAboutY(Point2D p, OriginMode mode, PartFrame f) => mode switch
    {
        OriginMode.LowerLeftOf91 => new Point2D(f.Max.X - p.X, p.Y + f.Min.Y),
        OriginMode.CenterOf91 => new Point2D(0.5 * (f.Min.X + f.Max.X) - p.X, p.Y + 0.5 * (f.Min.Y + f.Max.Y)),
        OriginMode.LocatingPin => f.PinA is { } pin
            ? new Point2D(pin.X - p.X, p.Y + pin.Y)
            : new Point2D(f.Max.X - p.X, p.Y + f.Min.Y),
        _ => new Point2D(f.Max.X - p.X, p.Y + f.Min.Y),
    };
}
