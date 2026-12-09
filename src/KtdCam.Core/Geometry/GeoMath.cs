namespace KtdCam.Core.Geometry;

/// <summary>Phép toán vector 2D và góc (mm, radian).</summary>
public static class GeoMath
{
    public const double TwoPi = 2 * Math.PI;

    public static Point2D Add(Point2D a, Point2D b) => new(a.X + b.X, a.Y + b.Y);
    public static Point2D Sub(Point2D a, Point2D b) => new(a.X - b.X, a.Y - b.Y);
    public static Point2D Mul(Point2D a, double k) => new(a.X * k, a.Y * k);
    public static double Dot(Point2D a, Point2D b) => a.X * b.X + a.Y * b.Y;
    public static double Cross(Point2D a, Point2D b) => a.X * b.Y - a.Y * b.X;
    public static double Length(Point2D a) => Math.Sqrt(a.X * a.X + a.Y * a.Y);
    public static double Dist(Point2D a, Point2D b) => Length(Sub(a, b));
    public static Point2D Mid(Point2D a, Point2D b) => new((a.X + b.X) * 0.5, (a.Y + b.Y) * 0.5);
    public static Point2D Lerp(Point2D a, Point2D b, double t) => new(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t);

    /// <summary>Vector đơn vị; trả (0,0) nếu độ dài &lt; Eps.</summary>
    public static Point2D Normalize(Point2D a)
    {
        double l = Length(a);
        return l < Tol.Eps ? default : new Point2D(a.X / l, a.Y / l);
    }

    /// <summary>Vuông góc quay +90° (bên trái).</summary>
    public static Point2D Perp(Point2D a) => new(-a.Y, a.X);

    public static Point2D Rotate(Point2D a, double rad)
    {
        double c = Math.Cos(rad), s = Math.Sin(rad);
        return new Point2D(a.X * c - a.Y * s, a.X * s + a.Y * c);
    }

    public static double AngleOf(Point2D v) => Math.Atan2(v.Y, v.X);

    /// <summary>Đưa góc về [0, 2π).</summary>
    public static double NormalizeAngle(double a)
    {
        a %= TwoPi;
        if (a < 0) a += TwoPi;
        return a;
    }

    /// <summary>Hiệu góc có dấu trong (-π, π].</summary>
    public static double WrapPi(double a)
    {
        a = NormalizeAngle(a);
        return a > Math.PI ? a - TwoPi : a;
    }

    public static double ToRad(double deg) => deg * Math.PI / 180.0;
    public static double ToDeg(double rad) => rad * 180.0 / Math.PI;
}
