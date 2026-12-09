namespace KtdCam.Core.Geometry;

/// <summary>Phép biến đổi affine 2D: x' = A·x + C·y + Tx ; y' = B·x + D·y + Ty.</summary>
public readonly record struct Affine2D(double A, double B, double C, double D, double Tx, double Ty)
{
    public static Affine2D Identity { get; } = new(1, 0, 0, 1, 0, 0);

    public static Affine2D Translate(double dx, double dy) => new(1, 0, 0, 1, dx, dy);

    public static Affine2D RotateDeg(double deg)
    {
        double r = GeoMath.ToRad(deg), c = Math.Cos(r), s = Math.Sin(r);
        return new Affine2D(c, s, -s, c, 0, 0);
    }

    /// <summary>Đối xứng qua trục X (y → -y).</summary>
    public static Affine2D MirrorAboutX { get; } = new(1, 0, 0, -1, 0, 0);

    /// <summary>Đối xứng qua trục Y (x → -x).</summary>
    public static Affine2D MirrorAboutY { get; } = new(-1, 0, 0, 1, 0, 0);

    public double Determinant => A * D - B * C;

    public Point2D Apply(Point2D p) => new(A * p.X + C * p.Y + Tx, B * p.X + D * p.Y + Ty);

    /// <summary>Áp dụng "first" trước rồi "this" sau: result(p) = this(first(p)).</summary>
    public Affine2D After(Affine2D first) => new(
        A * first.A + C * first.B,
        B * first.A + D * first.B,
        A * first.C + C * first.D,
        B * first.C + D * first.D,
        A * first.Tx + C * first.Ty + Tx,
        B * first.Tx + D * first.Ty + Ty);

    public Affine2D Invert()
    {
        double det = Determinant;
        if (Math.Abs(det) < Tol.Eps) throw new InvalidOperationException("Ma trận suy biến, không đảo được.");
        double ia = D / det, ib = -B / det, ic = -C / det, id = A / det;
        return new Affine2D(ia, ib, ic, id, -(ia * Tx + ic * Ty), -(ib * Tx + id * Ty));
    }
}
