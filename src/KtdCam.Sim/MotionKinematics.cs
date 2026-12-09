namespace KtdCam.Sim;

/// <summary>
/// Bộ tính thời gian chuyển động theo profile vận tốc hình thang (hoặc tam giác với đoạn ngắn).
/// </summary>
public static class MotionKinematics
{
    /// <summary>
    /// Tính thời gian (giây) đi hết quãng đường distanceMm với tốc độ mục tiêu feedMmPerMin và gia tốc accelMmS2.
    /// </summary>
    public static double TrapezoidalTimeSec(double distanceMm, double feedMmPerMin, double accelMmS2)
    {
        if (distanceMm <= 1e-12)
        {
            return 0.0;
        }

        double v = feedMmPerMin / 60.0;
        if (v <= 1e-12)
        {
            return 0.0;
        }

        if (accelMmS2 <= 1e-12)
        {
            return distanceMm / v;
        }

        double rampDist = (v * v) / accelMmS2;
        if (distanceMm >= rampDist)
        {
            // Profile hình thang: t = L/v + v/a
            return (distanceMm / v) + (v / accelMmS2);
        }

        // Profile tam giác: không kịp đạt vận tốc đỉnh v
        return 2.0 * Math.Sqrt(distanceMm / accelMmS2);
    }

    /// <summary>
    /// Tính vị trí chuẩn hóa s in [0, 1] tại thời điểm elapsedSec trong tổng thời gian totalSec
    /// theo profile hình thang/tam giác.
    /// </summary>
    public static double NormalizedProgress(double elapsedSec, double distanceMm, double feedMmPerMin, double accelMmS2)
    {
        if (distanceMm <= 1e-12 || elapsedSec <= 0)
        {
            return 0.0;
        }

        double total = TrapezoidalTimeSec(distanceMm, feedMmPerMin, accelMmS2);
        if (total <= 1e-12 || elapsedSec >= total)
        {
            return 1.0;
        }

        double v = feedMmPerMin / 60.0;
        if (accelMmS2 <= 1e-12)
        {
            return Math.Clamp(elapsedSec / total, 0.0, 1.0);
        }

        double rampDist = (v * v) / accelMmS2;
        double covered;
        if (distanceMm >= rampDist)
        {
            double tAccel = v / accelMmS2;
            double tDecelStart = total - tAccel;
            if (elapsedSec <= tAccel)
            {
                covered = 0.5 * accelMmS2 * elapsedSec * elapsedSec;
            }
            else if (elapsedSec <= tDecelStart)
            {
                double dAccel = 0.5 * accelMmS2 * tAccel * tAccel;
                covered = dAccel + v * (elapsedSec - tAccel);
            }
            else
            {
                double rem = total - elapsedSec;
                covered = distanceMm - 0.5 * accelMmS2 * rem * rem;
            }
        }
        else
        {
            double halfT = total * 0.5;
            if (elapsedSec <= halfT)
            {
                covered = 0.5 * accelMmS2 * elapsedSec * elapsedSec;
            }
            else
            {
                double rem = total - elapsedSec;
                covered = distanceMm - 0.5 * accelMmS2 * rem * rem;
            }
        }

        return Math.Clamp(covered / distanceMm, 0.0, 1.0);
    }

    /// <summary>
    /// Tính thời gian chạy nhanh G00 đồng thời 3 trục: max(t_XY, t_Z).
    /// </summary>
    public static double RapidTimeSec(double distXY, double distZ, double rapidXY, double rapidZ, double accelMmS2)
    {
        double tXY = TrapezoidalTimeSec(distXY, rapidXY, accelMmS2);
        double tZ = TrapezoidalTimeSec(distZ, rapidZ, accelMmS2);
        return Math.Max(tXY, tZ);
    }
}
