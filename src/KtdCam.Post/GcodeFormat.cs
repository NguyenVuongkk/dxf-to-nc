using System.Globalization;
using System.Text;

namespace KtdCam.Post;

/// <summary>Định dạng số và chú thích cho G-code Fanuc (chỉ ASCII).</summary>
public static class GcodeFormat
{
    /// <summary>
    /// Số có dấu chấm thập phân, làm tròn theo <paramref name="decimals"/> chữ số lẻ, bỏ số 0 thừa
    /// (10 → "10.", 12.5 → "12.5", -0.002 → "-0.002"); không bao giờ ghi "-0.".
    /// </summary>
    public static string Num(double v, int decimals = 3)
    {
        double r = Round(v, decimals);
        if (r == 0) r = 0; // loại -0
        string s = r.ToString("F" + decimals, CultureInfo.InvariantCulture);
        if (s.Contains('.'))
        {
            s = s.TrimEnd('0');
            if (!s.EndsWith('.')) return s;
        }
        else s += ".";
        return s;
    }

    public static double Round(double v, int decimals)
    {
        double r = Math.Round(v, decimals, MidpointRounding.AwayFromZero);
        return r == 0 ? 0 : r;
    }

    /// <summary>Số nguyên không dấu chấm (S, T, H, D, M, O, P).</summary>
    public static string Int(double v) => ((long)Math.Round(v, MidpointRounding.AwayFromZero)).ToString(CultureInfo.InvariantCulture);

    /// <summary>
    /// Chú thích an toàn cho Fanuc: chữ in hoa ASCII, bỏ dấu tiếng Việt (đ→D), không ngoặc lồng, không ký tự lạ.
    /// </summary>
    public static string Comment(string text)
    {
        if (string.IsNullOrWhiteSpace(text)) return "";
        var d = text.Replace('đ', 'd').Replace('Đ', 'D').Normalize(NormalizationForm.FormD);
        var sb = new StringBuilder(d.Length);
        foreach (char ch in d)
        {
            if (System.Globalization.CharUnicodeInfo.GetUnicodeCategory(ch) == UnicodeCategory.NonSpacingMark) continue;
            char u = char.ToUpperInvariant(ch);
            if ((u >= 'A' && u <= 'Z') || (u >= '0' && u <= '9') || " .,+-*/:=#_".Contains(u)) sb.Append(u);
            else sb.Append(' ');
        }
        return string.Join(' ', sb.ToString().Split(' ', StringSplitOptions.RemoveEmptyEntries));
    }
}
