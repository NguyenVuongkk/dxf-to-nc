using System.Globalization;
using System.Text;

namespace KtdCam.Post;

/// <summary>
/// Định dạng số Fanuc IS-B (luôn có dấu chấm thập phân, không "-0.", bỏ số 0 thừa)
/// và chuẩn hóa comment in hoa ASCII không dấu (đ→D, không lồng ngoặc).
/// </summary>
public static class FanucFormatter
{
    public static double Round(double value, int decimals = 3)
    {
        double rounded = Math.Round(value, Math.Clamp(decimals, 1, 6), MidpointRounding.AwayFromZero);
        return Math.Abs(rounded) < Math.Pow(10, -decimals) * 0.5 ? 0.0 : rounded;
    }

    /// <summary>
    /// Định dạng giá trị tọa độ / bán kính / bước tiến Fanuc: luôn có dấu chấm (X10., X12.5, X-0.002), không "-0.".
    /// </summary>
    public static string FormatDecimal(double value, int decimals = 3)
    {
        double r = Round(value, decimals);
        if (r == 0.0)
        {
            return "0.";
        }

        string fmt = "0." + new string('#', Math.Clamp(decimals, 1, 6));
        string s = r.ToString(fmt, CultureInfo.InvariantCulture);
        if (s == "-0" || s == "-0.")
        {
            return "0.";
        }

        if (!s.Contains('.'))
        {
            s += ".";
        }

        return s;
    }

    public static string SanitizeComment(string raw)
    {
        if (string.IsNullOrWhiteSpace(raw))
        {
            return string.Empty;
        }

        // Bỏ dấu tiếng Việt (đ -> D, Đ -> D, chuẩn hóa NFD bỏ dấu thanh/mũ)
        string replaced = raw.Replace('đ', 'd').Replace('Đ', 'D');
        string decomposed = replaced.Normalize(NormalizationForm.FormD);
        var sb = new StringBuilder(decomposed.Length);

        foreach (char ch in decomposed)
        {
            var cat = CharUnicodeInfo.GetUnicodeCategory(ch);
            if (cat == UnicodeCategory.NonSpacingMark)
            {
                continue;
            }

            char c = char.ToUpperInvariant(ch);
            if (c is '(' or ')')
            {
                c = ' ';
            }

            if (c >= 32 && c <= 126)
            {
                sb.Append(c);
            }
            else if (c == 'Ø' || ch == 'ø')
            {
                sb.Append('D');
            }
        }

        return sb.ToString().Trim();
    }
}
