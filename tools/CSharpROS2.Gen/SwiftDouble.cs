// Swift's `Double(String)` parsing and `String(Double)` (description) formatting, so default
// values and constants are written into message definitions exactly as the Swift generator
// writes them.

using System;
using System.Globalization;
using System.Text;

namespace CSharpROS2.Gen
{
    internal static class SwiftDouble
    {
        /// <summary>Swift <c>Double(text)</c>: decimal, or <c>inf</c>/<c>infinity</c>/<c>nan</c> in any case, with a sign.</summary>
        public static bool TryParse(string text, out double value)
        {
            value = 0;
            if (text.Length == 0) return false;
            string body = text;
            bool negative = false;
            if (body[0] == '+' || body[0] == '-')
            {
                negative = body[0] == '-';
                body = body.Substring(1);
            }
            switch (body.ToLowerInvariant())
            {
                case "inf":
                case "infinity":
                    value = negative ? double.NegativeInfinity : double.PositiveInfinity;
                    return true;
                case "nan":
                    value = double.NaN;
                    return true;
            }
            if (body.Length == 0 || !(char.IsDigit(body[0]) || body[0] == '.')) return false;
            if (!double.TryParse(body, NumberStyles.AllowDecimalPoint | NumberStyles.AllowExponent,
                    CultureInfo.InvariantCulture, out value))
                return false;
            if (negative) value = -value;
            return true;
        }

        /// <summary>Swift <c>String(d)</c>: shortest round-trip digits, <c>1.0</c>, <c>0.0001</c>, <c>1e-05</c>.</summary>
        public static string Format(double d)
        {
            if (double.IsNaN(d)) return "nan";
            if (double.IsPositiveInfinity(d)) return "inf";
            if (double.IsNegativeInfinity(d)) return "-inf";
            if (d == 0) return BitConverter.DoubleToInt64Bits(d) < 0 ? "-0.0" : "0.0";

            // Shortest round-trip digits and the decimal exponent of the first digit.
            string shortest = Math.Abs(d).ToString("R", CultureInfo.InvariantCulture);
            ParseDigits(shortest, out string digits, out int exp10);

            var sb = new StringBuilder();
            if (d < 0) sb.Append('-');
            if (exp10 < -4 || Math.Abs(d) > 18014398509481984.0) // 2^54, as SwiftDtoa decides
            {
                sb.Append(digits[0]);
                if (digits.Length > 1) sb.Append('.').Append(digits, 1, digits.Length - 1);
                sb.Append('e').Append(exp10 < 0 ? '-' : '+');
                sb.Append(Math.Abs(exp10).ToString("00", CultureInfo.InvariantCulture));
                return sb.ToString();
            }
            if (exp10 >= 0)
            {
                string intPart = digits.Length > exp10 + 1 ? digits.Substring(0, exp10 + 1) : digits.PadRight(exp10 + 1, '0');
                string frac = digits.Length > exp10 + 1 ? digits.Substring(exp10 + 1) : "0";
                sb.Append(intPart).Append('.').Append(frac);
            }
            else
            {
                sb.Append("0.").Append('0', -exp10 - 1).Append(digits);
            }
            return sb.ToString();
        }

        /// <summary>Splits a positive "R" string into significant digits and the exponent of the first one.</summary>
        private static void ParseDigits(string s, out string digits, out int exp10)
        {
            int exponent = 0;
            int e = s.IndexOfAny(new[] { 'E', 'e' });
            if (e >= 0)
            {
                exponent = int.Parse(s.Substring(e + 1), NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture);
                s = s.Substring(0, e);
            }
            int dot = s.IndexOf('.');
            string intPart = dot >= 0 ? s.Substring(0, dot) : s;
            string fracPart = dot >= 0 ? s.Substring(dot + 1) : "";
            string all = intPart + fracPart;
            int leadingZeros = 0;
            while (leadingZeros < all.Length - 1 && all[leadingZeros] == '0') leadingZeros++;
            digits = all.Substring(leadingZeros).TrimEnd('0');
            if (digits.Length == 0) digits = "0";
            exp10 = intPart.Length - 1 - leadingZeros + exponent;
        }
    }
}
