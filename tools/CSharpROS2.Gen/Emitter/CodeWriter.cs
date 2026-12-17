using System.Text;

namespace CSharpROS2.Gen
{
    /// <summary>Accumulates generated source with LF line endings.</summary>
    internal sealed class CodeWriter
    {
        private readonly StringBuilder _sb = new StringBuilder();

        public void Line(string text = "") => _sb.Append(text).Append('\n');

        /// <summary>Appends <paramref name="text"/> as is; it must end with a newline.</summary>
        public void Raw(string text) => _sb.Append(text);

        public override string ToString() => _sb.ToString();
    }
}
