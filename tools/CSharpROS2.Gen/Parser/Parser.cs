// Port of swift-ros2-rosidl SwiftROS2Gen/Parser/Parser.swift (Apache-2.0).

using System;
using System.Collections.Generic;
using System.Linq;

namespace CSharpROS2.Gen
{
    /// <summary>Parses <c>.msg</c>, <c>.srv</c> and <c>.action</c> source text.</summary>
    public static class Parser
    {
        private static readonly char[] Whitespaces = { ' ', '\t' };

        public static IdlFile ParseMessage(string source, string file, string package, string typeName) =>
            ParseMessage(source, file, package, typeName, 1);

        /// <summary><paramref name="firstLine"/> is the line of <paramref name="file"/> that <paramref name="source"/> starts at.</summary>
        internal static IdlFile ParseMessage(string source, string file, string package, string typeName, int firstLine)
        {
            var fields = new List<IdlField>();
            var constants = new List<IdlConstant>();
            var rawLines = NormalizeLineEndings(source).Split('\n');
            for (int index = 0; index < rawLines.Length; index++)
            {
                int lineNumber = firstLine + index;
                string stripped = StripCommentAndTrim(rawLines[index]);
                if (stripped.Length == 0) continue;
                int firstSpace = IndexOfWhitespace(stripped);
                if (firstSpace < 0)
                    throw new ParseError(file, lineNumber, $"expected '<type> <name>'; got '{stripped}'");
                string typeToken = stripped.Substring(0, firstSpace);
                string rest = stripped.Substring(firstSpace + 1).Trim(Whitespaces);
                if (rest.Length == 0)
                    throw new ParseError(file, lineNumber, $"expected '<type> <name>'; got '{stripped}'");

                // Constant detection: `<UPPER_SNAKE_NAME> = <value>` after the type.
                int eqIdx = rest.IndexOf('=');
                if (eqIdx >= 0)
                {
                    string preEq = rest.Substring(0, eqIdx).Trim(Whitespaces);
                    if (preEq.Length > 0 && !preEq.Any(char.IsWhiteSpace) && IsUpperSnakeIdent(preEq))
                    {
                        if (!PrimitiveTypes.TryParse(typeToken, out var prim))
                            throw new ParseError(file, lineNumber,
                                $"constant must have primitive type; got '{typeToken}' for '{preEq}'");
                        string value = rest.Substring(eqIdx + 1).Trim(Whitespaces);
                        if (value.Length == 0)
                            throw new ParseError(file, lineNumber, $"constant '{preEq}' has no value after '='");
                        constants.Add(new IdlConstant(preEq, prim, value, lineNumber));
                        continue;
                    }
                }

                // Field path: `<typeToken> <name> [defaultExpr]`.
                string nameToken;
                string? defaultExpression;
                int nameEnd = IndexOfWhitespace(rest);
                if (nameEnd >= 0)
                {
                    nameToken = rest.Substring(0, nameEnd);
                    string tail = rest.Substring(nameEnd + 1).Trim(Whitespaces);
                    defaultExpression = tail.Length == 0 ? null : tail;
                }
                else
                {
                    nameToken = rest;
                    defaultExpression = null;
                }

                var fieldType = ParseTypeToken(typeToken, file, lineNumber);
                RejectWString(fieldType, file, lineNumber);
                ValidateFieldName(nameToken, file, lineNumber);
                fields.Add(new IdlField(nameToken, fieldType, defaultExpression, lineNumber));
            }
            return new IdlFile(package, typeName, fields, constants);
        }

        /// <summary>Parses a <c>.srv</c> source: exactly one <c>---</c> separator line.</summary>
        public static IdlService ParseService(string source, string file, string package, string typeName)
        {
            var lines = NormalizeLineEndings(source).Split('\n');
            var separators = SeparatorIndices(lines);
            if (separators.Count != 1)
                throw new ParseError(file, 1,
                    $"expected exactly one '---' separator in service '{typeName}' (found {separators.Count})");
            int sep = separators[0];
            string reqText = string.Join("\n", lines.Take(sep)) + "\n";
            string resText = string.Join("\n", lines.Skip(sep + 1));
            var req = ParseMessage(reqText, file, package, typeName + "_Request");
            var res = ParseMessage(resText, file, package, typeName + "_Response", sep + 2);
            return new IdlService(package, typeName, req, res);
        }

        /// <summary>Parses a <c>.action</c> source: exactly two <c>---</c> separator lines.</summary>
        public static IdlAction ParseAction(string source, string file, string package, string typeName)
        {
            var lines = NormalizeLineEndings(source).Split('\n');
            var separators = SeparatorIndices(lines);
            if (separators.Count != 2)
                throw new ParseError(file, 1,
                    $"expected exactly two '---' separators in action '{typeName}' (found {separators.Count})");
            int goalSep = separators[0];
            int resultSep = separators[1];
            string goalText = string.Join("\n", lines.Take(goalSep)) + "\n";
            string resultText = string.Join("\n", lines.Skip(goalSep + 1).Take(resultSep - goalSep - 1)) + "\n";
            string feedbackText = string.Join("\n", lines.Skip(resultSep + 1));
            var goal = ParseMessage(goalText, file, package, typeName + "_Goal");
            var result = ParseMessage(resultText, file, package, typeName + "_Result", goalSep + 2);
            var feedback = ParseMessage(feedbackText, file, package, typeName + "_Feedback", resultSep + 2);
            return new IdlAction(package, typeName, goal, result, feedback);
        }

        private static List<int> SeparatorIndices(string[] lines)
        {
            var result = new List<int>();
            for (int i = 0; i < lines.Length; i++)
                if (StripCommentAndTrim(lines[i]) == "---") result.Add(i);
            return result;
        }

        private static int IndexOfWhitespace(string s)
        {
            for (int i = 0; i < s.Length; i++)
                if (char.IsWhiteSpace(s[i])) return i;
            return -1;
        }

        /// <summary><c>[A-Z_][A-Z0-9_]*</c>: the rosidl convention for constant names.</summary>
        internal static bool IsUpperSnakeIdent(string s)
        {
            if (s.Length == 0) return false;
            char first = s[0];
            if (!(char.IsLetter(first) || first == '_')) return false;
            if (char.IsLetter(first) && !char.IsUpper(first)) return false;
            return s.All(ch => (char.IsLetter(ch) && char.IsUpper(ch)) || char.IsDigit(ch) || ch == '_');
        }

        /// <summary>Replaces <c>\r\n</c> with <c>\n</c>.</summary>
        internal static string NormalizeLineEndings(string source) =>
            source.Contains('\r') ? source.Replace("\r\n", "\n") : source;

        internal static string StripCommentAndTrim(string line)
        {
            string trimmed = line.EndsWith("\r", StringComparison.Ordinal) ? line.Substring(0, line.Length - 1) : line;
            int hash = trimmed.IndexOf('#');
            if (hash >= 0) trimmed = trimmed.Substring(0, hash);
            return trimmed.Trim(Whitespaces);
        }

        internal static void ValidateFieldName(string name, string file, int line)
        {
            if (name.Length == 0) throw new ParseError(file, line, "empty field name");
            char first = name[0];
            if (!(char.IsLetter(first) || first == '_'))
                throw new ParseError(file, line, $"field name must start with a letter or underscore: '{name}'");
            foreach (char ch in name)
                if (!(char.IsLetter(ch) || char.IsDigit(ch) || ch == '_'))
                    throw new ParseError(file, line, $"field name contains invalid character '{ch}': '{name}'");
        }

        /// <summary>Decomposes <c>uint8[16]</c>, <c>float32[&lt;=8]</c>, <c>string&lt;=255</c> or <c>geometry_msgs/Vector3[]</c>.</summary>
        internal static IdlFieldType ParseTypeToken(string token, string file, int line)
        {
            int openIdx = token.IndexOf('[');
            if (openIdx >= 0)
            {
                int closeIdx = token.LastIndexOf(']');
                if (closeIdx < 0 || closeIdx <= openIdx)
                    throw new ParseError(file, line, $"malformed array/sequence token '{token}' — missing ']'");
                if (closeIdx != token.Length - 1)
                    throw new ParseError(file, line, $"trailing characters after ']' in type token '{token}'");
                string baseToken = token.Substring(0, openIdx);
                string inside = token.Substring(openIdx + 1, closeIdx - openIdx - 1);
                var element = ParseElementTypeToken(baseToken, file, line);
                if (inside.Length == 0) return new IdlFieldType.Sequence(element, null);
                if (inside.StartsWith("<=", StringComparison.Ordinal))
                {
                    if (!TryParsePositiveInt(inside.Substring(2), out int n))
                        throw new ParseError(file, line, $"invalid bounded-sequence size '{inside}' in '{token}'");
                    return new IdlFieldType.Sequence(element, n);
                }
                if (!TryParsePositiveInt(inside, out int length))
                    throw new ParseError(file, line, $"invalid fixed-array size '{inside}' in '{token}'");
                return new IdlFieldType.Array(element, length);
            }
            return ParseElementTypeToken(token, file, line);
        }

        /// <summary>Swift <c>Int(text)</c> &gt; 0: an optional sign and ASCII digits only.</summary>
        private static bool TryParsePositiveInt(string text, out int value) =>
            int.TryParse(text, System.Globalization.NumberStyles.AllowLeadingSign,
                System.Globalization.CultureInfo.InvariantCulture, out value) && value > 0;

        internal static IdlFieldType ParseElementTypeToken(string token, string file, int line) =>
            token.Contains("<=") ? ParseBoundedStringToken(token, file, line) : ParseScalarTypeToken(token, file, line);

        internal static IdlFieldType ParseBoundedStringToken(string token, string file, int line)
        {
            int leq = token.IndexOf("<=", StringComparison.Ordinal);
            string head = token.Substring(0, leq);
            string tail = token.Substring(leq + 2);
            if (!TryParsePositiveInt(tail, out int n))
                throw new ParseError(file, line, $"invalid bounded-string size in '{token}'");
            return head switch
            {
                "string" => new IdlFieldType.BoundedString(false, n),
                "wstring" => new IdlFieldType.BoundedString(true, n),
                _ => throw new ParseError(file, line, $"'<=' suffix only valid on string/wstring; got '{head}'"),
            };
        }

        /// <summary>
        /// Rejects a field type that is, or holds, a <c>wstring</c>: rosidl encodes it as UTF-16 code
        /// units with a layout that differs between RMWs.
        /// </summary>
        internal static void RejectWString(IdlFieldType type, string file, int line)
        {
            switch (type)
            {
                case IdlFieldType.Primitive { Type: PrimitiveType.WString }:
                case IdlFieldType.BoundedString { IsWide: true }:
                    throw new ParseError(file, line, "wstring is not supported yet");
                case IdlFieldType.Array a:
                    RejectWString(a.Element, file, line);
                    break;
                case IdlFieldType.Sequence s:
                    RejectWString(s.Element, file, line);
                    break;
            }
        }

        internal static IdlFieldType ParseScalarTypeToken(string token, string file, int line)
        {
            if (PrimitiveTypes.TryParse(token, out var prim)) return new IdlFieldType.Primitive(prim);
            int slash = token.IndexOf('/');
            if (slash >= 0)
            {
                string pkgPart = token.Substring(0, slash);
                string typePart = token.Substring(slash + 1);
                if (!IsValidPackageName(pkgPart) || !IsValidTypeName(typePart))
                    throw new ParseError(file, line, $"unsupported type '{token}'");
                return new IdlFieldType.Nested(pkgPart, typePart);
            }
            if (!IsValidTypeName(token)) throw new ParseError(file, line, $"unsupported type '{token}'");
            return new IdlFieldType.Nested(null, token);
        }

        internal static bool IsValidTypeName(string s) =>
            s.Length > 0 && char.IsUpper(s[0]) && s.All(c => char.IsLetter(c) || char.IsDigit(c) || c == '_');

        internal static bool IsValidPackageName(string s) =>
            s.Length > 0 && (char.IsLetter(s[0]) || s[0] == '_') && s.All(c => char.IsLetter(c) || char.IsDigit(c) || c == '_');
    }
}
