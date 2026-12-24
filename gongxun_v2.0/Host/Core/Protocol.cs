using System;
using System.Collections.Generic;
using System.Globalization;

namespace Gongxun.Host
{
    // One protocol line. Unknown messages still reach the terminal unchanged.
    internal sealed class Frame
    {
        public readonly string[] Words;
        private readonly Dictionary<string,string> fields = new Dictionary<string,string>();
        public Frame(string line)
        {
            Words = line.Split(new[] {' '}, StringSplitOptions.RemoveEmptyEntries);
            foreach (string token in Words)
            {
                int at = token.IndexOf('=');
                if (at > 0 && at < token.Length - 1)
                    fields[token.Substring(0,at)] = token.Substring(at+1);
            }
        }

        public string Word(int i) { return i < Words.Length ? Words[i] : ""; }
        public string Type { get { return Word(0); } }
        public string Get(string key)
        {
            string value;
            return fields.TryGetValue(key, out value) ? value : "—";
        }

        public string Scaled(string key, double divisor, string suffix)
        {
            long value;
            if (!long.TryParse(Get(key), NumberStyles.Integer, CultureInfo.InvariantCulture, out value))
                return "—";
            return (value/divisor).ToString("0.##", CultureInfo.InvariantCulture) + suffix;
        }

        public static string RunTime(string raw)
        {
            uint ms;
            if (!uint.TryParse(raw, out ms)) return "—";
            return String.Format("{0:00}:{1:00}:{2:00}", ms/3600000, ms/60000%60, ms/1000%60);
        }
    }

    internal static class Protocol
    {
        public static bool IsCommand(string line)
        {
            if (String.IsNullOrWhiteSpace(line) || line.Length>79) return false;
            foreach (char c in line) if (c < 32 || c > 126) return false;
            return true;
        }

        public static bool IsPulse(string line)
        {
            var f = new Frame(line);
            return (f.Type == "pwm" && !(f.Words.Length == 2 && (f.Word(1) == "off" || f.Word(1) == "status"))) ||
                   (f.Type == "cfg" && (f.Word(1) == "pulse" || f.Word(1) == "hold"));
        }
    }
}
