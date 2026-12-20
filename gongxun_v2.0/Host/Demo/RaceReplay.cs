using System;
using System.Diagnostics;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using System.Linq;

namespace Gongxun.Host
{
    // 直接跑同一套 C 代码。进程仅通过 stdin / stdout 交换文本，没有串口驱动。
    internal static class RaceReplay
    {
        public static bool Valid(string text)
        {
            if (!Regex.IsMatch(text, @"^[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}$")) return false;
            string[] groups = text.Split('+');
            return groups.All(g => g.Distinct().Count() == 3) &&
                   groups[0].OrderBy(c => c).SequenceEqual(groups[2].OrderBy(c => c));
        }

        public static string[] Run(string code, int scene, string input, int waitMs = 3000)
        {
            if (!Valid(code) || scene < 0 || scene > 3) throw new ArgumentException("任务码或场景无效。");
            if (waitMs < 0 || waitMs > 22000) throw new ArgumentOutOfRangeException("waitMs");
            string root = AppDomain.CurrentDomain.BaseDirectory;
            string exe = Path.Combine(root, "Host", "bin", "Gongxun.Replay.exe");
            if (!File.Exists(exe)) exe = Path.Combine(root, "Gongxun.Replay.exe");
            if (!File.Exists(exe)) throw new FileNotFoundException("请用 Host/build.ps1 重新生成电脑演练程序。");
            var options = new ProcessStartInfo(exe, code + " " + scene + " --config " + waitMs) {
                UseShellExecute = false, CreateNoWindow = true,
                RedirectStandardInput = true, RedirectStandardOutput = true
            };
            using (Process proc = Process.Start(options))
            {
                var read = proc.StandardOutput.ReadToEndAsync();
                proc.StandardInput.Write(input);
                proc.StandardInput.Close();
                if (!proc.WaitForExit(5000)) {
                    proc.Kill();
                    throw new TimeoutException("演练超时，已结束本次电脑演练。");
                }
                if (proc.ExitCode != 0) throw new InvalidDataException("演练程序和参数表不匹配，请重新构建。");
                return read.Result.Split(new [] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
            }
        }

        public static string Input(RaceProfile profile)
        {
            var text = new StringBuilder();
            foreach (var f in profile.Fields) text.AppendLine(f.Value.ToString());
            text.AppendLine(profile.Hash.ToString());
            return text.ToString();
        }
    }
}
