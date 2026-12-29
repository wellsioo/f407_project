using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using System.Text.RegularExpressions;

namespace Gongxun.Host
{
    internal sealed class RaceField
    {
        public string Key, Group, Label, Unit;
        public int Initial, Min, Max, Value;
    }

    // 与固件共用 Config/race_fields.def。协议与档案用整数，界面在 Display 和 EditDisplay 转换单位。
    internal sealed class RaceProfile
    {
        public readonly List<RaceField> Fields = new List<RaceField>();
        // Only the importer uses the historical wire order. Shared fields keep
        // the same object so the old checksum is verified before migration.
        internal readonly List<RaceField> LegacyFields = new List<RaceField>();
        public readonly HashSet<string> Measured = new HashSet<string>();
        public readonly HashSet<string> Invalid = new HashSet<string>();
        public readonly Dictionary<string, string> Unparsed = new Dictionary<string, string>();
        public string[] Groups { get { return Fields.Select(f => f.Group).Distinct().ToArray(); } }
        public uint? BoardHash, BenchHash;
        private readonly int[] sockets = new int[9];
        private bool socketsKnown;
        public bool BenchSynced { get { return Synced || (!Busy && Invalid.Count == 0 && BenchHash == Hash); } }

        // 调端点时可以继续使用同一组已验证的物理插座与脉宽限制。
        public void RememberSockets()
        {
            socketsKnown = BoardHash == Hash || BenchHash == Hash;
            for (int role = 0; role < 3; role++) {
                string prefix = "servo[" + role + "].";
                sockets[3*role] = this[prefix+"port"].Value;
                sockets[3*role+1] = this[prefix+"low"].Value;
                sockets[3*role+2] = this[prefix+"high"].Value;
            }
        }

        // 与固件 wiring_mismatch 对应。0 表示机构固定，其他端口须和本车接线一致。
        public bool WiringMismatch { get { return ServoMismatch || this["screen_port"].Value == 5; } }

        public bool ServoMismatch
        {
            get {
                for (int i = 0; i < 3; ++i) {
                    var port = this["servo[" + i + "].port"];
                    if (port.Value != 0 && port.Value != port.Initial) return true;
                }
                return false;
            }
        }

        public void RestorePorts()
        {
            if (Busy || !WiringMismatch) return;
            if (ServoMismatch) {
                for (int i = 0; i < 3; ++i) {
                    var port = this["servo[" + i + "].port"];
                    Edit(port, port.Initial.ToString(CultureInfo.InvariantCulture));
                }
            }
            var screen = this["screen_port"];
            if (screen.Value == 5) Edit(screen, screen.Initial.ToString(CultureInfo.InvariantCulture));
            BoardHash = BenchHash = null;
            socketsKnown = false;
        }

        public bool CanPulse(int role)
        {
            if (WiringMismatch) return false;
            if (!socketsKnown || Busy || Invalid.Count > 0 || (!BoardHash.HasValue && !BenchHash.HasValue)) return false;
            string prefix = "servo[" + role + "].";
            return sockets[3*role] == this[prefix+"port"].Value &&
                   sockets[3*role+1] == this[prefix+"low"].Value &&
                   sockets[3*role+2] == this[prefix+"high"].Value;
        }
        // 页面按钮和手输命令共用板端已确认的插座及范围，示教中改动端点不改变保护范围。
        public bool CanSendServo(Frame request)
        {
            int port, us;
            if (request.Type != "cfg" || request.Words.Length != 4 ||
                (request.Word(1) != "pulse" && request.Word(1) != "hold") ||
                !int.TryParse(request.Word(2), NumberStyles.None, CultureInfo.InvariantCulture, out port) ||
                !int.TryParse(request.Word(3), NumberStyles.None, CultureInfo.InvariantCulture, out us)) return false;
            if (port < 1 || port > 4) return false;
            for (int role = 0; role < 3; ++role) {
                int i = role * 3;
                if (sockets[i] == port && CanPulse(role) && us >= sockets[i+1] && us <= sockets[i+2]) return true;
            }
            return false;
        }

        public bool Busy;
        public bool Synced { get { return !Busy && Invalid.Count == 0 && BoardHash == Hash; } }
        public RaceField this[string key] { get { return Fields.Single(f => f.Key == key); } }

        internal bool TryTrayLiftLimit(out int limit)
        {
            int sign = this["lift_sign"].Value;
            int safe = this["safe_lift"].Value;
            int configured = this["tray_depth"].Value;
            int depth = configured;
            limit = safe;
            if (sign != -1 && sign != 1) return false;
            if (depth == 0) {
                depth = Enumerable.Range(1, 3)
                    .Min(i => (safe - this["pose[" + i + "].lift"].Value) * sign);
            }
            int low = this["axis[1].min"].Value, high = this["axis[1].max"].Value;
            limit = safe - Math.Max(0,depth) * sign;
            if (configured != 0) return limit >= low && limit <= high;
            // 旧档的默认车槽高度可能在本次示教范围之外，软限位仍约束有效边界。
            limit = sign > 0 ? Math.Max(limit,low) : Math.Min(limit,high);
            return true;
        }

        public RaceProfile()
        {
            using (var s = Assembly.GetExecutingAssembly().GetManifestResourceStream("race_fields.def"))
            using (var reader = new StreamReader(s, Encoding.UTF8))
            {
                string line;
                bool historical=true;
                while ((line = reader.ReadLine()) != null)
                {
                    if (line=="#ifndef GX_LEGACY_LAYOUT")historical=false;
                    if (line.StartsWith("LEGACY(")) {
                        string[] parts=line.Substring(7).TrimEnd(')').Split(',');
                        LegacyFields.Add(new RaceField { Key=parts[0],Value=int.Parse(parts[1]),
                            Min=int.Parse(parts[2]),Max=int.Parse(parts[3]) });
                        continue;
                    }
                    if (!line.StartsWith("FIELD(")) continue;
                    var m = Regex.Match(line,
                        @"^FIELD\(([^,]+), (-?\d+), (-?\d+), (-?\d+)\)\s*/\* (.+?) \| (.+?) \| (.*?) \*/$");
                    if (!m.Success) throw new InvalidDataException(line);
                    var g = m.Groups;
                    var f = new RaceField {
                        Key = g[1].Value, Initial = int.Parse(g[2].Value),
                        Min = int.Parse(g[3].Value), Max = int.Parse(g[4].Value),
                        Group = g[5].Value, Label = g[6].Value, Unit = g[7].Value
                    };
                    f.Value = f.Initial;
                    Fields.Add(f);
                    if(historical)LegacyFields.Add(f);
                }
            }
            if (Fields.Count == 0 || Fields.Select(f => f.Key).Distinct().Count() != Fields.Count)
                throw new InvalidDataException("比赛参数表为空或键名重复");
        }

        public uint Hash { get { return HashFields(Fields); } }

        internal static uint HashFields(IEnumerable<RaceField> fields)
        {
            unchecked
            {
                uint h = 2166136261U;
                foreach (var f in fields)
                {
                    foreach (char c in f.Key) h = (h ^ c) * 16777619U;
                    uint n = (uint)f.Value;
                    for (int k = 0; k < 4; k++) {
                        h = (h ^ (n & 255U)) * 16777619U;
                        n >>= 8;
                    }
                }
                return h;
            }
        }

        public int MeasuredMask
        {
            get {
                var groups = Groups;
                int mask = 0;
                for (int i = 0; i < groups.Length; ++i)
                    if (Measured.Contains(groups[i])) mask |= 1 << i;
                return mask;
            }
            set {
                var groups = Groups;
                Measured.Clear();
                for (int i = 0; i < groups.Length; ++i)
                    if ((value & (1 << i)) != 0) Measured.Add(groups[i]);
            }
        }

        public string StartupProblem(int mode)
        {
            if (WiringMismatch) return RaceMessages.Text("wiring");
            if (Invalid.Count != 0) return InvalidMessage();
            if (mode < 0 || mode >= BoardProfile.Modes.Length) return "请选择上电方式。";
            if ((mode == 1 || mode == BoardProfile.TeachMarks) && !Measured.Contains("三轴软限位"))
                return "请先实测并勾选三轴软限位，确认收车标记。";
            if (mode == 2) {
                if (this["chassis_only"].Value != 0) return "请关闭纯底盘巡航再保存整场待赛。";
                string missing = Missing(0);
                if (missing.Length > 0) return "还需实测并确认 " + missing;
            }
            return null;
        }

        public static int Factor(RaceField f)
        {
            if (f.Key == "boot_md") return 1000;
            if (f.Unit == "µm" || f.Key == "ratio_milli") return 1000;
            if (f.Unit == "× 100") return 100;
            return 1;
        }

        public static string Unit(RaceField f)
        {
            if (f.Key == "boot_md") return "°";
            if (f.Unit == "µm") return "mm";
            if (f.Key == "ratio_milli") return "倍";
            return Factor(f) == 100 ? "系数" : f.Unit;
        }

        public static string Display(RaceField f, int value)
        {
            return ((decimal)value / Factor(f)).ToString("0.###", CultureInfo.InvariantCulture);
        }

        public bool EditDisplay(RaceField f, string text)
        {
            if (Factor(f) == 1) return Edit(f, text);
            decimal value;
            if (decimal.TryParse(text, NumberStyles.AllowLeadingSign | NumberStyles.AllowDecimalPoint,
                    CultureInfo.InvariantCulture, out value) && value >= -1000000 && value <= 1000000) {
                value *= Factor(f);
                if (value == decimal.Truncate(value) && value >= f.Min && value <= f.Max)
                    return Edit(f, value.ToString("0", CultureInfo.InvariantCulture));
            }
            Measured.Remove(f.Group);
            Invalid.Add(f.Key);
            Unparsed[f.Key] = text;
            return false;
        }

        public bool Edit(RaceField field, string input)
        {
            int value;
            if (field.Group != "容错与联调") Measured.Remove(field.Group);
            if (!int.TryParse(input, NumberStyles.Integer, CultureInfo.InvariantCulture, out value)
                || value < field.Min || value > field.Max)
            {
                Invalid.Add(field.Key);
                Unparsed[field.Key] = input;
                return false;
            }
            Invalid.Remove(field.Key);
            Unparsed.Remove(field.Key);
            if (field.Value != value && (field.Key.EndsWith("].ppr", StringComparison.Ordinal) ||
                field.Key == "lift_sign" || field.Key == "reach_sign")) {
                // 三轴的脉冲比例、正方向变化后，旧抓放点和视觉换算需要按实物重验。
                Measured.ExceptWith(new[] { "转盘与车槽", "粗加工工位", "暂存下层", "同色码垛", "视觉纠偏" });
            }
            field.Value = value;
            return true;
        }

        public string InvalidMessage()
        {
            var f = Fields.FirstOrDefault(x => Invalid.Contains(x.Key));
            return f == null ? null : f.Group + " · " + f.Label + " 应在 " +
                Display(f, f.Min) + " 到 " + Display(f, f.Max) + " " + Unit(f) + " 之间。";
        }

        public string Missing(int trial, bool blind = false)
        {
            // 单件测试只要求相关机构。软件策略组不强制勾选物理实测。
            var required = new HashSet<string>(Groups);
            required.Remove("容错与联调");
            if (trial > 0)
            {
                int step = (trial - 1) % 12;
                required.Remove("场地与车道");
                required.Remove("底盘与保向");
                required.Remove("雷达舵机");
                if (step < 3 || step >= 9) required.Remove("粗加工工位");
                if (step < 9) required.Remove("暂存下层");
                if (trial < 22) required.Remove("同色码垛");
                if (blind)
                {
                    required.Remove("视觉纠偏");
                    required.Remove("车载显示");
                    required.Remove("通信与超时");
                }
            }
            else if (this["chassis_only"].Value != 0)
            {
                required.Remove("三轴软限位");
                required.Remove("转盘与车槽");
                required.Remove("粗加工工位");
                required.Remove("暂存下层");
                required.Remove("同色码垛");
                required.Remove("夹爪舵机");
                required.Remove("料盘舵机");
                required.Remove("雷达舵机");
                required.Remove("视觉纠偏");
                if (this["screen_port"].Value == 0) required.Remove("车载显示");
            }
            return String.Join("、", Groups.Where(g => required.Contains(g) && !Measured.Contains(g)));
        }

        // 按钮和手输指令共用同一份实测清单。0 为整场，1..24 为单件。
        public string StartProblem(int trial, bool blind = false)
        {
            if (WiringMismatch) return RaceMessages.Text("wiring");
            if (trial < 0 || trial > 24) return "单件序号应为 1 到 24。";
            string missing = Missing(trial, blind);
            if (missing.Length != 0) return "仍需实测并确认  " + missing;
            return Synced ? null : "请先下发当前整表，或读回已应用的主控参数。";
        }

        public void Save(string path)
        {
            File.WriteAllLines(path, ExportLines(), Encoding.UTF8);
        }

        internal List<string> ExportLines()
        {
            if (Invalid.Count != 0) throw new InvalidDataException(InvalidMessage());
            var lines = new List<string> { "# gongxun_v2", "# hash=" + Hash };
            foreach (string group in Groups)
            {
                lines.Add("");
                lines.Add("# " + group);
                if (Measured.Contains(group)) lines.Add("# measured=" + group);
                foreach (var f in Fields.Where(x => x.Group == group))
                    lines.Add(f.Key + "=" + f.Value.ToString(CultureInfo.InvariantCulture));
            }
            return lines;
        }

        public void Load(string path)
        {
            var other = new RaceProfile();
            var keys = new HashSet<string>();
            uint expected = 0;
            bool foundHash = false;
            var lines = File.ReadAllLines(path, Encoding.UTF8);
            if (lines.Length == 0 || lines[0] != "# gongxun_v2")
                throw new InvalidDataException("请选择 v2 标定档案。");
            int count=lines.Count(l=>l.Length>0 && !l.StartsWith("#"));
            bool legacy=new[]{124,128,129,133,134,151,163,166,167}.Contains(count);
            var layout=legacy ? other.LegacyFields.Take(count).ToList() : other.Fields;
            foreach (string line in lines)
            {
                if (line.StartsWith("# hash=")) {
                    if (foundHash || !uint.TryParse(line.Substring(7), out expected))
                        throw new InvalidDataException("档案校验值缺失或重复。");
                    foundHash = true;
                }
                if (line.StartsWith("# measured=")) other.Measured.Add(line.Substring(11));
                if (line.Length == 0 || line.StartsWith("#")) continue;
                string[] pair = line.Split('=');
                int n;
                var f = layout.SingleOrDefault(x => x.Key == pair[0]);
                if (pair.Length != 2 || f == null || !keys.Add(f.Key) ||
                    !int.TryParse(pair[1], out n) || n < f.Min || n > f.Max)
                    throw new InvalidDataException("档案字段有误  " + pair[0]);
                f.Value = n;
            }
            if (!foundHash || !keys.SetEquals(layout.Select(f=>f.Key)) ||
                HashFields(layout)!=expected || other.Measured.Except(Groups).Any())
                throw new InvalidDataException("档案不完整或校验值不一致。当前参数保持不变。");
            CopyFrom(other);
        }

        public void CopyFrom(RaceProfile source)
        {
            for (int i = 0; i < Fields.Count; ++i) Fields[i].Value = source.Fields[i].Value;
            Measured.Clear();
            Measured.UnionWith(source.Measured);
            Invalid.Clear();
            Unparsed.Clear();
        }
    }
}
