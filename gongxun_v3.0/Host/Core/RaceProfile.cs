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

    // 与固件共用 Config/race_fields.def。数值为整数，毫米和微米等单位不隐式换算。
    internal sealed class RaceProfile
    {
        public readonly List<RaceField> Fields = new List<RaceField>();
        public readonly HashSet<string> Measured = new HashSet<string>();
        public readonly HashSet<string> Invalid = new HashSet<string>();
        public readonly Dictionary<string, string> Unparsed = new Dictionary<string, string>();
        public string[] Groups { get { return Fields.Select(f => f.Group).Distinct().ToArray(); } }
        public uint? BoardHash;
        public bool Busy;
        public bool Synced { get { return !Busy && Invalid.Count == 0 && BoardHash == Hash; } }
        public RaceField this[string key] { get { return Fields.Single(f => f.Key == key); } }

        public RaceProfile()
        {
            using (var s = Assembly.GetExecutingAssembly().GetManifestResourceStream("race_fields.def"))
            using (var reader = new StreamReader(s, Encoding.UTF8))
            {
                string line;
                while ((line = reader.ReadLine()) != null)
                {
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
                }
            }
            if (Fields.Count == 0 || Fields.Select(f => f.Key).Distinct().Count() != Fields.Count)
                throw new InvalidDataException("比赛参数表为空或键名重复");
        }

        public uint Hash
        {
            get
            {
                unchecked
                {
                    uint h = 2166136261U;
                    foreach (var f in Fields)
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
            field.Value = value;
            return true;
        }

        public string InvalidMessage()
        {
            var f = Fields.FirstOrDefault(x => Invalid.Contains(x.Key));
            return f == null ? null : f.Group + " · " + f.Label + " 应在 " + f.Min + " 到 " + f.Max + " 之间。";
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
            if (trial < 0 || trial > 24) return "单件序号应为 1 到 24。";
            string missing = Missing(trial, blind);
            if (missing.Length != 0) return "仍需实测并确认  " + missing;
            return Synced ? null : "请先下发当前整表，或读回已应用的主控参数。";
        }

        public void Save(string path)
        {
            if (Invalid.Count != 0) throw new InvalidDataException(InvalidMessage());
            var lines = new List<string> { "# gongxun_v3", "# hash=" + Hash };
            foreach (string group in Groups)
            {
                lines.Add("");
                lines.Add("# " + group);
                if (Measured.Contains(group)) lines.Add("# measured=" + group);
                foreach (var f in Fields.Where(x => x.Group == group))
                    lines.Add(f.Key + "=" + f.Value.ToString(CultureInfo.InvariantCulture));
            }
            File.WriteAllLines(path, lines, Encoding.UTF8);
        }

        public void Load(string path)
        {
            var other = new RaceProfile();
            var keys = new HashSet<string>();
            uint expected = 0;
            var lines = File.ReadAllLines(path, Encoding.UTF8);
            if (lines.Length == 0 || (lines[0] != "# gongxun_v3" && lines[0] != "# gongxun_v2"))
                throw new InvalidDataException("请选择 v2 或 v3 标定档案。");
            bool isV3 = lines[0] == "# gongxun_v3";
            foreach (string line in lines)
            {
                if (line.StartsWith("# hash=")) expected = uint.Parse(line.Substring(7));
                if (line.StartsWith("# measured=")) other.Measured.Add(line.Substring(11));
                if (line.Length == 0 || line.StartsWith("#")) continue;
                string[] pair = line.Split('=');
                int n;
                var f = other.Fields.SingleOrDefault(x => x.Key == pair[0]);
                if (pair.Length != 2 || f == null || !keys.Add(f.Key) ||
                    !int.TryParse(pair[1], out n) || n < f.Min || n > f.Max)
                    throw new InvalidDataException("档案字段有误  " + pair[0]);
                f.Value = n;
            }
            if ((isV3 && (keys.Count != Fields.Count || other.Hash != expected)) ||
                other.Measured.Except(Groups).Any())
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
