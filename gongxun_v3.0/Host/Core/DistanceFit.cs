using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace Gongxun.Host
{
    // 一次定距完成帧只接受一个卷尺读数。先校准直行轮径，再用同一轮径校准横移。
    internal sealed class DistanceFit
    {
        internal sealed class Sample
        {
            public string Dir;
            public int Goal, Encoder, Cross, Peak;
            public decimal Tape;
            public bool Lateral { get { return Dir == "l" || Dir == "r"; } }
            public decimal Factor { get { return Lateral ? Encoder / Tape : Tape / Encoder; } }
            public string Direction { get { return Dir == "f" ? "前" : Dir == "b" ? "后" : Dir == "l" ? "左" : "右"; } }
        }
        private readonly RaceProfile profile;
        private readonly List<Sample> records = new List<Sample>();
        private uint? revision;
        private string direction;
        private int goal;
        private string setup;
        internal Sample Pending { get; private set; }
        internal int Count { get { return records.Count; } }
        internal bool Lateral { get { return Count != 0 && records[0].Lateral; } }
        internal RaceField Field { get { return profile[Lateral ? "strafe_pct" : "diameter_um"]; } }
        internal bool Current { get { return profile.BenchSynced && revision == profile.Hash; } }

        internal DistanceFit(RaceProfile p) { profile = p; }

        internal void Skip() { Pending = null; }

        internal void Clear()
        {
            records.Clear();
            Pending = null;
            revision = null;
            direction = null;
            setup = null;
        }

        internal void Begin(string dir, int target, string testSetup)
        {
            if (!Current) Clear();
            bool lateral = dir == "l" || dir == "r";
            if (Count > 0 && (Lateral != lateral || setup != testSetup)) Clear();
            Pending = null;
            revision = profile.BenchSynced ? (uint?)profile.Hash : null;
            setup = testSetup;
            goal = target;
            direction = dir;
        }

        internal string Finish(Frame f)
        {
            string wanted = direction;
            direction = null;
            if (f.Get("loc")!="—" && f.Get("loc")!="enc") return "仅编码器定位可标定轮径和横移补偿。";
            if (!Current) return "请先临时应用示教参数、整表或读回已应用的档案，再跑定距。";
            var s = new Sample { Dir = f.Get("dir") };
            int err;
            if (f.Type != "MOVE" || f.Word(1) != "done" || wanted == null || s.Dir != wanted ||
                !int.TryParse(f.Get("goal"), out s.Goal) || s.Goal != goal ||
                !int.TryParse(f.Get("delta"), out s.Encoder) || s.Encoder <= 0 ||
                !int.TryParse(f.Get("err"), out err) || Math.Abs((long)s.Goal - s.Encoder - err) > 1 ||
                !int.TryParse(f.Get("cross"), out s.Cross) || !int.TryParse(f.Get("peak"), out s.Peak) ||
                f.Get("diameter") != profile["diameter_um"].Value.ToString() ||
                f.Get("scale") != profile["strafe_pct"].Value.ToString() ||
                f.Get("ratio") != profile["ratio_milli"].Value.ToString())
                return "回包与本次方向、距离或几何参数不符。已忽略，请重新同步。";
            if (goal < 100) return "这趟距离太短。建议用 500 至 1000 mm 的直线复测。";
            if (Math.Abs((long)s.Cross) > Math.Max(profile["arrival_mm"].Value, 0.05 * goal) ||
                s.Peak > profile["yaw_limit"].Value * 1000 || Math.Abs((long)err) > Math.Max(30, goal * 0.1))
                return "横偏、偏航或到位误差偏大。先排查打滑和保向，本趟不计入。";
            Pending = s;
            return null;
        }

        internal string Record(string text)
        {
            if (Pending == null || !Current) return "请完成一次新的定距测试。";
            decimal mm;
            if (!decimal.TryParse(text.Trim(), NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture, out mm) ||
                mm <= 0 || mm > 6500) return "请填写沿目标方向实测的正距离，单位 mm。";
            if (mm < 0.70m * Pending.Encoder || mm > 1.30m * Pending.Encoder)
                return "实测与里程相差超过 30%，请复核单位、传动比、轮向或打滑。";
            Pending.Tape = mm;
            records.Add(Pending);
            Pending = null;
            return null;
        }

        internal void Undo()
        {
            if (Count == 0 || Pending != null) return;
            Pending = records[Count - 1];
            records.RemoveAt(Count - 1);
        }

        internal int Suggested
        {
            get {
                if (Count == 0) return 0;
                decimal observed = records.Sum(r => r.Tape);
                decimal estimated = records.Sum(r => (decimal)r.Encoder);
                decimal factor = Lateral ? estimated / observed : observed / estimated;
                return (int)Math.Round(Field.Value * factor, MidpointRounding.AwayFromZero);
            }
        }
        internal decimal Spread
        {
            get { return Count < 2 ? 0 : 100m * (records.Max(r => r.Factor) - records.Min(r => r.Factor)); }
        }
        internal string Summary
        {
            get {
                if (Count == 0) return "先跑直行，再校横移。方向换组、转速或参数改变时重新计数。";
                var last = records[Count - 1];
                return last.Direction + " " + last.Tape + " mm    " + Count + " 趟   ·   建议" + Field.Label + " " +
                    RaceProfile.Display(Field, Suggested) + " " + RaceProfile.Unit(Field) +
                    "   ·   系数极差 " + Spread.ToString("0.0") + " 个百分点" +
                    (Spread > 5m ? "，检查打滑" : Count < 3 ? "，建议至少 3 趟" : "");
            }
        }

        internal string Apply()
        {
            if (!Current || Count == 0 || Pending != null) return "请记录有效实测值再采纳。";
            if (Spread > 5m) return "各趟差异超过 5 个百分点。请先检查打滑和测量基准。";
            int value = Suggested;
            var field = Field;
            if (value < field.Min || value > field.Max) return "建议值超出参数范围，请检查传动比、轮向和打滑。";
            if (value != field.Value) profile.Edit(field, value.ToString());
            Clear();
            return null;
        }
    }
}
