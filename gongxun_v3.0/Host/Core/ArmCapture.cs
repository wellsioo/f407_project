using System;

namespace Gongxun.Host
{
    // 每次读取匹配一次应答。三轴都有效才更新点位，避免把不同次的读数拼在一起。
    internal sealed partial class RaceSync
    {
        private enum CaptureKind { Pose, Folded, Ppr, Limit, BeforeLook, AfterLook }
        private CaptureKind capture;
        private readonly int[] readings = new int[3];
        private int pose;
        private bool upper;

        public void Capture(int poseIndex)
        {
            if (profile.Busy || poseIndex < 0 || poseIndex > 12) return;
            pose = poseIndex;
            ReadAxis(CaptureKind.Pose, 0);
        }

        public void CaptureFolded() { ReadAxis(CaptureKind.Folded, 0); }
        public void ReadMotorSetup() { ReadAxis(CaptureKind.Ppr, 0); }

        public void CaptureLimit(int axis, bool maximum)
        {
            if (profile.Busy || axis < 0 || axis > 2) return;
            upper = maximum;
            ReadAxis(CaptureKind.Limit, axis);
        }

        private void ReadAxis(CaptureKind kind, int axis)
        {
            if (profile.Busy) return;
            capture = kind;
            Begin(Operation.Capture);
            index = axis;
            report("正在读取 " + (index + 5) + " 号轴。请保持三轴静止。", false);
            Request("arm " + (index + 5) + " read");
        }

        private void CaptureReply(Frame f)
        {
            if (f.Type != "ARM" || f.Get("id") != (index + 5).ToString() || f.Get("state") != "read") return;
            var ppr = profile["axis[" + index + "].ppr"];
            int options, actual, flags, pulseMode;
            if (f.Get("rpm") != "0" || !int.TryParse(f.Get("flags"), out flags) || (flags & 0x3F8D) != 0x0301 ||
                !int.TryParse(f.Get("pulse_mode"), out pulseMode) ||
                (pulseMode == 4 && (flags & 0x30) != 0x30) || (pulseMode == 3 && (flags & 0x10) == 0) ||
                f.Get("micro") != "16" || f.Get("response") != "1" ||
                !int.TryParse(f.Get("options"), out options) || (options & 0x86) != (profile["drive_x["+(index+4)+"]"].Value==1 ? 4 : 6) ||
                !int.TryParse(f.Get("ppr"), out actual) || actual != ((options & 1) == 0 ? 3200 : 6400) ||
                (capture != CaptureKind.Ppr && (profile.Invalid.Contains(ppr.Key) || actual != ppr.Value))) {
                End((5 + index) + " 号轴未通过检查。核对停稳、使能、X/Emm 选择、闭环、16 细分、应答和每圈脉冲。", true);
                return;
            }
            if (capture == CaptureKind.Ppr) readings[index] = actual;
            else if (!int.TryParse(f.Get("rel"), out readings[index]) || Math.Abs((long)readings[index]) > 100000) {
                End("请先在实车对齐标记后建立参考点。未改动草稿。", true);
                return;
            }
            if (capture == CaptureKind.Limit) {
                var limit = profile["axis[" + index + "]." + (upper ? "max" : "min")];
                int n = readings[index];
                if (n < limit.Min || n > limit.Max) { End("读数 " + n + " 不在该限位方向，请核对正负号。", true); return; }
                profile.Edit(limit, n.ToString());
                End(limit.Label + " 已填入 " + n + " 脉冲。请确认与机械端点留有制动余量。", false);
                return;
            }
            if (++index < 3) { Request("arm " + (5 + index) + " read"); return; }
            if (capture == CaptureKind.BeforeLook) { WatchEmptyRing(); return; }
            if (capture == CaptureKind.AfterLook) { FinishLook(); return; }
            string[] axes = { "rotate", "lift", "reach" };
            bool scaleChanged = false;
            string[] marks = { "folded_rotate", "safe_lift", "folded_reach" };
            for (int i = 0; i < 3; ++i) {
                string key = capture == CaptureKind.Ppr ? "axis[" + i + "].ppr" :
                    capture == CaptureKind.Folded ? marks[i] : "pose[" + pose + "]." + axes[i];
                if (capture == CaptureKind.Ppr && profile[key].Value != readings[i]) scaleChanged = true;
                if (profile[key].Value != readings[i] || profile.Invalid.Contains(key))
                    profile.Edit(profile[key], readings[i].ToString());
            }
            string label = capture == CaptureKind.Ppr ? "三轴每圈脉冲" :
                capture == CaptureKind.Folded ? "三轴收车位置" : "该点的三轴位置";
            End("已填入" + label + "  " + String.Join(" / ", readings) +
                (scaleChanged ? "。每圈脉冲改变，需重验限位、收车点、抓放点和视觉纠偏。" : "，请核对后下发。"), false);
        }
    }
}
