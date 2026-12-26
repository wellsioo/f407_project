using System;
using System.Diagnostics;
using System.Linq;
using System.Collections.Generic;

namespace Gongxun.Host
{
    // 一发一答。断线或中途失败时，主控仍沿用旧参数。读取完整后才替换编辑内容。
    internal sealed class RaceSync
    {
        private enum Operation { None, Upload, Download, Capture }
        private readonly RaceProfile profile;
        private readonly Func<string, bool> send;
        private readonly Action<string, bool> report;
        private readonly Stopwatch watch = new Stopwatch();
        private readonly int[] position = new int[3];
        private Operation operation;
        private RaceProfile incoming;
        private int index, pose;
        private uint expected;
        private bool staging, readApplied;
        public event Action Updated;

        public RaceSync(RaceProfile profile, Func<string, bool> send, Action<string, bool> report)
        {
            this.profile = profile;
            this.send = send;
            this.report = report;
        }

        public void Reset()
        {
            operation = Operation.None;
            profile.Busy = staging = false;
            profile.BoardHash = null;
            watch.Reset();
        }

        private void Request(string line)
        {
            watch.Restart();
            if (!send(line)) End("指令未发送，请检查串口。", true);
        }

        private void End(string message, bool failed)
        {
            bool discard = staging && failed;
            profile.Busy = staging = false;
            operation = Operation.None;
            watch.Reset();
            if (discard) send("cfg discard");
            if (Updated != null) Updated();
            report(message, failed);
        }

        public void Tick()
        {
            if (profile.Busy && watch.ElapsedMilliseconds > 2200)
                End("等待回包超时。可读回主控参数核对。", true);
        }

        public void Cancel()
        {
            if (profile.Busy) End("本次传输已取消。", true);
        }

        private void Begin(Operation op)
        {
            operation = op;
            index = -1;
            // 中途丢失 apply 回执时，无法断定新旧哪份参数生效。完整读回后再解锁。
            if (op != Operation.Capture) profile.BoardHash = null;
            profile.Busy = true;
            if (Updated != null) Updated();
        }

        public void Upload()
        {
            if (profile.Busy) return;
            if (profile.Invalid.Count > 0) { report(profile.InvalidMessage(), true); return; }
            Begin(Operation.Upload);
            expected = profile.Hash;
            staging = true;
            Request("cfg begin");
        }

        public void Download()
        {
            if (profile.Busy) return;
            Begin(Operation.Download);
            incoming = new RaceProfile();
            Request("cfg info");
        }

        public void Capture(int poseIndex)
        {
            if (profile.Busy) return;
            Begin(Operation.Capture);
            pose = poseIndex;
            index = 0;
            Request("arm 5 read");
        }

        private void CaptureReply(Frame f)
        {
            if (f.Type != "ARM" || f.Get("id") != (index + 5).ToString() || f.Get("state") != "read") return;
            if (f.Get("rpm") != "0" || !int.TryParse(f.Get("rel"), out position[index]) ||
                Math.Abs((long)position[index]) > 100000)
            {
                End("请先确认 5、6、7 三轴已设参考点并停稳。", true);
                return;
            }
            // rel 由固件在零点和健康检查通过后给出。读回单位还须与当前草稿一致。
            var ppr = profile["axis[" + index + "].ppr"];
            int options;
            if (profile.Invalid.Contains(ppr.Key) || f.Get("ppr") != ppr.Value.ToString() ||
                f.Get("micro") != "16" || f.Get("response") != "1" ||
                !int.TryParse(f.Get("options"), out options) || (options & 0x86) != 6 ||
                ppr.Value != ((options & 1) == 0 ? 3200 : 6400))
            {
                End((5 + index) + " 号轴与草稿不匹配，请核对 Emm 闭环、16 细分、应答和每圈脉冲。原点位已保留。", true);
                return;
            }
            if (++index < 3) { Request("arm " + (5 + index) + " read"); return; }
            string[] axes = {"rotate", "lift", "reach"};
            for (int i = 0; i < 3; i++)
                profile.Edit(profile["pose[" + pose + "]." + axes[i]], position[i].ToString());
            End("已填入三轴相对脉冲 " + String.Join(" / ", position) + "，请核对再下发。", false);
        }

        public void Receive(Frame f)
        {
            // 空闲时可接受终端主动查询。事务中的回包只经下方校验一次，
            // 避免刚被判为失败的 applied/info 又被当作独立回包解锁。
            if (!profile.Busy)
            {
                if (f.Type == "PARAM" && (f.Get("state") == "info" || f.Get("state") == "applied"))
                {
                    uint active;
                    profile.BoardHash = f.Get("count") == profile.Fields.Count.ToString() &&
                        f.Get("applied") == "1" && uint.TryParse(f.Get("hash"), out active)
                        ? (uint?)active : null;
                }
                return;
            }
            if (f.Type == "ERR" && (f.Word(1) == "PARAM" || f.Word(1) == "ARM" || f.Word(1) == "RACE"))
            {
                End("主控拒绝本次操作  " + RaceMessages.Text(f.Get("reason")), true);
                return;
            }
            if (operation == Operation.Capture) { CaptureReply(f); return; }
            if (f.Type != "PARAM") return;
            bool writing = operation == Operation.Upload;
            string state = f.Get("state");
            uint hash;
            if (index < 0)
            {
                if (state != (writing ? "begin" : "info")) return;
                if (f.Get("count") != profile.Fields.Count.ToString() || !uint.TryParse(f.Get("hash"), out hash))
                { End("上位机和固件的参数表版本不匹配。", true); return; }
                if (!writing)
                {
                    expected = hash;
                    readApplied = f.Get("applied") == "1";
                }
            }
            else if (index < profile.Fields.Count)
            {
                var field = profile.Fields[index];
                int value;
                if (state != (writing ? "set" : "read") || f.Get("key") != field.Key ||
                    !int.TryParse(f.Get("value"), out value) || value < field.Min || value > field.Max ||
                    (writing && value != field.Value))
                { End("回包和请求不一致，请检查 " + field.Label, true); return; }
                if (!writing) incoming.Fields[index].Value = value;
            }
            else
            {
                if (state != "applied" || f.Get("applied") != "1" ||
                    f.Get("count") != profile.Fields.Count.ToString() ||
                    !uint.TryParse(f.Get("hash"), out hash) || hash != expected)
                { End("整表校验失败，请读回主控参数。", true); return; }
                profile.BoardHash = hash;
                End("主控已应用 " + index + " 项参数，校验值 " + hash + "。复位后需重新下发。", false);
                return;
            }

            if (++index < profile.Fields.Count)
            {
                var field = profile.Fields[index];
                report((writing ? "正在下发 " : "正在读取 ") + (index + 1) + " / " +
                       profile.Fields.Count + "    " + field.Label, false);
                Request(writing ? "cfg set " + field.Key + " " + field.Value : "cfg get " + field.Key);
            }
            else if (writing) Request("cfg apply " + expected);
            else if (incoming.Hash != expected) End("主控参数读取不完整，编辑内容保持不变。", true);
            else
            {
                if (profile.Hash != expected || profile.Invalid.Count != 0) profile.CopyFrom(incoming);
                profile.BoardHash = readApplied ? (uint?)expected : null;
                End("已读回 " + index + " 项参数。校验值 " + expected, false);
            }
        }
    }
}
