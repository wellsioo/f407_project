using System;
using System.Diagnostics;

namespace Gongxun.Host
{
    // 参数表按键名逐条应答。应用、落盘、认标记是独立操作，不用超时推断成功。
    internal sealed partial class RaceSync
    {
        private enum Operation { None, Upload, Download, Save, Datum, Key, Capture, Observe }
        private readonly RaceProfile profile;
        private readonly Func<string, bool> send;
        private readonly Action<string, bool> report;
        private readonly Stopwatch watch = new Stopwatch();
        public readonly BoardProfile Board = new BoardProfile();
        private Operation operation, afterUpload;
        private RaceProfile incoming;
        // cfg begin 会以主控当前表为草稿。只有板上校验值仍匹配已校验的完整快照时，才能略过相同字段。
        private int[] confirmed;
        private uint confirmedHash;
        private bool sendChanges;

        private void RememberTable()
        {
            confirmedHash = profile.Hash;
            confirmed = profile.Fields.ConvertAll(f => f.Value).ToArray();
        }

        private int index, boot, mask, input;
        private uint expected;
        private bool staging, readApplied, teachUpload, readBench;
        public event Action Updated;

        public RaceSync(RaceProfile profile, Func<string, bool> send, Action<string, bool> report)
        {
            this.profile = profile;
            Vision = new VisionFit(profile);
            this.send = send;
            this.report = report;
        }

        public void Reset()
        {
            operation = afterUpload = Operation.None;
            profile.Busy = staging = false;
            profile.BoardHash = profile.BenchHash = null;
            Board.Reset();
            confirmed = null;
            Vision.Reset();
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
            if (failed) confirmed = null;
            profile.Busy = staging = false;
            operation = afterUpload = Operation.None;
            watch.Reset();
            if (discard) send("cfg discard");
            if (Updated != null) Updated();
            report(message, failed);
        }

        public void Tick()
        {
            int timeout = operation == Operation.Observe ? 19000 : operation == Operation.Key ? 13500 :
                operation == Operation.Save || operation == Operation.Datum ? 6500 : 2200;
            if (profile.Busy && watch.ElapsedMilliseconds > timeout) {
                if (operation == Operation.Save) Board.Reset();
                End("等待回包超时。请读回主控核对，不自动重发。", true);
            }
        }

        public void Cancel() { Cancel(true); }
        public void Cancel(bool stopCheck)
        {
            if (!profile.Busy) return;
            bool stop = operation == Operation.Key || operation == Operation.Datum || operation == Operation.Observe;
            bool writing = operation == Operation.Save;
            if (writing) Board.Reset();
            End(writing ? "已停止等待写入结果，请读回核对。已提交的存档不会撤销。" : "已取消本次操作。", true);
            if (stop && stopCheck) send("stop");
        }

        private void Begin(Operation op)
        {
            operation = op;
            index = -1;
            if (op == Operation.Upload || op == Operation.Download) profile.BoardHash = profile.BenchHash = null;
            profile.Busy = true;
            if (Updated != null) Updated();
        }

        public void Upload() { ApplyThen(Operation.None); }

        public void Teach() { ApplyThen(Operation.None, true); }

        private void ApplyThen(Operation follow, bool bench = false)
        {
            if (profile.Busy) return;
            if (profile.Invalid.Count > 0) { report(profile.InvalidMessage(), true); return; }
            if (profile.WiringMismatch) { report(RaceMessages.Text("wiring"), true); return; }
            expected = profile.Hash;
            afterUpload = follow;
            teachUpload = bench;
            bool readyToSave = bench ? profile.BenchSynced && !profile.Synced : profile.Synced;
            if ((readyToSave && follow == Operation.Save) || (profile.BenchSynced && follow == Operation.Datum)) {
                Begin(follow);
                FollowUp();
                return;
            }
            Begin(Operation.Upload);
            staging = true;
            Request("cfg begin");
        }

        public string SaveProblem(int mode)
        {
            string problem = profile.StartupProblem(mode);
            if (problem == null && mode == 2 && Board.VerifiedInput != profile["key_input"].Value)
                return RaceMessages.Text("key_unverified");
            return problem;
        }

        public void SaveToBoard(int mode)
        {
            if (profile.Busy) return;
            string problem = SaveProblem(mode);
            if (problem != null) { report(problem, true); return; }
            boot = mode;
            mask = profile.MeasuredMask;
            ApplyThen(Operation.Save, mode == BoardProfile.TeachMarks);
        }

        public void Datum() { ApplyThen(Operation.Datum); }

        public void CheckKey()
        {
            if (profile.Busy) return;
            input = profile["key_input"].Value;
            if (profile.Invalid.Contains("key_input")) { report("请选择一个按键输入。", true); return; }
            Board.VerifiedInput = -1;
            Begin(Operation.Key);
            report("请先松开 KEY，等待按下提示。全程无需碰 RST。", false);
            Request("cfg key " + input);
        }

        private void FollowUp()
        {
            staging = false;
            operation = afterUpload;
            if (profile.Hash != expected || profile.Invalid.Count != 0 ||
                (operation == Operation.Save && mask != profile.MeasuredMask)) {
                End("传输中草稿已改变，已停止后续操作。请核对后重试。", true);
                return;
            }
            if (teachUpload && operation != Operation.Save) {
                End("手动示教范围已应用。请确认三轴参考点。此模式只在 RAM 生效，不能待赛。", false);
                return;
            }
            if (operation == Operation.Save) {
                report("正在写入并校验板上 Flash，请保持供电。", false);
                Request("cfg save " + expected + " " + mask + " " + boot);
            } else if (operation == Operation.Datum) {
                report("正在读取三轴。保持在标记处，不要移动。", false);
                Request("cfg datum " + expected);
            } else End("主控已应用 " + profile.Fields.Count + " 项参数，校验值 " + expected +
                       "。本次仅写 RAM，断电保留请点“下发并保存”。", false);
        }

        public void Download()
        {
            if (profile.Busy) return;
            Begin(Operation.Download);
            incoming = new RaceProfile();
            Request("cfg info");
        }

        private bool Header(Frame f, out uint hash)
        {
            hash = 0;
            return f.Get("count") == profile.Fields.Count.ToString() &&
                uint.TryParse(f.Get("hash"), out hash) && (f.Get("applied") == "0" || f.Get("applied") == "1");
        }

        private void KeyReply(Frame f)
        {
            if (f.Type != "KEY" || f.Get("input") != input.ToString()) return;
            switch (f.Get("state")) {
                case "idle": report("松开 KEY，等屏幕提示。", false); break;
                case "press": report("现在按下 KEY 并保持，看到松开提示再放手。", false); break;
                case "release": report("已检测到按下。现在松开 KEY。", false); break;
                case "passed":
                    Board.VerifiedInput = input;
                    End("KEY 自检通过。当前输入可用于待赛，未发出运动指令。", false);
                    break;
            }
        }

        private void DatumReply(Frame f)
        {
            if (f.Type != "DATUM") return;
            if (f.Get("state") == "ready") {
                string msg = "三轴已认标记，回转 / 升降 / 伸缩为 " +
                    f.Get("rotate") + " / " + f.Get("lift") + " / " + f.Get("reach") + " 脉冲。";
                if (operation == Operation.Datum) End(msg, false);
                else report(msg, false);
            } else if (f.Get("state") == "skipped")
                report(RaceMessages.Text(f.Get("reason")), true);
            else report("正在核对 5、6、7 号轴静止位置，请勿移动。", false);
        }

        public void Receive(Frame f)
        {
            uint hash;
            string state = f.Get("state");
            if (f.Type == "DATUM" || f.Type == "MANUAL" || f.Type == "MOVE" ||
                (f.Type == "ARM" && (state == "zero" || state == "clear")) ||
                (f.Type == "RACE" && state == "running" && f.Get("mode") != "look")) Vision.Reset();
            if (f.Type == "DATUM" && (operation == Operation.Datum || !profile.Busy)) { DatumReply(f); return; }
            if (!profile.Busy) {
                if (f.Type == "PARAM" && (state == "info" || state == "applied" || state == "saved" || state == "bench")) {
                    bool valid = Header(f, out hash);
                    profile.BoardHash = valid && f.Get("applied") == "1" ? (uint?)hash : null;
                    profile.BenchHash = valid && f.Get("teach") == "1" ? (uint?)hash : null;
                    profile.RememberSockets();
                    if (valid) Board.Read(f);
                    else {
                        Board.Reset();
                        report("固件与上位机的参数表不同，请核对版本。", true);
                    }
                    if (Updated != null) Updated();
                } else if (f.Type == "ERR" && (f.Word(1) == "DATUM" || f.Word(1) == "KEY"))
                    report(RaceMessages.Text(f.Get("reason")), true);
                return;
            }
            if (f.Type == "ERR" && (f.Word(1) == "PARAM" || f.Word(1) == "ARM" ||
                f.Word(1) == "RACE" || f.Word(1) == "DATUM" || f.Word(1) == "KEY")) {
                if (operation == Operation.Save && f.Get("reason") == "profile_write") Board.Reset();
                string axis = (f.Get("id") == "—" || f.Get("id") == "0") ? "" : f.Get("id") + " 号轴 ";
                End("主控拒绝本次操作  " + axis + RaceMessages.Text(f.Get("reason")), true);
                return;
            }
            if (operation == Operation.Observe) { ObserveReply(f); return; }
            if (operation == Operation.Key) { KeyReply(f); return; }
            if (operation == Operation.Datum) return;
            if (operation == Operation.Capture) { CaptureReply(f); return; }
            if (f.Type != "PARAM") return;
            if (operation == Operation.Save) {
                if (state != "saved") return;
                Board.Read(f);
                bool benchSave = boot == BoardProfile.TeachMarks;
                bool correctMode = benchSave ? f.Get("teach") == "1" && f.Get("applied") == "0" :
                    f.Get("teach") != "1" && f.Get("applied") == "1";
                if (!Header(f, out hash) || !correctMode || hash != expected ||
                    !Board.Matches(expected) || Board.Mode != boot || Board.Mask != mask || Board.Recovered) {
                    profile.BoardHash = null;
                    profile.BenchHash = null;
                    Board.Reset();
                    End("保存回执与请求不符，请读回核对。", true);
                } else End("板上第 " + Board.Generation + " 版校验通过。下次冷启动将" + BoardProfile.Modes[boot] + "。", false);
                return;
            }
            bool writing = operation == Operation.Upload;
            if (index < 0) {
                if (state != (writing ? "begin" : "info")) return;
                if (!Header(f, out hash)) { End("参数表版本不匹配。请使用配套固件。", true); return; }
                Board.Read(f);
                sendChanges = writing && confirmed != null && hash == confirmedHash;
                if (!writing) {
                    expected = hash;
                    readApplied = f.Get("applied") == "1";
                    readBench = f.Get("teach") == "1";
                }
            } else if (index < profile.Fields.Count) {
                var field = profile.Fields[index];
                int value;
                if (state != (writing ? "set" : "read") || f.Get("key") != field.Key ||
                    !int.TryParse(f.Get("value"), out value) || value < field.Min || value > field.Max ||
                    (writing && value != field.Value)) {
                    End("回包和请求不一致，请检查 " + field.Label, true);
                    return;
                }
                if (!writing) incoming.Fields[index].Value = value;
            } else {
                bool validKind = teachUpload ? state == "bench" && f.Get("teach") == "1" && f.Get("applied") == "0" :
                    state == "applied" && f.Get("applied") == "1" && f.Get("teach") != "1";
                if (!validKind || !Header(f, out hash) || hash != expected) {
                    End("整表校验失败，请读回主控参数。", true);
                    return;
                }
                if (teachUpload) profile.BenchHash = hash;
                else profile.BoardHash = hash;
                profile.RememberSockets();
                if (profile.Hash == expected) RememberTable();
                Board.Read(f);
                FollowUp();
                return;
            }
            ++index;
            while (sendChanges && index < profile.Fields.Count && confirmed[index] == profile.Fields[index].Value)
                ++index;
            if (index < profile.Fields.Count) {
                var field = profile.Fields[index];
                report((writing ? "正在下发 " : "正在读取 ") + (index + 1) + " / " +
                       profile.Fields.Count + "    " + field.Label, false);
                Request(writing ? "cfg set " + field.Key + " " + field.Value : "cfg get " + field.Key);
            } else if (writing) Request((teachUpload ? "cfg bench " : "cfg apply ") + expected);
            else if (incoming.Hash != expected) End("主控参数读取不完整，编辑内容保持不变。", true);
            else {
                if ((readApplied || readBench || incoming.WiringMismatch) && Board.Matches(expected)) incoming.MeasuredMask = Board.Mask;
                profile.CopyFrom(incoming);
                if (profile.WiringMismatch) {
                    End(RaceMessages.Text("wiring"), true);
                    return;
                }
                RememberTable();
                profile.BoardHash = readApplied ? (uint?)expected : null;
                profile.BenchHash = readBench ? (uint?)expected : null;
                profile.RememberSockets();
                End("已读回 " + index + " 项，校验值 " + expected +
                    (readApplied ? "。" : readBench ? "。当前是手动示教模式。" : "。这是默认值，尚未应用。") +
                    (Board.Recovered ? "上一份记录受损，请核对回退档案，自动准备已暂停。" : ""), Board.Recovered);
            }
        }
    }
}
