using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace Gongxun.Host
{
    // 只认本轮请求的有序实机回包。普通心跳、比赛日志和电脑演练都不能给自检打勾。
    internal sealed class PiDiagnostics
    {
        internal enum Test { Board, Link, Map, Qr, Ring }
        internal enum State { Unknown, Waiting, Passed, Empty, Failed, Expired }
        internal sealed class Result
        {
            internal State Status;
            internal string Detail = "";
            internal long Time;
        }

        internal readonly Result[] Results = Enumerable.Range(0, 5).Select(i => new Result()).ToArray();
        internal bool Active { get { return pending.Count != 0 || finishing; } }
        internal string Message { get; private set; }
        private readonly Queue<Test> pending = new Queue<Test>();
        private readonly Func<string, bool> send;
        private static readonly string[] Items = { "board", "link", "map", "qr", "ring" };
        private int token = new Random().Next(1, 999999);
        private long deadline;
        private bool finishing;
        private string mode, place, baud;
        private int zone, slot;

        internal PiDiagnostics(Func<string, bool> send) { this.send = send; }

        private void Set(Test item, State state, string detail, long now)
        {
            var row = Results[(int)item];
            row.Status = state;
            row.Detail = detail;
            row.Time = now;
        }

        internal void Reset()
        {
            pending.Clear();
            finishing = false;
            Message = "";
            foreach (var row in Results) { row.Status = State.Unknown; row.Detail = ""; }
        }

        // 每次先以 status 确认当前固件。不读取草稿或改变主控的已应用配置。
        internal void Start(Test? single, int selectedZone, bool storage, int selectedSlot, long now)
        {
            if (Active) return;
            token = token % 999999 + 1;
            zone = selectedZone;
            slot = selectedSlot;
            place = storage ? "store" : "process";
            mode = !single.HasValue ? "all_" + place :
                   single == Test.Ring ? place : Items[(int)single.Value];
            pending.Enqueue(Test.Board);
            if (single != Test.Board) pending.Enqueue(Test.Link);
            foreach (Test item in new[] { Test.Map, Test.Qr, Test.Ring })
                if (!single.HasValue || single == item) pending.Enqueue(item);
            foreach (Test item in pending) Set(item, State.Unknown, "待检查", now);
            Set(Test.Board, State.Waiting, "等待版本回包", now);
            deadline = now + 2300;
            Message = "正在读取 STM32 固件版本。";
            if (!send("status")) End("未发出版本查询，请检查串口及其他调试任务。", now);
        }

        private void End(string error, long now)
        {
            // 链路失败时，尚未收到 wait 的传感器根本没有执行，不能误报为传感器故障。
            if (pending.Count > 0 && Results[(int)pending.Peek()].Status == State.Waiting)
                Set(pending.Dequeue(), State.Failed, error, now);
            foreach (var skipped in pending) Set(skipped, State.Unknown, "本轮未检查", now);
            if (Results[(int)Test.Board].Status == State.Failed || Results[(int)Test.Link].Status == State.Failed)
                for (int i = 1; i < Results.Length; ++i)
                    if (Results[i].Status == State.Passed || Results[i].Status == State.Empty)
                        Results[i].Status = State.Expired;
            pending.Clear();
            finishing = false;
            Message = error;
        }

        private bool SentTest { get { return Active && (finishing || pending.Peek() != Test.Board); } }

        internal void Cancel(long now, bool requestStop)
        {
            if (!Active) return;
            bool sent = requestStop && SentTest;
            End("已取消自检。", now);
            if (sent && !send("pidiag stop")) Message = "未发出取消指令，请等主控自检超时。";
        }

        internal void Tick(long now)
        {
            if (Active && now >= deadline) {
                bool sent = SentTest;
                End(sent ? "主控自检回包超时，请核对固件和串口。" : "STM32 未回复 status，请核对串口。", now);
                if (sent) send("pidiag stop");
            }
            foreach (var row in Results)
                if ((row.Status == State.Passed || row.Status == State.Empty) && now - row.Time >= 60000)
                    row.Status = State.Expired;
        }

        internal void Receive(Frame f, long now)
        {
            if (!Active) return;
            if (!SentTest) {
                if (f.Type != "GONGXUN" || f.Word(2) != "BENCH") return;
                string version = f.Word(1);
                if (version != "v2.0" && version != "v3.0") {
                    End("已收到 " + version + "，请使用带自检的 v2.0 或 v3.0 固件。", now);
                    return;
                }
                Set(pending.Dequeue(), State.Passed, "GONGXUN " + version + " BENCH", now);
                if (!Active) { Message = "已验证电脑与主控的串口收发。"; return; }
                deadline = now + 4000;
                Message = "正在检查 UART5 与树莓派的通信。";
                if (!send("pidiag " + token + " " + mode + " " + zone + " " + slot))
                    End("自检请求未发出。", now);
                return;
            }
            if (f.Type == "ERR" && f.Word(1).StartsWith("command/")) {
                End("主控不识别自检指令，请更新到带自检的 v2.0 或 v3.0 固件。", now);
                return;
            }
            if (f.Type != "PITEST" || f.Get("id") != token.ToString(CultureInfo.InvariantCulture)) return;
            string state = f.Get("state"), name = f.Get("item");
            if (name == "run") {
                if (state == "fail") {
                    if (f.Get("reason") == "pi_lost")
                        Set(Test.Link, State.Failed, "自检期间心跳中断", now);
                    End(Reason(f.Get("reason")), now);
                } else if (state == "done") {
                    if (!finishing) End("缺少本轮回包，请重测。", now);
                    else { finishing = false; Message = "本轮自检结束，请逐项核对结果。"; }
                }
                return;
            }
            if (finishing || name != Items[(int)pending.Peek()]) return;
            Test item = pending.Peek();
            bool waiting = Results[(int)item].Status == State.Waiting;
            if (state == "wait" && !waiting) {
                if (item == Test.Link) baud = f.Get("baud");
                string prompt = item == Test.Map ? "请确认雷达已处于扫描位" :
                    item == Test.Qr ? "请将任务码对准车头镜头" :
                    item == Test.Ring ? "请让夹爪镜头看到空环" : "等待树莓派 PONG";
                Set(item, State.Waiting, prompt, now);
                Message = prompt;
                deadline = now + (item == Test.Link ? 3500 : 16500);
            } else if (waiting && (state == "ok" || state == "fail")) {
                if (state == "fail") Set(item, State.Failed,
                    item == Test.Link && f.Get("reason") == "timeout" ?
                    "未收到 PONG，请核对 U10、波特率和树莓派程序。" : Reason(f.Get("reason")), now);
                else {
                    string value = ReadValue(item, f);
                    bool empty = item == Test.Map && f.Get("count") == "0";
                    Set(item, value == null ? State.Failed : empty ? State.Empty : State.Passed,
                        value ?? "结果不完整或与目标不符，请重测。", now);
                }
                pending.Dequeue();
                finishing = pending.Count == 0;
                deadline = now + 3000;
                Message = finishing ? "等待自检结束回执。" : "等待主控检查下一项。";
            }
        }

        private static bool InRange(string s, long min, long max)
        {
            long v;
            return long.TryParse(s, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out v)
                && v >= min && v <= max && v.ToString(CultureInfo.InvariantCulture) == s;
        }

        private string ReadValue(Test item, Frame f)
        {
            switch (item) {
                case Test.Link:
                    if (!InRange(baud, 9600, 460800) || !InRange(f.Get("ms"), 0, 2200)) return null;
                    return "U10 / UART5    ·    " + baud + " bps    ·    PONG " + f.Get("ms") + " ms";
                case Test.Map:
                    if (f.Get("zone") != zone.ToString() || !InRange(f.Get("count"), 0, 24)) return null;
                    return zone + " 区    ·    " + (f.Get("count") == "0" ?
                        "空地图，请摆放已知障碍物复测" : f.Get("count") + " 根障碍柱");
                case Test.Qr:
                    return RaceReplay.Valid(f.Get("code")) ? f.Get("code") : null;
                case Test.Ring:
                    if (f.Get("place") != place || f.Get("slot") != slot.ToString() ||
                        !InRange(f.Get("frame"), 0, uint.MaxValue) || !InRange(f.Get("age"), 0, 500) ||
                        !InRange(f.Get("conf"), 30, 100) || !InRange(f.Get("hits"), 2, 10) ||
                        !InRange(f.Get("dx"), -8192, 8192) || !InRange(f.Get("dy"), -8192, 8192)) return null;
                    return (place == "process" ? "加工 " : "暂存 ") + slot + " 号空环    (" +
                        f.Get("dx") + ", " + f.Get("dy") + ") px    " + f.Get("conf") + "%    " +
                        f.Get("age") + " ms    连续 " + f.Get("hits") + " 帧    #" + f.Get("frame");
                default: return null;
            }
        }

        private static string Reason(string reason)
        {
            switch (reason) {
                case "busy": return "主控正忙，先结束其他任务。";
                case "args": return "自检参数不符，请核对配套固件。";
                case "ports": return "UART5 打开失败。";
                case "timeout": return "等待有效结果超时。";
                case "pi_lost": return "树莓派心跳中断。";
                case "pi_camera": return "树莓派报告相机故障。";
                case "pi_radar": return "树莓派报告雷达故障。";
                case "pi_calibration": return "树莓派标定不完整。";
                case "pi_error": return "树莓派返回错误。";
                case "dispatch": return "主控未能发出请求。";
                case "stale": return "帧过旧或帧号未更新。";
                case "unstable": return "连续稳定帧不足。";
                case "low_conf": return "置信度不足。";
                case "wrong_slot": return "识别环号与所选环不符。";
                case "no_target": return "未识别到目标。";
                case "occupied": return "色环内有物料，请换空环。";
                case "canceled": return "已取消自检。";
                default: return "自检异常，请查看串口日志。";
            }
        }
    }
}
