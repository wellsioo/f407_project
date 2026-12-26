using System;
using System.IO;
using System.Linq;
using System.Collections.Generic;

namespace Gongxun.Host
{
    internal static class RaceTests
    {
        private static void Expect(bool ok, string message)
        {
            if (!ok) throw new Exception("Race: " + message);
        }

        public static void Run(string folder)
        {
            var p = new RaceProfile();
            Expect(p.Fields.Count == 131 && p.Groups.Length == 14, "resource");
            string file = Path.Combine(folder, "test-profile.gx3");
            p.Measured.Add("三轴软限位");
            p.Save(file);
            uint original = p.Hash;
            Expect(p.Edit(p["axis[1].min"], "-4300") && !p.Measured.Any(), "edit clears measured");
            Expect(!p.Edit(p["zone"], "5") && p.Invalid.Count == 1, "range");
            p.Load(file);
            Expect(p.Hash == original && p.Measured.Contains("三轴软限位") && !p.Invalid.Any(), "file round trip");
            /* v3 兼容旧 .gx2 档案（忽略缺失新字段并保留默认值）。 */
            string v2File = Path.Combine(folder, "legacy.gx2");
            File.WriteAllText(v2File, "# gongxun_v2\n# hash=0\nzone=2\ntravel_rpm=120\n");
            p.Load(v2File);
            Expect(p["zone"].Value == 2 && p["travel_rpm"].Value == 120 && p["tolerant_mode"].Value == 0, "legacy gx2 import");
            p.Load(file);
            File.AppendAllText(file, "zone=2\n");
            bool refused = false;
            try { p.Load(file); } catch (InvalidDataException) { refused = true; }
            Expect(refused && p.Hash == original, "corrupt file");
            /* 容错与联调开关不清空实测勾选，且纯底盘/盲测自动豁免无关组。 */
            p.Measured.Add("三轴软限位");
            Expect(p.Edit(p["tolerant_mode"], "1") && p.Measured.Contains("三轴软限位"), "policy edit keeps measured");
            Expect(!p.Missing(0).Contains("容错与联调"), "policy group exempt");
            p.Edit(p["chassis_only"], "1");
            Expect(!p.Missing(0).Contains("三轴软限位") && !p.Missing(0).Contains("夹爪舵机") && p.Missing(0).Contains("底盘与保向"), "chassis_only exempt");
            p.Edit(p["chassis_only"], "0");
            Expect(!p.Missing(1, true).Contains("视觉纠偏") && p.Missing(1, true).Contains("夹爪舵机"), "blind exempt");
            p.Edit(p["tolerant_mode"], "0");
            const string code = "156+123+516+231";
            Expect(p.Missing(22).Contains("暂存下层") && p.Missing(22).Contains("同色码垛") &&
                !p.Missing(22).Contains("粗加工工位") && !p.Missing(4).Contains("暂存下层"),
                "stack trials require the base to be measured");
            Expect(RacePage.TrialHint(code, 22).Contains("黑色物料") &&
                   RacePage.TrialHint(code, 22).Contains("暂存位 2"), "same colour");
            for (int scene = 0; scene <= 3; ++scene) {
                var rows = RaceReplay.Run(code, scene, RaceReplay.Input(p));
                int previous = 0;
                foreach (string row in rows) {
                    var stamp = new Frame(row);
                    string key = stamp.Get("estimate") == "—" ? "budget_ms" : "estimate";
                    int elapsed;
                    Expect(int.TryParse(stamp.Get(key), out elapsed) && elapsed >= previous, "cumulative estimate");
                    previous = elapsed;
                }
                Expect(rows.Last().Contains(scene < 2 ? "pick=12 put=12" :
                    scene == 2 ? "error=no_route" : "error=vision_timeout"), "C replay " + scene);
            }
            Expect(Protocol.IsPulse("cfg pulse 4 1000") && Protocol.IsPulse("cfg hold 4 1000") && !Protocol.IsPulse("cfg set open_us 1000"), "pulse checks");
            var noWait = new Frame(RaceReplay.Run(code, 1, RaceReplay.Input(p), 0).Last());
            var delayed = new Frame(RaceReplay.Run(code, 1, RaceReplay.Input(p), 3000).Last());
            Expect(int.Parse(delayed.Get("estimate")) - int.Parse(noWait.Get("estimate")) == 18000,
                "6 turntable waits");
            var opt = new RaceProfile();
            opt.Edit(opt["overlap_servo"], "1");
            opt.Edit(opt["tolerant_mode"], "1");
            var optRun = new Frame(RaceReplay.Run(code, 1, RaceReplay.Input(opt), 3000).Last());
            Expect(int.Parse(optRun.Get("estimate")) < int.Parse(delayed.Get("estimate")) - 3000,
                "overlap_servo + fast count readback must reduce estimate");
            var slowScreen = new RaceProfile();
            slowScreen.Edit(slowScreen["screen_baud"], "9600");
            var slow = new Frame(RaceReplay.Run(code, 1, RaceReplay.Input(slowScreen)).Last());
            Expect(int.Parse(slow.Get("estimate")) > int.Parse(delayed.Get("estimate"))+3000,
                   "9600 bps readback cost must appear in timing");
            Expect(ScoreboardPage.RequiredPixels(480, 76) == 76 &&
                ScoreboardPage.RequiredPixels(480, 0) == 0, "physical pixel height");
            Expect(RaceMessages.Text("screen_text").Contains("不一致"), "text mismatched");
            var timed = new RaceProfile();
            timed.Edit(timed["travel_rpm"], "150");
            for (int i = 0; i < 3; i++) timed.Edit(timed["axis[" + i + "].rpm"], "200");
            var faster = new Frame(RaceReplay.Run(code, 1, RaceReplay.Input(timed), 3000).Last());
            Expect(int.Parse(faster.Get("estimate")) < 180000 && int.Parse(delayed.Get("estimate")) > 180000,
                "timing with 6 waits before and after draft edit");
            System.Console.WriteLine("Estimated with 6 x 3 s turntable waits (ms)  " + delayed.Get("estimate") +
                              " / " + faster.Get("estimate"));
            CheckTransfer(p);
            System.Console.WriteLine("PASS profile, calibration ACKs, capture, telemetry and four C scenarios");
        }

        private static void CheckTransfer(RaceProfile p)
        {
            var lines = new Queue<string>();
            string error = null;
            var sync = new RaceSync(p, s => {lines.Enqueue(s); return true;},
                (s, failed) => {if (failed) error = s;});
            sync.Upload();
            Expect(lines.Dequeue() == "cfg begin" && p.Busy, "begin");
            string header = " count=" + p.Fields.Count + " hash=" + p.Hash + " applied=1";
            sync.Receive(new Frame("PARAM state=begin" + header));
            foreach (var f in p.Fields) {
                Expect(lines.Count == 1 && lines.Dequeue() == "cfg set " + f.Key + " " + f.Value, "one pending field");
                sync.Receive(new Frame("PARAM state=set key=" + f.Key + " value=" + f.Value));
            }
            Expect(lines.Dequeue() == "cfg apply " + p.Hash, "apply");
            sync.Receive(new Frame("PARAM state=applied" + header));
            Expect(error == null && p.Synced, "upload");
            sync.Download();
            Expect(lines.Dequeue() == "cfg info", "info");
            sync.Receive(new Frame("PARAM state=info" + header));
            foreach (var f in p.Fields) {
                Expect(lines.Dequeue() == "cfg get " + f.Key, "read back");
                sync.Receive(new Frame("PARAM state=read key=" + f.Key + " value=" + f.Value));
            }
            Expect(error == null && p.Synced, "download");
            sync.Upload();
            Expect(lines.Dequeue() == "cfg begin" && !p.Synced, "in flight");
            sync.Cancel();
            Expect(!p.Synced && lines.Dequeue() == "cfg discard", "cancel upload clears previous sync");
            sync.Download();
            lines.Clear();
            sync.Receive(new Frame("PARAM state=info" + header));
            sync.Cancel();
            Expect(!p.Synced, "incomplete download is unsynced");
            lines.Clear();
            string wrongVersion = "PARAM state=info count=1 hash=" + p.Hash + " applied=1";
            sync.Download();
            Expect(lines.Dequeue() == "cfg info", "version query");
            sync.Receive(new Frame(wrongVersion));
            Expect(!p.Busy && !p.Synced, "invalid response must not unlock after failed download");
            sync.Receive(new Frame(wrongVersion));
            Expect(!p.Synced, "invalid standalone version");
            sync.Receive(new Frame("PARAM state=info" + header));
            Expect(p.Synced, "explicit info query");
            const string units = " micro=16 ppr=3200 response=1 options=6";
            uint before = p.Hash;
            error = null;
            sync.Capture(2);
            sync.Receive(new Frame("ARM id=5 state=read rpm=0 rel=71" + units));
            sync.Receive(new Frame("ARM id=6 state=read rpm=0 rel=42 micro=16 ppr=6400 response=1 options=7"));
            Expect(!p.Busy && error != null && p.Hash == before &&
                   lines.SequenceEqual(new[] {"arm 5 read", "arm 6 read"}), "mismatched axis must not overwrite pose");
            lines.Clear();
            error = null;
            sync.Capture(2);
            for (int id = 5; id <= 7; ++id) {
                Expect(lines.Dequeue() == "arm " + id + " read", "capture order");
                sync.Receive(new Frame("ARM id=" + id + " state=read rpm=0 rel=" + id*10 + units));
            }
            Expect(error == null && p["pose[2].lift"].Value == 60 && !p.Synced, "pose");
            sync.Upload();
            lines.Clear();
            sync.Receive(new Frame("PARAM state=begin" + header));
            sync.Receive(new Frame("PARAM state=set key=wrong value=1"));
            Expect(!p.Busy && error != null && lines.Last() == "cfg discard", "bad ack");
        }
    }
}
