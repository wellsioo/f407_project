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
            Expect(p.Fields.Count == 170 && p.Groups.Length == 14 && p.LegacyFields.Count==167, "resource");
            Expect(!p.Fields.Any(f=>f.Key.StartsWith("drive_x[") || f.Key.StartsWith("x_ramp[")) &&
                p.Fields.Where(f=>f.Key.StartsWith("emm_accel[")).Select(f=>f.Value)
                    .SequenceEqual(new[]{100,100,100,100,145,216,216}),"Emm axes only");
            Expect(p["servo[0].port"].Value == 2 && p["servo[1].port"].Value == 3 &&
                   p["servo[2].port"].Value == 1, "PB4 radar, PB5 claw, PB6 tray");
            var oldServoMapping = new RaceProfile();
            oldServoMapping["servo[0].port"].Value = 1;
            oldServoMapping["servo[2].port"].Value = 2;
            oldServoMapping["open_us"].Value = 1270;
            Expect(oldServoMapping.WiringMismatch, "old claw and radar wiring is rejected");
            oldServoMapping.RestorePorts();
            Expect(!oldServoMapping.WiringMismatch && oldServoMapping["open_us"].Value == 1270,
                "restore only the ports without changing claw calibration");
            var old = new RaceProfile();
            old["servo[0].port"].Value = 4;
            old["servo[1].port"].Value = 2;
            old["servo[2].port"].Value = 1;
            old["axis[1].min"].Value = -4300;
            old.MeasuredMask = 8191;
            old.BoardHash = old.Hash;
            old.RememberSockets();
            Expect(old.WiringMismatch && !old.CanPulse(0) && old.StartProblem(0) != null &&
                   old.StartupProblem(0) != null, "block previous demonstration ports");
            old["servo[0].port"].Value = 1;
            old["servo[2].port"].Value = 3;
            Expect(old.WiringMismatch, "reject swapped tray and radar");
            old.RestorePorts();
            Expect(!old.WiringMismatch && !old.Synced && !old.CanPulse(1) &&
                old["axis[1].min"].Value == -4300 && old.Measured.Count == 10 &&
                !old.Measured.Any(group => group.EndsWith("舵机")) && old["servo[1].port"].Value == 3,
                "restore all three current sockets without losing other measurements");
            old.MeasuredMask = 8191;
            old["screen_port"].Value = 5;
            Expect(old.WiringMismatch && old.StartupProblem(2) != null, "do not let old screen share Pi port");
            old.RestorePorts();
            Expect(!old.WiringMismatch && old["screen_port"].Value == 4 &&
                   !old.Measured.Contains("车载显示") && old.Measured.Count == 12,
                   "screen-only migration keeps unrelated groups");
            string file = Path.Combine(folder, "test-profile.gx2");
            p.Measured.Add("三轴软限位");
            p.Save(file);
            uint original = p.Hash;
            Expect(p.Edit(p["axis[1].min"], "-4300") && !p.Measured.Any(), "edit clears measured");
            Expect(!p.Edit(p["zone"], "5") && p.Invalid.Count == 1, "range");
            p.Load(file);
            Expect(p.Hash == original && p.Measured.Contains("三轴软限位") && !p.Invalid.Any(), "file round trip");
            /* 旧标定档补齐新增字段，保留组顺序和已验证的数据。 */
            string legacyFile = Path.Combine(folder, "legacy.gx2");
            foreach (int n in new[] {124,128,129,133,134,151,163,166,167}) {
                var legacy = new List<string> { "# gongxun_v2", "# hash=" + RaceProfile.HashFields(p.LegacyFields.Take(n)) };
                legacy.AddRange(p.LegacyFields.Take(n).Select(f => f.Key + "=" + f.Value));
                File.WriteAllLines(legacyFile, legacy);
                p.Load(legacyFile);
                Expect(p.Hash == original && p["key_input"].Value == 0 && p["tray_depth"].Value==0, "legacy " + n);
                legacy[2] = "zone=2";
                File.WriteAllLines(legacyFile, legacy);
                bool rejected = false;
                try { p.Load(legacyFile); } catch (InvalidDataException) { rejected = true; }
                Expect(rejected && p.Hash == original, "damaged legacy " + n);
            }
            var accel=p["emm_accel[5]"];
            Expect(!p.Edit(accel,"256") && p.Edit(accel,"0") && p.Edit(accel,"242"),"Emm byte range");
            p.Save(legacyFile);
            var restored=new RaceProfile();
            restored.Load(legacyFile);
            Expect(restored.Hash==p.Hash && restored["emm_accel[5]"].Value==242 &&
                   !File.ReadAllText(legacyFile).Contains("x_ramp"),"Emm only export");
            p.Load(file);
            int safetyLimit;
            p["pose[2].lift"].Value=-1050;
            Expect(p.TryTrayLiftLimit(out safetyLimit) && safetyLimit==-950,"shallowest slot sets default limit");
            p["tray_depth"].Value=1300;
            Expect(p.TryTrayLiftLimit(out safetyLimit) && safetyLimit==-1300,"independent lowered limit");
            p["lift_sign"].Value=-1;
            p["axis[1].max"].Value=5000;
            Expect(p.TryTrayLiftLimit(out safetyLimit) && safetyLimit==1300,"opposite lift sign");
            p.Load(file);
            Expect(p.EditDisplay(p["track_um"], "216.258") && p["track_um"].Value == 216258, "convert mm");
            Expect(!p.EditDisplay(p["ratio_milli"], "1.0001"), "refuse excess precision");
            Expect(p.EditDisplay(p["kp100"], "1.23") && p["kp100"].Value == 123, "gain units");
            Expect(p.EditDisplay(p["ki100"], "0.15") && p["ki100"].Value == 15 &&
                p.EditDisplay(p["turn_ki100"], "0.05") && p["turn_ki100"].Value==5, "integral units");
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
            Expect(Protocol.IsPulse("cfg pulse 1 1000") && Protocol.IsPulse("cfg hold 1 1000") && !Protocol.IsPulse("cfg set open_us 1000"), "pulse checks");
            var noWait = new Frame(RaceReplay.Run(code, 1, RaceReplay.Input(p), 0).Last());
            var delayed = new Frame(RaceReplay.Run(code, 1, RaceReplay.Input(p), 3000).Last());
            Expect(int.Parse(delayed.Get("estimate")) - int.Parse(noWait.Get("estimate")) == 18000,
                "6 turntable waits");
            var opt = new RaceProfile();
            opt.Edit(opt["tolerant_mode"], "1");
            var optRun = new Frame(RaceReplay.Run(code, 1, RaceReplay.Input(opt), 3000).Last());
            Expect(int.Parse(optRun.Get("estimate")) <= int.Parse(delayed.Get("estimate")),
                "fast count readback must not increase estimate");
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
            CheckBoardProfile();
            CheckDistance();
            CheckVision(false);
            CheckVision(true);
            System.Console.WriteLine("PASS profile, calibration ACKs, capture, telemetry and four C scenarios");
        }

        private static void CheckVision(bool teaching)
        {
            var p = new RaceProfile();
            p.Edit(p["stable_frames"], "10");
            if (teaching) p.BenchHash=p.Hash; else p.BoardHash = p.Hash;
            var sent = new Queue<string>();
            var sync = new RaceSync(p, s => { sent.Enqueue(s); return true; },
                (s, failed) => { if (failed) throw new Exception(s); });
            for (int k=0; k<3; k++) {
                sync.CaptureVision(k);
                int[] pos = { 1000 + (k==1 ? 50 : 0), 0, 900 + (k==2 ? 90 : 0) };
                for (int pass=0; pass<2; ++pass) {
                    for (int axis=0;axis<3;axis++) {
                        Expect(sent.Dequeue() == "arm "+(axis+5)+" read", "vision reads only");
                        sync.Receive(new Frame("ARM id="+(axis+5)+" state=read rpm=0 flags=771 pulse_mode=0 micro=16 ppr=3200 response=1 options=6 rel="+pos[axis]));
                    }
                    if (pass==1) break;
                    Expect(sent.Dequeue()=="sight 4 dst 156+123+516+231 "+p.Hash, "vision uses read-only endpoint");
                    sync.Receive(new Frame("RACE mode=look state=running"));
                    for (int i=0;i<10;++i) {
                        var sight = new Frame("SIGHT action=aim place=process1 want=0 got=0 slot=1 dx="+(k==1?-20:0)+
                            " dy="+(k==2?30:0)+" frame="+(i+1)+" age=25 confidence=95 stable=1 reason="+(k==0?"ok":"offset"));
                        sync.Receive(sight);
                        sync.Receive(sight);
                    }
                    Expect(sync.Vision.Samples==10, "accept ten stable frames and reject duplicates");
                    sync.Receive(new Frame("RACE mode=look state=done"));
                }
                Expect(!p.Busy && sent.Count==0,"no unsolicited output");
            }
            Expect(sync.Vision.Apply()==null && p["rotate_x100"].Value==250 && p["reach_y100"].Value==-300 &&
                   p["rotate_y100"].Value==0 && p["reach_x100"].Value==0,"vision sign and units");
            sync.Reset();
            Expect(!sync.Vision.Ready, "reset drops old vision samples");
            System.Console.WriteLine("PASS read-only 3-point vision calibration and duplicate image handling");
        }

        private static void CheckDistance()
        {
            var p = new RaceProfile();
            p.BoardHash = p.Hash;
            p.Measured.Add("底盘与保向");
            var fit = new DistanceFit(p);
            string data = "MOVE done goal=1000 delta=998 err=2 diameter=76000 ratio=1000 scale=100 cross=1 peak=780 dir=";
            fit.Begin("f",1000,"60/lock");
            Expect(fit.Finish(new Frame(data+"f")) == null && fit.Record("948.1") == null, "straight sample");
            Expect(fit.Suggested == 72200 && fit.Record("948.1") != null, "use measured encoder distance once");
            fit.Begin("b",1000,"60/lock");
            Expect(fit.Finish(new Frame(data+"b")) == null && fit.Record("2") != null && fit.Record("948.1") == null,
                   "backward/outlier");
            fit.Undo();
            Expect(fit.Count == 1 && fit.Pending != null && fit.Record("948.1") == null && fit.Spread == 0, "repair sample");
            Expect(fit.Apply() == null && p["diameter_um"].Value == 72200 && !p.Synced && !p.Measured.Any(), "accept diameter");
            fit.Begin("l",1000,"60/lock");
            Expect(fit.Finish(new Frame(data+"l")) != null, "unsynced rejected");
            p.BenchHash=p.Hash;
            fit.Begin("l",1000,"60/lock");
            Expect(!p.Synced && fit.Finish(new Frame(data.Replace("76000","72200")+"l"))==null &&
                fit.Record("920")==null && fit.Suggested==108, "teaching-only tape calibration");
            fit.Clear();
            p.BenchHash=null;
            p.BoardHash = p.Hash;
            fit.Begin("l",1000,"60/lock");
            Expect(fit.Finish(new Frame(data+"l")) != null, "wrong geometry");
            data = data.Replace("76000","72200");
            fit.Begin("l",1000,"60/lock");
            Expect(fit.Finish(new Frame(data+"r")) != null, "wrong direction");
            fit.Begin("l",1000,"60/lock");
            Expect(fit.Finish(new Frame(data.Replace("peak=780","peak=8000")+"l")) != null, "bad yaw");
            fit.Begin("l",1000,"60/lock");
            Expect(fit.Finish(new Frame(data+"l")) == null && fit.Record("900") == null && fit.Suggested == 111,
                   "strafe compensation increases for short travel");
            fit.Begin("r",1000,"60/lock");
            Expect(fit.Finish(new Frame(data+"r")) == null && fit.Record("998") == null && fit.Apply() != null, "slip spread");
            fit.Begin("l",1000,"90/lock");
            Expect(fit.Count == 0, "new rpm new series");
            System.Console.WriteLine("PASS tape distance, scale direction, stale profiles, spread and sample correction");
        }

        private static void CheckBoardProfile()
        {
            var p = new RaceProfile();
            var sent = new Queue<string>();
            string error = null;
            var sync = new RaceSync(p, s => { sent.Enqueue(s); return true; },
                (s, failed) => { if (failed) error = s; });
            const string units = " rpm=0 flags=771 pulse_mode=0 micro=16 ppr=3200 response=1 options=6";
            sync.ReadMotorSetup();
            for (int i = 5; i <= 7; i++) {
                Expect(sent.Dequeue() == "arm " + i + " read", "read all ppr");
                sync.Receive(new Frame("ARM id=" + i + " state=read rel=NA" + units));
            }
            Expect(!p.Busy && error == null, "no reference required for PPR");
            sync.CaptureLimit(1,false);
            Expect(sent.Dequeue() == "arm 6 read", "read axis 6 lower limit");
            sync.Receive(new Frame("ARM id=6 state=read rel=-5500" + units));
            Expect(p["axis[1].min"].Value == -5500, "axis limit");
            sync.CaptureFolded();
            for (int i = 5; i <= 7; i++) {
                Expect(sent.Dequeue() == "arm " + i + " read", "read fold");
                sync.Receive(new Frame("ARM id=" + i + " state=read rel=" + i + units));
            }
            Expect(p["folded_rotate"].Value == 5 && p["safe_lift"].Value == 6 && p["folded_reach"].Value == 7, "fold");
            Expect(sync.SaveProblem(1) != null, "requires marked axes");
            p.MeasuredMask = 8191;
            Expect(p.Measured.Count == 13 && sync.SaveProblem(2) == null && sync.SaveProblem(1) == null, "host standby save");
            string header = " count=" + p.Fields.Count + " hash=" + p.Hash + " applied=1";
            string flash = header + " saved=" + p.Hash + " mask=8191 gen=9 boot=2 recovered=0";
            sync.SaveToBoard(2);
            Expect(sent.Dequeue() == "cfg begin", "one click starts upload");
            sync.Receive(new Frame("PARAM state=begin" + header));
            foreach (var f in p.Fields) {
                Expect(sent.Dequeue() == "cfg set " + f.Key + " " + f.Value, "upload field");
                sync.Receive(new Frame("PARAM state=set key=" + f.Key + " value=" + f.Value));
            }
            Expect(sent.Dequeue() == "cfg apply " + p.Hash, "apply before save");
            sync.Receive(new Frame("PARAM state=applied" + header));
            Expect(sent.Dequeue() == "cfg save " + p.Hash + " 8191 2" && p.Busy, "explicit commit");
            sync.Receive(new Frame("PARAM state=saved" + flash));
            Expect(error == null && p.Synced && sync.Board.Generation == 9 && sync.Board.Mode == 2, "commit ack");
            sync.Reset();
            p.Measured.Clear();
            sync.Download();
            Expect(sent.Dequeue() == "cfg info", "download");
            sync.Receive(new Frame("PARAM state=info" + flash));
            foreach (var f in p.Fields) {
                Expect(sent.Dequeue() == "cfg get " + f.Key, "read");
                sync.Receive(new Frame("PARAM state=read key=" + f.Key + " value=" + f.Value));
            }
            Expect(p.Synced && p.MeasuredMask == 8191 && sync.Board.Mode == 2, "resume after reconnect");
            sync.Datum();
            Expect(sent.Dequeue() == "cfg datum " + p.Hash && p.Busy, "datum only");
            sync.Receive(new Frame("DATUM state=checking match=0"));
            Expect(p.Busy, "wait for datum finish");
            sync.Receive(new Frame("DATUM state=ready rotate=5 lift=6 reach=7 match=0"));
            Expect(!p.Busy && p.Synced, "datum ready");
            sync.SaveToBoard(0);
            Expect(sent.Dequeue() == "cfg save " + p.Hash + " 8191 0", "mode only");
            sync.Receive(new Frame("PARAM state=saved" + flash));
            Expect(!p.Synced && error != null && !sync.Board.Known, "wrong boot mode rejected");
            sync.Teach();
            Expect(sent.Dequeue() == "cfg begin", "start teaching");
            sync.Receive(new Frame("PARAM state=begin" + header));
            foreach (var f in p.Fields) {
                Expect(sent.Dequeue() == "cfg set " + f.Key + " " + f.Value, "teach draft");
                sync.Receive(new Frame("PARAM state=set key=" + f.Key + " value=" + f.Value));
            }
            Expect(sent.Dequeue() == "cfg bench " + p.Hash, "explicit bench");
            sync.Receive(new Frame("PARAM state=bench" + header.Replace("applied=1","applied=0 teach=1")));
            Expect(p.BenchSynced && !p.Synced && p.CanPulse(0), "bench cannot arm competition");
            p.Edit(p["open_us"], "1230");
            Expect(!p.BenchSynced && p.CanPulse(0), "teaching endpoint keeps same envelope");
            Expect(p.CanSendServo(new Frame("cfg pulse 2 1200")) && p.CanSendServo(new Frame("cfg hold 2 1200")) &&
                p.CanSendServo(new Frame("cfg pulse 1 1850")) && p.CanSendServo(new Frame("cfg hold 3 1500")) &&
                !p.CanSendServo(new Frame("cfg pulse 4 1200")) && !p.CanSendServo(new Frame("cfg hold 4 1200")) &&
                p.CanSendServo(new Frame("cfg pulse 2 500")) && p.CanSendServo(new Frame("cfg pulse 2 3500")) &&
                !p.CanSendServo(new Frame("cfg pulse 2 3501")) && !p.CanSendServo(new Frame("cfg hold 5 1200")) &&
                !p.CanSendServo(new Frame("cfg hold 2 1200 1")), "teach commands check synced servo envelope");
            p.Edit(p["servo[0].low"], "930");
            Expect(!p.CanPulse(0) && !p.CanSendServo(new Frame("cfg pulse 2 1200")), "changed limit requires reapply");
            sync.Reset();
            p.MeasuredMask = 0;
            Expect(sync.SaveProblem(BoardProfile.TeachMarks) != null, "teaching boot still requires measured limits");
            p.Edit(p["axis[0].min"], "-464");
            p.MeasuredMask = 4;
            sync.SaveToBoard(BoardProfile.TeachMarks);
            Expect(sent.Dequeue() == "cfg begin", "save teaching begins transaction");
            string benchHeader = " count=" + p.Fields.Count + " hash=" + p.Hash + " applied=0 teach=1";
            sync.Receive(new Frame("PARAM state=begin" + benchHeader));
            foreach (var f in p.Fields) {
                Expect(sent.Dequeue() == "cfg set " + f.Key + " " + f.Value, "saved teaching draft");
                sync.Receive(new Frame("PARAM state=set key=" + f.Key + " value=" + f.Value));
            }
            Expect(sent.Dequeue() == "cfg bench " + p.Hash, "saved teaching uses bench validation");
            sync.Receive(new Frame("PARAM state=bench" + benchHeader));
            Expect(sent.Dequeue() == "cfg save " + p.Hash + " 4 3", "save teaching and marks boot");
            string benchFlash = benchHeader + " saved=" + p.Hash + " mask=4 gen=1 boot=3 recovered=0";
            sync.Receive(new Frame("PARAM state=saved" + benchFlash));
            Expect(p.BenchSynced && !p.Synced && sync.Board.Mode == 3 && !p.Busy, "saved teaching only");
            sync.Reset();
            p.MeasuredMask = 0;
            sync.Download();
            Expect(sent.Dequeue() == "cfg info", "read stored teaching");
            sync.Receive(new Frame("PARAM state=info" + benchFlash));
            foreach (var f in p.Fields) {
                Expect(sent.Dequeue() == "cfg get " + f.Key, "read stored teaching field");
                sync.Receive(new Frame("PARAM state=read key=" + f.Key + " value=" + f.Value));
            }
            Expect(p.BenchSynced && !p.Synced && p.MeasuredMask == 4, "readback restores teaching and measured limits");
            p.MeasuredMask = 8191;
            p.Edit(p["axis[0].ppr"], p["axis[0].ppr"].Value == 3200 ? "6400" : "3200");
            Expect(!p.Measured.Contains("视觉纠偏") && !p.Measured.Contains("同色码垛") &&
                !p.Measured.Contains("转盘与车槽") && p.Measured.Contains("底盘与保向"), "recheck arm after scale change");
            System.Console.WriteLine("PASS host flash transaction, standby, reconnect, measured mask, PPR, limit and fold");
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
            // 一次只改 1 个字段，仍校验整表。无变化时可直接重新应用，不能跳过板端校验。
            int old = p["diameter_um"].Value;
            int changed = old < 150000 ? old + 1 : old - 1;
            p.Edit(p["diameter_um"],changed.ToString());
            string newHeader = " count=" + p.Fields.Count + " hash=" + p.Hash + " applied=1";
            sync.Upload();
            Expect(lines.Dequeue() == "cfg begin", "delta begin");
            sync.Receive(new Frame("PARAM state=begin" + header));
            Expect(lines.Dequeue() == "cfg set diameter_um " + changed, "only send new diameter");
            sync.Receive(new Frame("PARAM state=set key=diameter_um value=" + changed));
            Expect(lines.Dequeue() == "cfg apply " + p.Hash, "verify full hash after delta");
            sync.Receive(new Frame("PARAM state=applied" + newHeader));
            Expect(p.Synced && lines.Count == 0, "delta success");
            sync.Upload();
            Expect(lines.Dequeue() == "cfg begin", "repeat begin");
            sync.Receive(new Frame("PARAM state=begin" + newHeader));
            Expect(lines.Dequeue() == "cfg apply " + p.Hash, "unchanged no set");
            sync.Receive(new Frame("PARAM state=applied" + newHeader));
            p.Edit(p["diameter_um"],old.ToString());
            sync.Upload();
            Expect(lines.Dequeue() == "cfg begin", "different board value");
            sync.Receive(new Frame("PARAM state=begin" + header));
            Expect(lines.Dequeue().StartsWith("cfg set zone "), "mismatched base requires all fields");
            sync.Cancel();
            Expect(lines.Dequeue() == "cfg discard", "discard draft");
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
            const string units = " flags=771 pulse_mode=0 micro=16 ppr=3200 response=1 options=6";
            uint before = p.Hash;
            error = null;
            sync.Capture(2);
            sync.Receive(new Frame("ARM id=5 state=read rpm=0 rel=71" + units));
            sync.Receive(new Frame("ARM id=6 state=read rpm=0 rel=42 flags=771 pulse_mode=0 micro=16 ppr=6400 response=1 options=7"));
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
