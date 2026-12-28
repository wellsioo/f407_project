using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Xml;
using System.Xml.Linq;

namespace Gongxun.Host
{
    internal sealed class TrialRecord
    {
        internal Guid Id = Guid.NewGuid();
        internal DateTime Started = DateTime.UtcNow;
        internal string Section, Strategy, Condition;
        internal string HostBuild, Firmware, FirmwareBuild, DraftHash, BoardHash;
        internal string Approach = "人工观察", Setup, DeviceOutcome, DeviceReason;
        internal string Target, Estimate, LastObservation, Notes;
        internal double? ErrorMm, Measurement1, Measurement2, Measurement3;
        internal long ElapsedMs;
        internal TrialOutcome Outcome;
        internal readonly List<string> Trace = new List<string>();

        internal static bool KnownSection(string section)
        {
            return section == "雷达" || section == "底盘" || section == "放置" || section == "抓取";
        }

        internal static string[] MeasureLabels(string section)
        {
            switch (section) {
                case "雷达": return new[] {"漏检数", "误检数", "真值柱数"};
                case "底盘": return new[] {"尺测行程 mm", "终点横偏 mm", "停车航向误差 °"};
                case "放置": return new[] {"一环数", "二环数", "实测放置件数"};
                default: return new[] {"等待 s", "抓入车槽件数", "漏过次数"};
            }
        }
    }

    internal enum TrialOutcome { Unverified, Success, Failure }

    // Firmware replies often repeat the last status. Bind a capture to an explicit command,
    // then check transaction identifiers and transitions before interpreting a terminal reply.
    internal sealed class TrialCapture
    {
        private enum Source { None, Move, Race, Sight, Drop, PiTest, RadarLab }
        private const string Missing = "—";
        private const int TraceLimit = 160;
        internal readonly TrialRecord Row;
        private readonly long startedAt;
        private readonly uint initialDropId, initialRaceTicket;
        private long commandAt, runAt = -1, endAt = -1, receivedAt = -1;
        private uint dropId, raceTicket, raceMs, run, fieldStamp, sightFrame;
        private int nextDropStep, workingDropStep, maxDropStep, zone;
        private bool started, hasField, hasSight, sawDropReady;
        private Source source;
        private string mode, direction, goal, token, radarOp, lastEvent, expectedHash;

        internal TrialCapture(TrialRecord row, long now, uint lastDropId, uint lastRaceTicket)
        {
            Row = row;
            startedAt = now;
            initialDropId = lastDropId;
            initialRaceTicket = lastRaceTicket;
        }

        internal bool Ended { get { return endAt >= 0; } }
        internal bool Failed { get { return Row.DeviceOutcome == "fault" || Row.DeviceOutcome == "interrupted"; } }
        internal bool IsRadarScan { get { return source == Source.RadarLab; } }
        internal long Elapsed(long now) { return Math.Max(0, (Ended ? endAt : now) - (runAt < 0 ? startedAt : runAt)); }

        internal void DeriveMoveError()
        {
            int distance;
            if (source == Source.Move && !Row.ErrorMm.HasValue && Row.Measurement1.HasValue && int.TryParse(goal,out distance))
                Row.ErrorMm = Row.Measurement1.Value - distance;
        }

        internal void Interrupt(long now)
        {
            if (!Ended) Finish("interrupted", "串口断开或主控复位", now);
        }

        private void Finish(string outcome, string reason, long now)
        {
            Row.DeviceOutcome = outcome;
            Row.DeviceReason = reason == Missing || reason == "-" ? null : reason;
            endAt = Math.Max(now,startedAt);
        }

        private static bool Newer(uint value, uint previous)
        {
            return value != 0 && (previous == 0 || unchecked((int)(value - previous)) > 0);
        }

        private static bool MatchesTrial(string word, string section)
        {
            int item;
            if (!int.TryParse(word,out item) || item < 1 || item > 24) return false;
            return ((item - 1)%12 < 3) == (section == "抓取");
        }

        private void Log(Frame f, long now, bool tx)
        {
            string value = String.Join(" ",f.Words);
            if (!tx && lastEvent == value) return;
            lastEvent = value;
            if (Row.Trace.Count >= TraceLimit) {
                // Keep the setup and first transitions as well as recent status and the end result.
                if (Row.Trace[12] != "… 中间回包已截断 …") Row.Trace[12] = "… 中间回包已截断 …";
                Row.Trace.RemoveAt(13);
            }
            Row.Trace.Add("+" + (now-startedAt) + " ms " + (tx ? "TX " : "RX ") + value);
        }

        internal bool Sent(Frame f, long now)
        {
            if (Ended || now < startedAt) return false;
            if (source == Source.Race && f.Type == "race" && f.Word(1) == "go" && raceTicket != 0 &&
                f.Word(2) == expectedHash && f.Word(3) == raceTicket.ToString(CultureInfo.InvariantCulture) && runAt < 0) {
                runAt = now;
                Log(f,now,true);
                return true;
            }
            int step;
            if (source == Source.Drop && f.Type == "drop" && f.Word(1) == "step" && sawDropReady &&
                f.Word(2) == dropId.ToString(CultureInfo.InvariantCulture) &&
                int.TryParse(f.Word(3),out step) && step == maxDropStep+1 && step != nextDropStep && step <= 6) {
                nextDropStep = step;
                workingDropStep = 0;
                if (runAt < 0) runAt = now;
                Log(f,now,true);
                return true;
            }
            if (source != Source.None) return false;
            string action = f.Word(1);
            if (Row.Section == "底盘" && (f.Type == "move" || f.Type == "locmove") && f.Words.Length >= 4) {
                source = Source.Move;
                goal = f.Word(2);
                direction = action;
                Row.Approach = f.Type + " " + f.Word(4);
                Row.Target = "方向 " + direction + " · " + goal + " mm · " + f.Word(3) + " RPM";
                Row.Setup = direction + " " + goal + " mm / " + f.Word(3) + " RPM " + String.Join(" ",f.Words.Skip(5));
                runAt = now;
            } else if (f.Type == "race" && (Row.Section == "底盘" && (action == "segment" || action == "chassis" || action == "survey") ||
                       (Row.Section == "放置" || Row.Section == "抓取") && (action == "trial" || action == "blind") &&
                       MatchesTrial(f.Word(2),Row.Section))) {
                source = Source.Race;
                mode = Row.Section == "底盘" ? "chassis" : action;
                expectedHash = mode == "chassis" ? f.Word(2) : f.Word(4);
                Row.Approach = action;
                Row.Setup = Row.Target = mode == "chassis" ? String.Join(" ",f.Words.Skip(3)) :
                    "单件 " + f.Word(2) + " · " + f.Word(3);
            } else if ((Row.Section == "抓取" || Row.Section == "放置") && f.Type == "sight" && f.Words.Length == 5) {
                source = Source.Sight;
                mode = "look";
                Row.Approach = "只观察 " + f.Word(2);
                Row.Setup = Row.Target = "单件 " + f.Word(1) + " · " + f.Word(3);
                runAt = now;
            } else if (f.Type == "drop" && (Row.Section == "抓取" ? action == "pick" : Row.Section == "放置" &&
                       (action == "begin" || action == "pc2" || action == "fixed" || action == "store" || action == "back" || action == "stack"))) {
                source = Source.Drop;
                Row.Approach = "分步 " + action;
                Row.Target = "车槽 " + f.Word(3) + " · 工位 " + f.Word(4) + " · 色号 " + f.Word(5);
                int pose = f.Words.Length == 15 ? 9 : 7;
                Row.Setup = Row.Target + " · " + String.Join("/",f.Words.Skip(6).Take(pose-6)) +
                    " RPM · " + String.Join(" ",f.Words.Skip(pose));
            } else if (Row.Section == "雷达" && f.Type == "pidiag" && f.Word(2) == "map" && int.TryParse(f.Word(3),out zone)) {
                source = Source.PiTest;
                token = action;
                Row.Approach = "主控地图检查";
                Row.Setup = Row.Target = "起区 " + zone;
                runAt = now;
            } else return false;
            commandAt = now;
            Log(f,now,true);
            return true;
        }

        internal bool Receive(Frame f, long now)
        {
            if (now < startedAt || now < commandAt || now < receivedAt) return false;
            if (Ended && !(source == Source.Race && hasField && f.Type == "FIELD" && now-endAt <= 500)) return false;
            bool captured = f.Type == "LABRADAR" && Radar(f,now) ||
                            source == Source.Move && Move(f,now) ||
                            (source == Source.Race || source == Source.Sight) && Race(f,now) ||
                            source == Source.Drop && Drop(f,now) || source == Source.PiTest && PiTest(f,now);
            if (!captured) return false;
            receivedAt = now;
            Log(f,now,false);
            return true;
        }

        private bool Move(Frame f, long now)
        {
            if (f.Type == "NAV" && f.Word(1) == "move" && f.Get("goal") == goal) {
                Row.Estimate = "行程 " + f.Get("delta") + " mm · 横偏 " + f.Get("cross") + " mm";
                return true;
            }
            if (f.Type != "MOVE" || f.Word(1) != "done" || f.Get("goal") != goal || f.Get("dir") != direction) return false;
            Row.Estimate = "行程 " + f.Get("delta") + " mm · 横偏 " + f.Get("cross") + " mm · 最大偏航 " +
                f.Scaled("peak",1000,"°");
            Finish("done",null,now);
            return true;
        }

        private bool Race(Frame f, long now)
        {
            if (f.Type == "ERR" && f.Word(1) == "RACE" && f.Get("reason") != Missing) {
                Finish("fault",f.Get("reason"),now);
                return true;
            }
            if (started && f.Type == "FIELD") {
                var field = FieldPose.Parse(f);
                if (field == null || field.Mode != mode || Ended && field.State == "running" || hasField && (field.Run != run ||
                    unchecked((int)(field.Stamp - fieldStamp)) <= 0)) return false;
                hasField = true;
                run = field.Run;
                fieldStamp = field.Stamp;
                Row.LastObservation = "场地估计 (" + field.X + ", " + field.Y + ") mm · 柱 " + field.Posts.Count;
                return true;
            }
            if (started && f.Type == "SIGHT") {
                uint frame;
                if (!uint.TryParse(f.Get("frame"),out frame) || hasSight && !Newer(frame,sightFrame)) return false;
                hasSight = true;
                sightFrame = frame;
                Row.LastObservation = "视觉 " + f.Get("action") + " · " + f.Get("place") + " · dx/dy " +
                    f.Get("dx") + "/" + f.Get("dy") + " px · " + f.Get("reason");
                return true;
            }
            if (f.Type != "RACE" || f.Get("mode") != mode) return false;
            string state = f.Get("state");
            uint number;
            if (state == "armed" && f.Get("hash") == expectedHash && uint.TryParse(f.Get("ticket"),out number) &&
                (number == raceTicket || raceTicket == 0 && Newer(number,initialRaceTicket))) {
                if (raceTicket==0) raceTicket = number;
                if (f.Get("survey")!=Missing) Row.LastObservation = "建图 " + f.Get("survey") + " · 障碍柱 " + f.Get("posts");
                return true;
            }
            if (state == "fault" && f.Get("ms") == Missing && (f.Get("stage") == "check" || f.Get("stage") == "survey")) {
                Finish("fault",f.Get("error"),now);
                return true;
            }
            if (runAt < 0 || now < runAt || !uint.TryParse(f.Get("ms"),out number) || number < raceMs) return false;
            if (state == "running") started = true;
            if (!started || state != "running" && state != "done" && state != "fault") return false;
            raceMs = number;
            if (f.Get("gx") != Missing && f.Get("gy") != Missing)
                Row.Target = "最近航点 (" + f.Get("gx") + ", " + f.Get("gy") + ") mm";
            if (mode == "chassis")
                Row.Estimate = "估计 (" + f.Get("ex") + ", " + f.Get("ey") + ") mm · 航向 " + f.Scaled("head10",10,"°");
            else Row.Estimate = "设备计数 抓 " + f.Get("pick") + " · 放 " + f.Get("put");
            if (state != "running") Finish(state,state == "fault" ? f.Get("error") : null,now);
            return true;
        }

        private bool Drop(Frame f, long now)
        {
            if (f.Type == "DROPVISION" && started) {
                if (f.Get("id")!=Missing && f.Get("id")!=dropId.ToString(CultureInfo.InvariantCulture)) return false;
                if (f.Get("step") != nextDropStep.ToString(CultureInfo.InvariantCulture)) return false;
                Row.LastObservation = "环 " + f.Get("ring") + " · dx/dy " + f.Get("dx") + "/" + f.Get("dy") + " px · " + f.Get("check");
                return true;
            }
            if (f.Type != "DROP") return false;
            string state = f.Get("state");
            if (state == "refused" && !sawDropReady) {
                Finish("fault",f.Get("reason"),now);
                return true;
            }
            uint id;
            int step;
            if (!uint.TryParse(f.Get("id"),out id) || !int.TryParse(f.Get("step"),out step)) return false;
            if (step == 0 && (state == "working" || state == "ready") && !sawDropReady) {
                if (dropId==0 && Newer(id,initialDropId)) dropId=id;
                if (dropId!=id || id==0) return false;
                sawDropReady = state=="ready";
                return true;
            }
            if (dropId==0 || id != dropId) return false;
            if ((state == "fault" || state == "canceled") && step >= maxDropStep) {
                Finish("fault",f.Get("reason"),now);
                return true;
            }
            if (!sawDropReady || runAt < 0 || now < runAt || step != nextDropStep || step <= maxDropStep) return false;
            if (state == "working") {
                started = true;
                workingDropStep = step;
            } else if ((state == "ready" || state == "done") && workingDropStep == step) {
                maxDropStep = step;
                if (state == "done") Finish("done",null,now);
            } else return false;
            Row.Target = AxisText(f,"t");
            Row.Estimate = AxisText(f,"p") + " · 已确认轴掩码 " + f.Get("mask") + DropSettleSummary(f);
            return true;
        }

        internal static string DropSettleSummary(Frame f)
        {
            var axes = new List<string>();
            var recovered = new List<string>();
            for (int axis=5;axis<=7;++axis) {
                int count;
                if (int.TryParse(f.Get("s"+axis),out count) && count>0)
                    axes.Add(axis+" 轴 "+count+" 次");
                if (int.TryParse(f.Get("r"+axis),out count) && count>0)
                    recovered.Add(axis+" 轴 "+count+" 次");
            }
            int rotateError;
            string accepted = int.TryParse(f.Get("e5"),out rotateError) && rotateError!=0 ?
                " 5 轴停稳后按容差继续，最大偏差 "+rotateError+" 脉冲。" : "";
            return (axes.Count==0 ? "" : " 停稳复读后继续："+String.Join("、",axes)+"。")+
                (recovered.Count==0 ? "" : " 低速补位后继续："+String.Join("、",recovered)+"。")+accepted;
        }

        private static string AxisText(Frame f, string prefix)
        {
            return "三轴 " + f.Get(prefix+"5") + " / " + f.Get(prefix+"6") + " / " + f.Get(prefix+"7") + " 脉冲";
        }

        private bool PiTest(Frame f, long now)
        {
            if (f.Type != "PITEST" || f.Get("id") != token) return false;
            string state = f.Get("state");
            if (state == "fail") Finish("fault",f.Get("reason"),now);
            else if (state == "ok" && f.Get("item") == "map" && f.Get("zone") == zone.ToString(CultureInfo.InvariantCulture)) {
                Row.Estimate = "地图柱数 " + f.Get("count");
                Finish("done",null,now);
            }
            return true;
        }

        private bool Radar(Frame f, long now)
        {
            int candidateZone;
            if (Row.Section != "雷达" || !int.TryParse(f.Get("zone"),out candidateZone) ||
                (candidateZone != 1 && candidateZone != 2)) return false;
            string state = f.Get("state"), operation = f.Get("op"), id = f.Get("id");
            if (id == Missing || operation != "scan" && operation != "verify" && operation != "calibrate") return false;
            if (state == "begin" && source == Source.None) {
                source = Source.RadarLab;
                commandAt = runAt = now;
                token = id;
                radarOp = operation;
                zone = candidateZone;
                Row.Approach = "雷达 " + operation;
                Row.Setup = Row.Target = "起区 " + zone;
                return true;
            }
            if (source != Source.RadarLab || id != token || operation != radarOp || zone != candidateZone) return false;
            if (state == "ok" || state == "review") {
                Row.Estimate = "本次检出 " + f.Get("count") + " · 漏/误检 " + f.Get("miss") + "/" + f.Get("extra");
                if (state == "ok") {
                    Row.ErrorMm = Measurement(f,"err_mm");
                    Row.Measurement1 = Measurement(f,"miss");
                    Row.Measurement2 = Measurement(f,"extra");
                }
                Finish(state == "ok" ? "done" : "review",null,now);
                return true;
            }
            if (state != "fail") return false;
            Finish("fault",f.Get("reason"),now);
            return true;
        }

        private static double? Measurement(Frame f, string key)
        {
            double value;
            return Double.TryParse(f.Get(key),NumberStyles.AllowDecimalPoint,CultureInfo.InvariantCulture,out value) &&
                !Double.IsNaN(value) && !Double.IsInfinity(value) ? (double?)value : null;
        }
    }

    internal sealed class TrialComparison
    {
        internal readonly string Condition, Strategy, Approach, Setup, Builds;
        internal readonly int Total, Success, Failure, Measured;
        internal readonly double? Median, Worst;
        internal readonly double?[] MetricMedians = new double?[3];
        internal readonly int[] MetricCounts = new int[3];

        private TrialComparison(TrialRecord first, TrialRecord[] samples)
        {
            Condition = first.Condition;
            Strategy = first.Strategy;
            Approach = first.Approach;
            Setup = first.Setup;
            Builds = (first.FirmwareBuild ?? "固件提交未填") + " / " +
                     (first.BoardHash ?? "主控参数未读") + " / " + (first.HostBuild ?? "上位机版本未知");
            Total = samples.Length;
            Success = samples.Count(r => r.Outcome == TrialOutcome.Success);
            Failure = samples.Count(r => r.Outcome == TrialOutcome.Failure);
            var errors = samples.Where(r => r.ErrorMm.HasValue).Select(r => Math.Abs(r.ErrorMm.Value))
                .OrderBy(x => x).ToArray();
            Measured = errors.Length;
            SummarizeMetric(0,samples.Select(r=>r.Measurement1));
            SummarizeMetric(1,samples.Select(r=>r.Measurement2));
            SummarizeMetric(2,samples.Select(r=>r.Measurement3));
            if (Measured == 0) return;
            Median = Middle(errors);
            Worst = errors[Measured - 1];
        }

        private static double Middle(double[] sorted)
        {
            return (sorted[(sorted.Length - 1)/2] + sorted[sorted.Length/2])/2.0;
        }

        private void SummarizeMetric(int index, IEnumerable<double?> observed)
        {
            double[] values = observed.Where(value=>value.HasValue).Select(value=>value.Value).OrderBy(value=>value).ToArray();
            MetricCounts[index] = values.Length;
            if (values.Length != 0) MetricMedians[index] = Middle(values);
        }

        internal static TrialComparison[] Summarize(IEnumerable<TrialRecord> rows, string section)
        {
            return rows.Where(r => r.Section == section)
                .GroupBy(r => new {r.Condition, r.Strategy, r.Approach, r.Setup, r.Firmware, r.FirmwareBuild, r.BoardHash, r.HostBuild})
                .OrderBy(g => g.Key.Condition).ThenBy(g => g.Key.Strategy).ThenBy(g => g.Key.Approach)
                .Select(g => new TrialComparison(g.First(), g.ToArray())).ToArray();
        }
    }

    internal sealed class TrialStore
    {
        private readonly string path;
        internal TrialStore(string path) { this.path = path; }

        internal static TrialStore Local()
        {
            string directory = Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData);
            return new TrialStore(Path.Combine(directory, "Gongxun", "v3-trials.xml"));
        }

        internal List<TrialRecord> Read()
        {
            if (!File.Exists(path)) return new List<TrialRecord>();
            var settings = new XmlReaderSettings { DtdProcessing = DtdProcessing.Prohibit, MaxCharactersInDocument = 32*1024*1024 };
            using (var reader = XmlReader.Create(path, settings)) {
                var document = XDocument.Load(reader);
                if (document.Root == null || document.Root.Name != "gongxun_trials" ||
                    (string)document.Root.Attribute("version") != "1") throw new FormatException("试验档案版本无法识别");
                return document.Root.Elements("trial").Select(ReadTrial).ToList();
            }
        }

        internal List<TrialRecord> Append(TrialRecord row)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(path));
            // Re-read under an exclusive lock so two workbenches do not overwrite one another's rows.
            using (var guard = new FileStream(path + ".lock", FileMode.OpenOrCreate, FileAccess.Write, FileShare.None)) {
                var rows = Read();
                if (rows.Any(r => r.Id == row.Id)) return rows;
                rows.Add(row);
                var document = new XDocument(new XElement("gongxun_trials", new XAttribute("version", 1), rows.Select(WriteTrial)));
                string temp = path + "." + Guid.NewGuid().ToString("N") + ".tmp";
                try {
                    document.Save(temp);
                    if (File.Exists(path)) File.Replace(temp, path, null);
                    else File.Move(temp, path);
                } finally {
                    if (File.Exists(temp)) File.Delete(temp);
                }
                return rows;
            }
        }

        private static XElement WriteTrial(TrialRecord row)
        {
            return new XElement("trial", new XAttribute("id",row.Id), new XAttribute("started",row.Started),
                new XElement("section",row.Section), new XElement("strategy",row.Strategy), new XElement("condition",row.Condition),
                new XElement("host",row.HostBuild), new XElement("firmware",row.Firmware), new XElement("commit",row.FirmwareBuild),
                new XElement("draft",row.DraftHash), new XElement("board",row.BoardHash), new XElement("approach",row.Approach),
                new XElement("setup",row.Setup),
                new XElement("device",row.DeviceOutcome), new XElement("reason",row.DeviceReason), new XElement("target",row.Target),
                new XElement("estimate",row.Estimate), new XElement("observation",row.LastObservation), new XElement("notes",row.Notes),
                new XElement("error",row.ErrorMm), new XElement("m1",row.Measurement1), new XElement("m2",row.Measurement2),
                new XElement("m3",row.Measurement3), new XElement("ms",row.ElapsedMs), new XElement("outcome",row.Outcome),
                new XElement("trace",row.Trace.Select(e => new XElement("line",e))));
        }

        private static TrialRecord ReadTrial(XElement x)
        {
            TrialOutcome outcome;
            string section = Value(x,"section");
            if (!TrialRecord.KnownSection(section) || !Enum.TryParse(Value(x,"outcome"),out outcome) ||
                !Enum.IsDefined(typeof(TrialOutcome),outcome)) throw new FormatException("试验档案中的分组或结果无法识别");
            var row = new TrialRecord {
                Id=(Guid)x.Attribute("id"), Started=(DateTime)x.Attribute("started"), Section=section,
                Strategy=Value(x,"strategy"), Condition=Value(x,"condition"), HostBuild=Value(x,"host"),
                Firmware=Value(x,"firmware"), FirmwareBuild=Value(x,"commit"), DraftHash=Value(x,"draft"), BoardHash=Value(x,"board"),
                Approach=Value(x,"approach"), Setup=Value(x,"setup"), DeviceOutcome=Value(x,"device"), DeviceReason=Value(x,"reason"),
                Target=Value(x,"target"), Estimate=Value(x,"estimate"), LastObservation=Value(x,"observation"), Notes=Value(x,"notes"),
                ErrorMm=Number(x,"error"), Measurement1=Number(x,"m1"), Measurement2=Number(x,"m2"), Measurement3=Number(x,"m3"),
                ElapsedMs=(long)x.Element("ms"), Outcome=outcome
            };
            var log = x.Element("trace");
            if (log != null) row.Trace.AddRange(log.Elements("line").Select(t => t.Value));
            return row;
        }

        private static string Value(XElement element, string name)
        {
            var value = (string)element.Element(name);
            return String.IsNullOrEmpty(value) ? null : value;
        }

        private static double? Number(XElement element, string name)
        {
            return Value(element,name) == null ? (double?)null : (double)element.Element(name);
        }

        internal static void Export(string destination, IEnumerable<TrialRecord> rows)
        {
            using (var stream = new StreamWriter(destination,false,new UTF8Encoding(true))) {
                Csv(stream, "起始时间", "类别", "同条件组", "方案", "执行方式", "现场结果", "误差 mm",
                    "指标1名称", "指标1", "指标2名称", "指标2", "指标3名称", "指标3", "用时 ms", "设备状态", "设备原因",
                    "固件版本", "固件提交", "上位机版次", "主控哈希", "草稿哈希", "执行设定", "目标", "估计", "最近观测", "备注", "回包记录");
                foreach (TrialRecord r in rows) {
                    var labels = TrialRecord.MeasureLabels(r.Section);
                    Csv(stream, r.Started.ToLocalTime().ToString("o",CultureInfo.InvariantCulture), r.Section, r.Condition, r.Strategy,
                        r.Approach, OutcomeText(r.Outcome), Format(r.ErrorMm), labels[0], Format(r.Measurement1), labels[1],
                        Format(r.Measurement2), labels[2], Format(r.Measurement3), r.ElapsedMs.ToString(CultureInfo.InvariantCulture),
                        r.DeviceOutcome, r.DeviceReason, r.Firmware, r.FirmwareBuild, r.HostBuild, r.BoardHash, r.DraftHash, r.Setup, r.Target,
                        r.Estimate, r.LastObservation, r.Notes, String.Join("\n",r.Trace));
                }
            }
        }

        internal static string OutcomeText(TrialOutcome outcome)
        {
            return outcome==TrialOutcome.Success ? "实物成功" : outcome==TrialOutcome.Failure ? "失败或中止" : "待核实";
        }

        internal static string Format(double? number)
        {
            return number.HasValue ? number.Value.ToString("0.##",CultureInfo.InvariantCulture) : "";
        }

        private static void Csv(TextWriter writer, params string[] fields)
        {
            writer.WriteLine(String.Join(",",fields.Select(CsvCell)));
        }

        internal static string CsvCell(string input)
        {
            string value = input ?? "";
            string first = value.TrimStart();
            // Excel can interpret even quoted cells as formulas. Preserve unambiguous signed decimals as numbers.
            double numeric;
            bool signedNumber = Double.TryParse(first,NumberStyles.AllowLeadingSign|NumberStyles.AllowDecimalPoint,
                CultureInfo.InvariantCulture,out numeric) && !Double.IsNaN(numeric) && !Double.IsInfinity(numeric);
            if (value.Length != 0 && (value[0] == '\t' || value[0] == '\r' || value[0] == '\n' ||
                first.Length != 0 && "=+-@＝＋－＠".IndexOf(first[0]) >= 0 && !signedNumber)) value = "'" + value;
            return "\"" + value.Replace("\"","\"\"") + "\"";
        }
    }
}
