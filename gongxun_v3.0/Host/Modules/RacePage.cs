using System;
using System.Linq;
using System.Collections.Generic;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Controls.Primitives;

namespace Gongxun.Host
{
    internal sealed partial class RacePage : Module
    {
        private readonly RaceProfile profile;
        private readonly Func<bool> live;
        private readonly Action<string> trace;
        private readonly TextBox code = UI.Entry("156+123+516+231", 169);
        private readonly ComboBox scenario = UI.Select(132, "空场", "中心有柱", "通道封闭", "画面冻结");
        private readonly ComboBox trial;
        private readonly TextBlock selection=UI.Text("",14,UI.Mint);
        internal TextBox TaskEditor { get { return code; } }
        private string TaskText { get { return code.Text.Trim(); } }
        private bool taskSelected;
        internal void ShowAllTasks()
        {
            taskSelected=false;
            foreach (var widget in new UIElement[]{trial,single,blind,ready,chassis,desktop,dry,scenario})
                widget.Visibility=Visibility.Visible;
            cameraTools.Visibility=live()?Visibility.Visible:Visibility.Collapsed;
            selection.Visibility=Visibility.Collapsed;
            segmentTools.Visibility=legResult.Visibility=Visibility.Visible;
        }

        internal void SelectTask(int number)
        {
            if (!trial.IsEnabled || hostArmed || remoteRunning || running || expectedLeg!=null) {
                Warn("当前任务未结束，未切换测试目标。");
                return;
            }
            if (number>0) {
                trial.SelectedIndex=number-1;
                int stage=(number-1)%12/3;
                subject.SelectedIndex=(stage==0 || stage==2)?0:1;
                segmentTools.Visibility=legResult.Visibility=Visibility.Collapsed;
            }
            foreach (var widget in new UIElement[]{ready,desktop,dry,scenario}) widget.Visibility=Visibility.Collapsed;
            chassis.Visibility=number==0 ? Visibility.Visible : Visibility.Collapsed;
            trial.Visibility=single.Visibility=blind.Visibility=number==0 ? Visibility.Collapsed : Visibility.Visible;
            taskSelected=true;
            EnableControls();
            selection.Visibility=Visibility.Visible;
            UpdateSelection();
        }

        private void UpdateSelection()
        {
            if (!taskSelected) return;
            if (segmentTools.Visibility==Visibility.Visible) {
                selection.Text="空场分段    选择起终点 → 分段准备 → 上位机启动。空场没有实时避障。";
                return;
            }
            selection.Text=trial.SelectedIndex>=0 && RaceReplay.Valid(TaskText)
                ? TrialHint(TaskText,trial.SelectedIndex+1)+"    ·    单件准备后再启动，底盘保持静止"
                : "请核对任务码与单件序号。";
        }

        private readonly ComboBox subject = UI.Select(128, "取料来源", "放前目标", "放后复核");
        private readonly Button observe;
        private readonly WrapPanel cameraTools = new WrapPanel();
        private readonly WrapPanel estimateTools = new WrapPanel();
        private readonly TextBox wait = UI.Entry("3000", 72);
        private readonly TextBlock timing = UI.Text("", 13, UI.Accent);
        private readonly TextBlock headline = UI.Text("等待演练", 16, UI.Mint);
        private readonly TextBlock detail = UI.Text("", 13);
        private readonly TextBlock positionReadout = UI.Text("", 14, UI.Mint);
        private readonly TextBlock telemetry = UI.Text("", 12, UI.Muted);
        private readonly Border[] progress = new Border[8];
        private readonly Button desktop, dry, stop, query, ready, single, blind, chassis, go;
        private readonly Func<long> clock;
        private uint ticket, armedHash;
        private bool armedChassis;
        private long lastChassis, nextBeat;
        private bool remoteRunning, hostArmed;
        internal bool SendingRemote { get; private set; }
        private readonly Button faultRead, faultClear;
        private readonly CheckBox tolerantBox = new CheckBox { Content = "比赛容错模式", Margin = new Thickness(0, 0, 12, 0) };
        private readonly CheckBox chassisOnlyBox = new CheckBox { Content = "纯底盘巡航", Margin = new Thickness(0, 0, 12, 0) };
        private readonly TextBlock faultBar = UI.Text("黑匣子：未读取（可点“读取上次故障”查看断电保留记录）", 12, UI.Muted);
        private bool syncingFlags;
        private readonly Queue<string> replay = new Queue<string>();
        private int generation;
        private bool loading, running;
        private long due;
        private readonly string[] stages = {"取原料","加工放","加工取","放下层","取原料","加工放","加工取","同色垛"};

        public override string Group { get { return "整车比赛"; } }

        public RacePage(Func<string, bool> send, Func<bool> live, RaceProfile profile, Action<string> trace, Func<long> clock)
            : base(send, "整场与单件", "\uE768", 550,
                   "正式整场使用已下发的实测参数和严格防撞检查。空场底盘可独立测试，树莓派备份程序请用“树莓派 FP”。")
        {
            this.live = live;
            this.profile = profile;
            this.trace = trace;
            this.clock = clock;
            Field.Zone=profile["zone"].Value;
            scenario.SelectedIndex = 1;
            desktop = UI.Button("电脑演练", RunLocal, true);
            dry = UI.Button("板端空跑", Dry);
            query = Cmd("查询状态", "race status");
            stop = UI.Button("停止", Stop);
            stop.Foreground = UI.Red;
            stop.BorderBrush = UI.Red;
            Add(UI.Label("演练码"), code, scenario, desktop, dry, query, stop);
            selection.TextWrapping=TextWrapping.Wrap;
            selection.Margin=new Thickness(0,0,0,10);
            selection.Visibility=Visibility.Collapsed;
            View.Children.Add(selection);
            trial = UI.Select(218, Enumerable.Range(0,24).Select(i =>
                String.Format("{0:00}   第 {1} 批 · {2} · 第 {3} 件", i + 1, i/12+1, stages[i/3], i%3+1)).ToArray());
            trial.SelectionChanged+=delegate { UpdateSelection(); };
            code.TextChanged+=delegate { UpdateSelection(); };
            single = UI.Button("单件准备", () => Prepare(true, false));
            blind = UI.Button("无视觉盲测", () => Prepare(true, true));
            blind.ToolTip = "仅需三轴与舵机（无需树莓派、IMU、四轮），就绪后点击“上位机启动”执行指定一次抓放配合。";
            ready = UI.Button("整场准备", () => Prepare(false, false));
            ready.ToolTip = "核对参赛必测项、三轴参考点和相关设备。就绪后点击“上位机启动”。";
            chassis = UI.Button("空场底盘准备", () => PrepareChassis(false));
            chassis.ToolTip = "需配套新版固件。仅准备，不发车。无需树莓派、任务码和串口屏，无雷达避障。";
            go = UI.Button("上位机启动", StartRemote, true);
            go.ToolTip = "启动已就绪的测试或整场。保持串口连接，按 Esc 或点停止可中止。";
            var actions = new WrapPanel { Margin = new Thickness(0, 0, 0, 10) };
            actions.Children.Add(trial);
            actions.Children.Add(single);
            actions.Children.Add(blind);
            actions.Children.Add(ready);
            actions.Children.Add(chassis);
            actions.Children.Add(go);
            observe = UI.Button("只读观察 15 s", Inspect);
            observe.ToolTip = "按选中的单件请求新图像结果。无需按键，不驱动电机和舵机，不修改计数。";
            cameraTools.Children.Add(UI.Label("   视觉"));
            cameraTools.Children.Add(subject);
            cameraTools.Children.Add(observe);
            actions.Children.Add(cameraTools);
            estimateTools.Children.Add(UI.Text("Q/R 整场 · 备份请用树莓派 FP", 12, UI.Gold));
            estimateTools.Children.Add(UI.Label("    演练每件等转盘 ms"));
            estimateTools.Children.Add(wait);
            actions.Children.Add(estimateTools);
            wait.ToolTip = "只影响电脑用时估算，0 到 22000 毫秒。实车由视觉窗口触发。";
            View.Children.Add(actions);
            BuildSegmentTools();
            var policyRow = new WrapPanel { Margin = new Thickness(0, 0, 0, 10) };
            tolerantBox.ToolTip = "非致命故障（刷屏、复核超时、视觉超限、轻微里程/航向抖动、总线只读丢包）不停车继续跑";
            chassisOnlyBox.ToolTip = "配合整场准备使用。需要 Q/R 树莓派提供雷达扫图和扫码，只驱动底盘。";
            WirePolicy(tolerantBox, "tolerant_mode");
            WirePolicy(chassisOnlyBox, "chassis_only");
            policyRow.Children.Add(tolerantBox);
            policyRow.Children.Add(chassisOnlyBox);
            faultRead = UI.Button("读取上次故障", () => Send("fault"));
            faultClear = UI.Button("清除故障", () => Send("fault clear"));
            policyRow.Children.Add(faultRead);
            policyRow.Children.Add(faultClear);
            View.Children.Add(policyRow);
            faultBar.Margin = new Thickness(0, 0, 0, 8);
            faultBar.TextWrapping = TextWrapping.Wrap;
            View.Children.Add(faultBar);
            Cards("批次 / 件次", "已抓入车", "已正确放置", "用时");
            var row = new UniformGrid { Rows = 1, Columns = 8, Margin = new Thickness(0, 2, 0, 12) };
            for (int i = 0; i < progress.Length; ++i) {
                var label = UI.Text((i/4+1) + " · " + stages[i], 12, UI.Light);
                label.HorizontalAlignment = HorizontalAlignment.Center;
                progress[i] = new Border {
                    Background = UI.Subtle, Height = 32, Child = label, CornerRadius = new CornerRadius(4),
                    Margin = new Thickness(i == 4 ? 7 : 0, 0, 3, 0)
                };
                row.Children.Add(progress[i]);
            }
            View.Children.Add(row);
            var box = new StackPanel();
            detail.Margin = new Thickness(0, 6, 0, 5);
            box.Children.Add(headline);
            positionReadout.TextWrapping = TextWrapping.Wrap;
            box.Children.Add(positionReadout);
            box.Children.Add(detail);
            box.Children.Add(telemetry);
            timing.TextWrapping = telemetry.TextWrapping = detail.TextWrapping = TextWrapping.Wrap;
            timing.Margin = new Thickness(0, 6, 0, 0);
            box.Children.Add(timing);
            // 实车时让就绪、故障和路径点紧跟发车控件，小窗口也能直接看到。
            BuildField(box);
            Footer();
            Note.Margin = new Thickness(0, 9, 0, 0);
            EnableControls();
        }

        private void WirePolicy(CheckBox box, string key)
        {
            box.Checked += delegate {
                if (syncingFlags || profile.Busy) return;
                profile.Edit(profile[key], "1");
                Note.Foreground = UI.Gold;
                Note.Text = "已开启 " + box.Content + "。连接实车后请到“参数与示教”点击“下发整表”生效。";
            };
            box.Unchecked += delegate {
                if (syncingFlags || profile.Busy) return;
                profile.Edit(profile[key], "0");
                Note.Foreground = UI.Muted;
                Note.Text = "已关闭 " + box.Content + "。连接实车后请重新下发整表生效。";
            };
        }

        private void SyncPolicyBoxes()
        {
            syncingFlags = true;
            tolerantBox.IsChecked = profile["tolerant_mode"].Value != 0;
            chassisOnlyBox.IsChecked = profile["chassis_only"].Value != 0;
            syncingFlags = false;
        }

        internal void EnableControls()
        {
            bool local = loading || replay.Count > 0;
            bool canUse = !running && !profile.Busy && !local;
            SyncPolicyBoxes();
            RadarControls(canUse);
            tolerantBox.IsEnabled = chassisOnlyBox.IsEnabled = canUse;
            faultRead.IsEnabled = faultClear.IsEnabled = live() && canUse;
            cameraTools.Visibility = live() && trial.Visibility==Visibility.Visible ? Visibility.Visible : Visibility.Collapsed;
            estimateTools.Visibility = live() || taskSelected ? Visibility.Collapsed : Visibility.Visible;
            observe.IsEnabled = subject.IsEnabled = canUse && live();
            desktop.IsEnabled = canUse && !live();
            dry.IsEnabled = single.IsEnabled = blind.IsEnabled = ready.IsEnabled = canUse && live();
            chassis.IsEnabled = canUse && live();
            segmentTools.IsEnabled = canUse && live();
            if (canUse && live()) RefreshLeg();
            if (drawing!=null && Field.Pose==null && !running && Field.Zone!=profile["zone"].Value) {
                Field.Zone=profile["zone"].Value;
                RefreshField(clock());
            }
            go.IsEnabled = CanStartRemote();
            query.IsEnabled = live();
            wait.IsEnabled = canUse && !live();
            stop.IsEnabled = live() || local;
            trial.IsEnabled = scenario.IsEnabled = code.IsEnabled = canUse;
        }

        private void Warn(string text)
        {
            Note.Text = text;
            Note.Foreground = UI.Gold;
        }

        private bool Check(bool useCode)
        {
            if (profile.Invalid.Count > 0) { Warn(profile.InvalidMessage()); return false; }
            if (useCode && !RaceReplay.Valid(code.Text.Trim())) {
                Warn("演练码格式错误。两批应包含相同三色，工位各为 1、2、3 的排列。");
                return false;
            }
            return true;
        }

        private async void RunLocal()
        {
            if (!Check(true) || live()) return;
            int waitMs;
            if (!int.TryParse(wait.Text, out waitMs) || waitMs < 0 || waitMs > 22000) {
                Warn("请输入 0 到 22000 毫秒的平均等待时间。");
                return;
            }
            Reset();
            int instance = generation;
            loading = true;
            EnableControls();
            string text = code.Text.Trim(), input = RaceReplay.Input(profile);
            int scene = scenario.SelectedIndex;
            try {
                string[] lines = await Task.Run(() => RaceReplay.Run(text, scene, input, waitMs));
                if (instance != generation || live()) return;
                foreach (string line in lines) replay.Enqueue(line);
                ShowBudget(new Frame(lines.Last()));
                due = 0;
                Note.Foreground = UI.Muted;
                Note.Text = "电脑演练使用模拟反馈。卡片为累计估算，下方为整场预算。未计打滑、负载和额外纠偏。";
            }
            catch (Exception e) { if (instance == generation) Warn(e.Message); }
            finally { if (instance == generation) { loading = false; EnableControls(); } }
        }

        private void ShowBudget(Frame result)
        {
            int total, limit;
            if (!int.TryParse(result.Get("estimate"), out total) || !int.TryParse(result.Get("limit"), out limit))
                return;
            timing.Foreground = total >= limit ? UI.Red : total + 10000 >= limit ? UI.Gold : UI.Mint;
            timing.Text = "整场估算 " + result.Scaled("estimate", 1000, " s") +
                (total >= limit ? "   预计超出 " : "   剩余 ") +
                (Math.Abs(limit - total) / 1000.0).ToString("0.0") + " s     ·     底盘 " +
                result.Scaled("chassis", 1000, " s") + "    三轴 " + result.Scaled("arm", 1000, " s") +
                "    舵机 " + result.Scaled("servo", 1000, " s") + "    感知与显示 " +
                result.Scaled("sensing", 1000, " s") + "    等转盘 " + result.Scaled("waiting", 1000, " s");
        }

        private void Dry()
        {
            if (!live() || !Check(true)) return;
            if (!profile.Synced) { Warn("请先在参数与示教页下发，或读回已应用的主控参数。"); return; }
            Send("race dry " + code.Text.Trim() + " " + scenario.SelectedIndex);
        }

        private void Inspect()
        {
            if (!live() || !Check(true)) return;
            if (!profile.BenchSynced) { Warn("请先下发示教范围或读回主控参数，核对树莓派串口波特率。"); return; }
            string[] targets = { "src", "dst", "verify" };
            if (Send("sight " + (trial.SelectedIndex+1) + " " + targets[subject.SelectedIndex] + " " +
                     code.Text.Trim() + " " + profile.Hash)) {
                timing.Text = "";
                Note.Foreground = UI.Muted;
                Note.Text = "只读取夹爪相机结果。请预先摆好目标和相机。15 秒后退出，也可按停止。";
            }
        }

        private void Prepare(bool one, bool isBlind)
        {
            if (!live() || !Check(one)) return;
            int n = one ? trial.SelectedIndex + 1 : 0;
            string problem = profile.StartProblem(n, isBlind);
            if (problem != null) { Warn(problem); return; }
            string msg = !one ?
                "整场将执行实际行驶" + (profile["chassis_only"].Value != 0 ? "（纯底盘巡航，跳过机械臂与舵机）" : "与抓放") +
                "。起点为 " + profile["zone"].Value + " 区，车头朝场地 +X。任务码由树莓派现场扫描。" :
                (isBlind ? "无视觉盲测将仅驱动机械臂与舵机（无需树莓派、IMU、四轮）。\n" :
                           "单件测试将操作机械臂和舵机，底盘保持静止。\n") +
                trial.Text + "\n" + TrialHint(code.Text.Trim(), n);
            if (MessageBox.Show(msg + "\n确认三轴参考点、收拢姿态、限位、线序与防坠措施。准备就绪后点击“上位机启动”。",
                "进入实车准备", MessageBoxButton.OKCancel, MessageBoxImage.Warning,
                MessageBoxResult.Cancel) != MessageBoxResult.OK || !live() || !profile.Synced) return;
            string mount = legMount.SelectedIndex>0 ? legMount.SelectedIndex+" " : "";
            Send(!one ? "race ready " + mount + profile.Hash :
                 (isBlind ? "race blind " : "race trial ") + n + " " + code.Text.Trim() + " " + profile.Hash);
        }

        internal static string TrialHint(string task, int n)
        {
            string[] g = task.Split('+');
            int b = (n-1)/12, i = (n-1)%3, stage = (n-1)%12/3;
            char color = g[b*2][i];
            string part = ColorName(color.ToString()) + "色物料";
            string pocket = "车槽 " + (i+1);
            string process = "加工位 " + g[b*2+1][i];
            string store = "暂存位 " + g[1][g[0].IndexOf(color)];
            if (stage == 0) return part + "  转盘 → " + pocket;
            if (stage == 1) return part + "  " + pocket + " → " + process;
            if (stage == 2) return part + "  " + process + " → " + pocket;
            return part + "  " + pocket + " → " + store + (b == 1 ? "（先放同色下层）" : "（空环）");
        }

        private bool CanStartRemote()
        {
            return live() && hostArmed && !remoteRunning && ticket!=0 && clock()-lastChassis<750 &&
                   (armedChassis ? profile.BenchSynced : profile.Synced) && profile.Hash==armedHash;
        }

        private bool RemoteCommand(string line)
        {
            SendingRemote=true;
            try { return Send(line); }
            finally { SendingRemote=false; }
        }

        private void StartRemote()
        {
            if (!CanStartRemote()) { Warn("请等待本轮就绪回包，核对启停区与参数。"); return; }
            if (expectSurvey) {
                uint approved=ticket;
                if (MessageBox.Show("请目视确认雷达已完全收回、车身自扫图后未移动、障碍物未变化。确认后立即按本轮静态地图行驶，无实时避障。",
                    "启动带柱巡航",MessageBoxButton.OKCancel,MessageBoxImage.Warning,MessageBoxResult.Cancel)!=MessageBoxResult.OK ||
                    approved!=ticket || !expectSurvey || !CanStartRemote()) return;
            }
            if (!RemoteCommand("race go "+armedHash+" "+ticket)) { Warn("发车指令未发出。"); return; }
            remoteRunning=true;
            go.IsEnabled=false;
            lastChassis=clock();
            nextBeat=lastChassis+200;
            headline.Text="已请求启动，等待主控检查";
            detail.Text="请保持本页打开，按 Esc 或点停止。";
        }

        internal void LeaveRun()
        {
            if (remoteRunning || hostArmed || expectSurvey) Stop();
        }

        internal void Stop()
        {
            expectedLeg=null;
            expectSurvey=false; reviewTicket=0;
            remoteRunning=hostArmed=false;
            ticket=0;
            go.IsEnabled=false;
            if (live()) Send("stop");
            else {
                Reset();
                headline.Text = "电脑演练已停止";
            }
        }

        public override void Reset()
        {
            expectedLeg=null;
            expectSurvey=false; reviewTicket=0; radarTip.Text="";
            legMode.SelectedIndex=PositionModes.Kalman;
            legMount.SelectedIndex=legAdvance.SelectedIndex=0;
            controller.SelectedIndex=0;
            legResult.Text="";
            ++generation;
            Field.Clear();
            Field.Zone=profile["zone"].Value;
            RefreshField(clock());
            base.Reset();
            replay.Clear();
            loading = running = false;
            remoteRunning=hostArmed=false;
            ticket=0;
            foreach (var bar in progress) bar.Background = UI.Subtle;
            headline.Text = "等待演练";
            positionReadout.Text = "";
            detail.Text = telemetry.Text = timing.Text = "";
            EnableControls();
        }

        public override void Tick(long now)
        {
            base.Tick(now);
            if (Field.Stale(now)!=drawing.Stale) RefreshField(now);
            if (remoteRunning && now>=nextBeat) {
                nextBeat=now+200;
                if (now-lastChassis>=750 || !RemoteCommand("race beat "+ticket)) {
                    Stop();
                    Warn("实车调试通信中断，已请求停车。请确认车轮停稳。");
                }
            }
            if (hostArmed && !remoteRunning && now-lastChassis>=750) {
                ticket=0;
                detail.Text="就绪回包已过期，请检查串口。";
            }
            if (!live() && replay.Count > 0 && now >= due) {
                string line = replay.Dequeue();
                trace(line);
                Receive(new Frame(line), now);
                due = now + 100;
            }
            EnableControls();
        }

        private static string ColorName(string code)
        {
            int n;
            string[] names = {"空环", "红", "黄", "蓝", "绿", "黑", "浅蓝"};
            return int.TryParse(code, out n) && n >= 0 && n < names.Length ? names[n] : "未知";
        }

        private static string Name(string key) { return RaceMessages.Text(key); }

        private static string Place(string key)
        {
            return key.Replace("tray","车槽 ").Replace("process","加工 ").Replace("raw1","原料口")
                      .Replace("store","下层 ").Replace("stack","上层 ");
        }

        private void ShowObservation(Frame f)
        {
            string reason = f.Get("reason");
            string label;
            switch (reason) {
                case "ok": label = "此帧合格"; break;
                case "old": label = "帧号未更新"; break;
                case "stale": label = "帧过期"; break;
                case "color": label = "颜色不符"; break;
                case "slot": label = "工位不符"; break;
                case "confidence": label = "置信度低"; break;
                case "unstable": label = "目标未稳定"; break;
                case "offset": label = "偏差超限"; break;
                default: label = reason; break;
            }
            timing.Foreground = reason == "ok" ? UI.Mint : UI.Gold;
            timing.Text = "最近观测  " + Place(f.Get("place")) + "    期望 " + ColorName(f.Get("want")) +
                "    实测 " + ColorName(f.Get("got")) + " / 位 " + f.Get("slot") +
                "    偏差 (" + f.Get("dx") + ", " + f.Get("dy") + ") px    帧龄 " + f.Get("age") +
                " ms    置信度 " + f.Get("confidence") + "%    " + label + "    连续 " +
                f.Get("good") + "/" + f.Get("need");
        }

        public override void Receive(Frame f, long now)
        {
            if (Field.Receive(f,now)) RefreshField(clock());
            if (f.Type=="MOVE" && f.Word(1)=="done" && remoteRunning && armedChassis) ShowLegResult(f);
            if (remoteRunning && armedChassis && f.Type=="ERR" && f.Word(1)=="MOVE" && f.Word(2)=="stop_verify_timeout") {
                legResult.Foreground=UI.Red;
                legResult.Text="停车未确认 · 1.2 秒内未完成连续两轮零速及末位置核对，检查 "+f.Get("id")+" 号轮"+
                    (f.Get("check")=="pos" ? "位置回包" : "速度回包")+"。";
            }
            if (f.Type == "FAULT") {
                Sample(now);
                string st = f.Get("state");
                if (st == "saved") {
                    faultBar.Foreground = UI.Red;
                    faultBar.Text = "黑匣子（断电保留 #" + f.Get("seq") + "）：" + f.Get("code") + " " +
                        Name(f.Get("error")) + "   ·   阶段 " + Name(f.Get("stage")) +
                        "   ·   动作 " + Name(f.Get("action")) + "   ·   (" + f.Get("x") + ", " + f.Get("y") + ") mm" +
                        "   ·   抓 " + f.Get("pick") + " 放 " + f.Get("put") + "   容错 " + f.Get("tol") + " 次";
                } else if (st == "cleared") {
                    faultBar.Foreground = UI.Mint;
                    faultBar.Text = "黑匣子：已清除历史故障记录，故障闪灯已解除。";
                } else {
                    faultBar.Foreground = UI.Muted;
                    faultBar.Text = "黑匣子：无历史故障记录。";
                }
                return;
            }
            if (f.Type == "SIGHT") { ShowObservation(f); return; }
            if (f.Type == "ERR" && f.Word(1) == "RACE") {
                if (remoteRunning) Stop();
                Warn("主控拒绝  " + Name(f.Get("reason"))); return;
            }
            if (f.Type != "RACE" || f.Get("state") == "—") return;
            Sample(now);
            string mode = f.Get("mode"), state = f.Get("state");
            if (live() && (!running || state == "armed")) timing.Text = "";
            running = state == "running" || state == "armed";
            bool fault = state == "fault";
            bool chassisRun = mode == "chassis";
            int encoderX, encoderY, imuX, imuY;
            if ((chassisRun || mode=="auto") && int.TryParse(f.Get("ex"),out encoderX) &&
                int.TryParse(f.Get("ey"),out encoderY)) {
                string imuIssue = f.Get("ixy");
                string imu = int.TryParse(f.Get("ix"),out imuX) && int.TryParse(f.Get("iy"),out imuY)
                    ? "X "+imuX+" mm    Y "+imuY+" mm"
                    : imuIssue=="off" ? "准备前选择 IMU +X 方向" :
                      imuIssue=="long" ? "已超过 30 秒单段观测上限" : InertialComparison.Status(imuIssue);
                positionReadout.Text = (fault ? "末次估算位置" : "估算位置")+
                    "    编码器 X "+encoderX+" mm    Y "+encoderY+" mm\nIMU    "+imu;
            } else {
                positionReadout.Text = "";
            }
            if (!chassisRun) legResult.Text="";
            bool usesHost = chassisRun || mode=="auto" || mode=="trial" || mode=="blind";
            armedChassis=chassisRun;
            hostArmed = usesHost && state=="armed";
            if (!usesHost || !running) { remoteRunning=false; ticket=0; expectedLeg=null; }
            if (usesHost && state=="running") lastChassis=now;
            if (hostArmed && !remoteRunning) {
                lastChassis=now;
                if ((chassisRun && (f.Get("face")!="left" || !MatchLeg(f) || f.Get("imu")!="1")) ||
                    f.Get("ready")!="1" ||
                    !uint.TryParse(f.Get("hash"),out armedHash) || !uint.TryParse(f.Get("ticket"),out ticket))
                    ticket=0;
            }
            bool mapped = chassisRun && (expectSurvey || f.Get("survey")!="—" || (Field.Pose!=null && Field.Pose.Posts.Count>0));
            reviewTicket=0;
            if (hostArmed && expectSurvey && f.Get("survey")=="review" && int.TryParse(f.Get("posts"),out reviewPosts) && MatchLeg(f) && uint.TryParse(f.Get("maprun"),out reviewRun) &&
                f.Get("hash")==profile.Hash.ToString() && profile.BenchSynced)
                uint.TryParse(f.Get("ticket"),out reviewTicket);
            if (!running) expectSurvey=false;
            string prefix = chassisRun ? (mapped?"带柱巡航":"空场底盘") : mode == "look" ? "只读观察" : mode == "dry" ? "演练" : mode == "blind" ? "无视觉单件" : mode == "trial" ? "单件" : mode == "auto" ? "实车" : "待机";
            headline.Foreground = fault ? UI.Red : UI.Mint;
            headline.Text = prefix + "    " + (fault ? (f.Get("error")=="canceled" ? "已取消，请确认车轮停稳" : "已中止  " + Name(f.Get("error"))) :
                state == "armed" ? "等待上位机启动" : state == "idle" ? "等待准备" :
                mode == "look" && state == "done" ? "已结束" : Name(f.Get("stage")));
            if (state == "armed") {
                foreach (var bar in progress) bar.Background = UI.Subtle;
                Values.Reset();
                if (chassisRun) {
                    legResult.Text="";
                    string hint = remoteRunning ? "已请求发车，等待主控检查" :
                        f.Get("ticket")=="—" ? "请更新主控固件，当前版本不支持上位机启动" :
                        f.Get("face")!="left" ? "请更新主控固件，当前版本不支持左侧对站" :
                        f.Get("setup")=="—" ? "请更新主控固件，当前版本不支持切换控制方式" :
                        !MatchLeg(f) ? "起点、控制方式、定位或限速不匹配，请停止后重新准备" :
                        f.Get("imu")!="1" ? "等待 IMU 在线" :
                        f.Get("xy")!="—" && f.Get("xy")!="off" && f.Get("xy")!="ready" ? InertialComparison.Status(f.Get("xy")) :
                        f.Get("ready")!="1" ? "等待主控就绪" :
                        CanStartRemote() ? "IMU 在线，清空车道后点“上位机启动”" : "请停止并重新同步参数";
                    if (mapped) {
                        radarTip.Text=!expectSurvey ? "请停止并重新准备" :
                            f.Get("survey")=="scan" ? "正在扫柱和预检全程" :
                            f.Get("survey")=="review" ? "已收到 "+f.Get("posts")+" 根柱，逐一核图后收回" :
                            f.Get("survey")=="stowing" ? "正在收回，请目视确认" : "目视确认收回后再启动";
                        detail.Text="启停区 "+f.Get("zone")+"    "+(f.Get("survey")=="check" ? hint : radarTip.Text);
                        telemetry.Text="本轮静态地图，90 秒内启动。无实时避障，切页取消。";
                        EnableControls();
                        return;
                    }
                    detail.Text=(expectedLeg==null ? "本轮 "+f.Get("zone")+" 区" : SegmentLabel())+"    "+hint;
                    telemetry.Text=(expectedLeg==null ? MotionLabel()+"   " : "")+"原料 →，粗加工 ←，暂存 ↑。无避障，切页或断联会请求停车。";
                    EnableControls();
                    return;
                }
                string devices = mode == "blind" ? "无视觉单件" : "树莓派 " + (f.Get("pi") == "1" ? "在线" : "等待") +
                    "      IMU " + (f.Get("imu") == "1" ? "在线" : "等待") +
                    "      显示 " + (f.Get("screen") == "ok" ? "读回通过" : f.Get("screen") == "pi" ? "树莓派" : f.Get("screen") == "warn" ? "容错放行" : "等待");
                detail.Text = (mode == "auto" ? "本轮 " + f.Get("zone") + " 区    " : "") + devices +
                    "      " + (CanStartRemote() ? "就绪，可点“上位机启动”" :
                    f.Get("ticket")=="—" ? "请更新主控固件以支持上位机启动" : "等待主控就绪和档案同步");
                telemetry.Text = "保持本页和串口连接。按 Esc 或点停止可中止。";
                EnableControls();
                return;
            }
            if (chassisRun) {
                Values.Reset();
                Values[0] = f.Get("batch");
                Values[3] = Frame.RunTime(f.Get("ms"));
                int px,py,gx,gy;
                if (int.TryParse(f.Get("px"),out px) && int.TryParse(f.Get("py"),out py) &&
                    int.TryParse(f.Get("gx"),out gx) && int.TryParse(f.Get("gy"),out gy)) {
                    int modeIndex=Array.FindIndex(PositionModes.WireModes,id=>id.ToString()==f.Get("src"));
                    string source=PositionModes.Label(modeIndex<0 ? "" : PositionModes.Codes[modeIndex]);
                    positionReadout.Text += "\n"+(f.Get("ctl")=="pose"?"坐标闭环":"原定距")+" · "+source+
                        "    位置 ("+px+", "+py+")    目标 ("+gx+", "+gy+")    误差 ΔX "+(gx-px)+" / ΔY "+(gy-py)+" mm";
                }
                detail.Text = f.Get("x")=="—" ? "" : "最近完成路径点  (" + f.Get("x") + ", " + f.Get("y") + ") mm";
                int head, target;
                if (int.TryParse(f.Get("head10"),out head) && int.TryParse(f.Get("aimdeg"),out target)) {
                    bool turning = running && f.Get("action")=="turn";
                    string left = target==180 ? "↓ −Y" : target==90 ? "← −X" : "↑ +Y";
                    detail.Text += "    车头 "+(head/10.0).ToString("0.0")+"°"+
                        (turning ? "  转向中，目标 " : "  目标 ")+target+"°    目标车左 "+left;
                }
                telemetry.Text = (mapped?"按本轮柱位绕行，无实时障碍检测。":"空场模式，无实时障碍检测。") + (fault ? (f.Get("err_code")=="—" ? "" : "  故障 " + f.Get("err_code")) :
                    running ? "  保持本页打开，按 Esc 或点停止。" : "");
                EnableControls();
                return;
            }
            int pick, put;
            if (!int.TryParse(f.Get("pick"), out pick) || !int.TryParse(f.Get("put"), out put)) {
                Values.Reset(); detail.Text = telemetry.Text = ""; EnableControls(); return;
            }
            Values[0] = f.Get("batch") + " / " + (f.Get("item") == "0" ? "—" : f.Get("item"));
            Values[1] = pick + (mode == "trial" ? "" : " / 12");
            Values[2] = put + (mode == "trial" ? "" : " / 12");
            // 电脑按行程及各项等待显示累计估计。板端空跑没有物理时间模型。
            int total, limit;
            if (mode == "dry" && int.TryParse(f.Get("estimate"), out total)) {
                Values[3] = "估 " + f.Scaled("estimate", 1000, " s");
                if (int.TryParse(f.Get("limit"), out limit) && total >= limit) {
                    headline.Foreground = UI.Red;
                    headline.Text = "演练    流程完成，预计超时";
                }
            } else if (mode == "dry" && f.Get("budget_ms") != "—") {
                Values[3] = "估 " + f.Scaled("budget_ms", 1000, " s");
            } else if (mode == "dry") {
                Values[3] = "虚拟 " + f.Scaled("ms", 1000, " s");
            } else Values[3] = Frame.RunTime(f.Get("ms"));
            detail.Text = (f.Get("color") == "0" ? "" : ColorName(f.Get("color")) + "色    " +
                Place(f.Get("from")) + " → " + Place(f.Get("to")) + "    ·    ") +
                Name(f.Get("action")) + "    ·    任务码 " + f.Get("code");
            if (mode == "look") {
                Values[1] = Values[2] = "—";
                if (!running && !fault) Note.Text = "观察已结束，保留最后一次检测结果。未执行抓放。";
            }
            telemetry.Text = mode == "look" ? "只读视觉，不控制执行器。图像向右为 X 正，向下为 Y 正。" :
                mode == "blind" ? "无视觉单件盲测，仅驱动机械臂与舵机。" :
                mode == "trial" ? "单件测试不行驶，计数只含本次测试。" :
                "最近路径点  (" + f.Get("x") + ", " + f.Get("y") + ") mm      障碍 " + f.Get("posts") +
                (f.Get("tol") != "—" && f.Get("tol") != "0" ? "      容错 " + f.Get("tol") + " (" + Name(f.Get("warn")) + ")" : "") +
                (fault ? "      故障 " + f.Get("err_code") + " " + f.Get("error") : "");
            for (int i = 0; i < progress.Length; ++i) {
                int completed = pick + put;
                progress[i].Background = mode == "trial" || mode == "look" ? UI.Subtle :
                    i < completed / 3 ? UI.Color("#176455") : i == completed / 3 ?
                    (fault ? UI.Color("#733A48") : UI.Color("#27527B")) : UI.Subtle;
            }
            EnableControls();
        }
    }
}
