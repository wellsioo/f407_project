using System;
using System.Globalization;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;

namespace Gongxun.Host
{
    // 临时 A/B 点归主控管理。比赛点位只读回电脑草稿，采集本身不会下发运动。
    internal sealed class ArmPage : Module
    {
        public override string Group { get { return "运动调试"; } }

        private readonly Func<bool> live;
        private readonly ComboBox axis = UI.Select(136, "5    底座回转", "6    垂直升降", "7    前后伸缩");
        private readonly TextBox pulses = UI.Entry("32", 66), rpm = UI.Entry("10", 56);
        private readonly TextBox target = UI.Entry("", 80);
        private readonly WrapPanel teaching = new WrapPanel { Margin = new Thickness(0,0,0,10) };
        private readonly StackPanel steps, speeds;
        private RaceProfile profile;
        private bool Transferring { get { return profile != null && profile.Busy; } }
        private readonly CheckBox unlock = new CheckBox { Content="已核对行程，允许本轴运动" };
        private readonly TextBlock info = UI.Text("", 13, UI.Muted);
        private readonly TextBlock points = UI.Text("", 13, UI.Accent);
        private readonly TextBlock motionDetails = UI.Text("", 13, UI.Muted);
        private readonly Button read, zero, a, b, clear, minus, plus, runMinus, runPlus, goZero, goA, goB;
        private readonly Button fold, moveTarget;
        private readonly CheckBox station = new CheckBox { Content="空爪在车外，已核对下方净空和防坠支撑" };
        private readonly Button teachDown;
        private Button held;
        private string pending;
        private bool ready, referenced, markedA, markedB, stoppingRun, postStopRead;
        private int? currentPosition, requestedPosition, pointA, pointB;
        private long started, feedback, nextKeep, autoReadAt;
        private int stopReadRetries;
        internal string Id { get { return (axis.SelectedIndex + 5).ToString(CultureInfo.InvariantCulture); } }
        internal string BeginProblem { get; private set; }
        public bool Moving { get { return pending=="teach" || pending=="jog" || pending=="goto" || pending=="run" ||
            pending=="fold" || pending=="target"; } }

        public ArmPage(Func<string,bool> send, Func<bool> live)
            : base(send, "机械臂调试", "\uE7C2", 485,
                "手动调试。先读取当前轴，确认驱动器就绪。升降轴须做好防坠支撑。")
        {
            this.live = live;
            read = Action("读取状态", "read");
            var stop = UI.Button("停止   Esc", delegate { RequestStop(); });
            stop.Background = UI.Color("#602C37");
            stop.BorderBrush = UI.Color("#B95662");
            stop.Foreground = UI.Color("#FFE2DD");
            stop.FontWeight = FontWeights.SemiBold;
            stop.Margin = new Thickness(20,0,0,0);
            unlock.Margin = new Thickness(8,0,0,0);
            Add(axis, read, unlock, stop);
            Cards("电机位置 / 编码器计数", "实际转速 / RPM", "相对参考点 / 脉冲");
            Row(info);

            pulses.ToolTip = "每次 1–256 脉冲，先用小步核对方向";
            rpm.ToolTip = "点动和返回示教点、收车姿态的电机限速，5–30 RPM";
            minus = UI.Button("−  CCW", ()=>Move("jog","-"));
            plus = UI.Button("+  CW", ()=>Move("jog","+"));
            steps = Presets(pulses, 1, 8, 32, 128, 256);
            speeds = Presets(rpm, 5, 10, 20, 30);
            Row(UI.Row(UI.Label("点动脉冲"), pulses, steps), UI.Row(UI.Label("限速 RPM"), rpm, speeds));
            runMinus = HoldButton("按住 − CCW", "-");
            runPlus = HoldButton("按住 + CW", "+");
            Row(UI.Label("单步"), minus, plus, UI.Label("连续"), runMinus, runPlus,
                UI.Label("松手即停并刷新位置"));
            teachDown=UI.Button("粗加工示教 · 下探一步", delegate {
                if (!InRange(pulses.Text,128)) { Status("先选 1–128 脉冲，示教固定 5 RPM。",true); return; }
                string sign=profile["lift_sign"].Value>0 ? "-" : "+";
                Send("arm 6 teach "+sign+pulses.Text+" 5");
            });
            Row(station,teachDown);
            target.Tag = "armTarget";
            target.ToolTip = "以本轴的参考点为 0，使用当前限速";
            moveTarget = UI.Button("移到目标", ()=>Move("target",target.Text.Trim()));
            Row(UI.Label("相对参考点目标"), target, UI.Label("脉冲"), moveTarget);
            motionDetails.TextWrapping = TextWrapping.Wrap;
            motionDetails.Margin = new Thickness(0,0,0,10);
            View.Children.Add(motionDetails);

            zero = Action("设参考点", "zero");
            a = Action("记 A", "mark a");
            b = Action("记 B", "mark b");
            clear = Action("清除本轴", "clear");
            goZero = UI.Button("回参考点", ()=>Move("goto","0"));
            goA = UI.Button("到 A", ()=>Move("goto","a"));
            goB = UI.Button("到 B", ()=>Move("goto","b"));
            fold = UI.Button("一键回收车姿态", RequestFold, true);
            fold.ToolTip = "使用已下发的收车点和当前限速，依次升降、缩臂、回转";
            Row(zero, a, b, clear, goZero, goA, goB, fold);
            Row(points);
            View.Children.Add(teaching);
            Footer();
            axis.SelectionChanged += delegate { Leave(); target.Clear(); };
            target.TextChanged += delegate { if (!Moving) requestedPosition=null; PaintMotionDetails(); };
            station.Checked += delegate { Update(); };
            station.Unchecked += delegate { if (pending=="teach") RequestStop(); else Update(); };
            unlock.Checked += delegate { Update(); };
            unlock.Unchecked += delegate { station.IsChecked=false; if (Moving) RequestStop(); else Update(); };
            Reset();
        }

        private static StackPanel Presets(TextBox editor, params int[] values)
        {
            var panel = UI.Row();
            foreach (int number in values) {
                string value = number.ToString(CultureInfo.InvariantCulture);
                var button = UI.Button(value, () => editor.Text = value);
                button.Padding = new Thickness(7, 3, 7, 3);
                button.Margin = new Thickness(0, 0, 5, 0);
                button.ToolTip = "只修改输入框，不启动运动";
                panel.Children.Add(button);
            }
            return panel;
        }

        internal void BindTeaching(RaceProfile profile, RaceSync sync)
        {
            this.profile = profile;
            string[] names = new string[13];
            for (int i = 0; i < names.Length; ++i)
                names[i] = profile["pose[" + i + "].rotate"].Label.Split('·')[0].Trim();
            var pose = UI.Select(123, names);
            teaching.Children.Add(CaptureButton("当前位置填下限", () => sync.CaptureLimit(axis.SelectedIndex, false)));
            teaching.Children.Add(CaptureButton("当前位置填上限", () => sync.CaptureLimit(axis.SelectedIndex, true)));
            teaching.Children.Add(CaptureButton("记录收车姿态", sync.CaptureFolded));
            teaching.Children.Add(pose);
            teaching.Children.Add(CaptureButton("读取三轴填入该点", () => sync.Capture(pose.SelectedIndex)));
            teaching.ToolTip = "先读状态并设好参考点，停稳后采集。限位取当前轴，收车与抓放点取三轴。只更新电脑草稿。";
            sync.Updated += Update;
            Update();
        }

        private Button CaptureButton(string text, System.Action capture)
        {
            return UI.Button(text, delegate {
                if (!teaching.IsEnabled || Transferring || pending != null || held != null || !live()) return;
                capture();
            });
        }

        internal void TeachingResult(string text, bool error)
        {
            if (error && !Moving) unlock.IsChecked = false;
            Status(text, error);
            Update();
        }

        private void Row(params UIElement[] items)
        {
            var row = new WrapPanel { Margin = new Thickness(0,0,0,11) };
            foreach (var item in items) row.Children.Add(item);
            View.Children.Add(row);
        }

        private Button Action(string label, string verb)
        {
            return UI.Button(label, ()=>Send("arm "+Id+" "+verb));
        }

        private Button HoldButton(string label, string sign)
        {
            var button = UI.Button(label, delegate {});
            button.Focusable = false;
            button.ToolTip = "按住以左侧限速 RPM 连续运行，松手立即停止并刷新位置";
            button.PreviewMouseLeftButtonDown += delegate(object sender, MouseButtonEventArgs args) {
                args.Handled = true;
                if (Transferring || held != null || pending != null || !ready || unlock.IsChecked != true || !live()) return;
                if (!InRange(rpm.Text, 30, 5)) {
                    Status("请输入整数限速，范围 5–30 RPM。", true);
                    return;
                }
                if (!button.CaptureMouse()) return;
                held = button;
                if (!Send("arm " + Id + " run " + sign + " " + rpm.Text)) {
                    ReleaseHeld();
                    Update();
                }
            };
            button.PreviewMouseLeftButtonUp += delegate(object sender, MouseButtonEventArgs args) {
                if (held != button) return;
                args.Handled = true;
                ReleaseRun();
            };
            button.LostMouseCapture += delegate { if (held == button) ReleaseRun(); };
            return button;
        }

        private void ReleaseHeld()
        {
            Button button = held;
            held = null;
            if (button != null && button.IsMouseCaptured) button.ReleaseMouseCapture();
        }

        private void ReleaseRun()
        {
            ReleaseHeld();
            if (!live()) { Reset(); return; }
            stoppingRun = true;
            postStopRead = false;
            pending = "stopping";
            feedback = -1;
            autoReadAt = -1;
            stopReadRetries = 0;
            Status("正在停止并刷新位置…");
            Update();
            if (!Send("stop")) {
                stoppingRun = false;
                Reset();
                Status("停止指令发送失败。请立即检查机构与通信。", true);
            }
        }

        private void Update()
        {
            bool idle = pending==null && !Transferring;
            bool canMove = idle && ready && unlock.IsChecked==true && live();
            axis.IsEnabled = !Transferring;
            station.Visibility=teachDown.Visibility=Id=="6" ? Visibility.Visible : Visibility.Collapsed;
            station.IsEnabled=canMove && referenced && profile!=null && profile.BenchSynced && Id=="6";
            teachDown.IsEnabled=station.IsEnabled && station.IsChecked==true;
            ToolTipService.SetShowOnDisabled(teachDown,true);
            teachDown.ToolTip=teachDown.IsEnabled ? "5 RPM 单步下探，车槽扇区、未伸臂或超过全局限位时禁止下探。" :
                "先应用示教参数、读取 6 轴并核对参考点和净空，再勾选本轴和空爪确认。";
            teaching.IsEnabled = idle && held==null && ready && referenced && live();
            read.IsEnabled = idle;
            unlock.IsEnabled = !Transferring && ready && live();
            pulses.IsEnabled = rpm.IsEnabled = steps.IsEnabled = speeds.IsEnabled = idle;
            minus.IsEnabled = plus.IsEnabled = canMove;
            runMinus.IsEnabled = canMove || held == runMinus;
            runPlus.IsEnabled = canMove || held == runPlus;
            zero.IsEnabled = idle && ready && live();
            clear.IsEnabled = idle && referenced && live();
            a.IsEnabled = b.IsEnabled = zero.IsEnabled && referenced;
            goZero.IsEnabled = canMove && referenced;
            goA.IsEnabled = goZero.IsEnabled && markedA;
            goB.IsEnabled = goZero.IsEnabled && markedB;
            fold.IsEnabled = idle && held==null && profile!=null && live();
            target.IsEnabled = idle;
            moveTarget.IsEnabled = canMove && referenced;
            string busyReason = Transferring ? "请等待当前参数操作结束。" :
                pending != null ? "请等待当前机械臂操作完成或超时。" : null;
            string liveReason = live() ? null : "请连接实车。";
            string readyReason = busyReason ?? liveReason ??
                (!ready ? "请先读取本轴状态并确认驱动器就绪。" : null);
            string referenceReason = referenced ? null : "请先设置本轴参考点。";
            string moveReason = readyReason ?? (unlock.IsChecked != true ? "请核对行程并勾选允许本轴运动。" : null);
            UI.DisabledReason(read, busyReason);
            UI.DisabledReason(zero, readyReason);
            UI.DisabledReason(clear, busyReason ?? liveReason ?? referenceReason);
            UI.DisabledReason(a, readyReason ?? referenceReason);
            UI.DisabledReason(b, readyReason ?? referenceReason);
            UI.DisabledReason(minus, moveReason);
            UI.DisabledReason(plus, moveReason);
            UI.DisabledReason(runMinus, moveReason);
            UI.DisabledReason(runPlus, moveReason);
            UI.DisabledReason(goZero, moveReason ?? referenceReason);
            UI.DisabledReason(goA, moveReason ?? referenceReason ?? "请先记录本轴 A 点。");
            UI.DisabledReason(goB, moveReason ?? referenceReason ?? "请先记录本轴 B 点。");
            UI.DisabledReason(moveTarget, moveReason ?? referenceReason);
            UI.DisabledReason(fold, busyReason ?? liveReason ??
                (held != null ? "请松开连续运动按钮。" : "请先载入标定参数。"));
            foreach (var button in steps.Children.OfType<Button>().Concat(speeds.Children.OfType<Button>()))
                UI.DisabledReason(button, busyReason);
            foreach (var button in teaching.Children.OfType<Button>())
                UI.DisabledReason(button, readyReason ?? referenceReason ?? "请停止连续运动并确认已停稳。");
            PaintMotionDetails();
        }

        private string AxisBounds()
        {
            if (profile==null || !profile.BenchSynced || axis.SelectedIndex<0) return null;
            string key = "axis["+axis.SelectedIndex+"]";
            return profile[key+".min"].Value+" 到 "+profile[key+".max"].Value;
        }

        private static string Pulses(int? position)
        {
            return position.HasValue ? position.Value.ToString(CultureInfo.InvariantCulture) : "—";
        }

        private void PaintMotionDetails()
        {
            int goal;
            int? shownTarget = requestedPosition;
            if (!Moving && !shownTarget.HasValue && ParsePosition(target.Text.Trim(),out goal)) shownTarget=goal;
            string bounds=AxisBounds();
            motionDetails.Text="当前位置 "+Pulses(currentPosition)+"   ·   目标 "+Pulses(shownTarget)+" 脉冲   ·   "+
                (bounds==null ? "限位未同步，请临时应用示教参数。无表仅能 ≤32 脉冲找零" : "已同步软限位 "+bounds+" 脉冲")+
                "。低位回转和伸缩只允许 ≤32 脉冲点动，主控限速 5 RPM。"+
                (Id=="5" ? "回转点动 ≤32 脉冲时，最高 10 RPM。" : "")+
                (Id=="6" ? "粗加工示教仅限车外伸臂，1–128 脉冲，固定 5 RPM。每步重新核对净空。" : "");
        }

        private string TargetProblem(string input)
        {
            int goal;
            if (!ParsePosition(input,out goal)) return "目标应填相对参考点的整数脉冲。";
            if (!referenced) return "请先设置本轴参考点。";
            string bounds=AxisBounds();
            if (bounds==null) return "请先临时应用示教参数，再移动到目标脉冲。";
            string key="axis["+axis.SelectedIndex+"]";
            if (goal<profile[key+".min"].Value || goal>profile[key+".max"].Value)
                return "目标 "+goal+" 超出本轴软限位 "+bounds+" 脉冲。";
            return null;
        }

        private static bool InRange(string text, int max, int min=1)
        {
            int value;
            return int.TryParse(text, NumberStyles.None, CultureInfo.InvariantCulture, out value)
                && value>=min && value<=max;
        }

        private void Move(string verb, string target)
        {
            if (!InRange(rpm.Text,30,5) || (verb=="jog" && !InRange(pulses.Text,256))) {
                Status("请输入整数。点动范围 1–256 脉冲，限速 5–30 RPM。", true);
                return;
            }
            if (verb=="jog") target += pulses.Text;
            Send("arm "+Id+" "+verb+" "+target+" "+rpm.Text);
        }

        private void RequestFold()
        {
            if (profile==null) return;
            Send("fold "+profile.Hash.ToString(CultureInfo.InvariantCulture)+" "+rpm.Text);
        }

        internal string FoldProblem(Frame command)
        {
            if (!live() || pending!=null || Transferring || held!=null) return "请连接实车并等机械臂空闲。";
            if (profile==null || !profile.BenchSynced)
                return "请先在参数与示教页临时应用示教参数或整表。";
            if (command.Words.Length!=3 || command.Word(1)!=profile.Hash.ToString(CultureInfo.InvariantCulture) ||
                !InRange(command.Word(2),30,5)) return "请核对档案和限速，收车速度范围为 5–30 RPM。";
            return null;
        }

        internal string FoldConfirmation(Frame command)
        {
            return "请确认底盘已停稳，三轴参考点与本次上电位置对应，升降有防坠支撑，收车路径无干涉。\n\n"+
                   "6 号到安全高度 "+profile["safe_lift"].Value+" → 7 号到收车伸缩位置 "+
                   profile["folded_reach"].Value+" → 5 号到收车角度 "+profile["folded_rotate"].Value+
                   "（脉冲）\n限速 "+command.Word(2)+" RPM。运行中按 Esc 可停止。";
        }

        internal void BeginFold(long now)
        {
            Reset();
            pending = "fold";
            started = feedback = now;
            nextKeep = now+100;
            Status("正在预检三轴参考点、驱动器和软限位。");
            Update();
        }

        // Shared by page buttons and terminal input. Never turn a received
        // moving frame into a new action or start sending keeps for it.
        internal bool Begin(Frame command, long now)
        {
            BeginProblem = null;
            string verb = command.Word(2), arg = command.Word(3);
            if (Transferring || pending!=null || command.Word(1)!=Id || (verb!="read" && !live())) return false;
            bool valid;
            switch (verb)
            {
                case "read": valid = command.Words.Length==3; break;
                case "zero": valid = command.Words.Length==3 && zero.IsEnabled; break;
                case "clear": valid = command.Words.Length==3 && clear.IsEnabled; break;
                case "mark": valid = command.Words.Length==4 && a.IsEnabled && (arg=="a" || arg=="b"); break;
                case "run":
                    valid = command.Words.Length==5 && ready && unlock.IsChecked==true && live()
                         && InRange(command.Word(4),30,5) && (arg=="+" || arg=="-");
                    break;
                case "teach":
                    valid = command.Words.Length==5 && teachDown.IsEnabled && command.Word(4)=="5" &&
                        arg.Length>=2 && arg[0]==(profile["lift_sign"].Value>0 ? '-' : '+') && InRange(arg.Substring(1),128);
                    break;
                case "jog":
                    valid = command.Words.Length==5 && plus.IsEnabled && InRange(command.Word(4),30,5)
                         && arg.Length>=2 && (arg[0]=='+' || arg[0]=='-') && InRange(arg.Substring(1),256);
                    break;
                case "goto":
                    valid = command.Words.Length==5 && InRange(command.Word(4),30,5)
                         && ((arg=="0" && goZero.IsEnabled) || (arg=="a" && goA.IsEnabled) || (arg=="b" && goB.IsEnabled));
                    break;
                case "target":
                    BeginProblem = TargetProblem(arg);
                    valid = command.Words.Length==5 && InRange(command.Word(4),30,5)
                         && moveTarget.IsEnabled && BeginProblem==null;
                    if (!valid && BeginProblem==null && !InRange(command.Word(4),30,5))
                        BeginProblem = "限速请填 5–30 RPM。";
                    break;
                default: valid = false; break;
            }
            if (!valid) return false;
            if (verb=="zero" || verb=="clear") unlock.IsChecked = false;
            int amount;
            if (verb=="target" && ParsePosition(arg,out amount)) requestedPosition=amount;
            else if ((verb=="jog" || verb=="teach") && ParsePosition(arg,out amount)) requestedPosition=currentPosition+amount;
            else if (verb=="goto") requestedPosition=arg=="0" ? (int?)0 : arg=="a" ? pointA : pointB;
            else if (verb=="run") requestedPosition=null;
            pending = verb;
            started = feedback = now;
            nextKeep = now+100;
            Status(verb=="run" ? "已请求连续移动（松手即停，按 Esc 可中止）。" :
                   Moving ? "已请求单轴运动，等待主控预检。按 Esc 可中止。" : "等待主控回包。");
            Update();
            return true;
        }

        private void Status(string text, bool error=false)
        {
            Note.Text = text;
            Note.Foreground = error ? UI.Red : UI.Mint;
        }

        public override void Reset()
        {
            ReleaseHeld();
            pending = null;
            ready = referenced = markedA = markedB = stoppingRun = postStopRead = false;
            currentPosition = requestedPosition = pointA = pointB = null;
            autoReadAt = -1;
            stopReadRetries = 0;
            station.IsChecked=false;
            unlock.IsChecked = false;
            base.Reset();
            Note.Foreground = UI.Muted;
            info.Text = "等待读取细分、每圈脉冲数及电机状态";
            info.ToolTip = null;
            info.Foreground = UI.Muted;
            TeachPoints("—", "—");
            Update();
        }

        private void TeachPoints(string first, string second)
        {
            points.Text = "A   "+first+"       B   "+second+"    脉冲      ·      A/B 为临时点。下方采集写入电脑草稿，需另行保存。";
        }

        public void Leave()
        {
            stoppingRun = false;
            postStopRead = false;
            if (Moving) RequestStop();
            Reset();
        }

        internal void RequestStop()
        {
            ReleaseHeld();
            stoppingRun = false;
            postStopRead = false;
            if (!live()) { Reset(); return; }
            if (!Send("stop")) {
                Reset();
                Status("停止指令发送失败。请立即检查机构与通信。",true);
            }
        }

        internal void Disarm()
        {
            if (stoppingRun) return;
            Reset();
            Status("已请求停止。核对机构停稳后重新读取状态。");
        }

        internal void Fail(string text)
        {
            if (Moving) RequestStop();
            Reset();
            Status(text,true);
        }

        public override void Tick(long now)
        {
            base.Tick(now);
            if (pending==null) return;
            if (stoppingRun) {
                if (feedback < 0) feedback = now;
                if (autoReadAt == -1) autoReadAt = now + 220;
                else if (autoReadAt == -2) autoReadAt = now + 120;
                if (now >= autoReadAt) {
                    pending = null;
                    stoppingRun = false;
                    postStopRead = true;
                    autoReadAt = -1;
                    if (!live() || !Send("arm " + Id + " read")) {
                        postStopRead = false;
                        Reset();
                        Status("自动读取失败，请手动点击读取状态。", true);
                    }
                    return;
                }
                if (now - feedback >= 1500) {
                    stoppingRun = false;
                    Reset();
                    Status("等待停止确认超时，请确认机构停稳后重新读取状态。", true);
                }
                return;
            }
            long maxTime = pending=="target" ? 63000 :
                pending=="run" ? 60000 : pending=="fold" ? 190000 : 13000;
            if (now-feedback>=1000 || now-started>=maxTime) {
                Fail("等待反馈超时。请检查机构是否停稳，再读取状态。");
                return;
            }
            if (Moving && now>=nextKeep) {
                nextKeep = now+100;
                if (!live() || !Send("keep")) Fail("续期失败。请确认机构停稳。");
            }
        }

        private static string Reason(string code)
        {
            switch(code) {
                case "args": return "检查动作参数、脉冲数和转速";
                case "speed": return "预计单轴行程用时超限，请核对行程并选择合适的限速";
                case "profile": return "请临时应用示教参数或整表。无表时仅能用 ≤32 脉冲点动找零，限 5 RPM";
                case "busy": case "moving": return "总线忙或电机未停稳";
                case "offline": case "uart": case "tx": case "protocol": case "ack": return "检查电机地址、供电和串口回包";
                case "config": case "mode": return "核对驱动板 FWType 和已下发的 X/Emm 模式、闭环、16 细分和倍率";
                case "response": return "驱动器 Response 须为 Receive";
                case "fault": case "stalled": return "检查使能、保护状态和卡阻";
                case "brake": return "已到软限位停车缓冲区，请停稳后读回，必要时小步反向点动";
                case "range": case "limit": return "检查限位和本次行程";
                case "overshoot": return "越过目标，已请求停止。停稳后读取状态，参考点有效时可回收车姿态";
                case "collision": case "arm_collision": return RaceMessages.Text("arm_collision");
                case "low_lift": return "请先将 6 号轴抬至安全高度，或使用 5/7 号轴的小步点动（至多 32 脉冲，限 5 RPM）";
                case "reference": return "请读取并设置参与防撞判断的轴参考点，再重试";
                case "unreferenced": return "请核对本轴及相关轴的参考点";
                case "unmarked": return "请先记录该示教点";
                case "changed": return "基准或配置已改变，请重新标定";
                case "timeout": case "lease": return "动作或续期超时";
                case "reversed": return "反馈方向异常，检查机械和电机方向";
                case "canceled": return "已取消，请确认停稳";
                default: return "请检查通信记录";
            }
        }

        private static bool ParsePosition(string text, out int value)
        {
            return int.TryParse(text, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out value);
        }

        private static bool Position(string text)
        {
            int value;
            return ParsePosition(text,out value);
        }

        private string RejectedMoveDetails(Frame f)
        {
            int reported;
            int? position=ParsePosition(f.Get("rel"),out reported)?(int?)reported:currentPosition;
            int? goal=ParsePosition(f.Get("target"),out reported)?(int?)reported:requestedPosition;
            string lo=f.Get("lo"), hi=f.Get("hi");
            bool reportedBounds=Position(lo)&&Position(hi);
            string bounds=reportedBounds?lo+" 到 "+hi:AxisBounds();
            if (!position.HasValue && !goal.HasValue && bounds==null) return "";
            return "\n当前位置 "+Pulses(position)+"   ·   目标 "+Pulses(goal)+
                (reportedBounds?"   ·   本次范围 ":"   ·   软限位 ")+(bounds??"—")+"（脉冲）";
        }

        public override void Receive(Frame f, long now)
        {
            if (pending=="fold") {
                if (f.Type!="FOLD") return;
                string foldState = f.Get("state"), id = f.Get("id"), reason = f.Get("reason");
                if (foldState=="checking" || foldState=="moving") {
                    feedback = now;
                    Status(foldState=="checking" ? "正在预检轴 "+id+"。" : "正在收车，轴 "+id+"。按 Esc 可停止。");
                } else if (foldState=="done" || foldState=="canceled" || foldState=="fault" || foldState=="refused") {
                    Reset();
                    if (foldState=="done") Status("主控已确认三轴到达收车姿态。");
                    else Status((id=="0" ? "收车" : "轴 "+id)+"   "+Reason(reason)+"   ·   "+reason, foldState!="canceled");
                }
                return;
            }
            if (stoppingRun) {
                if (f.Type=="STOP") {
                    autoReadAt = autoReadAt > 0 ? Math.Min(autoReadAt, now + 120) : -2;
                    return;
                }
                if (f.Type=="ERR" && f.Word(1)=="ARM" && f.Get("id")==Id && f.Get("reason")=="canceled")
                    return;
                if (f.Type=="ARM" && f.Get("id")==Id && f.Get("state")=="done")
                    return;
            }
            if (f.Type=="ERR" && f.Word(1)=="ARM" && f.Get("id")==Id) {
                string reason = f.Get("reason");
                string details=Moving || Position(f.Get("rel")) || Position(f.Get("target")) ? RejectedMoveDetails(f) : "";
                // 只有固件明确在发运动帧前拒绝，才保留解锁。运行中故障仍按原流程停止。
                int observed;
                if (Moving && f.Get("refused")=="1" && (reason=="low_lift" || reason=="collision") &&
                    ParsePosition(f.Get("rel"),out observed)) {
                    ReleaseHeld();
                    pending=null;
                    currentPosition=observed;
                    Values[2]=f.Get("rel");
                    Update();
                    Status("未发出动作。"+Reason(reason)+details,true);
                    return;
                }
                if (reason=="brake" && pending=="run") {
                    ReleaseHeld();
                    Reset();
                    pending="stopping"; stoppingRun=true; feedback=now; autoReadAt=now+220;
                    Status("已提前刹车，等待回读。"+details,true);
                    Update();
                    return;
                }
                Fail("轴 "+Id+"   "+Reason(reason)+"   ·   "+reason+details);
                return;
            }
            if (f.Type!="ARM" || pending==null || f.Get("id")!=Id) return;
            string state = f.Get("state");
            if (Moving ? state!="moving" && state!="done" : state!=pending) return;
            if (state=="clear") {
                Reset();
                Status("本轴参考点及 A、B 已清除。请重新读取状态。");
                return;
            }
            int flags, options, pulseMode, response, speed;
            if (!Position(f.Get("pos")) || !int.TryParse(f.Get("rpm"),out speed) ||
                !int.TryParse(f.Get("flags"),out flags) || flags<0 || flags>65535 ||
                !int.TryParse(f.Get("response"),out response) || response<0 || response>4 ||
                !int.TryParse(f.Get("options"),out options) || options<0 || options>65535 ||
                !int.TryParse(f.Get("pulse_mode"),out pulseMode) || pulseMode<0 || pulseMode>5 ||
                !InRange(f.Get("micro"),256) || !InRange(f.Get("ppr"),102400)) {
                Fail("反馈字段不完整。请确认固件版本和串口接线。");
                return;
            }
            feedback = now;
            Sample(now);
            Values[0] = f.Get("pos");
            Values[1] = f.Get("rpm");
            int relative, mark;
            referenced = ParsePosition(f.Get("rel"),out relative);
            currentPosition = referenced ? (int?)relative : null;
            pointA = referenced && ParsePosition(f.Get("a"),out mark)?(int?)mark:null;
            pointB = referenced && ParsePosition(f.Get("b"),out mark)?(int?)mark:null;
            markedA = pointA.HasValue;
            markedB = pointB.HasValue;
            Values[2] = referenced ? f.Get("rel") : "未设置";
            TeachPoints(markedA ? f.Get("a") : "—", markedB ? f.Get("b") : "—");
            string error = null;
            if ((flags&0x3F8D)!=0x0301) error = "fault";
            else if ((pulseMode==4 && (flags&0x30)!=0x30) || (pulseMode==3 && (flags&0x10)==0)) error = "limit";
            else if ((options&0x84)!=4 || (profile!=null && profile.BenchSynced && ((options&2)==0)!=(profile["drive_x["+(axis.SelectedIndex+4)+"]"].Value==1))) error = "mode";
            else if (f.Get("micro")!="16" || f.Get("ppr")!=((options&1)==0 ? "3200" : "6400")) error = "config";
            else if (response!=1) error = "response";
            else if (state!="moving" && speed!=0) error = "moving";
            ready = error==null;
            info.Foreground = ready ? UI.Light : UI.Gold;
            info.Text = ((options&2)!=0 ? "Emm" : "X")+((options&4)!=0 ? " 闭环" : " 开环")+
                "    ·    "+f.Get("micro")+" 细分    ·    "+f.Get("ppr")+" 脉冲 / 圈    ·    应答 "+
                new[]{"None","Receive","Reached","Both","Other"}[response]+"    ·    P_Pul "+pulseMode+
                "    ·    0x"+flags.ToString("X4")+((flags&1)!=0 ? "  已使能" : "  未使能")+
                ((flags&2)!=0 ? "  到位标志有效" : "  未到位");
            info.ToolTip = "options="+options+"    flags="+flags+"    response="+response+"    pulse_mode="+pulseMode;
            bool wasRun = pending=="run";
            bool wasPostStop = postStopRead;
            if (wasPostStop && state=="read" && error=="moving" && stopReadRetries<3) {
                stopReadRetries++;
                pending = "stopping";
                stoppingRun = true;
                postStopRead = false;
                feedback = now;
                autoReadAt = now + 150;
                Status("电机正在减速，等待停稳…");
                Update();
                return;
            }
            if (wasPostStop) { postStopRead = false; stopReadRetries = 0; }
            if (state!="moving") {
                if (wasRun) ReleaseHeld();
                bool taught=pending=="teach";
                pending = null;
                if (taught) station.IsChecked=false;
            }
            if (!ready) {
                if (Moving) { Fail("运动中状态异常，已请求中止。"); return; }
                unlock.IsChecked = false;
                Status(Reason(error)+"，请处理后重新读取。",true);
            } else if (!live()) Status("离线演示仅模拟读取状态，实机动作与示教已锁定。");
            else if (wasPostStop && state=="read") Status("已停止并刷新位置。可直接设参考点 / 记 A / 记 B 或继续按住移动。");
            else if (state=="done") Status("主控已确认电机到位。请核对机构实际位置。");
            else if (state=="moving") Status(pending=="run" ? "正在连续移动。松手即停，按 Esc 可中止。" : "正在运动。按 Esc 或点击停止可中止。");
            else if (state=="zero") Status("本轴已设临时参考点。请从小步点动或按住慢速移动开始。");
            else if (state=="mark") Status("主控已记录当前示教点。");
            else Status("先确认行程余量和防坠支撑，再解锁点动。正负号表示电机方向。");
            Update();
        }
    }
}
