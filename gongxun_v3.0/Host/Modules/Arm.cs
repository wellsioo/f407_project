using System;
using System.Globalization;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;

namespace Gongxun.Host
{
    // Teach points live only in the F407. Keep no movement targets on the PC.
    internal sealed class ArmPage : Module
    {
        public override string Group { get { return "运动调试"; } }

        private readonly Func<bool> live;
        private readonly ComboBox axis = UI.Select(136, "5    底座回转", "6    垂直升降", "7    前后伸缩");
        private readonly TextBox pulses = UI.Entry("32", 66), rpm = UI.Entry("10", 56);
        private readonly CheckBox unlock = new CheckBox { Content="已核对行程，允许本轴运动" };
        private readonly TextBlock info = UI.Text("", 13, UI.Muted);
        private readonly TextBlock points = UI.Text("", 13, UI.Accent);
        private readonly Button read, zero, a, b, clear, minus, plus, runMinus, runPlus, goZero, goA, goB;
        private Button held;
        private string pending;
        private bool ready, referenced, markedA, markedB, stoppingRun, postStopRead;
        private long started, feedback, nextKeep, autoReadAt;
        private int stopReadRetries;
        internal string Id { get { return (axis.SelectedIndex + 5).ToString(CultureInfo.InvariantCulture); } }
        public bool Moving { get { return pending=="jog" || pending=="goto" || pending=="run"; } }

        public ArmPage(Func<string,bool> send, Func<bool> live)
            : base(send, "机械臂调试", "\uE7C2", 363, "先读取当前轴，确认驱动器就绪。升降轴须做好防坠支撑。")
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
            rpm.ToolTip = "点动和返回示教点的电机限速，5–30 RPM";
            minus = UI.Button("−  CCW", ()=>Move("jog","-"));
            plus = UI.Button("+  CW", ()=>Move("jog","+"));
            Row(UI.Label("点动脉冲"), pulses, UI.Label("限速 RPM"), rpm, minus, plus,
                UI.Label("每次一段，机构方向待实测"));
            runMinus = HoldButton("按住 − CCW", "-");
            runPlus = HoldButton("按住 + CW", "+");
            Row(UI.Label("连续按住"), runMinus, runPlus,
                UI.Label("按住运行，松手即停并刷新位置（设参考点后仍可用）"));

            zero = Action("设参考点", "zero");
            a = Action("记 A", "mark a");
            b = Action("记 B", "mark b");
            clear = Action("清除本轴", "clear");
            goZero = UI.Button("回参考点", ()=>Move("goto","0"));
            goA = UI.Button("到 A", ()=>Move("goto","a"));
            goB = UI.Button("到 B", ()=>Move("goto","b"));
            Row(zero, a, b, clear, goZero, goA, goB);
            Row(points);
            Footer();
            axis.SelectionChanged += delegate { Leave(); };
            unlock.Checked += delegate { Update(); };
            unlock.Unchecked += delegate { if (Moving) RequestStop(); else Update(); };
            Reset();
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
                if (held != null || pending != null || !ready || unlock.IsChecked != true || !live()) return;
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
            bool idle = pending==null;
            bool canMove = idle && ready && unlock.IsChecked==true && live();
            read.IsEnabled = idle;
            unlock.IsEnabled = ready && live();
            pulses.IsEnabled = rpm.IsEnabled = idle;
            minus.IsEnabled = plus.IsEnabled = canMove;
            runMinus.IsEnabled = canMove || held == runMinus;
            runPlus.IsEnabled = canMove || held == runPlus;
            zero.IsEnabled = idle && ready && live();
            clear.IsEnabled = idle && referenced && live();
            a.IsEnabled = b.IsEnabled = zero.IsEnabled && referenced;
            goZero.IsEnabled = canMove && referenced;
            goA.IsEnabled = goZero.IsEnabled && markedA;
            goB.IsEnabled = goZero.IsEnabled && markedB;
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

        // Shared by page buttons and terminal input. Never turn a received
        // moving frame into a new action or start sending keeps for it.
        internal bool Begin(Frame command, long now)
        {
            string verb = command.Word(2), arg = command.Word(3);
            if (pending!=null || command.Word(1)!=Id || (verb!="read" && !live())) return false;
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
                case "jog":
                    valid = command.Words.Length==5 && plus.IsEnabled && InRange(command.Word(4),30,5)
                         && arg.Length>=2 && (arg[0]=='+' || arg[0]=='-') && InRange(arg.Substring(1),256);
                    break;
                case "goto":
                    valid = command.Words.Length==5 && InRange(command.Word(4),30,5)
                         && ((arg=="0" && goZero.IsEnabled) || (arg=="a" && goA.IsEnabled) || (arg=="b" && goB.IsEnabled));
                    break;
                default: valid = false; break;
            }
            if (!valid) return false;
            if (verb=="zero" || verb=="clear") unlock.IsChecked = false;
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
            autoReadAt = -1;
            stopReadRetries = 0;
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
            points.Text = "A   "+first+"       B   "+second+"    脉冲      ·      仅保存在主控 RAM，换电或重启后重新标定。";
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
            if (now-feedback>=1000 || now-started>=(pending=="run" ? 60000 : 13000)) {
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
                case "args": case "speed": return "检查动作参数、脉冲数和转速";
                case "busy": case "moving": return "总线忙或电机未停稳";
                case "offline": case "uart": case "tx": case "protocol": case "ack": return "检查电机地址、供电和串口回包";
                case "config": case "mode": return "核对 Emm 闭环、16 细分和速度倍率";
                case "response": return "驱动器 Response 须为 Receive";
                case "fault": case "stalled": return "检查使能、保护状态和卡阻";
                case "brake": return "已到软限位停车缓冲区，请停稳后读回，必要时小步反向点动";
                case "range": case "limit": return "检查限位和本次行程";
                case "unreferenced": return "请重新设置本轴参考点";
                case "unmarked": return "请先记录该示教点";
                case "changed": return "基准或配置已改变，请重新标定";
                case "timeout": case "lease": return "动作或续期超时";
                case "reversed": return "反馈方向异常，检查机械和电机方向";
                case "canceled": return "已取消，请确认停稳";
                default: return "请检查通信记录";
            }
        }

        private static bool Position(string text)
        {
            int value;
            return int.TryParse(text, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out value);
        }

        public override void Receive(Frame f, long now)
        {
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
                Fail("轴 "+Id+"   "+Reason(reason)+"   ·   "+reason);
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
            referenced = Position(f.Get("rel"));
            markedA = referenced && Position(f.Get("a"));
            markedB = referenced && Position(f.Get("b"));
            Values[2] = referenced ? f.Get("rel") : "未设置";
            TeachPoints(markedA ? f.Get("a") : "—", markedB ? f.Get("b") : "—");
            string error = null;
            if ((flags&0x3F8D)!=0x0301) error = "fault";
            else if ((pulseMode==4 && (flags&0x30)!=0x30) || (pulseMode==3 && (flags&0x10)==0)) error = "limit";
            else if ((options&0x86)!=6) error = "mode";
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
            if (wasPostStop && state=="read" && speed!=0 && error==null && stopReadRetries<3) {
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
                pending = null;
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
