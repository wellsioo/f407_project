using System;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed partial class StepperPage : Module
    {
        private static readonly string[] labels={"版本","电压","编码器","速度","位置","状态","回零标志"};
        private static readonly string[] commands={"ver","mv","enc","speed","pos","flags","homeflags"};
        private static readonly string[] codes={"1F","24","31","35","36","3A","3B"};
        private readonly CheckBox raised = new CheckBox { Content="四轮已架空，允许单轮测试" };
        private readonly ComboBox wheel = UI.Select(106, "1 左前", "2 右前", "3 左后", "4 右后");
        private readonly ComboBox pulses = UI.Select(84,"32","64","128","256");
        private int jogging;
        private readonly RaceProfile motorProfile;
        private bool queued, stopped;
        public void Disarm()
        {
            ReleaseSpin();
            spinDelta = null;
            UpdateEncoderButtons();
            if (Scanning) FinishScan("巡检已取消。未发送后续查询。");
            CancelEncoderCheck();
            raised.IsChecked = false;
            jogging = 0;
            queued = stopped = false;
        }
        public override void Reset()
        {
            Disarm();
            base.Reset();
            scanList.Visibility = Visibility.Collapsed;
            ResetEncoderResults();
        }

        public StepperPage(Func<string,bool> send, Func<bool> live, Action<int,bool> setSign,
                           RaceProfile profile, Func<long> clock)
            : base(send,"步进电机","\uE713",470,
            "先逐台读地址与配置。单轮点动只用于架空核对轮向，观察轮毂顶部，确认停稳后再记录。")
        {
            motorProfile=profile;
            var id=UI.Entry("1",54);
            var tip=UI.Text("预期模式在「参数与示教」选择。1–4 轴在「底盘与保向」，5–7 轴在「三轴软限位」。驱动板 FWType 需单独设置。",12,UI.Muted);
            tip.TextWrapping=TextWrapping.Wrap;
            View.Children.Add(tip);
            Add(UI.Label("地址"),id);
            for (int i=0;i<labels.Length;i++)
            {
                int n=i;
                Add(UI.Button(labels[n],delegate {
                    byte address;
                    if(byte.TryParse(id.Text,out address) && address>0) Send("zdt "+address+" "+commands[n]);
                    else Note.Text="地址须为 1 至 255 的整数。";
                }));
            }
            queries.Children.Add(Cmd("扫描四轮","wheels"));
            foreach (string label in new [] {"固件模式","细分与应答","综合状态","心跳保护"}) {
                string command = label == "固件模式" ? "opt" : label == "细分与应答" ? "cfg" :
                                 label == "综合状态" ? "both" : "hb";
                queries.Children.Add(UI.Button(label, delegate {
                    byte n;
                    if (byte.TryParse(id.Text,out n) && n > 0) Send("zdt " + n + " " + command);
                }));
            }
            var bar = new WrapPanel();
            scanButton = UI.Button("七轴只读巡检", () => ToggleScan(live()), true);
            bar.Children.Add(scanButton);
            bar.Children.Add(queries);
            View.Children.Add(bar);
            Cards("回包地址","功能码","原始值","最近结果");
            var controls = new WrapPanel { Margin=new Thickness(0,0,0,10) };
            wheel.SelectionChanged += delegate { Disarm(); };
            controls.Children.Add(wheel);
            controls.Children.Add(UI.Label("脉冲"));
            controls.Children.Add(pulses);
            raised.Margin = new Thickness(0,0,10,0);
            controls.Children.Add(raised);
            jogButton = UI.Button("本轮正向点动",delegate {
                if (Scanning || EncoderCheckActive) return;
                if (!live() || raised.IsChecked != true || jogging != 0) {
                    Note.Text="请连实车，架空后勾选允许。需要重试时先切换轮位。";
                    return;
                }
                int n = wheel.SelectedIndex + 1;
                if (Send("jog " + n + " + " + pulses.Text)) {
                    jogging = n;
                    queued = stopped = false;
                    raised.IsChecked = false;
                    Note.Text = "已请求 " + n + " 号正向点动。观测轮毂顶部，等待停止帧。";
                }
            });
            jogButton.ToolTip = "架空固定后勾选允许单轮测试。";
            controls.Children.Add(jogButton);
            controls.Children.Add(UI.Button("停止",delegate { Disarm(); if (live()) Send("stop"); }));
            foreach (string direction in new[] {"顶部朝前", "顶部朝后"}) {
                controls.Children.Add(UI.Button(direction, delegate {
                    if (!live() || !stopped || jogging != wheel.SelectedIndex+1) {
                        Note.Text="先在本页点动所选车轮，等待停止帧并确认停稳。";
                        return;
                    }
                    setSign(jogging-1, direction == "顶部朝前");
                    int tested = jogging;
                    Disarm();
                    if (tested < 4) wheel.SelectedIndex = tested;
                    Note.Text = "已将 " + tested + " 号轮方向写入电脑草稿。四轮完成后请在底盘页核对并应用。";
                }));
            }
            View.Children.Add(controls);
            BuildEncoderCheck(live, profile, clock);
            Footer();
            BuildScanList();
        }
        public override void Receive(Frame f,long now)
        {
            if (Spinning) { SpinReply(f,now); return; }
            if (Scanning) { ScanReply(f, now); return; }
            if (EncoderReadReply(f, now)) return;
            if (jogging > 0 && f.Type=="ERR") {
                Disarm();
                Note.Text="点动未确认，检查回包和实物后重试。";
            }
            if (jogging > 0 && f.Type=="JOG" && (f.Word(1)=="queued;" || f.Word(1)=="queued")) queued = true;
            if (queued && f.Type=="STOP" && f.Word(1)=="frames") {
                stopped = true;
                Note.Text="停车帧已发送。确认车轮确实转过并停稳，再点顶部运动方向。";
            }
            if (f.Type=="CFG") {
                Sample(now);
                Note.Text=f.Get("id")+" 号  ·  细分 "+f.Get("microsteps")+"    应答 "+f.Get("response")+"    本车预期 16 和 1";
                return;
            }
            if (f.Type=="ERR" && f.Word(1)=="ZDT")
            {
                Sample(now); Values.Reset(); Values[0]=f.Get("id"); Values[3]=f.Word(f.Words.Length-1);
                Note.Text="查询失败。检查驱动器地址、波特率、TTL 接口、尾字节和共线情况。";
            }
            if (f.Type!="ZDT") return;
            Sample(now);
            int n=Array.IndexOf(codes,f.Get("cmd"));
            Values[0]=f.Get("id"); Values[1]="0x"+f.Get("cmd"); Values[2]=f.Get("raw"); Values[3]="OK";
            Note.Text="查询成功    /    "+(n>=0?labels[n]:f.Get("cmd")=="1A"?"固件模式 "+f.Get("fw"):"原始查询")+"    ·    "+(n==1?
                f.Scaled("raw",1000," V"):n==3||n==4?(f.Get("fw")=="X"?"X 原始单位为 0.1° / 0.1 RPM":"Emm 位置每圈 65536 计数，速度为 RPM"):"显示十进制原始回包值");
        }
    }

    internal sealed class TaskPage : Module
    {
        public override string Group { get { return "比赛任务"; } }
        public TaskPage(Func<string,bool> send) : base(send,"任务与扫码","\uED14",230,
            "双摄接树莓派。U12 若接串口屏，请勿开启台架接收。校验会推算第二批同色位置，不启动搬运。")
        {
            var code=UI.Entry("156+123+516+231",170);
            var baud=UI.Select(100,"9600","115200","19200","38400","57600","4800");
            Add(UI.Label("任务码"),code,UI.Button("提交校验",()=>Send("code "+code.Text.Trim())),
                UI.Label("   U12 台架"),baud,UI.Button("开启接收",()=>Send("qr "+baud.Text)));
            Cards("第一批颜色","第一批加工 / 暂存","第二批颜色","第二批加工 → 暂存");
            Footer();
        }
        public override void Receive(Frame f,long now)
        {
            if (f.Type=="ERR" && f.Word(1)=="task")
            {
                Sample(now); Values.Reset(); Note.Text="任务码无效。检查四组三位数字、颜色集合和工位顺序。"; return;
            }
            if (f.Type=="QR") Note.Text="U12 接收已开启    ·    "+f.Get("baud")+" bps";
            if (f.Type!="TASK") return;
            string[] parts=f.Word(1).Split('+');
            if (parts.Length!=4 || f.Get("storage2")=="—") return;
            Sample(now); Values[0]=parts[0]; Values[1]=parts[1]; Values[2]=parts[2];
            Values[3]=parts[3]+" → "+f.Get("storage2");
            Note.Text="主控校验通过    ·    颜色编号    1 红    2 黄    3 蓝    4 绿    5 黑    6 浅蓝";
        }
    }

    internal sealed class ServoPage : Module
    {
        private readonly RaceProfile profile;
        private readonly ComboBox socket = UI.Select(154,"1   CN2   / PB4","2   CN13 / PB5","3   CN3   / PB6","4   U17   / PB7");
        private readonly TextBox width = UI.Entry("1500",78);
        private readonly string[] keys = { "open_us", "closed_us", "tray_us[0]", "tray_us[1]", "tray_us[2]", "scan_out_us", "scan_in_us" };
        private readonly ComboBox target = UI.Select(142, "夹爪 · 张开", "夹爪 · 夹紧", "料盘 · 槽 1", "料盘 · 槽 2",
                                                   "料盘 · 槽 3", "雷达 · 伸出", "雷达 · 收回");
        private readonly TextBlock limits = UI.Text("",12,UI.Gold);
        private readonly Func<long> clock;
        private readonly CheckBox fine = new CheckBox { Content = "本目标微调 45 秒" };
        private readonly TextBlock reminder = UI.Text("", 12, UI.Gold);
        private readonly Button capture, test;
        private int accepted, acceptedPort, requested;
        private long expires, pulseEnds, deadline;
        private bool fromButton;

        // 仅当前页面的“单路测试”可进入短时微调。终端、保持、换插座与换目标仍需重新确认。
        internal bool WantsFine { get { return fromButton && fine.IsChecked == true; } }
        internal bool CanRepeat(int port, int us)
        {
            return WantsFine && clock() < expires && accepted > 0 && clock() >= pulseEnds &&
                   port == acceptedPort && port == Port && port == socket.SelectedIndex + 1 &&
                   Math.Abs(us - accepted) <= 50 && profile.CanPulse(Role);
        }

        internal void ConfirmFine()
        {
            if (WantsFine) expires = clock() + 45000;
        }

        internal void ClearTrial()
        {
            accepted = requested = 0;
            expires = pulseEnds = deadline = 0;
            reminder.Text = "";
            if (capture != null) capture.IsEnabled = false;
            if (test != null) test.IsEnabled = true;
            if (capture != null) UI.DisabledReason(capture, "请完成当前插座和脉宽的 1 秒测试。");
            if (test != null) UI.DisabledReason(test, null);
        }

        private int Role { get { return target.SelectedIndex < 2 ? 0 : target.SelectedIndex < 5 ? 1 : 2; } }
        private string Prefix { get { return "servo[" + Role + "]."; } }
        private int Port { get { return profile[Prefix + "port"].Value; } }

        public ServoPage(Func<string,bool> send, RaceProfile profile, Func<long> clock) : base(send,"舵机测试","\uE9E9",294,
            "本车 PB4 雷达、PB5 夹爪、PB6 料盘。先核对安全脉宽。U17 预留，信号与地线顺序反向。")
        {
            this.profile = profile;
            this.clock = clock;
            test = UI.Button("单路测试 1 s", Test, true);
            capture = UI.Button("记录已测试值", Capture);
            fine.Margin = new Thickness(0,0,10,0);
            fine.Unchecked += delegate { expires = 0; };
            socket.SelectionChanged += delegate { ClearTrial(); };
            Add(UI.Label("示教目标"), target, UI.Button("载入当前值", LoadEndpoint), limits);
            target.SelectionChanged += delegate { LoadEndpoint(); };
            var tests = new WrapPanel { Margin = new Thickness(0, 0, 0, 10) };
            foreach (UIElement control in new UIElement[] { UI.Label("插座"), socket, UI.Label("脉宽 μs"), width,
                Adjust(-50), Adjust(-10), Adjust(10), Adjust(50),
                test, Cmd("停止 PWM","pwm off") })
                tests.Children.Add(control);
            View.Children.Add(tests);
            var options = UI.Row(fine, reminder);
            options.Margin = new Thickness(0,0,0,10);
            View.Children.Add(options);
            var save = UI.Row(capture, UI.Label("只写入电脑草稿，不会再次动作。"));
            save.Margin = new Thickness(0, 0, 0, 10);
            View.Children.Add(save);
            Footer();
            LoadEndpoint();
        }

        private Button Adjust(int delta)
        {
            return UI.Button((delta > 0 ? "+" : "") + delta, delegate {
                int n;
                var field = profile[keys[target.SelectedIndex]];
                if (!int.TryParse(width.Text, out n) || n < field.Min || n > field.Max ||
                    n+delta < field.Min || n+delta > field.Max) {
                    Note.Text = "请输入 " + field.Min + " 至 " + field.Max + " µs 以内的数值。";
                    return;
                }
                width.Text = (n+delta).ToString();
            });
        }

        internal void LoadEndpoint()
        {
            if (target.SelectedIndex < 0) return;
            if (Port > 0) socket.SelectedIndex = Port - 1;
            width.Text = profile[keys[target.SelectedIndex]].Value.ToString();
            limits.Text = Port == 0 ? "固定机构，输出已禁用" : "草稿插座 " + Port + "   ·   " +
                profile[Prefix+"low"].Value + " 至 " + profile[Prefix+"high"].Value + " µs";
            ClearTrial();
        }

        private void Test()
        {
            int us;
            if (requested != 0 || clock() < pulseEnds) return;
            if (profile.Busy || Port <= 0 || Port != socket.SelectedIndex + 1) {
                Note.Text = "请核对角色与插座，固定式机构不输出 PWM。";
                return;
            }
            if (!int.TryParse(width.Text, out us) || us < profile[Prefix+"low"].Value || us > profile[Prefix+"high"].Value) {
                Note.Text = "脉宽超出当前草稿的安全范围。";
                return;
            }
            if (!profile.CanPulse(Role)) { Note.Text = "请先临时应用示教参数或整表，核对插座与安全脉宽。"; return; }
            fromButton = true;
            try {
                if (!Send("cfg pulse " + Port + " " + us)) return;
                accepted = 0;
                requested = us;
                deadline = clock() + 2200;
                test.IsEnabled = capture.IsEnabled = false;
                UI.DisabledReason(test, "正在等主控确认脉冲。");
                UI.DisabledReason(capture, "正在等主控确认脉冲。");
            } finally { fromButton = false; }
        }

        private void Capture()
        {
            if (!profile.CanPulse(Role) || clock() < pulseEnds || accepted == 0 || Port != acceptedPort ||
                acceptedPort != socket.SelectedIndex + 1 || accepted.ToString() != width.Text ||
                accepted < profile[Prefix+"low"].Value || accepted > profile[Prefix+"high"].Value) {
                Note.Text = "需先在对应插座完成该脉宽的 1 秒测试，确认无顶死后再记录。";
                return;
            }
            string key = keys[target.SelectedIndex];
            profile.Edit(profile[key], accepted.ToString());
            Note.Text = target.Text + " 已填入 " + accepted + " µs。测完本组后请到参数页核对并保存。";
            ClearTrial();
        }

        public override void Reset()
        {
            base.Reset();
            fine.IsChecked = false;
            ClearTrial();
        }

        public override void Tick(long now)
        {
            base.Tick(now);
            if (requested != 0 && now >= deadline) {
                ClearTrial();
                Note.Text = "主控未确认脉冲，核对连接和机构。未记录。";
            }
            test.IsEnabled = requested == 0 && now >= pulseEnds && !profile.Busy;
            capture.IsEnabled = test.IsEnabled && accepted != 0 && accepted.ToString() == width.Text;
            string reason = requested != 0 ? "正在等主控确认脉冲。" :
                now < pulseEnds ? "请等待 1 秒测试结束。" :
                profile.Busy ? "请等待当前参数操作结束。" : null;
            UI.DisabledReason(test, reason);
            UI.DisabledReason(capture, reason ?? "请完成当前插座和脉宽的 1 秒测试。");
            reminder.Text = expires > now ? "剩 " + ((expires-now+999)/1000) + " 秒，每次变化不超过 50 µs。仍需手动点测试。" :
                "勾选后首次测试仍需确认。切换目标或插座即失效。";
        }

        public override void Receive(Frame f,long now)
        {
            if(f.Type=="PARAM" && f.Get("state")=="pulse") {
                Sample(now);
                if (requested == 0 || now >= deadline || !int.TryParse(f.Get("port"), out acceptedPort) ||
                    !int.TryParse(f.Get("us"), out accepted) || accepted != requested || acceptedPort != Port) {
                    ClearTrial();
                    return;
                }
                requested = 0;
                pulseEnds = now + 1000;
                Note.Text="已开始 1 秒测试    插座 "+f.Get("port")+"    "+f.Get("us")+" µs";
            }
            if (f.Type == "STOP" || (f.Type == "PARAM" && f.Get("state") == "hold")) ClearTrial();
            if(f.Type=="ERR" && (f.Word(1)=="PWM" || f.Word(1)=="PARAM")) {
                ClearTrial();
                Sample(now); Note.Text="主控拒绝了本次输出。检查通道是否启用、是否忙、脉宽有没有超限。";
            }
            if (f.Type=="PWM") {
                ClearTrial();
                Sample(now); Note.Text=f.Word(1)=="off"?"主控已关闭 PWM 输出。":"主控已接受单路测试指令。";
            }
        }
    }
}
