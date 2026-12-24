using System;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed class FpPage : Module
    {
        public override string Group { get { return "整车比赛"; } }
        private readonly RaceProfile profile;
        private readonly BoardProfile board;
        private readonly Func<bool> live;
        private readonly Func<long> clock;
        private readonly Button listen, query, stop, ready, finish, driveCheck;
        private readonly TextBox x = UI.Entry("",69), y = UI.Entry("",69), yaw = UI.Entry("",76);
        private readonly Slider speed = new Slider {
            Minimum=FpGuard.MinDriveCheckRpm, Maximum=FpGuard.MaxChassisRpm, Value=60,
            TickFrequency=1, IsSnapToTickEnabled=true, IsMoveToPointEnabled=true,
            SmallChange=1, LargeChange=10, Width=160, VerticalAlignment=VerticalAlignment.Center
        };
        private readonly TextBlock link = UI.Text("",13), packet = UI.Text("",13),
            pose = UI.Text("",13), arm = UI.Text("",13), prompt = UI.Text("",13,UI.Accent);
        private FpStatus status;
        private string pending, message;
        private long deadline, refresh;

        internal FpPage(Func<string,bool> send, Func<bool> live, Func<long> clock,
                        RaceProfile profile, BoardProfile board)
            : base(send, "树莓派 FP", "\uE9F9", 470,
                "FP 由树莓派安排动作。雷达点云、二维码原文和色环识别结果需在树莓派端核实。切页或关串口不会中止实车。")
        {
            this.live = live;
            this.clock = clock;
            this.profile = profile;
            this.board = board;
            listen = Cmd("只读监听 60 s","fp listen");
            listen.SetResourceReference(FrameworkElement.StyleProperty,"Primary");
            listen.ToolTip = "收听 U10 的 FP 帧，回送无效位姿和未授权状态。不会启动机构。";
            query = Cmd("查询状态","fp status");
            query.ToolTip = "仅查看主控最近的状态，不会启动监听或实车。";
            stop = Cmd("停止 FP","fp stop");
            stop.ToolTip = "请求主控退出监听或停止 FP 执行。按 Esc 也可请求停止。";
            stop.Foreground = stop.BorderBrush = UI.Red;
            finish = Cmd("确认到站并收雷达","fp finish");
            finish.ToolTip = "第 36 步完成并返回启停区、底盘停稳后，请人工确认终点。";
            Add(listen,stop,query,finish,UI.Label("    U10 / UART5   ·   115200 bps"));
            Add(UI.Button("打开电脑双摄预览", () => OpenLocal(8790)),
                UI.Button("打开雷达地图", () => OpenLocal(8788)));
            Cards("主控模式","收到 / 已发帧","机械步号","抓取 / 放置");
            var readings = new StackPanel();
            readings.Children.Add(Reading("树莓派来帧",link));
            readings.Children.Add(Reading("最近指令",packet));
            readings.Children.Add(Reading("主控位姿",pose));
            readings.Children.Add(Reading("执行反馈",arm));
            var panel = UI.Box(readings);
            panel.Margin = new Thickness(0,0,0,10);
            View.Children.Add(panel);

            x.ToolTip = "实测车中心 X，向右为正，252–2148 mm";
            y.ToolTip = "实测车中心 Y，向下为正，252–2148 mm";
            yaw.ToolTip = "从 +X 轴顺时针量取，0–359.99°";
            ready = UI.Button("实车准备", () => {
                string command = ReadyLine();
                if (command != null) Send(command);
            });
            driveCheck = UI.Button("底盘避障测试", () => {
                string command=DriveCheckLine();
                if (command!=null) Send(command);
            });
            var inputs = new WrapPanel { Margin=new Thickness(0,0,0,6) };
            foreach (var element in new UIElement[] { UI.Label("起点 X 向右 mm"),x, UI.Label("Y 向下 mm"),y,
                UI.Label("顺时针 °"), yaw, ready }) inputs.Children.Add(element);
            View.Children.Add(inputs);
            var rpm = UI.Label((int)speed.Value+" RPM");
            rpm.MinWidth=64;
            speed.ToolTip="5–200 电机 RPM。停车并退出测试后可改限速。";
            speed.ValueChanged += delegate { rpm.Text = (int)speed.Value+" RPM"; };
            View.Children.Add(UI.Row(UI.Label("避障测试限速"),speed,rpm,driveCheck));
            prompt.TextWrapping = TextWrapping.Wrap;
            prompt.Margin = new Thickness(0,0,0,6);
            View.Children.Add(prompt);
            Footer();
            foreach (var field in new[] { x,y,yaw }) field.TextChanged += delegate { EnableControls(); };
            Reset();
        }

        private static UIElement Reading(string name, TextBlock value)
        {
            var row = new DockPanel { MinHeight=25 };
            var label = UI.Label(name);
            label.Width = 95;
            row.Children.Add(label);
            value.TextWrapping = TextWrapping.Wrap;
            row.Children.Add(value);
            return row;
        }

        private string ReadyLine()
        {
            return FpGuard.ReadyLine(x.Text, y.Text, yaw.Text, profile.Hash);
        }

        private void OpenLocal(int port)
        {
            try { System.Diagnostics.Process.Start("http://127.0.0.1:"+port+"/"); }
            catch (Exception e) { Note.Text=e.Message; }
        }

        private string DriveCheckLine()
        {
            return FpGuard.DriveCheckLine(x.Text,y.Text,yaw.Text,profile.Hash,(int)speed.Value);
        }

        private string DriveCheckProblem()
        {
            if (profile.Busy || !profile.Synced || profile["pi_baud"].Value!=115200)
                return "先读回或下发含实测轮组、IMU 的整表。U10 固定 115200。";
            if (board.VerifiedInput!=profile["key_input"].Value)
                return "请在参数与示教里完成 KEY 自检。";
            return DriveCheckLine()==null ? "请输入开阔测试区内的实测起点和朝向。" : null;
        }

        // 页面按钮、终端、历史重发共用此校验。确认框关闭后还会重新核对。
        internal string Problem(Frame command)
        {
            if (!live()) return "请先连接实车 DAP 串口。";
            if (command.Words.Length==2 && command.Word(1)=="stop") return null;
            if (pending!=null) return "正在等待主控确认。";
            if (command.Words.Length==2 && command.Word(1)=="status") return null;
            if (command.Words.Length==2 && command.Word(1)=="finish")
                return status!=null && status.CanFinish(clock()) ? null : "请确认第 36 步已完成、已返回终点且车辆停稳。";
            if (status!=null && status.Active) return "已有 FP 任务或监听，请先确认已停止。";
            if (command.Words.Length==2 && command.Word(1)=="listen") return null;
            if (command.Word(1)=="drivecheck")
                return String.Join(" ",command.Words)==DriveCheckLine() ? DriveCheckProblem() : "请在 FP 页面填写测试起点。";
            if (command.Word(1)!="ready" || String.Join(" ",command.Words)!=ReadyLine())
                return "请在“树莓派 FP”页填写实际起点和航向，并核对指令与当前参数。";
            return FpGuard.ReadyProblem(profile,board);
        }

        internal string Confirmation(Frame command)
        {
            if (command.Word(1)=="drivecheck")
                return "仅用于有足够净空的测试区。请先可靠收拢机械臂、固定雷达在标定挡位并核对起点与轮组。\n"+
                       "本次限速 "+command.Word(6)+" 电机 RPM，保持初始朝向。按下并松开 KEY 后，在雷达网页点选目标才会移动。";
            if (command.Word(1)=="finish")
                return "请确认车辆已回到指定启停区，底盘停稳，雷达周围无干涉。\n提交后，雷达将收回并结束本轮。";
            if (command.Word(1)!="ready") return null;
            return "车中心 X "+x.Text+" mm、Y "+y.Text+" mm，顺时针 "+yaw.Text+"°。\n"+
                   "请确认起点满足树莓派净空要求、三轴已认标记、运动区域已清空。\n"+
                   "提交后等待实体 KEY。按下并松开 KEY 后雷达会伸出，底盘和机械臂可按树莓派指令运动。";
        }

        internal void Sent(Frame command)
        {
            message=null;
            pending=command.Word(1);
            deadline=clock()+2400;
            if (pending=="listen" || pending=="ready" || pending=="drivecheck") status=null;
            EnableControls();
        }

        internal void RequestStop() { if (live()) Send("fp stop"); }

        internal void EnableControls()
        {
            long now=clock();
            refresh=now+180;
            bool online=live();
            bool active=status!=null && status.Active;
            bool stale=active && !status.Fresh(now);
            bool available=online && !active && pending==null && !profile.Busy;
            string issue=!online ? "先打开实车 DAP 串口。只读监听无需参数或 KEY，不会授权执行。" :
                         FpGuard.ReadyProblem(profile,board);
            if (issue==null && ReadyLine()==null) issue="请填实测 X、Y（252–2148 mm）和航向（0–359.99°）。";
            listen.IsEnabled=available;
            query.IsEnabled=online && pending==null && !profile.Busy;
            stop.IsEnabled=online;
            x.IsEnabled=y.IsEnabled=yaw.IsEnabled=!active && pending==null;
            speed.IsEnabled=!active && pending==null;
            ready.IsEnabled=available && issue==null;
            var driveIssue=DriveCheckProblem();
            driveCheck.IsEnabled=available && driveIssue==null;
            driveCheck.ToolTip=driveIssue ?? "只跑底盘。请按实车手册在树莓派启用 drive_check。";
            ready.ToolTip=issue ?? "准备后仍须按下并松开实体 KEY。";
            finish.IsEnabled=online && pending==null && status!=null && status.CanFinish(now);

            if (status==null || stale) {
                Values.Reset();
                Values[0]=stale ? "回报过期" : "未测试";
                link.Text=stale ? "未收到新的主控状态，请检查 DAP。" : "尚未收到 FP 状态";
                link.Foreground=stale ? UI.Gold : UI.Muted;
                packet.Text=pose.Text=arm.Text="—";
            } else {
                Values[0]=status.Phase;
                Values[1]=status.Rx+" / "+status.Tx;
                Values[2]=status.Step==0 ? "—" : status.Step.ToString();
                Values[3]=status.Pick+" / "+status.Put;
                bool current=active && status.PiFresh(now);
                link.Text=!active ? (status.State=="idle" && status.Rx==0 && status.Tx==0 ?
                    "主控空闲，未开始监听" : "本轮已结束，以下为最后一次反馈") :
                !status.HasPacket ? status.ReceiveHint :
                    (current ? "收到有效帧" : "来帧已过期")+"    ·    距上次接收 "+(status.Age+now-status.ReceivedAt)+" ms";
                if (status.HasUartCounters)
                    link.Text += "    UART5 本轮 "+status.UartBytes+" 字节 / 错 "+status.UartErrors+" / 丢 "+status.UartDrops;
                link.Foreground=current ? UI.Mint : UI.Gold;
                packet.Text=status.LastPacket;
                pose.Text=status.Valid==0 ? "定位无效" : "X "+status.X+" mm    Y "+status.Y+
                    " mm    顺时针 "+(status.Yaw/100m).ToString("0.##")+"°";
                string[] actions={"空闲","执行中","完成","失败"};
                arm.Text=status.State=="listen" ? "只读，主控未授权底盘或机械臂" :
                    "底盘"+(status.Busy==1 ? "忙" : "空闲")+"    ·    机械臂"+actions[status.Arm];
            }

            prompt.Foreground=UI.Accent;
            if (message!=null) { prompt.Text=message; prompt.Foreground=UI.Red; }
            else if (pending!=null) prompt.Text="指令已提交，等待主控回报。";
            else if (stale) { prompt.Text="无法确认实车状态，请现场核实。切勿根据旧回包操作。"; prompt.Foreground=UI.Red; }
            else if (status!=null && status.Error!="-") {
                prompt.Text=FpStatus.Explain(status.Error)+"   ["+status.Error+"]";
                prompt.Foreground=UI.Red;
            }
            else if (!active) prompt.Text=issue ?? "已核对主控档案，请确认起点和航向后再准备。";
            else if (status.State=="wait") prompt.Text=status.Type==3 && status.Permit==0 && status.PiFresh(now) ?
                "已收到 FP3 停帧。请确认 IMU 正常、现场安全，先松开 KEY，再按下并松开启动。" :
                "等待树莓派连续发送 FP3 停帧。仅收到 FP2 时无法启动。";
            else if (status.State=="prep") prompt.Text=status.DriveCheck ?
                "主控正在检查四轮停稳。" : "主控正在检查轴状态并准备雷达，请保持距离。";
            else if (status.State=="listen") prompt.Text="监听期间不执行树莓派指令。仅收到 FP2 时，树莓派处于建议模式。";
            else if (status.State=="fold") prompt.Text="正在收回雷达，请等待主控确认。";
            else if (finish.IsEnabled) prompt.Text="请现场确认已返回终点并停稳，再点“确认到站并收雷达”。";
            else prompt.Text=status.DriveCheck ?
                "仅底盘。"+(status.DriveCheckRpm>0 ? "主控限速 "+status.DriveCheckRpm+" 电机 RPM。" : "")+
                "雷达连续扫描后，在网页点选测试目标。" :
                "树莓派负责规划。第 36 步后仍需等待车辆返程。";
        }

        public override void Reset()
        {
            base.Reset();
            status=null;
            pending=message=null;
            x.Clear(); y.Clear(); yaw.Clear();
            EnableControls();
        }

        public override void Receive(Frame f, long now)
        {
            if (!live()) return;
            if (f.Type=="ERR" && (f.Word(1)=="FP" || (pending!=null && f.Word(1).StartsWith("command/")))) {
                message=f.Word(1)=="FP" ? FpStatus.Explain(f.Get("reason")) : "主控不支持 FP，请核对固件版本。";
                pending=null;
            } else if (f.Type=="FP") {
                status=FpStatus.Parse(f,now);
                if (status==null) { message="FP 状态回包不完整，请重新核对。"; }
                else {
                    Sample(now);
                    message=null;
                    if ((pending!="stop" && pending!="finish") || !status.Active ||
                        (pending=="finish" && status.State=="fold")) pending=null;
                }
            } else return;
            EnableControls();
        }

        public override void Tick(long now)
        {
            base.Tick(now);
            if (pending!=null && now>=deadline) {
                message="主控尚未确认，请检查固件版本和 DAP，现场核实当前状态。";
                pending=null;
            }
            if (now>=refresh) EnableControls();
        }
    }
}
