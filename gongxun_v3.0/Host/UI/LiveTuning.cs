using System;
using System.Diagnostics;
using System.Globalization;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;

namespace Gongxun.Host
{
    internal sealed class LiveTuning
    {
        private const int EndpointMarginPulses=32;
        private sealed class Output
        {
            public Slider Slider;
            public TextBlock Range, Sent, Feedback;
            public TextBox Rpm;
            public int? Pending;
            public int Port;
            public bool Referenced;
        }

        private static readonly string[] Directions = {"f", "b", "l", "r", "ccw", "cw"};
        private readonly RaceProfile profile;
        private readonly Func<string,bool> send;
        private readonly Action<string> log;
        private readonly Stopwatch clock = Stopwatch.StartNew();
        private readonly Output[] axes = new Output[3], servos = new Output[2];
        private readonly Slider driveRpm = MakeSlider(1, 200, 20);
        private readonly ComboBox direction = UI.Select(115,"前进","后退","左移","右移","左转","右转");
        private readonly TextBlock driveValue = UI.Label("20 RPM");
        private readonly TextBlock driveSent = UI.Text("未发送", 13, UI.Muted);
        private readonly TextBlock driveFeedback = UI.Text("未回读", 13, UI.Muted);
        private readonly Button drive = new Button {Content="按住运行", MinHeight=32, Padding=new Thickness(12,0,12,0)};
        private bool updating, driveRequested, driveActive, driveStopping, armMoving;
        private int armId, nextAxis, nextServo, sentRpm;
        private long deadline, nextKeep, nextRead, nextNav, driveDeadline, speedChanged;

        public FrameworkElement View { get; private set; }

        public LiveTuning(RaceProfile profile, Func<string,bool> send, Action<string> log, Action openConnections)
        {
            this.profile = profile;
            this.send = send;
            this.log = log;
            var panel = new StackPanel {Margin=new Thickness(0,2,5,0)};
            View = new ScrollViewer {Content=panel, VerticalScrollBarVisibility=ScrollBarVisibility.Auto};
            var chassis = Section(panel,"底盘四轮联动 · 平移启用卡尔曼定位、IMU 保向和横向纠偏");
            chassis.Children.Add(new WrapPanel {Children={direction,driveValue,drive}});
            chassis.Children.Add(driveRpm);
            chassis.Children.Add(driveSent);
            chassis.Children.Add(driveFeedback);
            driveRpm.ValueChanged += delegate {
                driveValue.Text = Number((int)driveRpm.Value) + " RPM";
                speedChanged = clock.ElapsedMilliseconds;
            };
            drive.PreviewMouseLeftButtonDown += delegate(object sender, MouseButtonEventArgs e) {
                e.Handled = true;
                if (armMoving || !drive.CaptureMouse()) return;
                driveRequested = true;
                TryDrive(clock.ElapsedMilliseconds);
            };
            drive.PreviewMouseLeftButtonUp += delegate(object sender, MouseButtonEventArgs e) {
                e.Handled = true;
                ReleaseDrive();
            };
            drive.LostMouseCapture += delegate { ReleaseDrive(); };
            drive.Unloaded += delegate { Reset(); };
            driveRpm.ToolTip = "速度滑条聚焦时，按住空格运行，方向键调速，松开空格停车";
            driveRpm.PreviewKeyDown += delegate(object sender, KeyEventArgs e) {
                if (e.Key != Key.Space) return;
                e.Handled = true;
                if (!e.IsRepeat && !armMoving) {
                    driveRequested = true;
                    TryDrive(clock.ElapsedMilliseconds);
                }
            };
            driveRpm.PreviewKeyUp += delegate(object sender, KeyEventArgs e) {
                if (e.Key != Key.Space) return;
                e.Handled = true;
                ReleaseDrive();
            };
            driveRpm.LostKeyboardFocus += delegate {
                if (!drive.IsMouseCaptured) ReleaseDrive();
            };

            var motors = Section(panel,"机械臂与摄像头机构");
            motors.Children.Add(UI.Row(UI.Label("在串口页确认上电，读到相对位置后可调试。"),
                UI.Button("前往串口页确认上电",openConnections)));
            var names = new [] {"5 轴 · 回转", "6 轴 · 升降", "7 轴 · 摄像头伸缩"};
            for (int i=0; i<axes.Length; ++i) axes[i] = AddOutput(motors,names[i],true);
            var pwm = Section(panel,"舵机输出");
            servos[0] = AddOutput(pwm,"夹爪",false);
            servos[1] = AddOutput(pwm,"料盘",false);
            RefreshLimits();
        }

        private static string Number(int value) { return value.ToString(CultureInfo.InvariantCulture); }

        private static StackPanel Section(Panel panel, string title)
        {
            var content = new StackPanel();
            content.Children.Add(UI.Text(title,17));
            var box = UI.Box(content);
            box.Margin = new Thickness(0,0,0,6);
            box.Padding=new Thickness(14,6,14,6);
            panel.Children.Add(box);
            return content;
        }

        private static Slider MakeSlider(int min, int max, int value)
        {
            return new Slider {Minimum=min, Maximum=max, Value=value, IsSnapToTickEnabled=true,
                TickFrequency=1, SmallChange=1, LargeChange=16, Margin=new Thickness(0,4,0,4)};
        }

        private Output AddOutput(Panel panel, string title, bool motor)
        {
            var output = new Output {Slider=MakeSlider(0,1,0), Range=UI.Label(""),
                Sent=UI.Label("未发送"), Feedback=UI.Text("未回读",13,UI.Muted)};
            var row = new WrapPanel {Margin=new Thickness(0,4,0,0)};
            row.Children.Add(UI.Label(title));
            if (motor) {
                output.Rpm = UI.Entry("",60);
                row.Children.Add(output.Rpm);
                row.Children.Add(UI.Label("RPM"));
            }
            row.Children.Add(output.Range);
            row.Children.Add(output.Sent);
            panel.Children.Add(row);
            panel.Children.Add(output.Slider);
            if (motor) panel.Children.Add(output.Feedback);
            output.Slider.ValueChanged += delegate {
                var unit = motor ? " 脉冲" : " µs";
                output.Range.Text = Number((int)output.Slider.Value) + unit + "  [" +
                    Number((int)output.Slider.Minimum) + ", " + Number((int)output.Slider.Maximum) + "]";
                if (!updating) output.Pending = (int)output.Slider.Value;
            };
            return output;
        }

        private void Limits(Output output, string key, string low, string high, string unit)
        {
            int min = profile[key+low].Value, max = profile[key+high].Value;
            output.Pending = null;
            output.Slider.IsEnabled = min < max && output.Port > 0 && (output.Rpm==null || output.Referenced);
            if (min >= max) {
                output.Range.Text = "上下限无效";
                return;
            }
            int margin=output.Rpm==null?0:Math.Min(EndpointMarginPulses,(max-min-1)/2);
            int top=max-margin;
            if(output.Port==6 && output.Rpm!=null && profile["safe_lift"].Value>0 &&
               profile["lift_sign"].Value==1 && profile["safe_lift"].Value>min+margin)
                top=Math.Min(top,profile["safe_lift"].Value);
            output.Slider.Minimum = min+margin;
            output.Slider.Maximum = top;
            output.Range.Text = Number((int)output.Slider.Value) + unit + "  [" +
                Number(min+margin) + ", " + Number(top) + "]";
            if(output.Rpm!=null)output.Slider.ToolTip="固件软限位 ["+Number(min)+", "+Number(max)+
                "] 脉冲，两端各留 "+Number(margin)+" 脉冲"+(top<max-margin?"，升顶目标 "+Number(top):"");
        }

        public void RefreshLimits()
        {
            updating = true;
            try {
                driveRpm.Maximum=profile["travel_rpm"].Value;
                for (int i=0; i<axes.Length; ++i) {
                    string key = "axis[" + i + "].";
                    axes[i].Port = 5 + i;
                    axes[i].Rpm.Text = Number(profile[key+"rpm"].Value);
                    Limits(axes[i],key,"min","max"," 脉冲");
                }
                for (int i=0; i<servos.Length; ++i) {
                    string key = "servo[" + i + "].";
                    servos[i].Port = profile[key+"port"].Value;
                    Limits(servos[i],key,"low","high"," µs");
                }
            } finally {
                updating = false;
            }
        }

        private void TryDrive(long now)
        {
            if (!driveRequested || driveActive || driveStopping || armId != 0 || now-speedChanged < 100) return;
            int rpm = (int)driveRpm.Value;
            int index = direction.SelectedIndex;
            if (index < 0 || !send(RoadRun.DriveCommand(Directions[index],rpm))) {
                ReleaseDrive();
                return;
            }
            driveActive = true;
            sentRpm = rpm;
            nextKeep = now;
            nextNav = now + 250;
            direction.IsEnabled = false;
            driveSent.Text = "已发送 · " + direction.SelectedItem + "  " + Number(rpm) + " RPM";
            driveFeedback.Text = "等待运行反馈";
        }

        private void ReleaseDrive()
        {
            driveRequested = false;
            if (drive.IsMouseCaptured) drive.ReleaseMouseCapture();
            direction.IsEnabled = true;
            if (driveActive) StopDrive();
        }

        private void StopDrive()
        {
            driveActive = false;
            if (send("stop")) {
                driveSent.Text = "已发送停车";
                driveStopping = true;
                driveDeadline = clock.ElapsedMilliseconds + 1500;
            } else ReleaseDrive();
            driveFeedback.Text = "等待停车反馈";
        }

        public void Tick()
        {
            long now = clock.ElapsedMilliseconds;
            if (armId != 0 && now >= deadline) {
                log(Number(armId) + " 轴调试等待回包超时");
                if (armMoving) {
                    send("stop");
                    foreach (var axis in axes) axis.Pending = null;
                    foreach (var servo in servos) servo.Pending = null;
                }
                armId = 0;
                armMoving = false;
            }
            if (driveStopping && now >= driveDeadline) {
                driveStopping = false;
                ReleaseDrive();
                driveFeedback.Text = "未收到停车回包";
                log(driveFeedback.Text);
            }
            if (driveActive && sentRpm != (int)driveRpm.Value && now-speedChanged >= 100) StopDrive();
            TryDrive(now);
            if ((driveActive || armMoving) && now >= nextKeep) {
                send("keep");
                nextKeep = now + 100;
            }
            if (driveActive && direction.SelectedIndex < 4 && now >= nextNav) {
                send("nav");
                nextNav = now + 250;
            }
            if (driveRequested || driveActive || driveStopping || armId != 0) return;
            for (int i=0; i<axes.Length; ++i) {
                if (TryAxis(axes[(nextAxis+i)%axes.Length], now)) {
                    nextAxis = (armId-4)%axes.Length;
                    return;
                }
            }
            for (int i=0; i<servos.Length; ++i) {
                int index = (nextServo+i)%servos.Length;
                var servo = servos[index];
                if (!servo.Pending.HasValue) continue;
                int pulse = servo.Pending.Value;
                servo.Pending = null;
                if (send("cfg hold " + Number(servo.Port) + " " + Number(pulse)))
                    servo.Sent.Text = "已发送 " + Number(pulse) + " µs";
                nextServo = (index+1)%servos.Length;
                return;
            }
            if (now < nextRead) return;
            int id = nextAxis + 5;
            nextAxis = (nextAxis+1)%axes.Length;
            nextRead = now + 200;
            if (send("arm " + Number(id) + " read")) {
                armId = id;
                deadline = now + 1100;
            }
        }

        private bool TryAxis(Output axis, long now)
        {
            if (!axis.Referenced || !axis.Pending.HasValue) return false;
            int target = axis.Pending.Value;
            axis.Pending = null;
            int rpm;
            int max=profile["axis["+(axis.Port-5)+"].rpm"].Value;
            if (!int.TryParse(axis.Rpm.Text, NumberStyles.None, CultureInfo.InvariantCulture, out rpm) || rpm < 5 || rpm > max) {
                log(Number(axis.Port) + " 轴速度须为 5 到 " + Number(max) + " RPM，最大值在参数标定页设置");
                return false;
            }
            int timeout=RoadRun.AxisWaitMs(profile,axis.Port,rpm);
            if (!send("arm " + Number(axis.Port) + " target " + Number(target) + " " + Number(rpm))) return false;
            axis.Sent.Text = "已发送 " + Number(target) + " 脉冲 / " + Number(rpm) + " RPM";
            armId = axis.Port;
            armMoving = true;
            deadline = now + timeout;
            nextKeep = now;
            return true;
        }

        public void Receive(string line)
        {
            var frame = new Frame(line);
            if (frame.Type == "STOP" && frame.Word(1) == "frames") driveStopping = false;
            if (frame.Type == "MANUAL" || frame.Type == "DRIVE" || frame.Type == "TRAVEL" ||
                    (frame.Type == "STOP" && frame.Word(1) == "frames"))
                driveFeedback.Text = line;
            if (driveActive && frame.Type == "NAV" && frame.Word(1) == "lock")
                driveFeedback.Text = (frame.Get("loc")=="kf" && frame.Get("line")=="1" ? "卡尔曼" : "模式待核对") +
                    " · 航向误差 " + frame.Scaled("err",1000,"°") + " · 横偏 " + frame.Get("cross") +
                    " mm · 横向修正 " + frame.Scaled("trim",1000," RPM");
            if (frame.Type == "ERR" && (frame.Word(1) == "DRIVE" || frame.Word(1) == "MANUAL" ||
                    frame.Word(1) == "NAV" || frame.Word(1) == "LOC" || frame.Word(1) == "ZDT"))
            {
                ReleaseDrive();
                driveFeedback.Text = line;
            }
            bool error = frame.Type == "ERR" && frame.Word(1) == "ARM";
            if (frame.Type != "ARM" && !error) return;
            int id;
            if (!int.TryParse(frame.Get("id"), out id) || id < 5 || id > 7) {
                if (error && armId != 0) {
                    axes[armId-5].Feedback.Text = line;
                    armId = 0;
                    armMoving = false;
                }
                return;
            }
            var axis = axes[id-5];
            string state=frame.Get("state");
            if (error) {
                string reason=frame.Get("reason");
                if(reason=="limit") {
                    foreach(var output in axes)output.Pending=null;
                    foreach(var output in servos)output.Pending=null;
                    SetAxisReference(axis,false,0);
                    axis.Feedback.Text="触发限位，已中止 · "+line;
                } else if(reason=="unreferenced" || reason=="changed") {
                    SetAxisReference(axis,false,0);
                    axis.Feedback.Text="相对基准失效 · 请对齐收车标记后确认上电";
                } else axis.Feedback.Text=line;
            }
            else {
                int relative;
                bool referenced=int.TryParse(frame.Get("rel"),out relative);
                string key="axis["+(id-5)+"].";
                bool outside=referenced && (relative<profile[key+"min"].Value || relative>profile[key+"max"].Value);
                if(state=="read" || state=="done") SetAxisReference(axis,referenced && !outside,relative);
                string angle = id == 5 ? "   电机单圈绝对角 " + frame.Scaled("abs_md",1000,"°") : "";
                if(id==5 && referenced) {
                    double relativeAngle=(relative-(double)profile["folded_rotate"].Value)*360/profile["axis[0].ppr"].Value;
                    angle="   电机相对收车位 "+relativeAngle.ToString("0.###",CultureInfo.InvariantCulture)+"°"+angle;
                }
                string position=referenced?"相对编码 "+relative+" 脉冲":"未建立相对基准";
                if(outside)position+=" · 超出软限位";
                axis.Feedback.Text = position + angle + "   实测 " + frame.Get("rpm") +
                    " RPM   " + state + "   状态字 " + frame.Get("flags") + (frame.Get("ma")=="NA" ? "" : "   "+frame.Get("ma")+" mA");
            }
            if (id != armId) return;
            if (error || (armMoving ? state == "done" : state == "read")) {
                armId = 0;
                armMoving = false;
            }
        }

        private void SetAxisReference(Output axis, bool referenced, int relative)
        {
            if(!referenced)axis.Pending=null;
            else if(!axis.Referenced) {
                // Seed a newly enabled slider from readback without sending a target.
                updating=true;
                try {axis.Slider.Value=relative;}
                finally {updating=false;}
            }
            axis.Referenced=referenced;
            string key="axis["+(axis.Port-5)+"].";
            axis.Slider.IsEnabled=referenced && profile[key+"min"].Value<profile[key+"max"].Value;
        }

        public void Reset()
        {
            ReleaseDrive();
            driveStopping = false;
            if (armMoving) send("stop");
            foreach (var axis in axes) {
                SetAxisReference(axis,false,0);
                axis.Feedback.Text="等待读取相对基准";
            }
            foreach (var servo in servos) servo.Pending = null;
            armId = 0;
            armMoving = false;
        }
    }
}
