using System;
using System.Text.RegularExpressions;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Globalization;

namespace Gongxun.Host
{
    internal sealed partial class ChassisPage : Module
    {
        public override string Group { get { return "运动调试"; } }
        private readonly Func<bool> hasSerial;
        private readonly Slider rpm = new Slider {
            Minimum = 1, Maximum = 180, Value = 20, TickFrequency = 1,
            IsSnapToTickEnabled = true, IsMoveToPointEnabled = true,
            SmallChange = 1, LargeChange = 5, Width = 190,
            VerticalAlignment = VerticalAlignment.Center
        };
        private readonly TextBlock[,] wheelCells = new TextBlock[4,2];
        private readonly long[,] wheelStamps = new long[4,2];
        private readonly CheckBox lockHeading = new CheckBox {Content="平移保向"};
        private readonly CheckBox monitor = new CheckBox {Content="跟踪航向"};
        private readonly TextBox turnDegrees = UI.Entry("30",52);
        private readonly TextBox turnLimit = UI.Entry("25",52);
        private readonly TextBox moveDistance = UI.Entry("1000",58);
        private readonly TextBox moveLimit = UI.Entry("60",52);
        private readonly TextBox strafeScale = UI.Entry("1.00",56);
        private readonly TextBlock nav = UI.Text("待接收航向与角速度",13,UI.Muted);
        private readonly TextBlock result = UI.Text("",13,UI.Mint);
        private string trialKey, freePeak, lockedPeak;
        private long nextNav, lastNav = -1;
        private bool navReady, turning, moving;
        private Button held;
        private long nextKeep;
        private bool signsConfirmed;
        private string requestedSigns;

        public ChassisPage(Func<string,bool> send, Func<bool> hasSerial, RaceProfile profile, RaceSync sync)
            : base(send, "底盘控制", "\uE7C0", 448,
                   "按住方向按钮运行，松手停止。定角转动需让车身实际转动。")
        {
            this.hasSerial = hasSerial;
            this.profile = profile;
            this.sync = sync;
            fit = new DistanceFit(profile);
            signs.TextChanged += delegate { signsConfirmed = false; requestedSigns = null; Stop(); };
            var baud = UI.Select(95,"9600","115200","19200","38400","57600","230400","460800","921600");
            signs.ToolTip = "左前、右前、左后、右后";
            Add(UI.Label("四轮方向"), signs,
                UI.Button("应用轮向", delegate {
                    string value = signs.Text.Trim();
                    if (!hasSerial()) { Note.Text = "请连接真实串口。"; return; }
                    if (!Regex.IsMatch(value, @"\A[+-]{4}\z")) {
                        Note.Text = "请填写四个实测方向符号。";
                        return;
                    }
                    Stop();
                    signsConfirmed = false;
                    requestedSigns = Send("signs " + value) ? value : null;
                }), UI.Label("   JY901S"), baud, UI.Button("开启 IMU",delegate {
                    if (held != null || !hasSerial()) return;
                    if (Send("imu on " + baud.Text)) {
                        navReady = false;
                        monitor.IsChecked = true;
                        nextNav = 0;
                        result.Text = "";
                        Note.Text = "正在等待角度帧和角速度帧。静置检查可在姿态传感器页进行。";
                    }
                }), monitor);
            monitor.Checked += delegate { nextNav = 0; };
            lockHeading.Checked += delegate { monitor.IsChecked = true; };
            var speed = UI.Text("20 RPM", 14, UI.Mint);
            speed.MinWidth = 64;
            speed.Margin = new Thickness(10, 0, 0, 0);
            rpm.ValueChanged += delegate { speed.Text = (int)rpm.Value + " RPM"; };
            lockHeading.Margin = new Thickness(12,0,8,0);
            var speedRow = UI.Row(UI.Label("手动转速"), rpm, speed, lockHeading);
            speedRow.Margin = new Thickness(0, 0, 0, 10);
            View.Children.Add(speedRow);
            var directions = new WrapPanel { Margin = new Thickness(0, 0, 0, 10) };
            foreach (Button button in new[] {
                Direction("前进", "f"), Direction("后退", "b"),
                Direction("左移", "l"), Direction("右移", "r"),
                Direction("原地左转", "ccw"), Direction("原地右转", "cw"),
                UI.Button("停止", delegate { if (held != null) Stop(); else if (hasSerial()) Send("stop"); }) })
                directions.Children.Add(button);
            View.Children.Add(directions);
            var turns = new WrapPanel();
            foreach (var item in new UIElement[] {
                UI.Label("相对角度 °"), NumberEditor.For(turnDegrees,5,180,5), UI.Label("限速 RPM"),
                NumberEditor.For(turnLimit,5,180,5), Direction("定角左转","ccw",true), Direction("定角右转","cw",true) })
                turns.Children.Add(item);
            turns.Margin = new Thickness(0,0,0,7);
            turnDegrees.ToolTip = "5 至 180 度，按住到自动停车";
            turnLimit.ToolTip = "5 至 180 电机 RPM";
            View.Children.Add(turns);
            var moves = new WrapPanel { Margin = new Thickness(0,0,0,7) };
            foreach (UIElement item in new UIElement[] {
                UI.Label("目标距离 mm"), NumberEditor.For(moveDistance,10,5000,100), UI.Label("定距限速 RPM"),
                NumberEditor.For(moveLimit,5,180,5),
                Direction("定距前进","f",false,true), Direction("定距后退","b",false,true),
                Direction("定距左移","l",false,true), Direction("定距右移","r",false,true) }) {
                var fe = item as FrameworkElement;
                if (fe != null) fe.Margin = new Thickness(0,0,6,4);
                moves.Children.Add(item);
            }
            moveDistance.ToolTip = "10 至 5000 mm，按住到自动停车";
            moveLimit.ToolTip = "5 至 180 电机 RPM；勾选平移保向时需先开启 IMU";
            View.Children.Add(moves);
            var choices = new WrapPanel { Margin = new Thickness(0, 0, 0, 7) };
            choices.Children.Add(UI.Label("距离 mm"));
            foreach (string mm in new[] { "100", "500", "1000", "1500" })
                choices.Children.Add(UI.Button(mm, () => moveDistance.Text = mm));
            choices.Children.Add(UI.Label("转角 °"));
            foreach (string angle in new[] { "30", "45", "90", "180" })
                choices.Children.Add(UI.Button(angle, () => turnDegrees.Text = angle));
            choices.ToolTip = "只填目标值，按住相应方向键才会运动。";
            View.Children.Add(choices);
            nav.TextWrapping = result.TextWrapping = TextWrapping.Wrap;
            result.Margin = new Thickness(0,3,0,6);
            View.Children.Add(nav);
            View.Children.Add(result);
            var readouts = new System.Windows.Controls.Primitives.UniformGrid { Rows = 1, Columns = 4 };
            string[] positions = {"左前 1", "右前 2", "左后 3", "右后 4"};
            for (int i = 0; i < positions.Length; ++i) {
                var lines = new StackPanel();
                lines.Children.Add(UI.Text(positions[i], 13, UI.Mint));
                for (int metric = 0; metric < 2; ++metric) {
                    wheelCells[i,metric] = UI.Text("", 13, UI.Light);
                    wheelCells[i,metric].FontFamily = UI.Mono;
                    lines.Children.Add(wheelCells[i,metric]);
                }
                var tile = UI.Box(lines);
                tile.Margin = new Thickness(0, 0, 6, 8);
                readouts.Children.Add(tile);
            }
            View.Children.Add(readouts);
            ClearReadouts();
            BuildCalibration();
            Footer();
            var tuning = new Expander {
                Header = "调整保向与定角 PD 参数", Foreground = UI.Light,
                Margin = new Thickness(0,6,0,4)
            };
            var channels = new StackPanel();
            channels.Children.Add(GainRow("平移保向","lock","1.40","0.16"));
            channels.Children.Add(GainRow("定角转动","turn","1.60","0.18"));
            var applyScale = UI.Button("应用横移补偿", delegate {
                decimal s;
                if (held != null || !hasSerial()) return;
                if (!decimal.TryParse(strafeScale.Text, NumberStyles.AllowDecimalPoint,
                                      CultureInfo.InvariantCulture, out s) ||
                    s < 0.50m || s > 1.50m || decimal.Round(s, 2) != s) {
                    Note.Text = "横移补偿范围 0.50–1.50，最多两位小数。";
                    return;
                }
                pendingScale = ((int)(s * 100)).ToString();
                if (!Send("scale " + pendingScale)) pendingScale = null;
            });
            strafeScale.ToolTip = "实测横移偏短则调大 (>1.00 走更远，范围 0.50–1.50)";
            var scaleRow = UI.Row(UI.Label("横移补偿"), NumberEditor.For(strafeScale,0.5m,1.5m,0.01m), applyScale);
            scaleRow.Margin = new Thickness(0,5,0,2);
            channels.Children.Add(scaleRow);
            tuning.Content = channels;
            View.Children.Add(tuning);
        }

        private void ClearReadouts()
        {
            for (int i = 0; i < 4; ++i) {
                wheelCells[i,0].Text = "转速 — RPM";
                wheelCells[i,1].Text = "位置 —";
                wheelStamps[i,0] = wheelStamps[i,1] = -1;
            }
        }

        private StackPanel GainRow(string title, string mode, string kp, string kd)
        {
            var p = UI.Entry(kp,63);
            var d = UI.Entry(kd,63);
            if (mode == "lock") { lockP = p; lockD = d; }
            var apply = UI.Button("应用" + title, delegate {
                decimal pv,dv;
                if (held!=null || !hasSerial()) return;
                if (!decimal.TryParse(p.Text,NumberStyles.AllowDecimalPoint,CultureInfo.InvariantCulture,out pv) ||
                    !decimal.TryParse(d.Text,NumberStyles.AllowDecimalPoint,CultureInfo.InvariantCulture,out dv) ||
                    pv<0.1m || pv>5m || dv<0 || dv>1m ||
                    decimal.Round(pv,2)!=pv || decimal.Round(dv,2)!=dv) {
                    Note.Text = "P 范围 0.10–5.00，D 范围 0–1.00，最多两位小数。";
                    return;
                }
                if (Send("gain "+mode+" "+(int)(pv*100)+" "+(int)(dv*100)) && mode == "lock") {
                    pendingP = ((int)(pv*100)).ToString();
                    pendingD = ((int)(dv*100)).ToString();
                }
            });
            var row = UI.Row(UI.Label(title),UI.Label("P"),NumberEditor.For(p,0.10m,5,0.05m),
                UI.Label("D"),NumberEditor.For(d,0,1,0.01m),apply);
            row.Margin = new Thickness(0,5,0,2);
            return row;
        }

        private string MotionCommand(string direction, bool fixedAngle, bool fixedDistance)
        {
            bool lockMove = lockHeading.IsChecked == true && direction!="ccw" && direction!="cw";
            if (fixedAngle || lockMove) {
                monitor.IsChecked = true;
                if (!navReady || lastNav<0) {
                    Note.Text = "请开启 IMU，等航向和角速度均有效后再按住。";
                    return null;
                }
            }
            if (fixedAngle) {
                int deg, limit;
                if (!int.TryParse(turnDegrees.Text,out deg) || deg<5 || deg>180 ||
                    !int.TryParse(turnLimit.Text,out limit) || limit<5 || limit>180) {
                    Note.Text = "相对角度填 5–180 的整数，转速上限填 5–180 RPM。";
                    return null;
                }
                return "turn "+direction+" "+deg+" "+limit;
            }
            if (fixedDistance) {
                int mm, limit;
                if (!int.TryParse(moveDistance.Text,out mm) || mm<10 || mm>5000 ||
                    !int.TryParse(moveLimit.Text,out limit) || limit<5 || limit>180) {
                    Note.Text = "目标距离填 10–5000 的整数 mm，定距限速填 5–180 RPM。";
                    return null;
                }
                monitor.IsChecked = true;
                return "move "+direction+" "+mm+" "+limit+(lockMove ? " lock" : " live");
            }
            return "manual " + direction + " " + (int)rpm.Value + (lockMove ? " lock" : " live");
        }

        private Button Direction(string label, string direction, bool fixedAngle=false, bool fixedDistance=false)
        {
            var button = UI.Button(label, delegate {});
            button.Focusable = false;
            button.PreviewMouseLeftButtonDown += delegate(object sender, MouseButtonEventArgs args) {
                args.Handled = true;
                if (held != null || profile.Busy) return;
                if (!hasSerial() || !signsConfirmed) {
                    Note.Text = "打开真实串口并应用实测轮向后再按住方向按钮。";
                    return;
                }
                if (fixedDistance && fit.Pending != null && (fit.Count > 0 || tape.Text.Trim().Length > 0)) {
                    UpdateFit("上一趟尚未记录。请填卷尺读数回车，或点“跳过本趟”后再测。");
                    tape.Focus();
                    return;
                }
                string command = MotionCommand(direction,fixedAngle,fixedDistance);
                if (command==null || !button.CaptureMouse()) return;
                held = button;
                turning = fixedAngle;
                moving = fixedDistance;
                result.Text = "";
                nextKeep = 0;
                ClearReadouts();
                if (!Send(command)) { Stop(); return; }
                if (fixedDistance) {
                    var request = new Frame(command);
                    fit.Begin(direction, int.Parse(request.Word(2)), request.Word(3) + "/" + request.Word(4));
                    tape.Clear();
                }
                UpdateFit("行驶中。定距自动结束后再填写实测值。");
                Note.Text = "已请求" + label + "，等待主控检查。";
            };
            button.PreviewMouseLeftButtonUp += delegate(object sender, MouseButtonEventArgs args) {
                if (held != button) return;
                args.Handled = true;
                Stop();
            };
            button.LostMouseCapture += delegate { if (held == button) Stop(); };
            return button;
        }

        private void ReleaseButton()
        {
            Button button = held;
            held = null;
            turning = moving = false;
            if (button != null && button.IsMouseCaptured) button.ReleaseMouseCapture();
            UpdateFit(null);
        }

        public void Stop()
        {
            if (held == null) return;
            ReleaseButton();
            if (hasSerial()) Send("stop");
            Note.Text = "已请求停止。四轮读数保留最后一次回包。";
        }

        public override void Reset()
        {
            Stop();
            signsConfirmed = navReady = uploading = false;
            fit.Clear();
            tape.Clear();
            pendingP = pendingD = pendingScale = null;
            UpdateFit(null);
            requestedSigns = null;
            trialKey = freePeak = lockedPeak = null;
            monitor.IsChecked = lockHeading.IsChecked = false;
            lastNav = -1;
            nav.Text = "待接收航向与角速度";
            nav.Foreground = UI.Muted;
            result.Text = "";
            ClearReadouts();
            base.Reset();
        }

        public override void Tick(long now)
        {
            base.Tick(now);
            if (lastNav>=0 && now-lastNav>650) {
                lastNav = -1;
                navReady = false;
                nav.Foreground = UI.Gold;
                nav.Text = "航向显示已过期";
            }
            if (!profile.Busy && hasSerial() && monitor.IsChecked==true && now>=nextNav) {
                nextNav = now+150;
                if (!Send("nav")) { Stop(); monitor.IsChecked=false; }
            }
            if (held == null) return;
            if (!hasSerial() || !held.IsMouseCaptured || Mouse.LeftButton != MouseButtonState.Pressed) {
                Stop();
                return;
            }
            for (int i = 0; i < 4; ++i) {
                for (int metric = 0; metric < 2; ++metric) {
                    if (wheelStamps[i,metric] >= 0 && now-wheelStamps[i,metric] > 650) {
                        wheelCells[i,metric].Text = metric == 0 ? "转速 — RPM" : "位置 —";
                        wheelStamps[i,metric] = -1;
                    }
                }
            }
            if (now < nextKeep) return;
            nextKeep = now + 100;
            if (!Send("keep")) Stop();
        }

        private void ShowTravel(Frame frame)
        {
            string dir = frame.Get("dir"), key = dir+"/"+frame.Get("rpm");
            string name = dir=="f" ? "前进" : dir=="b" ? "后退" : dir=="l" ? "左移" : "右移";
            bool locked = frame.Word(1)=="lock";
            int peak;
            if (!int.TryParse(frame.Get("peak"),out peak) || peak<0) {
                result.Text = "本次平移缺少连续姿态数据，请先开启 IMU，再做开关保向对比。";
                return;
            }
            if (trialKey!=key) {
                trialKey=key;
                freePeak=lockedPeak="—";
            }
            if (locked) lockedPeak=frame.Scaled("peak",1000,"°");
            else freePeak=frame.Scaled("peak",1000,"°");
            result.Text = name+" "+frame.Get("rpm")+" RPM    最近最大偏角    未保向 "+freePeak+
                "    保向 "+lockedPeak+"    本次"+(locked?"保向":"未保向")+"末偏 "+frame.Scaled("delta",1000,"°");
        }

        public override void Receive(Frame frame, long now)
        {
            if (frame.Type=="NAV") {
                lastNav = now;
                navReady = frame.Get("ok")=="1";
                nav.Foreground = navReady ? UI.Mint : UI.Gold;
                nav.Text = navReady ? "航向 "+frame.Scaled("yaw",1000,"°")+"      Z 轴 "+frame.Scaled("rate",1000,"°/s")
                    : "等待 IMU    请确认已开启接收，角度和角速度帧龄均需 ≤150 ms";
                if (frame.Word(1)=="move") {
                    result.Text = "目标 "+frame.Get("goal")+" mm     已走 "+frame.Get("delta")+
                        " mm     剩余 "+frame.Get("err")+" mm"+
                        (navReady ? "     旋转分量 "+frame.Scaled("out",1000," RPM") : "");
                } else if (navReady && (frame.Word(1)=="turn" || frame.Word(1)=="lock")) {
                    result.Text = "目标 "+frame.Scaled("goal",1000,"°")+"     已转 "+frame.Scaled("delta",1000,"°")+
                        "     误差 "+frame.Scaled("err",1000,"°")+"     旋转分量 "+frame.Scaled("out",1000," RPM");
                }
            } else if (frame.Type=="TRAVEL") {
                ShowTravel(frame);
            } else if (frame.Type=="TURN" && frame.Word(1)=="done") {
                if (turning) ReleaseButton();
                result.Text = "定角完成    已转 "+frame.Scaled("delta",1000,"°")+
                    "    到位误差 "+frame.Scaled("err",1000,"°");
                Note.Text = "定角已达到稳定条件，正在停车。";
            } else if (frame.Type=="MOVE" && frame.Word(1)=="done") {
                if (moving) {
                    string issue = fit.Finish(frame);
                    ReleaseButton();
                    UpdateFit(issue);
                    if (issue == null) tape.Focus();
                    fitInfo.BringIntoView();
                }
                result.Text = "定距完成    目标 "+frame.Get("goal")+" mm    已走 "+frame.Get("delta")+
                    " mm    到位误差 "+frame.Get("err")+" mm";
                Note.Text = "定距已到达目标并停车。";
            } else if (frame.Type=="STOP" && frame.Word(1)=="frames" && !Note.Text.StartsWith("主控中止")) {
                Note.Text = "停止帧已发送，请确认四轮停稳。轮速和位置保留最后一次读数。";
            } else if (frame.Type=="GAIN") {
                if (frame.Word(1) == "lock" && frame.Get("p100") == pendingP && frame.Get("d100") == pendingD) {
                    SetDraft("kp100",pendingP);
                    SetDraft("kd100",pendingD);
                    pendingP = pendingD = null;
                }
                Note.Text = frame.Word(1)=="turn" ? "定角调试值本次上电有效。" : "保向已临时生效，比赛用值请确认整表。";
            } else if (frame.Type=="SCALE") {
                if (frame.Get("pct") == pendingScale) {
                    SetDraft("strafe_pct",pendingScale);
                    pendingScale = null;
                }
                Note.Text = "横移补偿已临时设为 "+frame.Get("pct")+"%，下次上电恢复存档或初值。";
            } else if (frame.Type == "WHEEL") {
                int address;
                long value;
                if (!int.TryParse(frame.Get("id"), out address) || address < 1 || address > 4) return;
                int index = address - 1;
                if (long.TryParse(frame.Get("rpm"), out value)) {
                    wheelCells[index,0].Text = "转速 " + value + " RPM";
                    wheelStamps[index,0] = now;
                }
                if (long.TryParse(frame.Get("pos"), out value)) {
                    wheelCells[index,1].Text = "位置 " + value;
                    wheelStamps[index,1] = now;
                }
            } else if (frame.Type == "SIGNS" && frame.Word(5) == requestedSigns) {
                signsConfirmed = true;
                for (int i = 0; i < 4; ++i) SetDraft("motor_sign[" + i + "]",requestedSigns[i] == '+' ? "1" : "-1");
                requestedSigns = null;
                Note.Text = "轮向已确认，按住方向按钮开始。";
            } else if (held != null && frame.Type == "MANUAL" && frame.Word(1) == "active") {
                Note.Text = turning ? "正在定角转动，按住至到位，松手可中止。" :
                            moving ? "正在定距移动，按住至到位，松手可中止。" :
                            "正在按住控制，松手停止。";
            } else if (held != null && frame.Type == "ERR") {
                Stop();
                Note.Text = "主控中止动作    "+String.Join(" ",frame.Words);
            }
        }
    }
}
