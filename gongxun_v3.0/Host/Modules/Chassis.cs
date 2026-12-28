using System;
using System.Collections.Generic;
using System.Text.RegularExpressions;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Globalization;

namespace Gongxun.Host
{
    internal sealed partial class ChassisPage : Module
    {
        private const int MaxTurnDegrees = 720;
        public override string Group { get { return "运动调试"; } }
        private readonly Func<bool> hasSerial;
        private readonly Slider rpm = new Slider {
            Minimum = 1, Maximum = FpGuard.MaxChassisRpm, Value = 20, TickFrequency = 1,
            IsSnapToTickEnabled = true, IsMoveToPointEnabled = true,
            SmallChange = 1, LargeChange = 5, Width = 190,
            VerticalAlignment = VerticalAlignment.Center
        };
        private readonly TextBlock[,] wheelCells = new TextBlock[4,2];
        private readonly long[,] wheelStamps = new long[4,2];
        private readonly CheckBox lockHeading = new CheckBox {Content="平移保向"};
        private readonly CheckBox lineXY = new CheckBox {Content="XY 路线纠偏", IsChecked=true, IsEnabled=false};
        private readonly CheckBox monitor = new CheckBox {Content="跟踪航向"};
        private readonly TextBox turnDegrees = UI.Entry("30",52);
        private readonly TextBox turnLimit = UI.Entry("25",52);
        private readonly TextBox moveDistance = UI.Entry("1000",58);
        private readonly TextBox moveLimit = UI.Entry("60",52);
        private readonly TextBlock distanceXY = UI.Text("",14,UI.Mint);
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
        private readonly Dictionary<string,TextBox> gainInputs = new Dictionary<string,TextBox>();
        private readonly Dictionary<string,string[]> pendingGains = new Dictionary<string,string[]>();

        internal string GuideText
        {
            get {
                if (moving) return "定距运行中。按住至自动停车，松手中止。";
                if (held!=null) return "底盘正在运行。松开当前按钮，车稳后再做定距。";
                if (!hasSerial()) return "连接实车串口后，核对并应用四轮方向。";
                if (profile.Busy) return "参数正在读写。等主控完成后再做定距。";
                if (record.IsEnabled) return "确认车已停稳，用卷尺量沿目标方向的行程。填入后点“记录标定距离”。";
                if (!signsConfirmed) return "核对实测四轮方向，点“应用轮向”并等待主控确认。";
                if (positionMode.SelectedIndex==PositionModes.Inertial && mounting.SelectedIndex<1)
                    return "纯 IMU 定位需先按 JY901S 的 +X 箭头选择安装方向。";
                if (lockHeading.IsChecked==true && (!navReady || lastNav<0))
                    return "平移保向需先开启 IMU，等待角度和角速度有效。";
                int mm, limit;
                if (!TryMoveSettings(out mm,out limit)) return "目标距离填 10–5000 的整数 mm，定距限速填 5–200 RPM。";
                if (distanceCompletion!=null && Experimental)
                    return "确认车已停稳。可在三模式定距对比表填写卷尺行程和终点偏移。";
                if (!Experimental && !profile.BenchSynced)
                    return "可先试定距。若要标定距离，请先临时应用示教参数、整表或读回主控。";
                if (distanceFitIssue!=null) return distanceFitIssue;
                if (fit.Count>0 && fit.Current)
                    return "已记录标定距离。可按同条件复测，或核对建议值后采纳并下发。";
                return "留足车道净空，再按住所需定距方向。要保存现场对比，请在运行前开始对比实验。";
            }
        }

        public ChassisPage(Func<string,bool> send, Func<bool> hasSerial, RaceProfile profile, RaceSync sync)
            : base(send, "底盘控制", "\uE7C0", 448,
                   "按住方向按钮运行，松手停止。定角转动需让车身实际转动。")
        {
            this.hasSerial = hasSerial;
            this.profile = profile;
            this.sync = sync;
            fit = new DistanceFit(profile);
            signs.TextChanged += delegate { signsConfirmed = false; requestedSigns = null; Stop(); };
            var baud = UI.Select(95,"115200","9600","19200","38400","57600","230400","460800","921600");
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
            lockHeading.Checked += delegate { monitor.IsChecked = true; RefreshPositionMode(); };
            lockHeading.Unchecked += delegate { RefreshPositionMode(); };
            lineXY.Checked += delegate { RefreshPositionMode(); };
            lineXY.Unchecked += delegate { RefreshPositionMode(); };
            lineXY.ToolTip = "横移时纠正前后串动，直行时纠正左右偏移。编码器模式可取消勾选，单测保向 PID。";
            var speed = UI.Text("20 RPM", 14, UI.Mint);
            speed.MinWidth = 64;
            speed.Margin = new Thickness(10, 0, 0, 0);
            rpm.ValueChanged += delegate { speed.Text = (int)rpm.Value + " RPM"; };
            lockHeading.Margin = new Thickness(12,0,8,0);
            var speedRow = UI.Row(UI.Label("手动转速"), rpm, speed, lockHeading, lineXY);
            speedRow.Margin = new Thickness(0, 0, 0, 10);
            View.Children.Add(speedRow);
            BuildPositionMode();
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
                UI.Label("相对角度 °"), NumberEditor.For(turnDegrees,5,MaxTurnDegrees,5), UI.Label("限速 RPM"),
                NumberEditor.For(turnLimit,5,FpGuard.MaxChassisRpm,5), Direction("定角左转","ccw",true), Direction("定角右转","cw",true) })
                turns.Children.Add(item);
            turns.Margin = new Thickness(0,0,0,7);
            turnDegrees.ToolTip = "5 至 " + MaxTurnDegrees + " 度，按住到自动停车";
            turnLimit.ToolTip = "5 至 200 电机 RPM";
            View.Children.Add(turns);
            var moves = new WrapPanel { Margin = new Thickness(0,0,0,7) };
            foreach (UIElement item in new UIElement[] {
                UI.Label("目标距离 mm"), NumberEditor.For(moveDistance,10,5000,100), UI.Label("定距限速 RPM"),
                NumberEditor.For(moveLimit,5,FpGuard.MaxChassisRpm,5),
                Direction("定距前进","f",false,true), Direction("定距后退","b",false,true),
                Direction("定距左移","l",false,true), Direction("定距右移","r",false,true) }) {
                var fe = item as FrameworkElement;
                if (fe != null) fe.Margin = new Thickness(0,0,6,4);
                moves.Children.Add(item);
            }
            moveDistance.ToolTip = "10 至 5000 mm，按住到自动停车";
            moveDistance.Tag="moveDistance";
            moveLimit.ToolTip = "5 至 200 电机 RPM。勾选平移保向时需先开启 IMU";
            View.Children.Add(moves);
            var choices = new WrapPanel { Margin = new Thickness(0, 0, 0, 7) };
            choices.Children.Add(UI.Label("距离 mm"));
            foreach (string mm in new[] { "100", "500", "1000", "1500", "3000" })
                choices.Children.Add(UI.Button(mm, () => moveDistance.Text = mm));
            choices.Children.Add(UI.Label("转角 °"));
            foreach (string angle in new[] { "30", "45", "90", "180", "360", MaxTurnDegrees.ToString() })
                choices.Children.Add(UI.Button(angle, () => turnDegrees.Text = angle));
            choices.ToolTip = "只填目标值，按住相应方向键才会运动。";
            View.Children.Add(choices);
            nav.TextWrapping = result.TextWrapping = TextWrapping.Wrap;
            result.Margin = new Thickness(0,3,0,6);
            View.Children.Add(nav);
            View.Children.Add(result);
            distanceXY.TextWrapping = TextWrapping.Wrap;
            View.Children.Add(distanceXY);
            BuildTrialTable();
            BuildComparison();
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
            moveDistance.TextChanged += delegate { ClearDistanceTape(); UpdateFit(null); };
            moveLimit.TextChanged += delegate { ClearDistanceTape(); UpdateFit(null); };
            lockHeading.Checked += delegate { ClearDistanceTape(); UpdateFit(null); };
            lockHeading.Unchecked += delegate { ClearDistanceTape(); UpdateFit(null); };
            lineXY.Checked += delegate { ClearDistanceTape(); UpdateFit(null); };
            lineXY.Unchecked += delegate { ClearDistanceTape(); UpdateFit(null); };
            mounting.SelectionChanged += delegate { ClearDistanceTape(); UpdateFit(null); };
            positionMode.SelectionChanged += delegate { ClearDistanceTape(); UpdateFit(null); };
            Footer();
            var tuning = new Expander {
                Header = "调整保向与定角 PID 参数", Foreground = UI.Light,
                Margin = new Thickness(0,6,0,4)
            };
            var channels = new StackPanel();
            channels.Children.Add(UI.Text("I 设为 0 关闭积分。应用后下次动作生效，不会自动发车。",12,UI.Muted));
            channels.Children.Add(GainRow("平移保向","lock"));
            channels.Children.Add(GainRow("定角转动","turn"));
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

        private static string[] GainKeys(string mode)
        {
            string prefix = mode == "turn" ? "turn_" : "";
            return new[] {prefix+"kp100",prefix+"ki100",prefix+"kd100"};
        }

        private StackPanel GainRow(string title, string mode)
        {
            string[] keys = GainKeys(mode);
            var row = UI.Row(UI.Label(title));
            for (int j=0; j<keys.Length; ++j) {
                var f = profile[keys[j]];
                var input = UI.Entry(RaceProfile.Display(f,f.Value),55);
                input.Tag = f.Key;
                gainInputs[f.Key] = input;
                row.Children.Add(UI.Label("PID"[j].ToString()));
                row.Children.Add(NumberEditor.For(input,f.Min/100m,f.Max/100m,j==2 ? 0.01m : 0.05m));
            }
            row.Children.Add(UI.Button("I 归零",()=>gainInputs[keys[1]].Text="0"));
            row.Children.Add(UI.Button("应用" + title, delegate {
                if (held!=null || !hasSerial() || profile.Busy) return;
                var values = new string[3];
                for (int j=0; j<keys.Length; ++j) {
                    decimal v;
                    var f = profile[keys[j]];
                    if (!decimal.TryParse(gainInputs[f.Key].Text,NumberStyles.AllowDecimalPoint,
                            CultureInfo.InvariantCulture,out v) || v<f.Min/100m || v>f.Max/100m ||
                            decimal.Round(v,2)!=v) {
                        Note.Text = "P 范围 0.01–20，I 范围 0–5，D 范围 0–10，最多两位小数。";
                        return;
                    }
                    values[j] = ((int)(v*100)).ToString();
                }
                if (Send("gain "+mode+" "+String.Join(" ",values))) pendingGains[mode]=values;
            }));
            row.Margin = new Thickness(0,5,0,2);
            return row;
        }

        internal string MotionCommand(string direction, bool fixedAngle, bool fixedDistance)
        {
            bool lockMove = lockHeading.IsChecked == true && direction!="ccw" && direction!="cw";
            bool path = lockMove && lineXY.IsChecked==true;
            string feedback = lockMove ? " lock" : " live";
            if (direction!="ccw" && direction!="cw" && positionMode.SelectedIndex==PositionModes.Inertial && mounting.SelectedIndex<1) {
                Note.Text = "请先按 JY901S 上的 +X 箭头选择安装方向。";
                return null;
            }
            if (path) feedback = " "+PositionModes.Codes[positionMode.SelectedIndex]+" "+mounting.SelectedIndex;
            if (fixedAngle || lockMove) {
                monitor.IsChecked = true;
                if (!navReady || lastNav<0) {
                    Note.Text = "请开启 IMU，等航向和角速度均有效后再按住。";
                    return null;
                }
            }
            if (fixedAngle) {
                int deg, limit;
                if (!int.TryParse(turnDegrees.Text,out deg) || deg<5 || deg>MaxTurnDegrees ||
                    !int.TryParse(turnLimit.Text,out limit) || limit<5 || limit>FpGuard.MaxChassisRpm) {
                    Note.Text = "相对角度填 5–" + MaxTurnDegrees + " 的整数，转速上限填 5–200 RPM。";
                    return null;
                }
                return "turn "+direction+" "+deg+" "+limit;
            }
            if (fixedDistance) {
                int mm, limit;
                if (!TryMoveSettings(out mm,out limit)) {
                    Note.Text = "目标距离填 10–5000 的整数 mm，定距限速填 5–200 RPM。";
                    return null;
                }
                monitor.IsChecked = true;
                if (!path && mounting.SelectedIndex>0) feedback += " "+mounting.SelectedIndex;
                return (path ? "locmove " : "move ")+direction+" "+mm+" "+limit+feedback;
            }
            return (path ? "locmanual " : "manual ") + direction + " " + (int)rpm.Value + feedback;
        }

        private bool TryMoveSettings(out int mm,out int limit)
        {
            bool validLimit=int.TryParse(moveLimit.Text,out limit) && limit>=5 && limit<=FpGuard.MaxChassisRpm;
            return int.TryParse(moveDistance.Text,out mm) && mm>=10 && mm<=5000 && validLimit;
        }

        private Button Direction(string label, string direction, bool fixedAngle=false, bool fixedDistance=false, bool joint=false)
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
                if (fixedDistance && !Experimental && fit.Pending != null && (fit.Count > 0 || tape.Text.Trim().Length > 0)) {
                    UpdateFit("上一趟尚未记录。请填写卷尺并点“记录标定距离”，或点“跳过本趟”后再测。");
                    tape.Focus();
                    return;
                }
                if (joint && !PrepareDock(direction,fixedAngle)) return;
                string command = MotionCommand(direction,fixedAngle,fixedDistance);
                if (command==null || !button.CaptureMouse()) return;
                ClearDistanceTape();
                held = button;
                RefreshPositionMode();
                turning = fixedAngle;
                moving = fixedDistance;
                ShowComparison(null);
                xyStatus.Text = "";
                result.Text = "";
                distanceXY.Text = "";
                nextKeep = 0;
                ClearReadouts();
                SendingPosition = command.StartsWith("loc");
                if (fixedDistance) distanceSentAt=distanceClock!=null ? distanceClock() : 0;
                try { if (!Send(command)) { Stop(); return; } }
                finally { SendingPosition = false; }
                if (fixedDistance) {
                    distanceRequest=new Frame(command);
                    distanceMotionVersion=trialBook!=null ? trialBook.DistanceMotionVersion : 0;
                    distanceDraftHash=profile.Hash;
                    distanceBoardHash=profile.BenchHash ?? profile.BoardHash;
                    if (!Experimental) {
                        fit.Begin(direction,int.Parse(distanceRequest.Word(2)),distanceRequest.Word(3)+"/"+distanceRequest.Word(4));
                        tape.Clear();
                    }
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
            RefreshPositionMode();
            turning = moving = false;
            if (button != null && button.IsMouseCaptured) button.ReleaseMouseCapture();
            UpdateFit(null);
        }

        internal void CancelHold()
        {
            if (held==null) return;
            ClearDistanceTape();
            ReleaseButton();
        }

        public void Stop()
        {
            if (held == null) return;
            CancelHold();
            if (hasSerial()) Send("stop");
            Note.Text = "已请求停止。四轮读数保留最后一次回包。";
        }

        public override void Reset()
        {
            Stop();
            ClearDistanceTape();
            signsConfirmed = navReady = uploading = false;
            fit.Clear();
            tape.Clear();
            pendingGains.Clear();
            ResetManualXY();
            positionMode.SelectedIndex = mounting.SelectedIndex = 0;
            ClearTrials();
            pendingScale = null;
            UpdateFit(null);
            requestedSigns = null;
            trialKey = freePeak = lockedPeak = null;
            monitor.IsChecked = lockHeading.IsChecked = false;
            lastNav = -1;
            nav.ToolTip = null;
            nav.Text = "待接收航向与角速度";
            ShowComparison(null);
            xyStatus.Text = "";
            nav.Foreground = UI.Muted;
            result.Text = "";
            distanceXY.Text = "";
            ClearReadouts();
            base.Reset();
        }

        public override void Tick(long now)
        {
            base.Tick(now);
            PollManualXY(now);
            if (lastNav>=0 && now-lastNav>650) {
                lastNav = -1;
                navReady = false;
                nav.Foreground = UI.Gold;
                nav.ToolTip = null;
                nav.Text = "航向显示已过期";
                xyStatus.Text = "";
            }
            if (!profile.Busy && hasSerial() && monitor.IsChecked==true && now>=nextNav) {
                nextNav = now+150;
                if (!Send("nav")) { Stop(); monitor.IsChecked=false; }
            }
            for (int i = 0; i < 4; ++i) {
                for (int metric = 0; metric < 2; ++metric) {
                    if (wheelStamps[i,metric] >= 0 && now-wheelStamps[i,metric] > 650) {
                        wheelCells[i,metric].Text = held==null ? "上次"+wheelCells[i,metric].Text :
                            metric == 0 ? "转速 — RPM" : "位置 —";
                        wheelStamps[i,metric] = -1;
                    }
                }
            }
            if (held == null) return;
            if (!hasSerial() || !held.IsMouseCaptured || Mouse.LeftButton != MouseButtonState.Pressed) {
                Stop();
                return;
            }
            if (now < nextKeep) return;
            nextKeep = now + 100;
            if (!Send("keep")) Stop();
        }

        private void ShowTravel(Frame frame)
        {
            string dir = frame.Get("dir"), key = dir+"/"+frame.Get("rpm")+"/"+frame.Get("loc");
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
                "    保向 "+lockedPeak+"    本次"+(locked?"保向":"未保向")+"末偏 "+frame.Scaled("delta",1000,"°")+CrossTrack(frame);
        }

        private static string CrossTrack(Frame frame)
        {
            if (frame.Get("line")=="1") {
                if (frame.Get("maxcross")=="-1") return "    XY 等待四轮位置";
                bool lateral = frame.Get("lateral")!="0";
                string axis = lateral ? "X" : "Y";
                return "    "+(frame.Get("loc")=="enc" || frame.Get("loc")=="—" ? "轮算" : PositionModes.Label(frame.Get("loc")))+" X "+frame.Get(lateral?"cross":"along")+" / Y "+
                    frame.Get(lateral?"along":"cross")+" mm    最大 |"+axis+"| "+
                    frame.Get("maxcross")+" mm    "+axis+" 修正 "+frame.Scaled("trim",1000," RPM");
            }
            if (frame.Get("maxcross")=="—" || frame.Get("maxcross")=="-1") return "";
            return "    估算横偏 "+frame.Get("cross")+" mm    途中最大 "+frame.Get("maxcross")+" mm";
        }

        public override void Receive(Frame frame, long now)
        {
            if (frame.Type=="IMUXY") { ReceiveManualXY(frame,now); return; }
            if (frame.Type=="DXY") {
                int ex, ey, ix, iy;
                if (!int.TryParse(frame.Get("ex"),out ex) || !int.TryParse(frame.Get("ey"),out ey)) return;
                string issue = frame.Get("xy");
                string imu = int.TryParse(frame.Get("ix"),out ix) && int.TryParse(frame.Get("iy"),out iy)
                    ? "X "+ix+" mm    Y "+iy+" mm"
                    : issue=="long" ? "已超过 30 秒观测上限" : InertialComparison.Status(issue);
                distanceXY.Text = (frame.Word(1)=="last" ? "末次相对位移" : "相对本次起点")+
                    "    编码器 X "+ex+" mm    Y "+ey+" mm\nIMU    "+imu;
                return;
            }
            if (frame.Type=="ERR" && frame.Word(1)=="LOC") {
                if (held!=null) Stop();
                result.Text = "定位测试中止 · "+InertialComparison.Status(frame.Word(2));
                Note.Text = "主控中止动作    "+result.Text;
                return;
            }
            if (frame.Type=="KF") {
                nav.ToolTip = "本段 EKF    X "+frame.Get("x")+" mm    Y "+frame.Get("y")+" mm    航向 "+
                    frame.Scaled("yaw_md",1000,"°")+"    IMU "+frame.Scaled("imu_md",1000,"°")+
                    "\n四轮整帧 "+frame.Get("frames");
                return;
            }
            if (frame.Type=="NAV") {
                nav.ToolTip = null;
                lastNav = now;
                navReady = frame.Get("ok")=="1";
                xyStatus.Text = frame.Word(1)=="idle" && held==null && frame.Get("xy")!="—"
                    ? InertialComparison.Status(frame.Get("xy")) : "";
                nav.Foreground = navReady ? UI.Mint : UI.Gold;
                nav.Text = navReady ? "航向 "+frame.Scaled("yaw",1000,"°")+"      Z 轴 "+frame.Scaled("rate",1000,"°/s")
                    : "等待 IMU    请确认已开启接收，角度和角速度帧龄均需 ≤150 ms";
                if (navReady && frame.Word(1)!="idle" && frame.Get("i_mrpm")!="—")
                    nav.Text += "     积分修正 "+frame.Scaled("i_mrpm",1000," RPM");
                if (frame.Word(1)=="move") {
                    result.Text = "目标 "+frame.Get("goal")+" mm     已走 "+frame.Get("delta")+
                        " mm     剩余 "+frame.Get("err")+" mm"+
                        (navReady ? "     旋转分量 "+frame.Scaled("out",1000," RPM") : "")+CrossTrack(frame);
                } else if (navReady && (frame.Word(1)=="turn" || frame.Word(1)=="lock")) {
                    string goal = "目标 "+frame.Scaled("goal",1000,"°");
                    int remaining, traveled;
                    if (frame.Word(1)=="turn" && int.TryParse(frame.Get("err"),out remaining) &&
                        int.TryParse(frame.Get("delta"),out traveled) && Math.Abs((long)remaining+traveled)>180000)
                        goal = "累计目标 "+(((long)remaining+traveled)/1000m).ToString("0.##")+"°";
                    result.Text = goal+"     已转 "+frame.Scaled("delta",1000,"°")+
                        "     误差 "+frame.Scaled("err",1000,"°")+"     旋转分量 "+frame.Scaled("out",1000," RPM")+
                        (frame.Get("line")=="1" ? CrossTrack(frame) : "");
                }
            } else if (frame.Type=="TRAVEL") {
                if (!Note.Text.StartsWith("主控中止")) ShowTravel(frame);
            } else if (frame.Type=="TURN" && frame.Word(1)=="done") {
                if (turning) ReleaseButton();
                result.Text = "定角完成    已转 "+frame.Scaled("delta",1000,"°")+
                    "    到位误差 "+frame.Scaled("err",1000,"°");
                Note.Text = "定角已达到稳定条件，正在停车。";
            } else if (frame.Type=="MOVE" && frame.Word(1)=="done") {
                if (frame.Get("auto")=="1") return; // 分段结果由整场页展示，保留手动卷尺对照
                ShowComparison(frame);
                var row=RecordTrial(frame);
                bool sameRun=moving && distanceStarted && now>=distanceSentAt && MatchesDistanceCompletion(distanceRequest,frame) &&
                    profile.Hash==distanceDraftHash && (profile.BenchHash ?? profile.BoardHash)==distanceBoardHash &&
                    (trialBook==null || trialBook.DistanceMotionVersion==distanceMotionVersion);
                if (sameRun) {
                    distanceCompletion=frame;
                    distanceRow=row;
                    if (row!=null) row.ShowReuse(true);
                }
                if (moving) {
                    distanceRequest=null;
                    distanceStarted=false;
                }
                if (moving && Experimental) ReleaseButton();
                else if (moving) {
                    string issue = fit.Finish(frame);
                    distanceFitIssue=issue;
                    if (sameRun) distanceSample=fit.Pending;
                    ReleaseButton();
                    UpdateFit(issue);
                    if (!trials.IsExpanded && fit.Current) {
                        if (issue == null) tape.Focus();
                        fitInfo.BringIntoView();
                    }
                }
                result.Text = (frame.Get("loc")=="—" ? "" : PositionModes.Label(frame.Get("loc")))+"定距完成    目标 "+frame.Get("goal")+" mm    已走 "+frame.Get("delta")+
                    " mm    到位误差 "+frame.Get("err")+" mm"+CrossTrack(frame);
                Note.Text = "定距已到达目标并停车。";
            } else if (frame.Type=="STOP" && frame.Word(1)=="frames" && !Note.Text.StartsWith("主控中止")) {
                Note.Text = "停止帧已发送，请确认四轮停稳。轮速和位置保留最后一次读数。";
            } else if (frame.Type=="GAIN") {
                string mode = frame.Word(1);
                string[] values;
                if (pendingGains.TryGetValue(mode,out values) && frame.Get("p100")==values[0] &&
                    frame.Get("i100")==values[1] && frame.Get("d100")==values[2] && !profile.Busy) {
                    string[] keys = GainKeys(mode);
                    for (int j=0; j<keys.Length; ++j) SetDraft(keys[j],values[j]);
                    pendingGains.Remove(mode);
                    Note.Text = (mode=="turn" ? "定角" : "保向")+" PID 已应用到调试和电脑草稿。比赛前请下发参数。";
                } else {
                    Note.Text = "已收到增益回包，未同步草稿。请核对固件版本和参数。";
                }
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
                if (moving && now>=distanceSentAt) distanceStarted=true;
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
