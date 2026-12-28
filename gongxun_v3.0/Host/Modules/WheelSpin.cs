using System;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;

namespace Gongxun.Host
{
    internal sealed partial class StepperPage
    {
        private readonly TextBox spinTurns = UI.Entry("1",48);
        private readonly TextBox spinRpm = UI.Entry("30",54);
        private Button spinForward, spinBack, confirmSpin, heldSpin;
        private long? spinOrigin, spinDelta;
        private long spinDeadline, spinKeep, spinFeedback;
        private int requestedTurns, requestedRpm, actualRpm;
        private string spinDirection;
        internal bool Spinning { get; private set; }
        internal bool SendingSpin { get; private set; }

        private void BuildSpin(StackPanel section, Func<bool> live, RaceProfile profile)
        {
            spinForward = SpinButton("按住前转",true,live,profile);
            spinBack = SpinButton("按住后转",false,live,profile);
            confirmSpin = UI.Button("按实转圈数核算",ConfirmSpin);
            var row = new WrapPanel { Margin = new Thickness(0,4,0,5) };
            foreach (var item in new UIElement[] {
                UI.Label("电机圈数"), NumberEditor.For(spinTurns,1,MaxWheelTurns,1),
                UI.Label("限速 RPM"), NumberEditor.For(spinRpm,10,FpGuard.MaxChassisRpm,5),
                spinForward,spinBack,UI.Label("松开 / Esc 停止") })
                row.Children.Add(item);
            section.Children.Add(row);
            confirmSpin.ToolTip = "按轮毂标记数出实际轮圈。只有标记回到起始线且圈数明确时才核算。";
        }

        private Button SpinButton(string label, bool forward, Func<bool> live, RaceProfile profile)
        {
            var b = UI.Button(label,delegate {},true);
            b.ToolTip = "架空固定后勾选允许单轮测试，按住转动，松开停止。";
            b.Focusable = false;
            b.PreviewMouseLeftButtonDown += delegate(object sender, MouseButtonEventArgs e) {
                e.Handled = true;
                if (Spinning || !b.CaptureMouse()) return;
                heldSpin = b;
                if (!BeginSpin(forward,live(),profile)) ReleaseSpin();
            };
            b.PreviewMouseLeftButtonUp += delegate(object sender, MouseButtonEventArgs e) {
                if (heldSpin == b) { e.Handled = true; StopSpin(); }
            };
            b.LostMouseCapture += delegate { if (heldSpin == b) StopSpin(); };
            return b;
        }

        internal bool BeginSpin(bool forward, bool live, RaceProfile profile)
        {
            if (Spinning) return false;
            if (!live || profile.Busy || Scanning || jogging!=0 || EncoderCheckActive || raised.IsChecked!=true) {
                encoderInfo.Text="请连实车，结束其他测量，架空固定并勾选允许单轮测试。";
                return false;
            }
            int index = wheel.SelectedIndex;
            if (index<0 || index>3 || !int.TryParse(spinTurns.Text,out requestedTurns) ||
                requestedTurns<1 || requestedTurns>MaxWheelTurns || !int.TryParse(spinRpm.Text,out requestedRpm) ||
                requestedRpm<10 || requestedRpm>FpGuard.MaxChassisRpm) {
                encoderInfo.Text="电机圈数填 1–20 的整数，限速填 10–200 RPM。";
                return false;
            }
            var field = profile["motor_sign["+index+"]"];
            if (Math.Abs(field.Value)!=1 || profile["ratio_milli"].Value<=0) {
                encoderInfo.Text="请先核对电脑草稿的轮向和传动比。";
                return false;
            }
            encoderRatio = profile["ratio_milli"].Value;
            encoderWheel = index+1;
            spinDirection = (field.Value>0)==forward ? "+" : "-";
            spinOrigin = spinDelta = null;
            actualRpm = 0;
            raised.IsChecked = false;
            spinKeep = encoderClock();
            spinFeedback = spinKeep+1300;
            spinDeadline = spinKeep+60000L*requestedTurns/requestedRpm+4500;
            Spinning = SendingSpin = true;
            bool sent;
            try {
                sent = Send("spin "+encoderWheel+" "+spinDirection+" "+requestedTurns+" "+requestedRpm);
            } finally { SendingSpin = false; }
            if (!sent) {
                ReleaseSpin();
                encoderInfo.Text="单轮指令未发出，请检查连接。";
                return false;
            }
            UpdateEncoderButtons();
            encoderResults[index].Text=wheel.Items[index]+"    待完成";
            encoderInfo.Text=encoderWheel+" 号轮预检中，请保持按住。松手立即请求停止。";
            return true;
        }

        private void ReleaseSpin()
        {
            var b = heldSpin;
            heldSpin = null;
            Spinning = false;
            spinOrigin = null;
            if (b!=null && b.IsMouseCaptured) b.ReleaseMouseCapture();
            UpdateEncoderButtons();
        }

        public void StopSpin(string reason="已中止单轮测试，请确认停稳。")
        {
            if (!Spinning) return;
            ReleaseSpin();
            encoderInfo.Text=Send("stop") ? reason : "停止指令未发出，请立即核对实车，必要时切断电机电源。";
        }

        private void TickSpin(long now)
        {
            if (heldSpin==null || !heldSpin.IsMouseCaptured || Mouse.LeftButton!=MouseButtonState.Pressed) {
                StopSpin();
                return;
            }
            if (now>=spinDeadline || now>=spinFeedback) {
                StopSpin("单轮回读超时。请检查驱动器、连接及固件版本，确认停稳。");
                return;
            }
            if (now<spinKeep) return;
            spinKeep=now+100;
            if (!Send("keep")) StopSpin("续发失败，请确认停稳。");
        }

        private void SpinReply(Frame f, long now)
        {
            if (f.Type=="ERR") {
                StopSpin("单轮测试中止，检查实车及串口回包。"+String.Join(" ",f.Words));
                return;
            }
            if (f.Type=="STOP") {
                ReleaseSpin();
                encoderInfo.Text="已收到停止回包，缺少完整测量，请确认停稳。";
                return;
            }
            if (f.Type!="SPIN" && f.Type!="WHEEL") return;
            if (f.Get("id")!=encoderWheel.ToString()) { StopSpin("回包轮号不符，已中止。"); return; }
            long pos;
            if (f.Type=="WHEEL") {
                if (!spinOrigin.HasValue) return;
                int speed;
                if (int.TryParse(f.Get("rpm"),out speed)) { actualRpm=speed; return; }
                if (!long.TryParse(f.Get("pos"),out pos)) return;
                spinFeedback=now+650;
                encoderInfo.Text=String.Format("{0} 号轮    反馈 {1:0.000} / {2} 电机圈    位置 {3}    {4} RPM    松手中止",
                    encoderWheel,Math.Abs((decimal)pos-spinOrigin.Value)/CountsPerMotorTurn,requestedTurns,pos,actualRpm);
                return;
            }
            if (f.Get("dir")!=spinDirection || f.Get("turns")!=requestedTurns.ToString() ||
                f.Get("rpm")!=requestedRpm.ToString() || (f.Get("ppr")!="3200" && f.Get("ppr")!="6400") ||
                !long.TryParse(f.Get("pos"),out pos) || pos < -(long)uint.MaxValue || pos>uint.MaxValue) {
                StopSpin("回包参数不符，已中止。");
                return;
            }
            if (f.Word(1)=="begin" && !spinOrigin.HasValue) {
                spinOrigin=pos;
                spinFeedback=now+650;
                encoderInfo.Text=encoderWheel+" 号轮起点 "+pos+"，每电机圈 "+f.Get("ppr")+" 脉冲，保持按住。";
                return;
            }
            if (f.Word(1)!="end" || !spinOrigin.HasValue) { StopSpin("缺少配对读数。"); return; }
            long origin=spinOrigin.Value;
            long delta=pos-origin;
            if (delta==0 || (delta>0)!=(spinDirection=="+") || Math.Abs(delta)>(requestedTurns+0.25m)*CountsPerMotorTurn) {
                StopSpin("编码器回读方向或增量异常，请检查轮号与标记。");
                return;
            }
            decimal turns=(decimal)Math.Abs(delta)/CountsPerMotorTurn;
            bool shortRun = Math.Abs(turns-requestedTurns)>0.05m;
            if (!shortRun) spinDelta=delta;
            ReleaseSpin();
            encoderResults[encoderWheel-1].Text=String.Format("{0}    指令 {1} 圈    反馈 {2:0.0000} 圈    Δ {3}",
                wheel.Items[encoderWheel-1],requestedTurns,turns,delta)+(shortRun ? "    圈数不符" : "");
            if (shortRun) {
                encoderInfo.Text="已停，反馈与指令相差超过 0.05 圈，保留读数但不核算。请检查轮毂标记、驱动器状态和供电。";
                return;
            }
            encoderInfo.Text=String.Format("{0} → {1}    增量 {2:+0;-0;0}，期望 {3}。核对轮毂标记后按实转圈数核算。",
                origin,pos,delta,requestedTurns*CountsPerMotorTurn*(spinDirection=="+"?1:-1));
            wheelTurns.Text=encoderRatio==1000 ? requestedTurns.ToString() : "";
        }

        private void ConfirmSpin()
        {
            int actual;
            if (!spinDelta.HasValue || EncoderCheckActive || Scanning || wheel.SelectedIndex+1!=encoderWheel) return;
            if (!int.TryParse(wheelTurns.Text,out actual) || actual<1 || actual>MaxWheelTurns) {
                encoderInfo.Text="请填写从轮毂标记观察到的整圈数（1–20）。";
                return;
            }
            decimal expected=RecordWheelTurns(spinDelta.Value,actual);
            encoderInfo.Text=String.Format("{0} 号轮实转 {1} 圈，增量 {2}。按草稿传动比预计每轮圈 {3:0.##} 计数。未改参数。",
                encoderWheel,actual,spinDelta.Value,expected);
        }
    }
}
