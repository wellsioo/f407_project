using System;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;

namespace Gongxun.Host
{
    internal sealed partial class StepperPage
    {
        private enum EncoderRead { Idle, Speed, Position }

        private const int CountsPerMotorTurn = 65536;
        private const int MaxWheelTurns = 20;
        private const string EncoderInstructions = "架空固定，贴轮毂标记。抱死用按住定圈，松手中止。前后按电脑草稿轮向。手转仅限可自由转动时。";
        private readonly TextBox wheelTurns = UI.Entry("5",60);
        private readonly TextBlock encoderInfo = UI.Text(EncoderInstructions,12,UI.Muted);
        private readonly TextBlock[] encoderResults = new TextBlock[4];
        private Button encoderStart, encoderEnd, encoderCancel;
        private EncoderRead encoderRead;
        private Func<long> encoderClock;
        private long encoderDeadline;
        private long? encoderOrigin;
        private int encoderWheel, measuredTurns, encoderRatio;
        private bool readingEnd;

        internal bool CapturingEncoder { get { return encoderRead != EncoderRead.Idle; } }
        private bool EncoderCheckActive { get { return Spinning || CapturingEncoder || encoderOrigin.HasValue; } }

        private void BuildEncoderCheck(Func<bool> live, RaceProfile profile, Func<long> clock)
        {
            encoderClock = clock;
            encoderStart = UI.Button("读编码器起点", () => StartEncoderRead(live(), false, profile["ratio_milli"].Value));
            encoderEnd = UI.Button("读编码器终点", () => StartEncoderRead(live(), true, profile["ratio_milli"].Value));
            encoderCancel = UI.Button("取消本轮测量", CancelEncoderCheck);
            var section = new StackPanel { Margin = new Thickness(0,4,0,8) };
            section.Children.Add(UI.Text("单轮编码器校验",14,UI.Light));
            BuildSpin(section, live, profile);
            section.Children.Add(UI.Row(UI.Label("实转轮圈"), NumberEditor.For(wheelTurns,1,MaxWheelTurns,1),
                                        confirmSpin, encoderStart, encoderEnd, encoderCancel));
            encoderInfo.TextWrapping = TextWrapping.Wrap;
            section.Children.Add(encoderInfo);
            var results = new UniformGrid { Columns = 2 };
            for (int i=0; i<encoderResults.Length; ++i) {
                encoderResults[i] = UI.Text("",12,UI.Light);
                encoderResults[i].TextWrapping = TextWrapping.Wrap;
                results.Children.Add(encoderResults[i]);
            }
            section.Children.Add(results);
            View.Children.Add(section);
            ResetEncoderResults();
            UpdateEncoderButtons();
        }

        private void ResetEncoderResults()
        {
            for (int i=0; i<encoderResults.Length; ++i)
                encoderResults[i].Text = wheel.Items[i] + "    —";
            encoderInfo.Text = EncoderInstructions;
        }

        private void UpdateEncoderButtons()
        {
            encoderStart.IsEnabled = !Scanning && !CapturingEncoder && !Spinning;
            encoderEnd.IsEnabled = encoderStart.IsEnabled && encoderOrigin.HasValue;
            encoderCancel.IsEnabled = EncoderCheckActive && !Spinning;
            wheelTurns.IsEnabled = !CapturingEncoder && !Spinning;
            spinTurns.IsEnabled = spinRpm.IsEnabled = !EncoderCheckActive && !Scanning;
            confirmSpin.IsEnabled = spinDelta.HasValue && !Scanning && !EncoderCheckActive;
            spinForward.IsEnabled = spinBack.IsEnabled = !Scanning && (!EncoderCheckActive || Spinning);
            if (!Scanning) {
                jogButton.IsEnabled = raised.IsEnabled = scanButton.IsEnabled = !EncoderCheckActive;
                Actions.IsEnabled = queries.IsEnabled = wheel.IsEnabled = !CapturingEncoder && !Spinning;
            }
            const string scanReason = "请先结束七轴巡检。";
            const string captureReason = "正在等待编码器读数。";
            const string spinReason = "请先结束定圈转动。";
            const string measureReason = "请先完成或取消本轮编码器测量。";
            string readReason = Scanning ? scanReason : CapturingEncoder ? captureReason : Spinning ? spinReason : null;
            UI.DisabledReason(encoderStart, readReason);
            UI.DisabledReason(encoderEnd, readReason ?? "请先读编码器起点。");
            UI.DisabledReason(encoderCancel, Spinning ? spinReason : "当前没有可取消的测量。");
            UI.DisabledReason(confirmSpin, Scanning ? scanReason : EncoderCheckActive ?
                readReason ?? measureReason : "请先完成一次定圈转动并读到终点。");
            string runReason = Scanning ? scanReason : readReason ?? measureReason;
            UI.DisabledReason(spinForward, runReason);
            UI.DisabledReason(spinBack, runReason);
            UI.DisabledReason(jogButton, runReason);
            UI.DisabledReason(scanButton, readReason ?? measureReason);
            foreach (var button in Actions.Children.OfType<Button>())
                UI.DisabledReason(button, readReason);
            foreach (var button in queries.Children.OfType<Button>())
                UI.DisabledReason(button, readReason);
        }

        private void CancelEncoderCheck()
        {
            if (!EncoderCheckActive) return;
            encoderOrigin = null;
            FinishEncoderRead("本轮未完成的测量已取消，已完成的四轮结果保留。");
        }

        private void StartEncoderRead(bool live, bool end, int ratio)
        {
            if (!live || Scanning || jogging != 0 || CapturingEncoder || Spinning) {
                encoderInfo.Text = "请连接实车，结束巡检或点动后再读数。";
                return;
            }
            if (end && (!encoderOrigin.HasValue || !int.TryParse(wheelTurns.Text, out measuredTurns) ||
                        measuredTurns < 1 || measuredTurns > MaxWheelTurns)) {
                encoderInfo.Text = "请先读起点，并填写实际转过的整圈数（1–20）。";
                return;
            }
            if (!end) {
                spinDelta = null;
                encoderOrigin = null;
                encoderWheel = wheel.SelectedIndex + 1;
                encoderRatio = ratio;
            }
            if (encoderWheel < 1 || encoderWheel > 4) return;
            raised.IsChecked = false;
            readingEnd = end;
            RequestEncoder(EncoderRead.Speed);
        }

        private void RequestEncoder(EncoderRead next)
        {
            string command = next == EncoderRead.Speed ? "speed" : "pos";
            encoderRead = EncoderRead.Idle;
            if (!Send("zdt " + encoderWheel + " " + command)) {
                FinishEncoderRead("读数请求未发送，请检查连接和主控状态。");
                return;
            }
            encoderRead = next;
            encoderDeadline = encoderClock() + 1500;
            encoderInfo.Text = "正在读取 " + encoderWheel + " 号轮的" +
                               (next == EncoderRead.Speed ? "转速以确认停稳…" : "累计位置…");
            UpdateEncoderButtons();
        }

        private void FinishEncoderRead(string message)
        {
            encoderRead = EncoderRead.Idle;
            encoderInfo.Text = message;
            UpdateEncoderButtons();
        }

        private bool EncoderReadReply(Frame f, long now)
        {
            if (f.Type == "STOP") { CancelEncoderCheck(); return false; }
            if (!CapturingEncoder) return false;
            string code = encoderRead == EncoderRead.Speed ? "35" : "36";
            bool match = f.Get("id") == encoderWheel.ToString() && f.Get("cmd") == code;
            if (f.Type == "ERR" && (match || f.Word(1) == "ZDT" && f.Get("id") == "—")) {
                FinishEncoderRead("查询失败，请查看串口回包。失败读数未记录。");
                return true;
            }
            if (f.Type != "ZDT" || !match) return false;
            Sample(now);
            long raw;
            if (!long.TryParse(f.Get("norm")=="—" ? f.Get("raw") : f.Get("norm"),out raw) || raw < -(long)uint.MaxValue || raw > uint.MaxValue) {
                FinishEncoderRead("回包数值无效，未记录。");
            } else if (encoderRead == EncoderRead.Speed) {
                if (raw == 0) RequestEncoder(EncoderRead.Position);
                else FinishEncoderRead("驱动器反馈车轮仍在转动。停稳后重读。");
            } else if (!readingEnd) {
                encoderOrigin = raw;
                FinishEncoderRead(encoderWheel + " 号轮起点 " + raw + "。手转轮毂，标记重新对齐后读终点。");
            } else {
                long origin = encoderOrigin.Value;
                long delta = raw - origin;
                decimal expected = RecordWheelTurns(delta,measuredTurns);
                encoderOrigin = null;
                string measured = String.Format("{0} → {1}，增量 {2:+0;-0;0}，实转 {3} 圈。预计 {4:0.##} 计数/轮圈。",
                                                origin, raw, delta, measuredTurns, expected);
                FinishEncoderRead(delta == 0 ? measured + " 位置未变，请核对是否转动了轮毂。" : measured);
            }
            return true;
        }

        private decimal RecordWheelTurns(long delta, int actual)
        {
            decimal perWheelTurn = (decimal)Math.Abs(delta) / actual;
            decimal expected = CountsPerMotorTurn * encoderRatio / 1000m;
            decimal error = 100m * (perWheelTurn / expected - 1m);
            encoderResults[encoderWheel-1].Text = String.Format(
                "{0}    {1:0.##} 计数/轮圈    偏差 {2:+0.0;-0.0;0.0}%",
                wheel.Items[encoderWheel-1], perWheelTurn, error);
            return expected;
        }
    }
}
