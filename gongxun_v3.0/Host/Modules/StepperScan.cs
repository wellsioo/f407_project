using System;
using System.Diagnostics;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed partial class StepperPage
    {
        private static readonly string[] scanKeys = { "opt", "cfg", "both", "hb" };
        private static readonly string[] scanCodes = { "1A", "42", "3C", "16" };
        private readonly WrapPanel queries = new WrapPanel { Margin = new Thickness(0,0,0,10) };
        private readonly Button scanButton, jogButton;
        private readonly Grid scanList = new Grid { Margin = new Thickness(0,8,0,0), Visibility = Visibility.Collapsed };
        private readonly TextBlock[,] cells = new TextBlock[8,6];
        private readonly Stopwatch wait = new Stopwatch();
        private int address, item, warnings;
        internal bool Scanning { get; private set; }

        private void BuildScanList()
        {
            string[] headers = { "轴", "模式 / 原值", "细分 / 应答", "3C 原值", "心跳 ms", "核对结果" };
            string[] names = { "", "1 左前", "2 右前", "3 左后", "4 右后", "5 回转", "6 升降", "7 伸缩" };
            for (int c = 0; c < headers.Length; c++)
                scanList.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(c == 5 ? 2 : 1, GridUnitType.Star) });
            for (int r = 0; r < names.Length; ++r) {
                scanList.RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
                for (int c = 0; c < headers.Length; ++c) {
                    var t = UI.Text(r == 0 ? headers[c] : c == 0 ? names[r] : "—", 12, r == 0 ? UI.Muted : UI.Light);
                    t.Margin = new Thickness(0,2,3,2);
                    t.TextWrapping = TextWrapping.Wrap;
                    Grid.SetRow(t, r);
                    Grid.SetColumn(t, c);
                    scanList.Children.Add(t);
                    cells[r,c] = t;
                }
            }
            View.Children.Add(scanList);
        }

        private void ToggleScan(bool live)
        {
            if (Scanning) { Disarm(); return; }
            if (EncoderCheckActive) return;
            if (!live || jogging != 0) {
                Note.Text = "请连接实车，待点动停止并完成轮向记录后再巡检。";
                return;
            }
            Disarm();
            address = 1;
            warnings = item = 0;
            for (int r = 1; r <= 7; ++r)
                for (int c = 1; c <= 5; ++c) {
                    cells[r,c].Text = c == 5 ? "待查" : "—";
                    cells[r,c].Foreground = UI.Light;
                }
            scanList.Visibility = Visibility.Visible;
            scanList.BringIntoView();
            Scanning = true;
            scanButton.Content = "取消巡检";
            Actions.IsEnabled = queries.IsEnabled = jogButton.IsEnabled = raised.IsEnabled = wheel.IsEnabled = false;
            UpdateEncoderButtons();
            AskNext();
        }

        private void FinishScan(string message)
        {
            Scanning = false;
            wait.Reset();
            scanButton.Content = "七轴只读巡检";
            UpdateEncoderButtons();
            Note.Text = message;
        }

        private void AskNext()
        {
            if (address > 7) {
                scanList.BringIntoView();
                FinishScan("巡检完成，共 " + warnings + " 项需核对。结果只反映本次回包，不确认机械方向或实际动作。");
                return;
            }
            if (item == 0) cells[address,5].Text = "";
            Note.Text = "只读巡检   " + address + " 号   ·   " + scanKeys[item] + "    /    7 轴共 28 项";
            wait.Restart();
            if (!Send("zdt " + address + " " + scanKeys[item])) FinishScan("查询未发出，已中止巡检。");
        }

        private void RecordReply(string value, bool ok)
        {
            var cell = cells[address,item + 1];
            var result = cells[address,5];
            cell.Text = value;
            if (!ok) {
                ++warnings;
                cell.Foreground = result.Foreground = UI.Gold;
                result.Text += (result.Text.Length == 0 ? "核对 " : " / ") + scanKeys[item];
            }
            if (++item == 4) {
                if (result.Text.Length == 0) { result.Text = "符合预期"; result.Foreground = UI.Mint; }
                ++address;
                item = 0;
            }
            AskNext();
        }

        // 只匹配当前地址和功能码。台架允许 hb=0，巡检额外提醒断线保护尚未设置。
        private void ScanReply(Frame f, long now)
        {
            if (f.Type == "STOP") { Disarm(); return; }
            if (f.Type == "ERR") {
                if (f.Get("id") != "—" && f.Get("id") != address.ToString()) return;
                if (f.Get("cmd") != "—" && f.Get("cmd") != scanCodes[item]) return;
                // cfg 的固件错误帧只有 ERR CFG timeout/invalid，不附地址。
                if (item == 1 && f.Word(1) == "CFG" && (f.Word(2) == "timeout" || f.Word(2) == "invalid"))
                    RecordReply(f.Word(2) == "timeout" ? "超时" : "无效", false);
                else if (f.Word(1) == "ZDT" && f.Get("id") == address.ToString() && f.Get("cmd") == scanCodes[item])
                    RecordReply(f.Word(4) == "timeout" ? "超时" : "读失败", false);
                else FinishScan("巡检中止，请查看串口错误回包。");
                return;
            }
            if (f.Get("id") != address.ToString()) return;
            if (item == 1) {
                if (f.Type != "CFG") return;
                Sample(now);
                string micro = f.Get("microsteps"), response = f.Get("response");
                RecordReply(micro + " / " + response, micro == "16" && response == "1");
                return;
            }
            if (f.Type != "ZDT" || f.Get("cmd") != scanCodes[item]) return;
            Sample(now);
            ushort raw;
            if (!ushort.TryParse(f.Get("raw"), out raw)) { RecordReply("格式异常", false); return; }
            if (item == 0) {
                bool wantX=motorProfile!=null && motorProfile["drive_x["+(address-1)+"]"].Value==1;
                bool isX=(raw & 2)==0;
                RecordReply((isX ? "X / " : "Emm / ")+raw+(wantX==isX ? "" : wantX ? " 需 X" : " 需 Emm"),
                    (raw & 0x84)==4 && wantX==isX);
            }
            else if (item == 2) RecordReply(raw.ToString(), (raw & 0x3F8D) == 0x0301);
            else RecordReply(raw == 0 ? "0 · 关闭" : raw.ToString(), raw >= 80 && raw <= 500);
        }

        public override void Tick(long now)
        {
            base.Tick(now);
            if (Spinning) TickSpin(now);
            if (CapturingEncoder && now >= encoderDeadline)
                FinishEncoderRead("位置采集超时，检查串口后重新读数。");
            if (Scanning && wait.ElapsedMilliseconds >= 1700) {
                cells[address,item+1].Text = "超时";
                cells[address,5].Text = "未完成";
                cells[address,5].Foreground = UI.Gold;
                FinishScan(address + " 号 " + scanKeys[item] + " 回包超时，已停止巡检，请检查连接。");
            }
        }
    }
}
