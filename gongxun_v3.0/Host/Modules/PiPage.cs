using System;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using Test = Gongxun.Host.PiDiagnostics.Test;
using State = Gongxun.Host.PiDiagnostics.State;

namespace Gongxun.Host
{
    internal sealed class PiPage : Module
    {
        public override string Group { get { return "整车比赛"; } }
        private readonly PiDiagnostics checks;
        private readonly Func<bool> live;
        private readonly Func<long> clock;
        private readonly ComboBox zone = UI.Select(96, "启停区 1", "启停区 2");
        private readonly ComboBox place = UI.Select(94, "粗加工区", "暂存区");
        private readonly ComboBox slot = UI.Select(94, "1 号空环", "2 号空环", "3 号空环");
        private readonly Button all, cancel;
        private readonly TextBlock[] status = new TextBlock[5], detail = new TextBlock[5], age = new TextBlock[5];
        private readonly Button[] buttons = new Button[5];
        private long refresh;
        private readonly TextBlock prompt = UI.Text("", 13, UI.Accent);
        private static readonly string[] labels = { "STM32 串口", "树莓派通信", "雷达地图", "二维码", "色环识别" };
        private static readonly string[] hints = { "电脑 ↔ STM32    ·    无线 DAP", "STM32 ↔ 树莓派    ·    U10 / UART5",
            "核对雷达扫描位置和障碍柱数量", "让车头相机看到完整任务码", "让夹爪相机看到指定工位的空环" };

        internal bool Active { get { return checks.Active; } }
        internal PiPage(Func<string, bool> send, Func<bool> live, Func<long> clock)
            : base(send, "Q/R 自检", "\uE8F1", 428,
                "仅用于旧 Q/R 应答端。备份程序请用“树莓派 FP”。此处只读检查，结果 60 秒后过期。")
        {
            this.live = live;
            this.clock = clock;
            checks = new PiDiagnostics(send);
            all = UI.Button("一键自检", () => Start(null), true);
            all.ToolTip = "依次查版本、心跳、地图、任务码和空环。相机视野不同，可分别单测。";
            cancel = UI.Button("取消自检", () => Cancel(true));
            Add(zone, place, slot, all, cancel);
            prompt.Margin = new Thickness(0, 0, 0, 8);
            prompt.TextWrapping = TextWrapping.Wrap;
            View.Children.Add(prompt);
            var list = new StackPanel();
            for (int i = 0; i < labels.Length; ++i) list.Children.Add(Row(i));
            var box = UI.Box(list);
            box.Padding = new Thickness(14, 5, 6, 5);
            box.Margin = new Thickness(0, 0, 0, 8);
            View.Children.Add(box);
            Footer();
            Reset();
        }

        private UIElement Row(int i)
        {
            var row = new DockPanel { MinHeight = 46 };
            var title = UI.Text(labels[i], 14);
            title.Width = 102;
            row.Children.Add(title);
            status[i] = UI.Text("", 13);
            status[i].Width = 74;
            row.Children.Add(status[i]);
            buttons[i] = UI.Button(i == 0 ? "读版本" : "单测", () => Start((Test)i));
            buttons[i].VerticalAlignment = VerticalAlignment.Center;
            buttons[i].Width = 74;
            buttons[i].ToolTip = i == 0 ? "只发送 status" : "先查版本和树莓派心跳，再检查" + labels[i];
            DockPanel.SetDock(buttons[i], Dock.Right);
            row.Children.Add(buttons[i]);
            age[i] = UI.Text("", 12, UI.Muted);
            age[i].Width = 74;
            age[i].TextAlignment = TextAlignment.Center;
            DockPanel.SetDock(age[i], Dock.Right);
            row.Children.Add(age[i]);
            detail[i] = UI.Text("", 13);
            detail[i].TextWrapping = TextWrapping.Wrap;
            detail[i].Margin = new Thickness(0, 4, 0, 4);
            row.Children.Add(detail[i]);
            return row;
        }

        private void Start(Test? test)
        {
            if (!live() || Active) return;
            checks.Start(test, zone.SelectedIndex + 1, place.SelectedIndex == 1, slot.SelectedIndex + 1, clock());
            EnableControls();
        }

        internal void Cancel(bool sendStop)
        {
            checks.Cancel(clock(), sendStop);
            EnableControls();
        }

        internal void EnableControls()
        {
            bool online = live();
            all.IsEnabled = zone.IsEnabled = place.IsEnabled = slot.IsEnabled = online && !Active;
            cancel.IsEnabled = online && Active;
            string reason=online?"已有自检任务，请等待或取消。":"先连接实车串口。";
            UI.DisabledReason(all,reason);
            UI.DisabledReason(cancel,online?"没有进行中的自检。":reason);
            foreach (var button in buttons) { button.IsEnabled = all.IsEnabled; UI.DisabledReason(button,reason); }
            prompt.Text = !online ? "请打开实车 DAP 串口。离线演示不产生自检结果。" :
                String.IsNullOrEmpty(checks.Message) ? "旧 Q/R 协议专用。备份程序请用“树莓派 FP”。" : checks.Message;
            Render(clock());
        }

        private void Render(long now)
        {
            refresh = now + 300;
            for (int i = 0; i < labels.Length; ++i) {
                var row = checks.Results[i];
                string badge;
                Brush color;
                switch (row.Status) {
                    case State.Waiting: badge = "检查中"; color = UI.Accent; break;
                    case State.Passed: badge = "已收到"; color = UI.Mint; break;
                    case State.Empty: badge = "待核实"; color = UI.Gold; break;
                    case State.Failed: badge = "未通过"; color = UI.Red; break;
                    case State.Expired: badge = "已过期"; color = UI.Gold; break;
                    default: badge = "未测试"; color = UI.Muted; break;
                }
                status[i].Text = badge;
                status[i].Foreground = color;
                detail[i].Text = row.Detail.Length == 0 ? hints[i] : row.Detail;
                detail[i].Foreground = row.Status == State.Unknown || row.Status == State.Expired ? UI.Muted : UI.Light;
                long seconds = Math.Max(0, (now - row.Time) / 1000);
                age[i].Text = row.Status == State.Unknown ? "" : row.Status == State.Waiting ? seconds + " 秒" :
                    seconds < 1 ? "刚刚" : seconds < 60 ? seconds + " 秒前" : seconds / 60 + " 分前";
            }
        }

        public override void Reset()
        {
            base.Reset();
            checks.Reset();
            EnableControls();
        }

        public override void Receive(Frame f, long now)
        {
            if (!live() || !Active || (f.Type != "GONGXUN" && f.Type != "PITEST" && f.Type != "ERR")) return;
            checks.Receive(f, now);
            EnableControls();
        }

        public override void Tick(long now)
        {
            bool wasActive = Active;
            checks.Tick(now);
            if (wasActive != Active) EnableControls();
            else if (now >= refresh) Render(now);
        }
    }
}
