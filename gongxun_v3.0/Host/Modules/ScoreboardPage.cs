using System;
using System.Globalization;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;

namespace Gongxun.Host
{
    // 这是 PC 预览和 F407 屏口联调页。屏幕读回的内容由 F407 独立核对。
    internal sealed class ScoreboardPage : Module
    {
        private readonly RaceProfile profile;
        private readonly Func<bool> live;
        private readonly TextBox code = UI.Entry("156+123+516+231", 174);
        private readonly TextBox picked = UI.Entry("12", 48);
        private readonly TextBox placed = UI.Entry("12", 48);
        private readonly TextBox pixelRows = UI.Entry("", 65);
        private readonly TextBox heightMm = UI.Entry("", 65);
        private readonly TextBlock line1 = Row("", 36), line2 = Row("", 36), counts = Row("", 25);
        private readonly TextBlock result = UI.Text("", 13, UI.Muted);
        private readonly TextBlock connection = UI.Text("", 13, UI.Muted);
        private readonly TextBlock minimum = UI.Text("", 13, UI.Accent);
        private readonly Button test, clear;
        private bool reserved, writing;
        private readonly System.Diagnostics.Stopwatch watch = new System.Diagnostics.Stopwatch();

        public override string Group { get { return "整车比赛"; } }

        public ScoreboardPage(Func<string, bool> send, Func<bool> live, RaceProfile profile)
            : base(send, "车载串口屏", "\uE7F4", 420,
                "上方醒目安装，发光且无遮挡。任务码和统计同页常显，用尺核对实屏字高至少 12 mm。电脑预览未按实物比例缩放。")
        {
            this.profile = profile;
            this.live = live;
            test = UI.Button("写屏并读回", () => Write(false), true);
            clear = UI.Button("清除测试码", () => Write(true));
            Add(UI.Label("测试码"), code, UI.Label("抓取"), picked, UI.Label("放置"), placed,
                UI.Button("本地预览", Preview), test, clear);
            var columns = new Grid { Margin = new Thickness(0, 3, 0, 10) };
            columns.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(296) });
            columns.ColumnDefinitions.Add(new ColumnDefinition());
            var display = new StackPanel();
            display.Children.Add(line1);
            display.Children.Add(line2);
            counts.Margin = new Thickness(0, 6, 0, 0);
            display.Children.Add(counts);
            var screen = UI.Box(display);
            screen.Background = UI.Color("#070D13");
            columns.Children.Add(screen);
            var details = new StackPanel { Margin = new Thickness(20, 2, 0, 2) };
            connection.TextWrapping = result.TextWrapping = minimum.TextWrapping = TextWrapping.Wrap;
            details.Children.Add(connection);
            result.Margin = new Thickness(0, 7, 0, 12);
            details.Children.Add(result);
            var labels = UI.Text("排版助手    ·    按屏幕有效显示区计算", 13, UI.Light);
            labels.Margin = new Thickness(0, 0, 0, 6);
            details.Children.Add(labels);
            var row = new WrapPanel();
            row.Children.Add(UI.Label("垂直像素"));
            row.Children.Add(pixelRows);
            row.Children.Add(UI.Label("高度 mm"));
            row.Children.Add(heightMm);
            details.Children.Add(row);
            minimum.Margin = new Thickness(0, 6, 0, 0);
            details.Children.Add(minimum);
            Grid.SetColumn(details, 1);
            columns.Children.Add(details);
            View.Children.Add(columns);
            Footer();
            pixelRows.TextChanged += delegate { Calculate(); };
            heightMm.TextChanged += delegate { Calculate(); };
            Calculate();
            Preview();
            EnableControls();
        }

        private static TextBlock Row(string content, double size)
        {
            var text = UI.Text(content, size, Brushes.White);
            text.FontFamily = UI.Mono;
            text.FontWeight = FontWeights.Bold;
            text.HorizontalAlignment = HorizontalAlignment.Center;
            return text;
        }

        internal static int RequiredPixels(int rows, double height)
        {
            if (rows < 1 || rows > 16384 || !(height >= 12 && height < 5000)) return 0;
            return (int)Math.Ceiling(12.0 * rows / height);
        }

        private void Calculate()
        {
            int rows;
            double height;
            int pixels = int.TryParse(pixelRows.Text, out rows) && double.TryParse(heightMm.Text,
                NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture, out height) ?
                RequiredPixels(rows, height) : 0;
            minimum.Text = pixels > 0 ? "数字可见笔画至少高 " + pixels + " px，字体字号可能包含留白。" :
                "请输入实测有效高度和分辨率。";
        }

        private void Report(string text, Brush color)
        {
            result.Text = text;
            result.Foreground = color;
        }

        private bool Valid()
        {
            uint pick, put;
            return RaceReplay.Valid(code.Text.Trim()) &&
                   uint.TryParse(picked.Text, out pick) && pick <= 12 &&
                   uint.TryParse(placed.Text, out put) && put <= 12;
        }

        private void Show(string task, string pick, string put)
        {
            line1.Text = task.Substring(0, 8);
            line2.Text = task.Substring(8);
            counts.Text = "抓 " + pick + "    放 " + put;
        }

        private void Preview()
        {
            if (!Valid()) { Report("请输入有效四段码，抓取和放置数为 0 到 12。", UI.Red); return; }
            Show(code.Text.Trim(), picked.Text.Trim(), placed.Text.Trim());
            Report("本地预览。测试码不会进入比赛任务。", UI.Muted);
        }

        internal void EnableControls()
        {
            int port = profile["screen_port"].Value;
            string path = port == 4 ? "UART4  ·  U14" : port == 2 ? "USART2  ·  U12" :
                          port == 0 ? "树莓派显示" : "接口待修正";
            connection.Text = path + (port == 2 || port == 4 ? "    " + profile["screen_baud"].Value + " bps" : "") +
                          (profile.BenchSynced ? "    已同步" : "    本地草稿，请在参数与示教页下发");
            test.IsEnabled = clear.IsEnabled = live() && profile.BenchSynced && !reserved && !writing && (port == 2 || port == 4);
            string reason=!live()?"请连接实车。":!profile.BenchSynced?"先同步屏幕参数。":
                reserved?"串口屏正在被任务使用。":writing?"正在等待读回。":"请先指定主控屏幕接口。";
            UI.DisabledReason(test,reason);
            UI.DisabledReason(clear,reason);
        }

        private void Write(bool blank)
        {
            if (!blank && !Valid()) { Preview(); return; }
            string message = blank ? "screen clear" : "screen test " + code.Text.Trim() + " " +
                uint.Parse(picked.Text) + " " + uint.Parse(placed.Text);
            if (Send(message)) {
                writing = true;
                watch.Restart();
                EnableControls();
                if (blank) Show("---+---+---+---", "0", "0");
                else Preview();
                Report("等待车板逐项读回。", UI.Gold);
            }
        }

        public override void Reset()
        {
            base.Reset();
            writing = reserved = false;
            Preview();
            EnableControls();
        }

        public override void Tick(long now)
        {
            base.Tick(now);
            if (writing && watch.ElapsedMilliseconds > 2500) {
                writing = false;
                Report("未收到终态，请检查主控连接及串口日志。", UI.Red);
                EnableControls();
            }
        }

        public override void Receive(Frame f, long now)
        {
            if (f.Type == "RACE") {
                if (f.Get("state") == "—") return;
                reserved = f.Get("state") == "armed" || f.Get("state") == "running";
                if (f.Get("mode") == "look" || f.Get("mode") == "dry") { EnableControls(); return; }
                if (f.Get("state") == "armed") Show("---+---+---+---", "0", "0");
                if (RaceReplay.Valid(f.Get("code"))) {
                    Show(f.Get("code"), f.Get("pick"), f.Get("put"));
                    Report("主控任务记录。实屏状态需要现场核对。", UI.Muted);
                }
                EnableControls();
            } else if (f.Type == "SCREEN") {
                Sample(now);
                writing = f.Get("state") == "writing";
                watch.Restart();
                EnableControls();
                if (f.Get("state") == "verified") Report(f.Get("layout") == "testplay" ?
                    "已识别 TestPlay。四段任务码和两项计数已写入并读回，请核对实屏两行。":
                    "6 个文本控件均已读回。请实测字高和遮挡。", UI.Mint);
                else Report("主控正在写屏并读回。", UI.Gold);
            } else if (f.Type == "ERR" && f.Word(1) == "SCREEN") {
                Sample(now);
                writing = false;
                EnableControls();
                Report("屏幕未通过    " + RaceMessages.Text(f.Get("reason")), UI.Red);
            }
        }
    }
}
