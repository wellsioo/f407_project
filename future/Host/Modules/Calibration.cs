using System;
using System.IO;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using Microsoft.Win32;

namespace Gongxun.Host
{
    internal sealed class CalibrationPage : Module
    {
        private readonly RaceProfile profile;
        private readonly Func<bool> live;
        private readonly ComboBox group, pose;
        private readonly StackPanel form = new StackPanel();
        private readonly WrapPanel teach = new WrapPanel();
        private readonly CheckBox measured = new CheckBox { Content = "本组已实测" };
        private readonly TextBlock badge = UI.Text("", 12, UI.Gold);
        private readonly Button upload, download, capture, cancel;
        private bool drawing;
        internal readonly RaceSync Sync;

        public override string Group { get { return "整车比赛"; } }

        public CalibrationPage(Func<string, bool> send, Func<bool> live, RaceProfile profile)
            : base(send, "参数与示教", "\uE9D2", 580,
                "初值用于演练。本组测完后勾选，改值会取消勾选。下发写入主控 RAM，记得把实测档案另存到电脑。")
        {
            this.profile = profile;
            this.live = live;
            Sync = new RaceSync(profile, send, Report);
            Sync.Updated += delegate {
                if (!profile.Busy) Draw();
                EnableControls();
            };
            group = UI.Select(162, profile.Groups);
            pose = UI.Select(152, Enumerable.Range(0, 13)
                .Select(i => profile["pose[" + i + "].rotate"].Label.Split('·')[0].Trim()).ToArray());
            upload = UI.Button("下发整表", Sync.Upload, true);
            download = UI.Button("读回主控", Download);
            cancel = UI.Button("取消传输", Sync.Cancel);
            Add(group, UI.Button("导入档案", Load), UI.Button("另存档案", Save),
                upload, download, cancel, badge);
            var options = new WrapPanel { Margin = new Thickness(0, 0, 0, 8) };
            measured.Margin = new Thickness(0, 0, 16, 0);
            options.Children.Add(measured);
            capture = UI.Button("读取三轴填入该点", () => Sync.Capture(pose.SelectedIndex));
            teach.Children.Add(UI.Label("示教目标"));
            teach.Children.Add(pose);
            teach.Children.Add(capture);
            teach.Children.Add(HoldServoButton("张爪保持", "servo[0].port", "open_us"));
            teach.Children.Add(HoldServoButton("夹紧保持", "servo[0].port", "closed_us"));
            teach.Children.Add(HoldServoButton("转槽1", "servo[1].port", "tray_us[0]"));
            teach.Children.Add(HoldServoButton("转槽2", "servo[1].port", "tray_us[1]"));
            teach.Children.Add(HoldServoButton("转槽3", "servo[1].port", "tray_us[2]"));
            teach.Children.Add(UI.Button("释放舵机", () => Send("pwm off")));
            options.Children.Add(teach);
            View.Children.Add(options);
            Footer();
            Note.Margin = new Thickness(0, 0, 0, 10);
            View.Children.Add(form);

            group.SelectionChanged += delegate { Draw(); };
            pose.SelectionChanged += delegate {
                if (drawing || pose.SelectedIndex < 0) return;
                // 允许跨工位选点，三轴读回后要让用户看到真正被修改的那一组。
                string target = profile["pose[" + pose.SelectedIndex + "].rotate"].Group;
                if (target != Selected) group.SelectedIndex = Array.IndexOf(profile.Groups, target);
            };
            measured.Checked += delegate {
                if (drawing) return;
                if (profile.Fields.Any(f => f.Group == Selected && profile.Invalid.Contains(f.Key))) {
                    measured.IsChecked = false;
                    Report(profile.InvalidMessage(), true);
                    return;
                }
                profile.Measured.Add(Selected);
                Badge();
            };
            measured.Unchecked += delegate {
                if (!drawing) { profile.Measured.Remove(Selected); Badge(); }
            };
            Draw();
            EnableControls();
        }

        private string Selected { get { return (string)group.SelectedItem; } }

        private Button HoldServoButton(string title, string portKey, string usKey)
        {
            return UI.Button(title, delegate {
                int port = profile[portKey].Value;
                if (port <= 0) { Report(title + "：该舵机端口设为 0（固定式）。", true); return; }
                Send("cfg hold " + port + " " + profile[usKey].Value);
            });
        }

        private void Report(string message, bool error)
        {
            Note.Text = message;
            Note.Foreground = error ? UI.Red : UI.Muted;
        }

        private void Badge()
        {
            badge.Text = "  已测 " + profile.Measured.Count + " / " + profile.Groups.Length +
                (profile.Synced ? "   已同步" : "   本地草稿");
            badge.Foreground = profile.Synced ? UI.Mint : UI.Gold;
        }

        internal void EnableControls()
        {
            bool idle = !profile.Busy;
            form.IsEnabled = group.IsEnabled = measured.IsEnabled = pose.IsEnabled = idle;
            upload.IsEnabled = download.IsEnabled = capture.IsEnabled = idle && live();
            cancel.IsEnabled = !idle;
            Badge();
        }

        private void Draw()
        {
            drawing = true;
            form.Children.Clear();
            measured.IsChecked = profile.Measured.Contains(Selected);
            bool hasPose = false;
            var columns = new System.Windows.Controls.Primitives.UniformGrid { Columns = 2 };
            foreach (var f in profile.Fields.Where(f => f.Group == Selected))
            {
                if (!hasPose && f.Key.StartsWith("pose[")) {
                    if (pose.SelectedIndex < 0 || profile["pose[" + pose.SelectedIndex + "].rotate"].Group != Selected)
                        pose.SelectedIndex = int.Parse(f.Key.Split('[', ']')[1]);
                    hasPose = true;
                }
                columns.Children.Add(FieldPanel(f));
            }
            teach.Visibility = hasPose ? Visibility.Visible : Visibility.Collapsed;
            form.Children.Add(columns);
            drawing = false;
            Badge();
        }

        private UIElement FieldPanel(RaceField f)
        {
            var panel = new DockPanel { Margin = new Thickness(0, 0, 12, 8) };
            string initial;
            if (!profile.Unparsed.TryGetValue(f.Key, out initial)) initial = f.Value.ToString();
            var editor = UI.Entry(initial, 89);
            editor.ToolTip = f.Key + "   " + f.Min + " 至 " + f.Max + "    初值 " + f.Initial;
            var unit = UI.Text(f.Unit, 12, UI.Muted);
            unit.Width = 88;
            unit.TextWrapping = TextWrapping.Wrap;
            unit.ToolTip = f.Unit;
            var label = UI.Text(f.Label, 13);
            label.TextWrapping = TextWrapping.Wrap;
            label.ToolTip = editor.ToolTip;
            DockPanel.SetDock(unit, Dock.Right);
            DockPanel.SetDock(editor, Dock.Right);
            panel.Children.Add(unit);
            panel.Children.Add(editor);
            panel.Children.Add(label);
            if (profile.Invalid.Contains(f.Key)) editor.BorderBrush = UI.Red;
            editor.TextChanged += delegate {
                if (drawing) return;
                bool ok = profile.Edit(f, editor.Text);
                editor.BorderBrush = ok ? UI.Mint : UI.Red;
                measured.IsChecked = false;
                Badge();
                Report(ok ? f.Label + " 已编辑。下发前请核对单位、方向与实测值。" :
                    profile.InvalidMessage(), !ok);
            };
            return panel;
        }

        private void Download()
        {
            if (MessageBox.Show("完整读回后，将用主控当前值替换本地草稿。继续读取吗？",
                    "读回标定参数", MessageBoxButton.OKCancel, MessageBoxImage.Question) == MessageBoxResult.OK)
                Sync.Download();
        }

        private void Load()
        {
            if (profile.Busy) return;
            var dialog = new OpenFileDialog { Filter = "工创搬运标定档案|*.gx3;*.gx2" };
            if (dialog.ShowDialog() != true) return;
            try {
                profile.Load(dialog.FileName);
                Draw();
                Report("已加载 " + Path.GetFileName(dialog.FileName) + "。请检查是否对应本车和本次原点。", false);
            }
            catch (Exception e) { Report(e.Message, true); }
        }

        private void Save()
        {
            if (profile.Busy) return;
            var dialog = new SaveFileDialog {
                Filter = "工创搬运 v3 档案|*.gx3|兼容 v2 档案|*.gx2", FileName = "实车标定-" + DateTime.Now.ToString("yyyyMMdd-HHmm")
            };
            if (dialog.ShowDialog() != true) return;
            try { profile.Save(dialog.FileName); Report("已保存到 " + dialog.FileName, false); }
            catch (Exception e) { Report(e.Message, true); }
        }

        public override void Reset()
        {
            base.Reset();
            Sync.Reset();
            EnableControls();
        }

        public override void Receive(Frame f, long now)
        {
            Sync.Receive(f);
            if (f.Type == "PARAM") {
                Sample(now);
                Badge();
            }
        }
    }
}
