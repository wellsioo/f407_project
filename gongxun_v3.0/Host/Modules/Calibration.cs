using System;
using System.IO;
using System.Diagnostics;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using Microsoft.Win32;

namespace Gongxun.Host
{
    internal sealed partial class CalibrationPage : Module
    {
        private readonly RaceProfile profile;
        private readonly Func<bool> live;
        private readonly ComboBox group, pose;
        private readonly StackPanel form = new StackPanel();
        private readonly WrapPanel teach = new WrapPanel();
        private readonly CheckBox measured = new CheckBox { Content = "本组已实测" };
        private readonly TextBlock badge = UI.Text("", 12, UI.Gold);
        private readonly Button restoreWiring;
        private readonly Button upload, download, capture, cancel, persist, datum, info, bench;
        private readonly ComboBox power = UI.Select(212, BoardProfile.Modes);
        private readonly TextBlock storage = UI.Text("", 12, UI.Muted);
        private readonly WrapPanel vision = new WrapPanel { Margin = new Thickness(0,0,0,8) };
        private readonly TextBlock samples = UI.Text("", 12, UI.Mint);
        private readonly WrapPanel axes = new WrapPanel { Margin = new Thickness(0, 0, 0, 8) };
        private bool drawing;
        internal readonly RaceSync Sync;
        internal event Action<string, bool> Reported;

        public override string Group { get { return "整车比赛"; } }

        public CalibrationPage(Func<string, bool> send, Func<bool> live, RaceProfile profile)
            : base(send, "参数与示教", "\uE9D2", 580,
                "初值仅供演练。下发整表用于临时调试，断电保留请用“下发并保存”。认标记前须手动摆正三轴。")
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
            upload = UI.Button("下发整表", Sync.Upload);
            upload.ToolTip = "临时写入主控 RAM，不修改板上档案";
            download = UI.Button("读回主控", Download);
            cancel = UI.Button("取消传输", Sync.Cancel);
            info = UI.Button("查存档", () => Send("cfg info"));
            Add(group, UI.Button("导入档案", Load), UI.Button("另存档案", Save),
                upload, download, info, cancel, UI.Button("实测手册", Manual));
            persist = UI.Button("下发并保存", Persist, true);
            datum = UI.Button("三轴认标记", Datum);
            datum.ToolTip = "已手动对齐三处收车标记后，将本次编码器位置设为档案对应坐标。不会自动转动";
            Row(UI.Label("下次上电"), power, persist, datum, storage);
            bench = UI.Button("下发示教范围", Sync.Teach);
            bench.ToolTip = "使用本表手动限位和舵机范围，允许 13 个点尚未教完。仅写 RAM，暂时禁用比赛";
            restoreWiring = UI.Button("恢复实车插座", RestoreWiring);
            restoreWiring.ToolTip = "只改草稿。旧 U10 屏幕改为 U14，舵机插座设为 PB4 雷达、PB5 夹爪、PB6 料盘";
            Row(UI.Label("上位机启动"), bench, restoreWiring);
            var axis = UI.Select(110, "5 回转", "6 升降", "7 伸缩");
            axes.Children.Add(UI.Button("读三轴每圈脉冲", Sync.ReadMotorSetup));
            axes.Children.Add(UI.Button("记录收车姿态", Sync.CaptureFolded));
            axes.Children.Add(axis);
            axes.Children.Add(UI.Button("当前位置填下限", () => Sync.CaptureLimit(axis.SelectedIndex, false)));
            axes.Children.Add(UI.Button("当前位置填上限", () => Sync.CaptureLimit(axis.SelectedIndex, true)));
            axes.Children.Add(UI.Button("回转末段 8 RPM", delegate {
                if (profile.Busy) return;
                profile.Edit(profile["finish_rpm[0]"],"8");
                Draw();
                Report("已填入 5 轴末段限速 8 RPM。请先下发示教参数，0 关闭分段。点动和按住不分段。",false);
            }));
            View.Children.Add(axes);
            vision.Children.Add(UI.Label("加工 1 空环"));
            vision.Children.Add(UI.Button("采对中点", () => Sync.CaptureVision(0)));
            vision.Children.Add(UI.Button("采回转 A", () => Sync.CaptureVision(1)));
            vision.Children.Add(UI.Button("采伸缩 B", () => Sync.CaptureVision(2)));
            vision.Children.Add(UI.Button("计算并填入", delegate {
                string issue = Sync.Vision.Apply();
                Draw();
                Report(issue ?? "四项已填入草稿，请用新的偏移复测方向与误差后再保存。", issue != null);
            }));
            vision.Children.Add(samples);
            vision.ToolTip = "固定车身和 6 轴。先对中，再单独微调 5 轴、回到中心后微调 7 轴。每点只读观察 15 秒。";
            View.Children.Add(vision);
            var options = new WrapPanel { Margin = new Thickness(0, 0, 0, 8) };
            measured.Margin = new Thickness(0, 0, 16, 0);
            options.Children.Add(measured);
            options.Children.Add(badge);
            capture = UI.Button("读取三轴填入该点", () => Sync.Capture(pose.SelectedIndex));
            teach.Children.Add(UI.Label("示教目标"));
            teach.Children.Add(pose);
            teach.Children.Add(capture);
            teach.Children.Add(HoldServoButton("张爪保持", 0, "open_us"));
            teach.Children.Add(HoldServoButton("夹紧保持", 0, "closed_us"));
            teach.Children.Add(HoldServoButton("转槽1", 1, "tray_us[0]"));
            teach.Children.Add(HoldServoButton("转槽2", 1, "tray_us[1]"));
            teach.Children.Add(HoldServoButton("转槽3", 1, "tray_us[2]"));
            teach.Children.Add(HoldServoButton("雷达伸出并保持", 2, "scan_out_us"));
            teach.Children.Add(HoldServoButton("雷达收回并保持", 2, "scan_in_us"));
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

        private void Row(params UIElement[] controls)
        {
            var panel = new WrapPanel { Margin = new Thickness(0, 0, 0, 8) };
            foreach (var item in controls) panel.Children.Add(item);
            View.Children.Add(panel);
        }

        private void Manual()
        {
            try {
                var dir = new DirectoryInfo(AppDomain.CurrentDomain.BaseDirectory);
                for (int i = 0; i < 3 && dir != null; i++, dir = dir.Parent) {
                    string file = Path.Combine(dir.FullName, "Docs", "实车标定手册.html");
                    if (!File.Exists(file)) continue;
                    Process.Start(new ProcessStartInfo(file) { UseShellExecute = true });
                    return;
                }
                Report("请把 Docs 文件夹与 Gongxun.exe 放在一起。", true);
            } catch (Exception ex) { Report("打开手册失败  " + ex.Message, true); }
        }

        private void Persist()
        {
            int mode = power.SelectedIndex;
            string issue = Sync.SaveProblem(mode);
            if (issue != null) { Report(issue, true); return; }
            string note = mode == 0 ? "上电仅恢复参数，三轴不建立参考点。" :
                "每次冷启动前先对齐三轴收车标记。软件无法检查实际摆放，摆错会导致坐标错误。";
            if (mode == 2) note += "\n进入待赛后，在“整场与单件”点“上位机启动”。请核对起点与所有实测项。";
            if (mode == BoardProfile.TeachMarks) note += "\n上电后启用手动示教，比赛任务保持禁用。";
            string prompt = "保存当前整表和实测勾选到主控 Flash？\n下次上电将" + BoardProfile.Modes[mode] +
                "。默认起点为 " + profile["zone"].Value + " 区。\n" + note +
                "\n写入期间请保持车辆静止和供电，确认 PWM 已释放。";
            if (MessageBox.Show(prompt, "保存断电档案", MessageBoxButton.OKCancel,
                                MessageBoxImage.Warning, MessageBoxResult.Cancel) == MessageBoxResult.OK && live())
                Sync.SaveToBoard(mode);
        }

        private void Datum()
        {
            if (MessageBox.Show("已手动对齐收车标记并停稳？\n将使用当前整表，替换三轴本次参考点和临时 A/B 点。" +
                "\n仅读取编码器，不会自动寻找零点。板上存档不变。",
                "按标记建立坐标", MessageBoxButton.OKCancel, MessageBoxImage.Warning,
                MessageBoxResult.Cancel) == MessageBoxResult.OK && live()) Sync.Datum();
        }

        internal void SelectRadar() { group.SelectedIndex=Array.IndexOf(profile.Groups,profile["scan_out_us"].Group); }

        internal void RefreshDraft() { if (!profile.Busy) Draw(); }

        private string Selected { get { return (string)group.SelectedItem; } }

        private Button HoldServoButton(string title, int role, string usKey)
        {
            return UI.Button(title, delegate {
                if (!profile.CanPulse(role)) { Report("请先下发示教范围或整表，让端口与安全脉宽一致。", true); return; }
                int port = profile["servo[" + role + "].port"].Value;
                if (port <= 0) { Report(title + "：该舵机端口设为 0（固定式）。", true); return; }
                Send("cfg hold " + port + " " + profile[usKey].Value);
            });
        }

        private void Report(string message, bool error)
        {
            if (Reported != null) Reported(message, error);
            Note.Text = message;
            Note.Foreground = error ? UI.Red : UI.Muted;
        }

        private void Badge()
        {
            badge.Text = "已测 " + profile.Measured.Count(g => g != "容错与联调") + " / 13" +
                (profile.Synced ? "   已同步    " : profile.BenchSynced ? "   手动示教    " : profile.Busy ? "   传输中    " : "   本地草稿    ");
            bool legacy = profile.WiringMismatch;
            restoreWiring.Visibility = legacy ? Visibility.Visible : Visibility.Collapsed;
            restoreWiring.IsEnabled = !profile.Busy;
            storage.Text = legacy ? "接线不符，请恢复实车插座后复测" : Sync.Board.Summary(profile);
            storage.Foreground = legacy || Sync.Board.Recovered ? UI.Red : UI.Muted;
            badge.Foreground = profile.Synced ? UI.Mint : UI.Gold;
        }

        internal void EnableControls()
        {
            bool idle = !profile.Busy;
            form.IsEnabled = group.IsEnabled = measured.IsEnabled = pose.IsEnabled = idle;
            upload.IsEnabled = download.IsEnabled = capture.IsEnabled = info.IsEnabled =
                persist.IsEnabled = bench.IsEnabled = datum.IsEnabled = axes.IsEnabled = teach.IsEnabled = idle && live();
            power.IsEnabled = idle;
            vision.IsEnabled = idle && live();
            cancel.IsEnabled = !idle;
            Badge();
        }

        private void Draw()
        {
            drawing = true;
            form.Children.Clear();
            measured.Visibility = Selected == "容错与联调" ? Visibility.Collapsed : Visibility.Visible;
            measured.IsChecked = profile.Measured.Contains(Selected);
            axes.Visibility = Selected == "三轴软限位" ? Visibility.Visible : Visibility.Collapsed;
            vision.Visibility = Selected == "视觉纠偏" ? Visibility.Visible : Visibility.Collapsed;
            samples.Text = Sync.Vision.State;
            bool hasPose = false;
            var columns = new System.Windows.Controls.Primitives.UniformGrid { Columns = 2 };
            foreach (var f in profile.Fields.Where(f => f.Group == Selected))
            {
                if (!hasPose && f.Key.StartsWith("pose[")) {
                    if (pose.SelectedIndex < 0 || profile["pose[" + pose.SelectedIndex + "].rotate"].Group != Selected)
                        pose.SelectedIndex = int.Parse(f.Key.Split('[', ']')[1]);
                    hasPose = true;
                }
                if (f.Key != "key_input") columns.Children.Add(FieldPanel(f));
            }
            teach.Visibility = hasPose ? Visibility.Visible : Visibility.Collapsed;
            form.Children.Add(columns);
            drawing = false;
            Badge();
        }

        private UIElement FieldPanel(RaceField f)
        {
            var panel = new DockPanel { Margin = new Thickness(0, 0, 12, 8) };
            if (f.Key.StartsWith("drive_x[")) {
                var choice=UI.Select(98,"Emm","X");
                choice.Tag=f.Key;
                choice.SelectedIndex=f.Value;
                choice.ToolTip="预期 FWType，需在驱动板菜单选择同一模式。下发仅配置主控，不写电机。";
                choice.SelectionChanged+=delegate {
                    if (drawing || choice.SelectedIndex<0) return;
                    profile.Edit(f,choice.SelectedIndex.ToString());
                    measured.IsChecked=false;
                    Badge();
                    Report(f.Label+" 已改。停机核对驱动板 FWType，先临时应用示教参数，再巡检。换臂轴模式后重新认标记。",false);
                };
                DockPanel.SetDock(choice,Dock.Right);
                panel.Children.Add(choice);
                panel.Children.Add(UI.Text(f.Label,13));
                return panel;
            }
            string initial;
            if (!profile.Unparsed.TryGetValue(f.Key, out initial)) initial = RaceProfile.Display(f, f.Value);
            var editor = UI.Entry(initial, 85);
            editor.Tag = f.Key;
            editor.ToolTip = f.Key + "   " + RaceProfile.Display(f, f.Min) + " 至 " +
                RaceProfile.Display(f, f.Max) + "    初值 " + RaceProfile.Display(f, f.Initial);
            if (f.Key.StartsWith("finish_rpm["))
                editor.ToolTip="0 关闭。1–4 按最低 5 RPM 执行。按目标定位时最后 0.02 圈降速，短距离全程限速。";
            if (f.Key == "tray_depth")
                editor.ToolTip = "从 6 轴安全高度沿下降方向计算的最大脉冲数。0 使用三个车槽中最浅的位置，独立设置更深的边界前须实测车内净空。";
            var unit = UI.Text(RaceProfile.Unit(f), 12, UI.Muted);
            unit.Width = 73;
            unit.TextWrapping = TextWrapping.Wrap;
            unit.ToolTip = unit.Text;
            var label = UI.Text(f.Label, 13);
            label.TextWrapping = TextWrapping.Wrap;
            label.ToolTip = editor.ToolTip;
            DockPanel.SetDock(unit, Dock.Right);
            var control = NumberEditor.Field(f, editor);
            DockPanel.SetDock(control, Dock.Right);
            panel.Children.Add(unit);
            panel.Children.Add(control);
            panel.Children.Add(label);
            if (profile.Invalid.Contains(f.Key)) editor.BorderBrush = UI.Red;
            editor.TextChanged += delegate {
                if (drawing) return;
                bool ok = profile.EditDisplay(f, editor.Text);
                editor.BorderBrush = ok ? UI.Mint : UI.Red;
                measured.IsChecked = false;
                Badge();
                bool scale = f.Key.EndsWith("].ppr", StringComparison.Ordinal) || f.Key == "lift_sign" || f.Key == "reach_sign";
                Report(!ok ? profile.InvalidMessage() : scale ?
                    "请重验三轴软限位、四组抓放点和视觉纠偏，确认后再下发。" :
                    f.Label + " 已编辑。下发前请核对单位、方向与实测值。", !ok);
            };
            return panel;
        }

        private void Download()
        {
            if (MessageBox.Show("完整读回后，将用主控当前值替换本地草稿。继续读取吗？",
                    "读回标定参数", MessageBoxButton.OKCancel, MessageBoxImage.Question) == MessageBoxResult.OK)
                Sync.Download();
        }

        private void RestoreWiring()
        {
            if (profile.Busy || !profile.WiringMismatch) return;
            bool servos = profile.ServoMismatch;
            bool screen = profile["screen_port"].Value == 5;
            profile.RestorePorts();
            group.SelectedIndex = Array.IndexOf(profile.Groups, servos ? "夹爪舵机" : "车载显示");
            Draw();
            Report("已改草稿，尚未下发。请复测" + (servos ? " PB4 雷达、PB5 夹爪、PB6 料盘" : "") +
                   (screen ? " U14 串口屏" : "") + "。", false);
        }

        private void Load()
        {
            if (profile.Busy) return;
            var dialog = new OpenFileDialog { Filter = "工创搬运 v2 档案|*.gx2" };
            if (dialog.ShowDialog() != true) return;
            try {
                profile.Load(dialog.FileName);
                Draw();
                if (profile.WiringMismatch) { Report(RaceMessages.Text("wiring"), true); return; }
                Report("已加载 " + Path.GetFileName(dialog.FileName) + "。请检查是否对应本车和本次原点。", false);
            }
            catch (Exception e) { Report(e.Message, true); }
        }

        private void Save()
        {
            if (profile.Busy) return;
            var dialog = new SaveFileDialog {
                Filter = "工创搬运 v2 档案|*.gx2", FileName = "实车标定-" + DateTime.Now.ToString("yyyyMMdd-HHmm")
            };
            if (dialog.ShowDialog() != true) return;
            try { profile.Save(dialog.FileName); Report("已保存到 " + dialog.FileName, false); }
            catch (Exception e) { Report(e.Message, true); }
        }

        public override void Reset()
        {
            base.Reset();
            Sync.Reset();
            power.SelectedIndex = 0;
            Draw();
            EnableControls();
        }

        public override void Receive(Frame f, long now)
        {
            Sync.Receive(f);
            if (f.Type == "PARAM" || f.Type == "DATUM") {
                Sample(now);
                if (f.Type == "PARAM" && (f.Get("state") == "info" || f.Get("state") == "saved") &&
                    Sync.Board.Known && Sync.Board.Generation > 0) power.SelectedIndex = Sync.Board.Mode;
                if (f.Type == "PARAM" && f.Get("state") == "info" && !profile.Busy && Sync.Board.Known) {
                    int id;
                    if (int.TryParse(f.Get("lastaxis"), out id) && id > 0)
                        Report("上次认标记在 " + id + " 号轴中断，" + RaceMessages.Text(f.Get("lastdatum")), true);
                    else Report("当前 RAM 校验值 " + f.Get("hash") + "，板上存档校验值 " + f.Get("saved") +
                        "。查存档保留电脑草稿，读回主控才替换。", false);
                }
                Badge();
            }
        }
    }
}
