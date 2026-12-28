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
        private readonly TextBlock ram = UI.Text("", 12, UI.Muted);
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
                "初值仅供演练。应用到 RAM 后可临时调试，冷启动使用主控存档。设置参考位置前须手动对齐三轴收车标记。")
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
            upload = UI.Button("临时应用整表", Sync.Upload);
            upload.ToolTip = "应用草稿整表，本次在主控 RAM 中生效";
            download = UI.Button("从主控读回", Download);
            cancel = UI.Button("取消传输", Sync.Cancel);
            info = UI.Button("查询主控存档", () => Send("cfg info"));
            var status = new StackPanel { Margin = new Thickness(0, 0, 0, 8) };
            var draftStatus = new WrapPanel();
            badge.Margin = new Thickness(0, 0, 18, 0);
            draftStatus.Children.Add(badge);
            draftStatus.Children.Add(ram);
            status.Children.Add(draftStatus);
            storage.TextWrapping = TextWrapping.Wrap;
            status.Children.Add(storage);
            View.Children.Insert(1, status);
            Add(UI.Label("电脑文件"), UI.Button("从电脑载入", Load), UI.Button("保存到电脑", Save),
                UI.Button("实测手册", Manual));
            persist = UI.Button("保存到主控（断电保留）", Persist, true);
            datum = UI.Button("将当前姿态设为参考位置", Datum);
            datum.ToolTip = "手动对齐三处收车标记后，把当前位置对应到草稿中的收车坐标";
            bench = UI.Button("临时应用示教参数", Sync.Teach);
            bench.ToolTip = "在主控 RAM 中启用手动限位和舵机范围，可继续示教未完成的点。比赛暂时禁用";
            Row(UI.Label("主控 RAM"), bench, upload, download, cancel);
            Row(UI.Label("下次上电"), power, persist, info);
            restoreWiring = UI.Button("恢复实车插座", RestoreWiring);
            restoreWiring.ToolTip = "只改草稿。旧 U10 屏幕改为 U14，舵机插座设为 PB4 雷达、PB5 夹爪、PB6 料盘";
            measured.Margin = new Thickness(0, 0, 16, 0);
            Row(UI.Label("标定分组"), group, measured, datum, restoreWiring);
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
            teach.Margin = new Thickness(0, 0, 0, 8);
            View.Children.Add(teach);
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
                if (!profile.CanPulse(role)) { Report("请先临时应用示教参数或整表，让端口与安全脉宽一致。", true); return; }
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
            badge.Text = "电脑草稿 · 已实测 " + profile.Measured.Count(g => g != "容错与联调") + " / " +
                profile.Groups.Count(g => g != "容错与联调") + " 组";
            string ramState = "未确认";
            if (profile.Busy) ramState = "操作中";
            else if (profile.BoardHash.HasValue) ramState = "整表 · " + (profile.Synced ? "与草稿一致" : "与草稿不同");
            else if (profile.BenchHash.HasValue) ramState = "示教参数 · " + (profile.BenchSynced ? "与草稿一致" : "与草稿不同");
            ram.Text = "主控 RAM · " + ramState;
            ram.Foreground = profile.BenchSynced ? UI.Mint : UI.Muted;
            bool legacy = profile.WiringMismatch;
            restoreWiring.Visibility = legacy ? Visibility.Visible : Visibility.Collapsed;
            restoreWiring.IsEnabled = !profile.Busy;
            UI.DisabledReason(restoreWiring, "请先完成或取消当前参数操作。");
            storage.Text = "主控存档 · " + Sync.Board.Summary(profile) +
                (legacy ? "   ·   接线不符，请恢复实车插座后复测" : "");
            storage.Foreground = legacy || Sync.Board.Recovered ? UI.Red : UI.Muted;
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
            string reason = !idle ? "请先完成或取消当前参数操作。" : "请连接实车。";
            foreach (var button in new[] { upload, download, info, persist, bench, datum })
                UI.DisabledReason(button, button.IsEnabled ? null : reason);
            foreach (var button in axes.Children.OfType<Button>().Concat(teach.Children.OfType<Button>())
                         .Concat(vision.Children.OfType<Button>()))
                UI.DisabledReason(button, button.IsEnabled ? null : reason);
            UI.DisabledReason(cancel, "当前没有可取消的参数操作。");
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
                Report("已载入电脑草稿 " + Path.GetFileName(dialog.FileName) + "。请检查是否对应本车和本次原点。", false);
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
            try { profile.Save(dialog.FileName); Report("已保存到电脑 " + dialog.FileName, false); }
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
                        "。如需用主控当前值替换电脑草稿，请选“从主控读回”。", false);
                }
                Badge();
            }
        }
    }
}
