using System;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;

namespace Gongxun.Host
{
    internal sealed partial class ChassisPage
    {
        private readonly RaceProfile profile;
        private readonly RaceSync sync;
        private readonly DistanceFit fit;
        private readonly TextBox signs = UI.Entry("+-+-", 65);
        private TextBox lockP, lockD;
        private readonly TextBox tape = UI.Entry("", 75);
        private readonly TextBlock fitInfo = UI.Text("", 12, UI.Muted);
        private readonly TextBlock fitStatus = UI.Text("", 12, UI.Gold);
        private Button record, undo, applyFit, push;
        private bool uploading;
        private string pendingScale, pendingP, pendingD;

        private void BuildCalibration()
        {
            var row = new WrapPanel { Margin = new Thickness(0, 0, 0, 3) };
            tape.ToolTip = "用车体同一基准点测量沿目标方向的实际移动距离，回车记一趟";
            tape.KeyDown += delegate(object sender, KeyEventArgs e) {
                if (e.Key == Key.Enter) { e.Handled = true; Record(); }
            };
            record = UI.Button("记一趟", Record, true);
            undo = UI.Button("改上一趟", delegate {
                if (fit.Count == 0 || fit.Pending != null) return;
                fit.Undo();
                tape.Text = fit.Pending.Tape.ToString(System.Globalization.CultureInfo.InvariantCulture);
                UpdateFit(null);
                tape.Focus();
                tape.SelectAll();
            });
            applyFit = UI.Button("采纳并下发", delegate {
                if (held != null || !hasSerial() || profile.Busy) return;
                string error = fit.Apply();
                if (error != null) { UpdateFit(error); return; }
                UploadForTest();
            });
            applyFit.ToolTip = "更新草稿，应用整表到 RAM，保留原 Flash 存档。不会自动试跑";
            push = UI.Button("下发整表到 RAM", UploadForTest);
            var skip = UI.Button("跳过本趟", delegate {
                if (held != null || profile.Busy || fit.Pending == null) return;
                fit.Skip();
                tape.Clear();
                UpdateFit("已跳过未记录的一趟，已录入的测量保留。");
            });
            var clear = UI.Button("清空", () => { fit.Clear(); tape.Clear(); UpdateFit(null); });
            foreach (var item in new UIElement[] { UI.Label("卷尺实测 mm"), tape, record, undo, skip, clear, applyFit, push })
                row.Children.Add(item);
            fitInfo.TextWrapping = fitStatus.TextWrapping = TextWrapping.Wrap;
            var panel = new StackPanel();
            panel.Children.Add(row);
            panel.Children.Add(fitStatus);
            panel.Children.Add(fitInfo);
            panel.Margin = new Thickness(0, 0, 0, 7);
            View.Children.Add(panel);
            sync.Updated += Synced;
            UpdateFit(null);
        }

        internal void RefreshCalibration()
        {
            if (!fit.Current) { fit.Clear(); tape.Clear(); }
            if (held == null && !uploading) UpdateFit(null);
        }

        private void UploadForTest()
        {
            if (held != null || profile.Busy || !hasSerial()) return;
            if (profile.Invalid.Count != 0) { UpdateFit(profile.InvalidMessage()); return; }
            uploading = true;
            monitor.IsChecked = false;
            sync.Upload();
        }

        private void Synced()
        {
            if (profile.Busy) {
                if (uploading) UpdateFit("正在下发整表，请稍候。");
                return;
            }
            if (profile.Synced) {
                string restored = String.Concat(Enumerable.Range(0,4).Select(i =>
                    profile["motor_sign[" + i + "]"].Value > 0 ? "+" : "-"));
                if (signs.Text != restored) signs.Text = restored;
                lockP.Text = RaceProfile.Display(profile["kp100"], profile["kp100"].Value);
                lockD.Text = RaceProfile.Display(profile["kd100"], profile["kd100"].Value);
                strafeScale.Text = (profile["strafe_pct"].Value / 100m).ToString("0.00",
                    System.Globalization.CultureInfo.InvariantCulture);
            }
            if (!fit.Current) { fit.Clear(); tape.Clear(); }
            UpdateFit(!uploading ? null : profile.Synced ? "已应用到 RAM。请复测，合格后去“参数与示教”保存。" :
                "下发未成功，请到“参数与示教”查看原因。");
            uploading = false;
        }

        private void UpdateFit(string note)
        {
            var sample = fit.Pending;
            bool idle = held == null && !profile.Busy;
            record.IsEnabled = tape.IsEnabled = idle && sample != null && fit.Current;
            undo.IsEnabled = applyFit.IsEnabled = idle && sample == null && fit.Count > 0 && fit.Current;
            push.IsEnabled = idle && hasSerial();
            fitStatus.Text = note ?? (sample != null ?
                "向" + sample.Direction + "  " + sample.Goal + " mm    编码器 " + sample.Encoder + " mm    横偏 " +
                sample.Cross + " mm    " + (sample.Peak < 0 ? "无连续航向" : "最大偏角 " +
                (sample.Peak/1000m).ToString("0.00") + "°") + "    填入卷尺读数后按回车。" :
                profile.Synced ? "整表已同步。按住定距按钮至自动停车，松手中断不计入。" :
                "如需标定，请先下发整表，或在“参数与示教”读回主控。");
            fitInfo.Text = fit.Summary;
        }

        private void Record()
        {
            if (!record.IsEnabled || held != null) return;
            string issue = fit.Record(tape.Text);
            if (issue == null) tape.Clear();
            UpdateFit(issue);
            fitInfo.BringIntoView();
        }

        internal void SetWheelSign(int index, bool positive)
        {
            if (held != null || profile.Busy || index < 0 || index > 3) return;
            SetDraft("motor_sign[" + index + "]", positive ? "1" : "-1");
            signsConfirmed = false;
            signs.Text = String.Concat(Enumerable.Range(0,4).Select(i =>
                profile["motor_sign[" + i + "]"].Value > 0 ? "+" : "-"));
        }

        private void SetDraft(string key, string number)
        {
            if (profile.Busy || number == profile[key].Value.ToString()) return;
            profile.Edit(profile[key], number);
            fit.Clear();
            tape.Clear();
            UpdateFit("已把本次调试值同步到电脑草稿，需下发整表后才用于比赛。");
        }
    }
}
