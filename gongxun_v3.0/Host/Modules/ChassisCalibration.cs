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
        private readonly TextBox tape = UI.Entry("", 75);
        private readonly TextBlock fitInfo = UI.Text("", 12, UI.Muted);
        private readonly TextBlock fitStatus = UI.Text("", 12, UI.Gold);
        private Button record, undo, applyFit, push, reuseFitTape;
        private bool uploading;
        private string pendingScale;
        private string distanceFitIssue;

        private void BuildCalibration()
        {
            var row = new WrapPanel { Margin = new Thickness(0, 0, 0, 3) };
            tape.ToolTip = "用车体同一基准点测量沿目标方向的实际移动距离，回车记录标定距离。";
            tape.KeyDown += delegate(object sender, KeyEventArgs e) {
                if (e.Key == Key.Enter) { e.Handled = true; Record(); }
            };
            record = UI.Button("记录标定距离", Record, true);
            reuseFitTape = UI.Button("复用卷尺行程", delegate {
                if (distanceSample==null || !ReferenceEquals(fit.Pending,distanceSample) || !record.IsEnabled) return;
                UpdateFit(CopyDistanceTape(tape,6500) ?? "已填入本次定距的卷尺行程。核对后可记录标定距离。");
            });
            undo = UI.Button("改上一趟", delegate {
                if (fit.Count == 0 || fit.Pending != null) return;
                fit.Undo();
                recordedTape=null;
                tape.Text = fit.Pending.Tape.ToString(System.Globalization.CultureInfo.InvariantCulture);
                UpdateFit(null);
                tape.Focus();
                tape.SelectAll();
            });
            applyFit = UI.Button("采纳并下发", delegate {
                if (held != null || !hasSerial() || profile.Busy) return;
                bool teaching=profile.BenchSynced && !profile.Synced;
                string error = fit.Apply();
                if (error != null) { UpdateFit(error); return; }
                UploadForTest(teaching);
            });
            applyFit.ToolTip = "更新草稿，按当前示教或整表模式下发到 RAM。保留原 Flash 存档，不自动试跑";
            push = UI.Button("临时应用整表", ()=>UploadForTest(false));
            var skip = UI.Button("跳过本趟", delegate {
                if (held != null || profile.Busy || fit.Pending == null) return;
                fit.Skip();
                tape.Clear();
                UpdateFit("已跳过未记录的一趟，已录入的测量保留。");
            });
            var clear = UI.Button("清空", () => { fit.Clear(); recordedTape=null; tape.Clear(); UpdateFit(null); });
            foreach (var item in new UIElement[] { UI.Label("卷尺实测 mm"), tape, record, reuseFitTape, undo, skip, clear, applyFit, push })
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

        private void UploadForTest(bool teaching)
        {
            if (held != null || profile.Busy || !hasSerial()) return;
            if (profile.Invalid.Count != 0) { UpdateFit(profile.InvalidMessage()); return; }
            uploading = true;
            monitor.IsChecked = false;
            if (teaching) sync.Teach(); else sync.Upload();
        }

        private void Synced()
        {
            if (profile.Busy) {
                if (uploading) UpdateFit("正在下发参数，请稍候。");
                return;
            }
            if (profile.BenchSynced) {
                string restored = String.Concat(Enumerable.Range(0,4).Select(i =>
                    profile["motor_sign[" + i + "]"].Value > 0 ? "+" : "-"));
                if (signs.Text != restored) signs.Text = restored;
                foreach (var entry in gainInputs)
                    entry.Value.Text = RaceProfile.Display(profile[entry.Key],profile[entry.Key].Value);
                strafeScale.Text = (profile["strafe_pct"].Value / 100m).ToString("0.00",
                    System.Globalization.CultureInfo.InvariantCulture);
            }
            if (!fit.Current) { fit.Clear(); tape.Clear(); }
            UpdateFit(!uploading ? null : profile.BenchSynced ? "已应用到 RAM。请复测，合格后去“参数与示教”保存。" :
                "下发未成功，请到“参数与示教”查看原因。");
            uploading = false;
        }

        private void UpdateFit(string note)
        {
            var sample = fit.Pending;
            bool idle = held == null && !profile.Busy && !Experimental;
            record.IsEnabled = tape.IsEnabled = idle && sample != null && fit.Current;
            reuseFitTape.Visibility=record.IsEnabled && HasDistanceTape(distanceCompletion) && ReferenceEquals(sample,distanceSample) ?
                Visibility.Visible : Visibility.Collapsed;
            undo.IsEnabled = applyFit.IsEnabled = idle && sample == null && fit.Count > 0 && fit.Current;
            push.IsEnabled = idle && hasSerial();
            string reason=Experimental?"请切回编码器定位进行距离标定。":!idle?"请先停稳并等待本次操作结束。":
                !fit.Current?"先同步参数，再跑一趟定距。":null;
            UI.DisabledReason(record,reason ?? "定距自动停车后，填写本趟卷尺实测距离。");
            UI.DisabledReason(undo,reason ?? (sample!=null?"先处理本趟读数。":"还没有已记录的标定距离。"));
            UI.DisabledReason(applyFit,reason ?? "先记录定距结果，处理当前未记录的读数。");
            UI.DisabledReason(push,reason ?? "请连接实车串口。");
            fitStatus.Text = Experimental ? "纯 IMU 和航向卡尔曼数据用于定位对比。切回编码器定位后可标定轮径和补偿。" : note ?? (sample != null ?
                "向" + sample.Direction + "  " + sample.Goal + " mm    编码器 " + sample.Encoder + " mm    横偏 " +
                sample.Cross + " mm    " + (sample.Peak < 0 ? "无连续航向" : "最大偏角 " +
                (sample.Peak/1000m).ToString("0.00") + "°") + "    填入卷尺读数后按回车。" :
                profile.Synced ? "整表已同步。按住定距按钮至自动停车，松手中断不计入。" :
                profile.BenchSynced ? "示教参数已同步，采纳结果时仍按示教模式下发。" :
                "如需标定，请先临时应用示教参数或整表，或读回主控。");
            fitInfo.Text = fit.Summary;
        }

        private void Record()
        {
            if (!record.IsEnabled || held != null) return;
            bool sameRun=HasDistanceTape(distanceCompletion) && ReferenceEquals(distanceSample,fit.Pending);
            string issue = fit.Record(tape.Text);
            if (issue == null) {
                if (sameRun) recordedTape=tape.Text;
                tape.Clear();
            }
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
            UpdateFit("已把本次调试值同步到电脑草稿，需应用整表后才用于比赛。");
        }
    }
}
