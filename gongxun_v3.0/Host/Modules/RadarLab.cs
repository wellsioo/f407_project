using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net;
using System.Text;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Shapes;
using System.Windows.Threading;
using Microsoft.Win32;
using Path = System.IO.Path;

namespace Gongxun.Host
{
    // The STM32 controls the deployment mechanism. This panel only requests a measurement from the Pi.
    internal sealed class RadarLab : StackPanel
    {
        private const double PlotSize = 224, PlotLeft = 34, PlotTop = 12;
        private readonly RadarRecord[] records = { new RadarRecord(1), new RadarRecord(2) };
        private readonly ComboBox zone = UI.Select(98, "启停区 1", "启停区 2");
        private readonly ComboBox point = UI.Select(186);
        private readonly ComboBox mapSource = UI.Select(130, "标定扫描", "验证复扫");
        private readonly ComboBox pasteFor = UI.Select(130, "标定扫描", "验证复扫");
        private readonly TextBox x = UI.Entry("", 64), y = UI.Entry("", 64), tolerance = UI.Entry("30", 58);
        private readonly TextBox pasted = UI.Entry("", 240), truth = UI.Entry("", 240);
        private readonly TextBlock status = UI.Text("", 13, UI.Accent);
        private readonly TextBlock fitSummary = UI.Text("", 13, UI.Light);
        private readonly TextBlock readiness = UI.Text("", 12, UI.Gold);
        private readonly TextBlock compareSummary = UI.Text("", 13, UI.Light);
        private readonly Canvas plot = new Canvas { Width = 274, Height = 265, ClipToBounds = true };
        private readonly ListBox details = new ListBox {
            Height = 124, FontFamily = UI.Mono, Background = UI.Panel, Foreground = UI.Light
        };
        private readonly Button scanButton, verifyButton, applyButton, addButton, removeButton, saveButton,
            loadButton, pasteButton;
        private RadarFit fit;
        internal bool Pending { get { return busy; } }
        internal string GuideText {
            get {
                if (busy) return "等待树莓派响应，保持车身和场地不动。";
                if (Record.Calibration==null) return "选启停区 → 确认雷达伸出且车身静止 → 采集标定点。独立供电可脱机采集。";
                if (Record.Pairs.Count<3) return "逐个选雷达点，输入尺量柱心坐标并保存配对。还需至少 "+(3-Record.Pairs.Count)+" 个分散的点。";
                if (fit!=null && Record.SavedTransform==fit.Transform.Query(Record.Zone) && Record.Verification!=null)
                    return "核对复扫时间、误差、漏检和误报，换区需单独验证。结束后目视确认雷达收回。";
                return readiness.Text;
            }
        }
        private bool busy, editing;
        private int currentTolerance;
        private uint operationId;

        internal Func<string> Interlock { get; set; }
        internal event Action<Frame> TrialEvidence;

        private RadarRecord Record { get { return records[zone.SelectedIndex]; } }

        internal RadarLab()
        {
            scanButton = UI.Button("采集标定点", () => Scan(false), true);
            verifyButton = UI.Button("复扫验证", () => Scan(true));
            applyButton = UI.Button("确认并保存到树莓派", Apply, true);
            saveButton = UI.Button("保存记录", Save);
            loadButton = UI.Button("导入本区记录", Load);
            addButton = UI.Button("保存配对", AddPair);
            removeButton = UI.Button("移除配对", RemovePair);
            pasteButton = UI.Button("载入坐标", Paste);

            Children.Add(Line(zone, scanButton, verifyButton, saveButton, loadButton,
                UI.Label("允许误差 mm"), tolerance));
            Children.Add(Note(status));
            Children.Add(Line(point, UI.Label("尺量 X"), x, UI.Label("Y"), y, addButton, removeButton));
            Children.Add(Note(UI.Text("以场地左下角为原点输入柱心，单位 mm。选择雷达点配对至少三个分布开的柱心。", 12, UI.Muted)));
            Children.Add(Note(fitSummary));
            Children.Add(Line(applyButton, readiness));

            var content = new Grid { Margin = new Thickness(0, 5, 0, 4) };
            content.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
            content.ColumnDefinitions.Add(new ColumnDefinition());
            var map = new StackPanel { Margin = new Thickness(0, 0, 12, 0) };
            map.Children.Add(Line(mapSource));
            map.Children.Add(plot);
            map.Children.Add(Note(UI.Text("浅蓝 雷达点   白色 实测点\n绿色 已配对   橙色 未匹配", 12, UI.Muted)));
            content.Children.Add(map);
            var right = new StackPanel();
            Grid.SetColumn(right, 1);
            right.Children.Add(Note(compareSummary));
            right.Children.Add(details);
            right.Children.Add(Note(UI.Text("复扫实测柱心，每行 X Y。留空沿用标定柱心。", 12, UI.Muted)));
            ConfigureInput(truth);
            right.Children.Add(truth);
            content.Children.Add(right);
            Children.Add(content);

            var manual = new StackPanel();
            manual.Children.Add(Line(pasteFor, pasteButton));
            manual.Children.Add(Note(UI.Text("每行原始 X Y，或粘贴完整 RAW 回包。导入与粘贴可用于离线比较。", 12, UI.Muted)));
            ConfigureInput(pasted);
            manual.Children.Add(pasted);
            Children.Add(new Expander { Header = "手工录入或粘贴原始扫描", Foreground = UI.Light,
                Content = manual, Margin = new Thickness(0, 4, 0, 6) });

            zone.SelectionChanged += delegate { LoadRecord(); Show(null); };
            mapSource.SelectionChanged += delegate { Render(); };
            point.SelectionChanged += delegate { FillPair(); };
            tolerance.TextChanged += delegate { if (!editing) Render(); };
            truth.TextChanged += delegate { if (!editing) Render(); };
            var timer = new DispatcherTimer { Interval = TimeSpan.FromSeconds(5) };
            timer.Tick += delegate { UpdateActions(); };
            Loaded += delegate { UpdateActions(); timer.Start(); };
            Unloaded += delegate { timer.Stop(); };
            LoadRecord();
            Show(null);
        }

        private static WrapPanel Line(params UIElement[] elements)
        {
            var row = new WrapPanel { Margin = new Thickness(0, 0, 0, 6) };
            foreach (UIElement item in elements) row.Children.Add(item);
            return row;
        }

        private static TextBlock Note(TextBlock note)
        {
            note.TextWrapping = TextWrapping.Wrap;
            note.Margin = new Thickness(0, 0, 0, 6);
            return note;
        }

        private static void ConfigureInput(TextBox input)
        {
            input.Width = Double.NaN;
            input.MinWidth = 90;
            input.Height = 80;
            input.AcceptsReturn = true;
            input.VerticalScrollBarVisibility = ScrollBarVisibility.Auto;
        }

        private void Show(string message, bool failed = false)
        {
            status.Text = message ?? "车停稳且雷达已伸出后采集。若雷达独立供电，可脱机标定。";
            status.Foreground = failed ? UI.Red : UI.Accent;
        }

        private void LoadRecord()
        {
            editing = true;
            tolerance.Text = Record.Tolerance.ToString(CultureInfo.InvariantCulture);
            truth.Text = String.Join(Environment.NewLine, Record.Truth.Select(p => p.ToString()));
            pasted.Clear();
            mapSource.SelectedIndex = Record.Verification == null ? 0 : 1;
            editing = false;
            FillScan(0);
        }

        private void FillScan(int selected)
        {
            RadarScan data = Record.Calibration;
            point.ItemsSource = data == null ? new string[0] :
                data.Points.Select((p, i) => RadarPoint.Formattable("#{0}   ({1}, {2})", i + 1, p.X, p.Y)).ToArray();
            point.SelectedIndex = point.Items.Count == 0 ? -1 : Math.Min(selected, point.Items.Count - 1);
            FillPair();
        }

        private void FillPair()
        {
            RadarPoint measured;
            bool selected = Record.Pairs.TryGetValue(point.SelectedIndex, out measured);
            x.Text = selected ? measured.X.ToString(CultureInfo.InvariantCulture) : "";
            y.Text = selected ? measured.Y.ToString(CultureInfo.InvariantCulture) : "";
            Render();
        }

        private void AddPair()
        {
            int selected = point.SelectedIndex;
            if (busy || selected < 0) return;
            try {
                RadarPoint measured = RadarPoint.Parse(x.Text, y.Text, true);
                if (Record.Pairs.Any(p => p.Key != selected && p.Value.Equals(measured)))
                    throw new FormatException("这个实测柱心已经配对。");
                Record.Pairs[selected] = measured;
                mapSource.SelectedIndex = 0;
                int next = Enumerable.Range(0, point.Items.Count)
                    .Skip(selected + 1).FirstOrDefault(i => !Record.Pairs.ContainsKey(i));
                if (next > selected) point.SelectedIndex = next;
                Show("已记录 #" + (selected + 1) + " 的实测柱心。");
                Render();
            } catch (FormatException error) {
                Show(error.Message, true);
            }
        }

        private void RemovePair()
        {
            if (!busy && Record.Pairs.Remove(point.SelectedIndex)) FillPair();
        }

        private void Render()
        {
            if (editing) return;
            currentTolerance = 0;
            int mm;
            if (RadarScan.SmallInt(tolerance.Text, 1, 2400, out mm)) {
                Record.Tolerance = mm;
                currentTolerance = mm;
            }

            fit = null;
            string fitDetail = "";
            if (Record.Calibration != null && Record.Pairs.Count >= 3) {
                try {
                    fit = RadarFit.Estimate(Record.Calibration.Points, Record.Pairs);
                    RadarTransform f = fit.Transform;
                    fitDetail = RadarPoint.Formattable(
                        "\n交换 XY {0}   反 X {1}   反 Y {2}   平移 ({3}, {4}) mm\nRMS {5:F1} mm   最大残差 {6:F1} mm   次优 RMS {7:F1} mm",
                        Yes(f.Swap), Yes(f.FlipX), Yes(f.FlipY), f.BiasX, f.BiasY, fit.Rms, fit.Errors.Max(), fit.SecondRms);
                } catch (ArgumentException error) { fitDetail = "\n" + error.Message; }
            }
            string collection = Record.Calibration == null ? "未采集标定扫描" : ScanLabel(Record.Calibration);
            fitSummary.Text = collection + "   已配对 " + Record.Pairs.Count + " 点" + fitDetail;
            RenderComparison();
            UpdateActions();
        }

        private static string Yes(bool flag) { return flag ? "是" : "否"; }

        private static string ScanLabel(RadarScan scan)
        {
            string time = scan.Collected.HasValue ? " · " + scan.Collected.Value.ToLocalTime().ToString("MM-dd HH:mm:ss") : "";
            return (scan.Live ? "本次实扫" : "离线数据") + " " + scan.Points.Length + " 点" + time;
        }

        private string BlockApply()
        {
            if (currentTolerance == 0) return "允许误差需填写 1 至 2400 的毫米整数。";
            if (fit == null) return "完成三个及以上的有效配对后生成标定参数。";
            string invalid = fit.Reject(currentTolerance);
            if (invalid != null) return invalid;
            if (!Record.Calibration.Fresh(DateTimeOffset.UtcNow))
                return "应用需使用当前页、当前区最近 20 分钟内的实扫。";
            if (Record.SavedTransform == fit.Transform.Query(Record.Zone))
                return "树莓派已确认保存本组参数，可复扫验证。";
            return null;
        }

        private void UpdateActions()
        {
            string blocked = BlockApply();
            readiness.Text = busy ? "正在等待派端响应" : blocked ?? "拟合可用，核对方向及误差后保存。";
            applyButton.IsEnabled = !busy && blocked == null;
            scanButton.IsEnabled = verifyButton.IsEnabled = loadButton.IsEnabled = pasteButton.IsEnabled = zone.IsEnabled = !busy;
            saveButton.IsEnabled = !busy && (Record.Calibration != null || Record.Verification != null);
            point.IsEnabled = !busy && point.Items.Count > 0;
            x.IsEnabled = y.IsEnabled = addButton.IsEnabled = !busy && point.SelectedIndex >= 0;
            removeButton.IsEnabled = !busy && Record.Pairs.ContainsKey(point.SelectedIndex);
            UI.DisabledReason(applyButton,readiness.Text);
            UI.DisabledReason(saveButton,busy ? "请等待采集完成。" : "请先采集或载入本区扫描。");
            UI.DisabledReason(addButton,busy ? "请等待采集完成。" : "先采集并选中一个柱心。");
            UI.DisabledReason(removeButton,"请先选择已有配对的柱心。");
            tolerance.IsEnabled = truth.IsEnabled = pasted.IsEnabled = pasteFor.IsEnabled = !busy;
        }

        private RadarPoint[] GroundTruth()
        {
            RadarPoint[] entered = RadarScan.PointsFromLines(RadarScan.Lines(truth.Text), true);
            if (entered.Distinct().Count() != entered.Length) throw new FormatException("复扫实测清单有重复柱心。");
            return entered;
        }

        private RadarComparison Compare(out RadarPoint[] reference, out RadarPoint[] result)
        {
            reference = GroundTruth();
            Record.Truth = reference;
            if (reference.Length == 0) reference = Record.Pairs.Values.ToArray();
            RadarScan scan = Record.Verification;
            result = scan == null ? new RadarPoint[0] : scan.Points;
            if (scan == null || fit == null || currentTolerance == 0 || fit.Reject(currentTolerance) != null) return null;
            result = scan.Points.Select(fit.Transform.Apply).ToArray();
            return reference.Length == 0 ? null : RadarComparison.Compare(reference, result, currentTolerance);
        }

        private void RenderComparison()
        {
            RadarPoint[] reference, result;
            RadarComparison comparison;
            string validationError = null;
            try { comparison = Compare(out reference, out result); }
            catch (FormatException error) {
                reference = new RadarPoint[0];
                result = Record.Verification == null ? new RadarPoint[0] : Record.Verification.Points;
                comparison = null;
                validationError = error.Message;
            }

            if (mapSource.SelectedIndex == 1) {
                var scan = Record.Verification;
                compareSummary.Text = scan == null ? "完成标定后复扫，与尺量的全部柱心比较。" :
                    ScanLabel(scan) + (comparison == null ? "\n待有效拟合、允许误差和实测清单。" :
                    RadarPoint.Formattable("\n匹配 {0}/{1}   漏检候选 {2}   未匹配回波 {3}",
                        comparison.Matched.Count(j => j >= 0), reference.Length,
                        comparison.Matched.Count(j => j < 0), comparison.Extra.Length));
                if (comparison != null && comparison.Overlap) compareSummary.Text += "\n候选重叠，请核对配对。";
                if (comparison != null && Record.SavedTransform != fit.Transform.Query(Record.Zone))
                    compareSummary.Text += "\n使用当前拟合预览。";
                if (comparison != null && comparison.Extra.Any(j => !result[j].InField))
                    compareSummary.Text += "\n存在变换后越界回波，派端将拒绝该地图。";
                details.ItemsSource = comparison == null ? result.Select((p, i) => "#" + (i + 1) + " 原始 " + p).ToArray() :
                    reference.Select((p, i) => comparison.Matched[i] < 0 ? p + "   未检出" :
                        RadarPoint.Formattable("{0} → {1}   {2:F1} mm", p,
                            result[comparison.Matched[i]], comparison.Distances[i])).Concat(
                            comparison.Extra.Select(j => result[j] + "   未匹配回波")).ToArray();
                PaintMap(result, comparison == null ? new RadarPoint[0] : reference,
                    comparison == null ? new int[0] : comparison.Matched, comparison != null, -1);
            } else {
                compareSummary.Text = "配对清单与各点残差";
                details.ItemsSource = Record.Pairs.Select((p, i) => RadarPoint.Formattable("#{0} → {1}{2}",
                    p.Key + 1, p.Value, fit == null ? "" : RadarPoint.Formattable("   {0:F1} mm", fit.Errors[i]))).ToArray();
                RadarPoint[] raw = Record.Calibration == null ? new RadarPoint[0] : Record.Calibration.Points;
                PaintMap(fit == null ? raw : raw.Select(fit.Transform.Apply).ToArray(),
                    fit == null ? new RadarPoint[0] : Record.Pairs.Values.ToArray(),
                    fit == null ? new int[0] : Record.Pairs.Keys.ToArray(), fit != null, point.SelectedIndex);
            }
            if (validationError != null) compareSummary.Text += "\n" + validationError;
        }

        private void PaintMap(RadarPoint[] seen, RadarPoint[] known, int[] matches, bool transformed, int selected)
        {
            plot.Children.Clear();
            int low = seen.Aggregate(0, (n, p) => Math.Min(n, Math.Min(p.X, p.Y)));
            int high = seen.Aggregate(2400, (n, p) => Math.Max(n, Math.Max(p.X, p.Y)));
            double scale = PlotSize/(high - low);
            Func<int, double> px = v => PlotLeft + (v-low)*scale;
            Func<int, double> py = v => PlotTop + (high-v)*scale;
            for (int tick = 0; tick <= 2400; tick += 600) {
                double a = px(tick), b = py(tick);
                PlotLine(a, py(0), a, py(2400), UI.Border, 1);
                PlotLine(px(0), b, px(2400), b, UI.Border, 1);
                Place(UI.Text(tick.ToString(), 10, UI.Muted), a - 11, py(0) + 3);
                Place(UI.Text(tick.ToString(), 10, UI.Muted), Math.Max(0, px(0) - 30), b - 6);
            }
            for (int i = 0; i < matches.Length; i++) {
                int j = matches[i];
                if (j >= 0) PlotLine(px(known[i].X), py(known[i].Y),
                    px(seen[j].X), py(seen[j].Y), UI.Mint, 1.5);
            }
            for (int i = 0; i < seen.Length; i++) {
                RadarPoint p = seen[i];
                Brush color = i == selected || matches.Contains(i) ? UI.Mint :
                    transformed && mapSource.SelectedIndex == 1 ? UI.Gold : UI.Accent;
                var dot = new Ellipse { Width = 11, Height = 11, Fill = color,
                    ToolTip = RadarPoint.Formattable("#{0}  ({1}, {2}) mm", i + 1, p.X, p.Y) };
                int index = i;
                if (mapSource.SelectedIndex == 0)
                    dot.MouseLeftButtonDown += delegate { if (!busy) point.SelectedIndex = index; };
                Place(dot, px(p.X) - 5, py(p.Y) - 5);
                var label = UI.Text((i + 1).ToString(), 10, color);
                label.IsHitTestVisible = false;
                Place(label, px(p.X) + 7, py(p.Y) - 7);
            }
            for (int i = 0; i < known.Length; i++) {
                var p = known[i];
                var target = new Rectangle { Width = 15, Height = 15, StrokeThickness = 1.5,
                    Stroke = matches[i] >= 0 ? UI.Light : UI.Gold, IsHitTestVisible = false };
                Place(target, px(p.X) - 7.5, py(p.Y) - 7.5);
            }
            Place(UI.Text("X →", 10, UI.Muted), PlotLeft + PlotSize - 19, PlotTop + PlotSize + 18);
            Place(UI.Text("Y ↑", 10, UI.Muted), 7, 0);
            if (!transformed && seen.Length > 0)
                Place(UI.Text("原始坐标 · 待换算", 10, UI.Muted), PlotLeft + 5, PlotTop + PlotSize + 18);
        }

        private void Place(UIElement element, double left, double top)
        {
            Canvas.SetLeft(element, left);
            Canvas.SetTop(element, top);
            plot.Children.Add(element);
        }

        private void PlotLine(double x1, double y1, double x2, double y2, Brush color, double thickness)
        {
            plot.Children.Add(new System.Windows.Shapes.Line { X1=x1, Y1=y1, X2=x2, Y2=y2,
                Stroke=color, StrokeThickness=thickness, IsHitTestVisible=false });
        }

        private bool Confirm(string body, string title)
        {
            var owner = Window.GetWindow(this);
            MessageBoxResult answer = owner == null ?
                MessageBox.Show(body, title, MessageBoxButton.OKCancel, MessageBoxImage.Question, MessageBoxResult.Cancel) :
                MessageBox.Show(owner, body, title, MessageBoxButton.OKCancel, MessageBoxImage.Question, MessageBoxResult.Cancel);
            return answer == MessageBoxResult.OK;
        }

        private bool Allowed()
        {
            if (busy) return false;
            string reason = Interlock == null ? null : Interlock();
            if (String.IsNullOrEmpty(reason)) return true;
            Show(reason, true);
            return false;
        }

        private void SetScan(RadarScan scan, bool verification)
        {
            if (verification) Record.Verification = scan;
            else {
                Record.Pairs.Clear();
                Record.Calibration = scan;
                Record.Verification = null;
            }
            mapSource.SelectedIndex = verification ? 1 : 0;
            if (verification) Render();
            else FillScan(0);
        }

        private async void Scan(bool verification)
        {
            if (!Allowed()) return;
            string replace = !verification && Record.Pairs.Count > 0 ? "\n新的标定扫描将替换本区配对。请先保存需保留的记录。" : "";
            int expected = Record.Zone;
            if (!Confirm("确认使用启停区 " + expected +
                "。底盘已停稳，雷达已展开到测量位置。独立测试时确认雷达已固定。" + replace,
                verification ? "复扫验证" : "采集标定点") || !Allowed() || expected != Record.Zone) return;
            busy = true;
            UpdateActions();
            Show("正在采集启停区 " + expected + " 的雷达点，请保持位置不动。");
            string operation = verification ? "verify" : "scan";
            uint id = Begin(operation, expected);
            string evidence;
            try {
                string response = await Task.Run(() => PostLocal("/scan?zone=" + expected));
                var scan = RadarScan.Parse(response, expected, DateTimeOffset.UtcNow, true);
                SetScan(scan, verification);
                Show("收到启停区 " + expected + " 的 " + scan.Points.Length + " 个原始点。");
                evidence = VerificationEvidence(scan, verification);
            } catch (Exception error) {
                Show(error.Message, true);
                evidence = "state=fail";
            } finally {
                busy = false;
                UpdateActions();
            }
            Evidence(operation, expected, id, evidence);
        }

        private string VerificationEvidence(RadarScan scan, bool verification)
        {
            string count = "count=" + scan.Points.Length;
            if (!verification) return "state=ok " + count;
            RadarPoint[] reference, result;
            RadarComparison comparison;
            try { comparison = Compare(out reference, out result); }
            catch (FormatException) { return "state=review " + count; }
            if (comparison == null) return "state=review " + count;
            double maximum = comparison.Distances.Where(d => !Double.IsNaN(d)).DefaultIfEmpty(0).Max();
            int missing = comparison.Matched.Count(i => i < 0), extra = comparison.Extra.Length;
            bool verified = Record.SavedTransform == fit.Transform.Query(Record.Zone) &&
                !comparison.Overlap && missing == 0 && extra == 0;
            return RadarPoint.Formattable("state={0} {1} miss={2} extra={3} err_mm={4:F1}",
                verified ? "ok" : "review", count, missing, extra, maximum);
        }

        private async void Apply()
        {
            if (!Allowed()) return;
            string blocked = BlockApply();
            if (blocked != null) { Show(blocked, true); return; }
            int expected = Record.Zone;
            RadarTransform transform = fit.Transform;
            string query = transform.Query(expected);
            if (!Confirm("将当前标定写入树莓派启停区 " + expected + "，用于后续地图换算。\n" +
                fitSummary.Text + "\n写入后请用现场尺量柱心复扫。", "确认保存雷达标定") ||
                !Allowed() || expected != Record.Zone || BlockApply() != null ||
                fit.Transform.Query(expected) != query) return;
            busy = true;
            UpdateActions();
            Show("等待树莓派保存标定…");
            uint id = Begin("calibrate", expected);
            string evidence;
            try {
                string response = await Task.Run(() => PostLocal("/calibrate?" + query));
                if (response.Trim() != transform.Reply(expected))
                    throw new FormatException("树莓派确认内容与申请写入的启停区或参数不符。请核对派端状态。");
                Record.SavedTransform = query;
                Show("树莓派已确认保存启停区 " + expected + "。现在用独立实测柱心复扫。");
                evidence = RadarPoint.Formattable("state=ok count={0} err_mm={1:F1}", Record.Pairs.Count, fit.Errors.Max());
            } catch (Exception error) {
                Record.SavedTransform = null;
                Show(error.Message, true);
                evidence = "state=fail";
            } finally {
                busy = false;
                Render();
            }
            Evidence("calibrate", expected, id, evidence);
        }

        private uint Begin(string operation, int selectedZone)
        {
            if (++operationId == 0) operationId = 1;
            Evidence(operation, selectedZone, operationId, "state=begin");
            return operationId;
        }

        private void Evidence(string operation, int selectedZone, uint id, string result)
        {
            var handler = TrialEvidence;
            if (handler != null) handler(new Frame(RadarPoint.Formattable("LABRADAR op={0} zone={1} id={2} {3}",
                operation, selectedZone, id, result)));
        }

        private static string PostLocal(string path)
        {
            var request = (HttpWebRequest)WebRequest.Create("http://127.0.0.1:8765" + path);
            request.Method = "POST";
            request.ContentLength = 0;
            request.Proxy = null;
            request.AllowAutoRedirect = false;
            request.Timeout = request.ReadWriteTimeout = 20000;
            try {
                using (var response = (HttpWebResponse)request.GetResponse()) {
                    if (response.StatusCode != HttpStatusCode.OK) throw new IOException("树莓派未确认请求。");
                    return ReadPayload(response);
                }
            } catch (WebException error) {
                using (var reply = error.Response as HttpWebResponse) {
                    if (reply == null) throw new IOException("无法从 127.0.0.1:8765 收到响应，请检查 SSH 隧道和现场服务。", error);
                    throw new IOException(RadarPoint.Formattable("派端请求失败 HTTP {0} · {1}",
                        (int)reply.StatusCode, ReadPayload(reply).Trim()), error);
                }
            }
        }

        private static string ReadPayload(HttpWebResponse response)
        {
            using (Stream stream = response.GetResponseStream())
            using (var reader = new StreamReader(stream, Encoding.UTF8)) {
                var data = new char[4097];
                int count = reader.ReadBlock(data, 0, data.Length);
                if (count == data.Length) throw new IOException("派端回包过长。");
                return new String(data, 0, count);
            }
        }

        private void Paste()
        {
            if (busy) return;
            bool verification = pasteFor.SelectedIndex == 1;
            try {
                RadarScan scan = RadarScan.Parse(pasted.Text, Record.Zone, null, false);
                if (!verification && Record.Pairs.Count > 0 &&
                    !Confirm("载入后替换本区现有配对。", "载入离线坐标")) return;
                SetScan(scan, verification);
                Show("已载入当前区的离线坐标。");
            } catch (FormatException error) { Show(error.Message, true); }
        }

        private void Save()
        {
            if (busy || currentTolerance == 0) { Show("请先填写有效的误差限。", true); return; }
            try {
                Record.Truth = GroundTruth();
                var dialog = new SaveFileDialog { Filter = "雷达标定记录 (*.gxradar)|*.gxradar", DefaultExt = ".gxradar",
                    FileName = "雷达-启停区" + Record.Zone + "-" + DateTime.Now.ToString("yyyyMMdd-HHmmss") };
                if (dialog.ShowDialog(Window.GetWindow(this)) != true) return;
                File.WriteAllText(dialog.FileName, Record.Export(), new UTF8Encoding(false));
                Show("已保存 " + Path.GetFileName(dialog.FileName));
            } catch (FormatException error) { Show(error.Message, true); }
            catch (IOException error) { Show(error.Message, true); }
            catch (UnauthorizedAccessException error) { Show(error.Message, true); }
        }

        private void Load()
        {
            if (busy) return;
            var dialog = new OpenFileDialog { Filter = "雷达标定记录 (*.gxradar)|*.gxradar" };
            if (dialog.ShowDialog(Window.GetWindow(this)) != true) return;
            try {
                if (new FileInfo(dialog.FileName).Length > 16384) throw new FormatException("档案过大。");
                var loaded = RadarRecord.Import(File.ReadAllText(dialog.FileName, Encoding.UTF8), Record.Zone);
                if ((Record.Calibration != null || Record.Verification != null) &&
                    !Confirm("导入后替换本区的当前记录。", "导入雷达记录")) return;
                records[zone.SelectedIndex] = loaded;
                LoadRecord();
                Show("已导入 " + Path.GetFileName(dialog.FileName) + "，可复盘配对和误差。");
            } catch (FormatException error) { Show(error.Message, true); }
            catch (IOException error) { Show(error.Message, true); }
            catch (UnauthorizedAccessException error) { Show(error.Message, true); }
        }
    }
}
