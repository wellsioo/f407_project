using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net;
using System.Text;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Shapes;

namespace Gongxun.Host
{
    internal sealed class CameraLab : StackPanel
    {
        internal static readonly string[] Planes = { "raw", "tray", "ring", "base", "top" };
        internal static readonly string[] Colors = { "red", "yellow", "blue", "green", "black", "cyan" };
        private static readonly string[] Sections = { "video", "planes", "colors" };
        private readonly Func<string> interlock;
        private readonly ComboBox source = UI.Select(112, "夹爪摄像头", "前摄");
        private readonly ComboBox plane = UI.Select(112, "原料", "车槽", "空环", "加工及下层", "码垛上层");
        private readonly ComboBox tool = UI.Select(128, "点中心", "点最小圆边", "点最大圆边", "点取颜色");
        private readonly ComboBox color = UI.Select(75, "红", "黄", "蓝", "绿", "黑", "浅蓝");
        private readonly TextBox centerX = UI.Entry("", 56), centerY = UI.Entry("", 56);
        private readonly TextBox minRadius = UI.Entry("", 52), maxRadius = UI.Entry("", 52);
        private readonly TextBox hsv = UI.Entry("", 310), advanced = UI.Entry("", 400);
        private readonly TextBlock status = UI.Text("", 13, UI.Accent), frameInfo = UI.Text("尚未取图", 12, UI.Muted);
        private readonly TextBlock sampleInfo = UI.Text("阈值顺序 H,S,V,H,S,V，允许两段。", 12, UI.Muted);
        private readonly CheckBox verified = new CheckBox { Content = "已实测前摄、夹爪摄像头和物料识别" };
        private readonly Canvas canvas = new Canvas { Width = 640, Height = 480, Background = UI.Panel, ClipToBounds = true };
        private readonly Button read, snapshot, write, planeEdit, colorEdit, advancedEdit, undo;
        private CameraDocument draft;
        private CameraFrame preview;
        private string baseline, tag;
        private readonly RingAlignment rings;
        internal bool Pending { get { return busy; } }
        private bool busy, filling, planeDirty, colorDirty, advancedDirty;

        internal CameraLab(Func<string> interlock)
        {
            this.interlock = interlock;
            read = UI.Button("从树莓派读取", Read, true);
            snapshot = UI.Button("取当前画面", Snapshot);
            write = UI.Button("确认并保存到树莓派", Write, true);
            planeEdit = UI.Button("记录此平面", SetPlane);
            colorEdit = UI.Button("记录此颜色", SetColor);
            advancedEdit = UI.Button("采用编辑内容", SetAdvanced);
            undo = UI.Button("撤销未记录输入", ResetInputs);
            Children.Add(Row(read, source, snapshot, write, undo));
            Children.Add(Wrapped(status));
            Children.Add(Row(plane, tool, frameInfo));
            var viewport = new Viewbox { Stretch = Stretch.Uniform, StretchDirection = StretchDirection.DownOnly,
                Height = 330, HorizontalAlignment = HorizontalAlignment.Left, Child = canvas, Margin = new Thickness(0, 0, 0, 8) };
            rings=new RingAlignment(()=>preview!=null && source.SelectedIndex==0 && !busy && !advancedDirty,Paint);
            Children.Add(rings.Tools);
            Children.Add(viewport);
            Children.Add(Row(UI.Label("中心 X"), centerX, UI.Label("Y"), centerY,
                UI.Label("半径 px"), minRadius, maxRadius, planeEdit));
            Children.Add(Row(color, hsv, colorEdit));
            Children.Add(Wrapped(sampleInfo));
            verified.Margin = new Thickness(0, 2, 0, 8);
            Children.Add(verified);

            advanced.Width = Double.NaN;
            advanced.Height = 180;
            advanced.AcceptsReturn = true;
            advanced.VerticalScrollBarVisibility = ScrollBarVisibility.Auto;
            var more = new StackPanel();
            more.Children.Add(Wrapped(UI.Text("可编辑设备路径、分辨率、时效、静止窗口、空环识别和全部阈值。", 12, UI.Muted)));
            more.Children.Add(advanced);
            more.Children.Add(Row(advancedEdit));
            Children.Add(new Expander { Header = "高级相机配置", Foreground = UI.Light, Content = more });

            plane.SelectionChanged += delegate { FillPlane(); Paint(); };
            color.SelectionChanged += delegate { FillColor(); };
            source.SelectionChanged += delegate { ClearPreview(); };
            tool.SelectionChanged += delegate { UpdateControls(); };
            foreach (TextBox input in new[] { centerX, centerY, minRadius, maxRadius })
                input.TextChanged += delegate { if (!filling) { planeDirty = true; Paint(); UpdateControls(); } };
            hsv.TextChanged += delegate { if (!filling) { colorDirty = true; UpdateControls(); } };
            advanced.TextChanged += delegate { if (!filling) { advancedDirty = true; UpdateControls(); } };
            verified.Checked += delegate { CaptureVerified(true); };
            verified.Unchecked += delegate { CaptureVerified(false); };
            canvas.MouseLeftButtonDown += ClickImage;
            UpdateControls();
            Show("先读取当前配置，再取夹爪画面。点击画面可记录中心、圆边或颜色。");
        }

        private static WrapPanel Row(params UIElement[] elements)
        {
            var row = new WrapPanel { Margin = new Thickness(0, 0, 0, 6) };
            foreach (var element in elements) row.Children.Add(element);
            return row;
        }

        private static TextBlock Wrapped(TextBlock text)
        {
            text.TextWrapping = TextWrapping.Wrap;
            text.Margin = new Thickness(0, 0, 0, 6);
            return text;
        }

        private void Show(string message, bool failed = false)
        {
            status.Text = message;
            status.Foreground = failed ? UI.Red : UI.Accent;
        }

        internal string GuideText {
            get {
                if (busy) return "等待树莓派响应，请保持连接。";
                if (draft==null) return "先从树莓派读取配置，再选择相机和标定平面。";
                if (advancedDirty || planeDirty || colorDirty) return "先记录本次编辑或撤销输入，再切换项目或保存到树莓派。";
                if (write.IsEnabled) return "核对修改后的参数和识别结果，确认后保存到树莓派。";
                return preview==null ? "点击取当前画面，确认相机和标定平面。" : "选择工具，在画面上点选中心、边缘或颜色。";
            }
        }

        private void UpdateControls()
        {
            bool ready = !busy && draft != null;
            bool dirty = draft != null && draft.Export() != baseline;
            read.IsEnabled = !busy;
            snapshot.IsEnabled = source.IsEnabled = ready;
            write.IsEnabled = ready && dirty && !planeDirty && !colorDirty && !advancedDirty;
            plane.IsEnabled = ready && !planeDirty && !advancedDirty;
            color.IsEnabled = ready && !colorDirty && !advancedDirty;
            tool.IsEnabled = ready && !advancedDirty;
            centerX.IsEnabled = centerY.IsEnabled = minRadius.IsEnabled = maxRadius.IsEnabled = ready && !advancedDirty;
            hsv.IsEnabled = ready && !advancedDirty;
            planeEdit.IsEnabled = ready && planeDirty && !advancedDirty;
            colorEdit.IsEnabled = ready && colorDirty && !advancedDirty;
            advanced.IsEnabled = ready && !planeDirty && !colorDirty;
            advancedEdit.IsEnabled = ready && advancedDirty;
            undo.IsEnabled = ready && (planeDirty || colorDirty || advancedDirty);
            verified.IsEnabled = ready && !planeDirty && !colorDirty && !advancedDirty;
            string reason=busy ? "请等待本次请求完成。" : draft==null ? "请先从树莓派读取配置。" : null;
            UI.DisabledReason(snapshot,reason);
            UI.DisabledReason(write,reason ?? (planeDirty || colorDirty || advancedDirty ? "先记录或撤销未提交的编辑。" : "尚无已记录的更改。"));
            UI.DisabledReason(undo,reason ?? "没有未记录的输入。");
            UI.DisabledReason(planeEdit,reason ?? "先修改平面，若有高级编辑请先采用或撤销。");
            UI.DisabledReason(colorEdit,reason ?? "先修改颜色，若有高级编辑请先采用或撤销。");
            UI.DisabledReason(advancedEdit,reason ?? "先编辑高级配置。");
            canvas.Cursor = ready && preview != null && !advancedDirty ? Cursors.Cross : Cursors.Arrow;
        }

        private bool Confirm(string text, string title)
        {
            var owner = Window.GetWindow(this);
            MessageBoxResult answer = owner == null ?
                MessageBox.Show(text, title, MessageBoxButton.OKCancel, MessageBoxImage.Question, MessageBoxResult.Cancel) :
                MessageBox.Show(owner, text, title, MessageBoxButton.OKCancel, MessageBoxImage.Question, MessageBoxResult.Cancel);
            return answer == MessageBoxResult.OK;
        }

        private void Busy(bool value)
        {
            busy = value;
            UpdateControls();
        }

        private void Load(CameraReply response)
        {
            draft = CameraDocument.Parse(response.Text);
            tag = response.Tag;
            baseline = draft.Export();
            FillPlane();
            FillColor();
            FillAdvanced();
            ClearPreview();
            UpdateControls();
        }

        private void FillPlane()
        {
            if (draft == null) return;
            filling = true;
            int[] data = draft.Vector("planes", Planes[plane.SelectedIndex]);
            centerX.Text = StringOf(data[0]); centerY.Text = StringOf(data[1]);
            minRadius.Text = StringOf(data[2]); maxRadius.Text = StringOf(data[3]);
            planeDirty = false;
            filling = false;
            UpdateControls();
        }

        private void FillColor()
        {
            if (draft == null) return;
            filling = true;
            hsv.Text = Join(draft.Vector("colors", Colors[color.SelectedIndex]));
            colorDirty = false;
            filling = false;
            UpdateControls();
        }

        private void FillAdvanced()
        {
            filling = true;
            advanced.Text = draft.Export();
            verified.IsChecked = draft.GetVerified();
            advancedDirty = false;
            filling = false;
            UpdateControls();
        }

        private void CaptureVerified(bool value)
        {
            if (filling || draft == null) return;
            draft.Put("video", "verified", value ? "yes" : "no");
            FillAdvanced();
        }

        private void ResetInputs()
        {
            FillPlane();
            FillColor();
            FillAdvanced();
            Paint();
        }

        private void SetPlane()
        {
            try {
                var data = ReadPlane();
                CameraDocument.CheckPlane(data, draft.Width, draft.Height);
                draft.Put("planes", Planes[plane.SelectedIndex], Join(data));
                FillPlane();
                Edited("本平面");
                Paint();
            } catch (FormatException error) { Show(error.Message, true); }
        }

        private int[] ReadPlane()
        {
            return new[] { ParseInt(centerX.Text), ParseInt(centerY.Text),
                ParseInt(minRadius.Text), ParseInt(maxRadius.Text) };
        }

        private void SetColor()
        {
            try {
                var data = CameraDocument.Numbers(hsv.Text);
                CameraDocument.CheckHsv(data);
                draft.Put("colors", Colors[color.SelectedIndex], Join(data));
                FillColor();
                Edited("本颜色");
            } catch (FormatException error) { Show(error.Message, true); }
        }

        private void SetAdvanced()
        {
            try {
                draft = CameraDocument.Parse(advanced.Text);
                FillPlane();
                FillColor();
                Edited("高级配置");
                Paint();
            } catch (FormatException error) { Show(error.Message, true); }
        }

        private void Edited(string name)
        {
            draft.Put("video", "verified", "no");
            FillAdvanced();
            Show(name + "已记入本次草稿。核对设备和目标后可保存。");
        }

        private async void Read()
        {
            if (busy || (draft != null && (draft.Export() != baseline || planeDirty || colorDirty || advancedDirty) &&
                !Confirm("重新读取会替换未保存草稿。", "读取相机配置"))) return;
            Busy(true);
            tag = null;
            ClearPreview();
            try {
                Load(await Task.Run(() => Request("/camera", null, null)));
                Show("已读取树莓派配置。选平面并取图，在实际工作高度对准目标。");
            } catch (Exception error) { Invalidate(error.Message); }
            finally { Busy(false); }
        }

        private async void Snapshot()
        {
            if (busy || tag == null) return;
            int camera = source.SelectedIndex;
            string expected = tag;
            Busy(true);
            ClearPreview();
            try {
                CameraFrame sample = await Task.Run(() => {
                    CameraReply image = Request(camera == 0 ? "/hand.jpg" : "/front.jpg", null, null);
                    if (Request("/camera", null, null).Tag != expected)
                        throw new CameraStaleException();
                    return CameraFrame.Decode(image);
                });
                preview = sample;
                frameInfo.Text = String.Format("帧 {0} · {1} × {2} · 收到时帧龄 {3} ms",
                    sample.Number, sample.Width, sample.Height, sample.Age);
                Show(camera == 0 ? "画面已定格，可点选标定。移动目标后重新取图。" : "前摄画面已定格，用于核对扫码视野。");
                Paint();
            } catch (CameraStaleException error) { Invalidate(error.Message); }
            catch (Exception error) { Show(error.Message, true); }
            finally { Busy(false); }
        }

        private async void Write()
        {
            if (!write.IsEnabled || tag == null || !Allowed()) return;
            string payload;
            try { draft.Validate(); payload = draft.Export(); }
            catch (FormatException error) { Show(error.Message, true); return; }
            string expected = tag;
            if (!Confirm("保存草稿会更新树莓派相机参数。实测标记为" +
                (draft.GetVerified() ? "已实测" : "待实测") + "。请确保测试流程已退出。", "保存相机标定") ||
                !Allowed() || tag != expected || draft.Export() != payload) return;
            Busy(true);
            try {
                CameraReply response = await Task.Run(() => Request("/camera", payload, expected));
                if (CameraDocument.Parse(response.Text).Export() != payload)
                    throw new FormatException("保存后的配置与草稿不一致，请重新读取。");
                Load(response);
                Show("树莓派已确认保存。重新取图确认视野与定位。");
            } catch (Exception error) {
                Invalidate(error.Message + "  保存状态以重新读取为准。");
            } finally { Busy(false); }
        }

        private bool Allowed()
        {
            string reason = interlock == null ? null : interlock();
            if (String.IsNullOrEmpty(reason)) return true;
            Show(reason, true);
            return false;
        }

        private void Invalidate(string message)
        {
            draft = null;
            tag = baseline = null;
            filling = true;
            centerX.Clear(); centerY.Clear(); minRadius.Clear(); maxRadius.Clear();
            hsv.Clear(); advanced.Clear(); verified.IsChecked = false;
            filling = planeDirty = colorDirty = advancedDirty = false;
            ClearPreview();
            Show(message, true);
            UpdateControls();
        }

        private void ClearPreview()
        {
            rings.NewFrame();
            preview = null;
            frameInfo.Text = "尚未取图";
            Paint();
        }

        private void ClickImage(object sender, MouseButtonEventArgs e)
        {
            if (busy || draft == null || preview == null || source.SelectedIndex != 0 || advancedDirty) return;
            if (preview.Width != draft.Width || preview.Height != draft.Height) {
                Show("画面分辨率与草稿不同。先保存分辨率并重新取图。", true);
                return;
            }
            Point position = e.GetPosition(canvas);
            int x = Math.Max(0, Math.Min(preview.Width - 1, (int)Math.Floor(position.X)));
            int y = Math.Max(0, Math.Min(preview.Height - 1, (int)Math.Floor(position.Y)));
            if (rings.Collecting) { rings.Add(new Point(x,y),tag,preview.Number); Paint(); return; }
            if (tool.SelectedIndex == 0) {
                centerX.Text = StringOf(x); centerY.Text = StringOf(y);
            } else if (tool.SelectedIndex == 3) {
                int[] median = preview.Sample(x, y);
                int[] suggestion = CameraDocument.SuggestHsv(median, color.SelectedIndex == 4);
                hsv.Text = Join(suggestion);
                sampleInfo.Text = "取样 HSV " + Join(median) + "。当前是取样建议，可修改后记录。";
            } else {
                try {
                    int cx = ParseInt(centerX.Text), cy = ParseInt(centerY.Text);
                    double dx = x - (double)cx, dy = y - (double)cy;
                    int radius = (int)Math.Min(Int32.MaxValue, Math.Round(Math.Sqrt(dx*dx + dy*dy)));
                    (tool.SelectedIndex == 1 ? minRadius : maxRadius).Text = StringOf(radius);
                } catch (FormatException error) { Show(error.Message, true); }
            }
        }

        private void Paint()
        {
            canvas.Children.Clear();
            if (preview == null) return;
            canvas.Width = preview.Width; canvas.Height = preview.Height;
            canvas.Children.Add(new Image { Source = preview.Image, Stretch = Stretch.Fill,
                Width = preview.Width, Height = preview.Height, IsHitTestVisible = false });
            if (source.SelectedIndex != 0 || draft == null) return;
            for (int i=0;i<rings.Count;++i)
                DrawCircle((int)rings.Points[i].X,(int)rings.Points[i].Y,8,UI.Red,3);
            int[] p;
            try { p = ReadPlane(); CameraDocument.CheckPlane(p, preview.Width, preview.Height); }
            catch (FormatException) { return; }
            double border = Math.Max(1.5, preview.Width / 380.0);
            DrawCircle(p[0], p[1], p[2], UI.Mint, border);
            DrawCircle(p[0], p[1], p[3], UI.Gold, border);
            DrawCircle(p[0], p[1], border*2, UI.Light, border);
        }

        private void DrawCircle(int x, int y, double radius, Brush brush, double border)
        {
            var mark = new Ellipse { Width=2*radius, Height=2*radius, Stroke=brush,
                StrokeThickness=border, IsHitTestVisible=false };
            Canvas.SetLeft(mark, x-radius);
            Canvas.SetTop(mark, y-radius);
            canvas.Children.Add(mark);
        }

        private static int ParseInt(string value)
        {
            int result;
            if (!Int32.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out result))
                throw new FormatException("请填写整数。");
            return result;
        }

        private static string StringOf(int n) { return n.ToString(CultureInfo.InvariantCulture); }
        private static string Join(IEnumerable<int> values) { return String.Join(",", values.Select(StringOf)); }

        private sealed class CameraStaleException : IOException
        {
            internal CameraStaleException() : base("树莓派会话或配置已改变，请重新读取。") {}
        }

        internal sealed class CameraReply
        {
            internal byte[] Bytes;
            internal string Tag;
            internal WebHeaderCollection Headers;
            internal string Text { get { return new UTF8Encoding(false, true).GetString(Bytes); } }
        }

        internal static CameraReply Request(string path, string body, string tag)
        {
            var request = (HttpWebRequest)WebRequest.Create("http://127.0.0.1:8765" + path);
            request.Proxy = null;
            request.AllowAutoRedirect = false;
            request.Timeout = request.ReadWriteTimeout = 5000;
            request.Method = body == null ? "GET" : "POST";
            bool image = path.EndsWith(".jpg", StringComparison.Ordinal);
            try {
                if (body != null) {
                    if (!CameraDocument.ValidTag(tag)) throw new CameraStaleException();
                    byte[] bytes = new UTF8Encoding(false).GetBytes(body);
                    if (bytes.Length > 16384) throw new FormatException("配置超过 16 KiB。");
                    request.Headers[HttpRequestHeader.IfMatch] = tag;
                    request.ContentType = "text/plain; charset=utf-8";
                    request.ContentLength = bytes.Length;
                    using (Stream output = request.GetRequestStream()) output.Write(bytes, 0, bytes.Length);
                }
                using (var reply = (HttpWebResponse)request.GetResponse()) {
                    if (reply.StatusCode != HttpStatusCode.OK)
                        throw new IOException("树莓派未确认请求。HTTP " + (int)reply.StatusCode);
                    string stamp = reply.Headers[HttpResponseHeader.ETag];
                    if (path=="/camera" && !CameraDocument.ValidTag(stamp)) throw new CameraStaleException();
                    if (image && !reply.ContentType.StartsWith("image/jpeg", StringComparison.OrdinalIgnoreCase))
                        throw new FormatException("树莓派回包不是 JPEG。");
                    return new CameraReply { Bytes=ReadBytes(reply, image ? 2097152 : 16384),
                        Tag=stamp, Headers=reply.Headers };
                }
            } catch (WebException error) {
                using (var reply = error.Response as HttpWebResponse) {
                    if (reply == null) throw new IOException("无法读取现场服务。检查 SSH 隧道和树莓派服务。", error);
                    if ((int)reply.StatusCode == 412) throw new CameraStaleException();
                    throw new IOException("派端 HTTP " + (int)reply.StatusCode + " · " +
                        Encoding.UTF8.GetString(ReadBytes(reply, 4096)).Trim(), error);
                }
            }
        }

        private static byte[] ReadBytes(HttpWebResponse response, int limit)
        {
            using (Stream input = response.GetResponseStream())
            using (var buffer = new MemoryStream()) {
                var bytes = new byte[8192];
                int count;
                while ((count = input.Read(bytes, 0, bytes.Length)) > 0) {
                    if (buffer.Length + count > limit) throw new IOException("树莓派回包过大。");
                    buffer.Write(bytes, 0, count);
                }
                return buffer.ToArray();
            }
        }

        internal sealed class CameraFrame
        {
            internal BitmapSource Image;
            internal int Width, Height, Age;
            internal uint Number;

            internal static CameraFrame Decode(CameraReply reply)
            {
                int width = ParseInt(reply.Headers["X-Width"]), height = ParseInt(reply.Headers["X-Height"]);
                int age = ParseInt(reply.Headers["X-Age-Ms"]);
                uint number;
                if (width < 160 || width > 4096 || height < 120 || height > 4096 || age < 0 || age > 1000 ||
                    !UInt32.TryParse(reply.Headers["X-Frame"], NumberStyles.None, CultureInfo.InvariantCulture, out number))
                    throw new FormatException("相机原图尺寸、帧龄或帧号无效。");
                using (var data = new MemoryStream(reply.Bytes)) {
                    var image = new JpegBitmapDecoder(data, BitmapCreateOptions.PreservePixelFormat, BitmapCacheOption.OnLoad).Frames[0];
                    double scale = Math.Min(1, 1280.0/width);
                    if (image.PixelWidth != Math.Min(1280, width) ||
                        Math.Abs(image.PixelHeight - Math.Max(1, Math.Round(height*scale))) > 1)
                        throw new FormatException("JPEG 与上报的原图尺寸不一致。");
                    var rgb = new FormatConvertedBitmap(image, PixelFormats.Bgr24, null, 0);
                    rgb.Freeze();
                    return new CameraFrame { Image=rgb, Width=width, Height=height, Age=age, Number=number };
                }
            }

            internal int[] Sample(int x, int y)
            {
                int cx = Math.Min(Image.PixelWidth - 1, x*Image.PixelWidth/Width);
                int cy = Math.Min(Image.PixelHeight - 1, y*Image.PixelHeight/Height);
                int left = Math.Max(0, cx - 2), top = Math.Max(0, cy - 2);
                int w = Math.Min(Image.PixelWidth, cx + 3) - left, h = Math.Min(Image.PixelHeight, cy + 3) - top;
                var pixels = new byte[w*h*3];
                Image.CopyPixels(new Int32Rect(left, top, w, h), pixels, w*3, 0);
                var colors = new List<int[]>();
                for (int i = 0; i < pixels.Length; i += 3)
                    colors.Add(CameraDocument.Hsv(pixels[i + 2], pixels[i + 1], pixels[i]));
                // Hue wraps at 180. Pick the sampled hue minimizing circular distance, and median S/V.
                int hue = colors.OrderBy(c => colors.Sum(v => {
                    int gap = Math.Abs(c[0] - v[0]);
                    return Math.Min(gap, 180-gap);
                })).First()[0];
                return new[] { hue, colors.Select(v => v[1]).OrderBy(v => v).ElementAt(colors.Count/2),
                    colors.Select(v => v[2]).OrderBy(v => v).ElementAt(colors.Count/2) };
            }
        }

        internal sealed class CameraDocument
        {
            private readonly Dictionary<string, SortedDictionary<string,string>> entries =
                new Dictionary<string, SortedDictionary<string,string>>(StringComparer.OrdinalIgnoreCase);
            private static readonly string[][] Required = {
                new[] { "front","hand","width","height","fps","max_age_ms","still_frames","still_px",
                    "max_offset_px","min_fill","verified" },
                Planes.Concat(new[] { "process_deg","store_deg","digit_score","digit_margin","hough_threshold" }).ToArray(),
                Colors
            };

            internal int Width { get { return ParseInt(entries["video"]["width"]); } }
            internal int Height { get { return ParseInt(entries["video"]["height"]); } }
            internal int[] Vector(string section, string name) { return Numbers(entries[section][name]); }
            internal void Put(string section, string name, string value) { entries[section][name] = value; }
            internal bool GetVerified()
            {
                string value = entries["video"]["verified"].ToLowerInvariant();
                return value == "yes" || value == "true" || value == "on" || value == "1";
            }

            internal static bool ValidTag(string value)
            {
                return value != null && value.Length > 2 && value.Length <= 128 && value[0] == '"' &&
                    value[value.Length - 1] == '"' && value.Skip(1).Take(value.Length - 2).All(ch =>
                        (ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'z') ||
                        (ch >= 'A' && ch <= 'Z') || ch == '-');
            }

            internal static CameraDocument Parse(string text)
            {
                var result = new CameraDocument();
                SortedDictionary<string,string> row = null;
                foreach (string line in text.Split(new[] {'\r','\n'}, StringSplitOptions.RemoveEmptyEntries)) {
                    string data = line.Split(';')[0].Trim();
                    if (data.Length == 0 || data[0] == '#') continue;
                    if (data[0] == '[' && data.EndsWith("]", StringComparison.Ordinal)) {
                        string section = data.Substring(1, data.Length - 2);
                        if (!Sections.Contains(section) || result.entries.ContainsKey(section))
                            throw new FormatException("未知或重复的相机配置节 " + section);
                        row = new SortedDictionary<string,string>(StringComparer.Ordinal);
                        result.entries.Add(section, row);
                    } else {
                        int separator = data.IndexOf('=');
                        if (row == null || separator < 1) throw new FormatException("配置行应为 name = value。");
                        string key = data.Substring(0, separator).Trim().ToLowerInvariant();
                        if (row.ContainsKey(key)) throw new FormatException("重复配置项 " + key);
                        row.Add(key, data.Substring(separator + 1).Trim());
                    }
                }
                result.Validate();
                return result;
            }

            internal string Export()
            {
                var result = new StringBuilder();
                foreach (string name in Sections) {
                    result.Append('[').Append(name).Append("]\n");
                    foreach (var item in entries[name]) result.Append(item.Key).Append(" = ").Append(item.Value).Append('\n');
                    result.Append('\n');
                }
                return result.ToString();
            }

            internal void Validate()
            {
                for (int i = 0; i < Sections.Length; i++)
                    if (!entries.ContainsKey(Sections[i]) ||
                        !entries[Sections[i]].Keys.SequenceEqual(Required[i].OrderBy(key => key, StringComparer.Ordinal)))
                        throw new FormatException("相机配置节 " + Sections[i] + " 有未知或缺失字段。");
                foreach (string plane in Planes) CheckPlane(Vector("planes", plane), Width, Height);
                foreach (string color in Colors) CheckHsv(Vector("colors", color));
                Bound("video", "width", 160, 4096); Bound("video", "height", 120, 4096);
                Bound("video", "fps", 1, 120); Bound("video", "still_frames", 2, 15);
                Bound("video", "still_px", 0, 30); Bound("video", "max_age_ms", 10, 500);
                Bound("video", "max_offset_px", 1, Math.Max(Width, Height)); Bound("video", "min_fill", 40, 100);
                Bound("planes", "process_deg", -360, 360); Bound("planes", "store_deg", -360, 360);
                Bound("planes", "digit_score", 20, 100); Bound("planes", "digit_margin", 1, 80);
                Bound("planes", "hough_threshold", 5, 255);
                if (Vector("planes", "base")[3] >= Vector("planes", "top")[2])
                    throw new FormatException("下层最大半径必须小于上层最小半径。");
                var values = entries["video"];
                string front = values["front"], hand = values["hand"];
                if (String.IsNullOrEmpty(front) || String.IsNullOrEmpty(hand) || front == hand)
                    throw new FormatException("请为两路相机指定不同的设备。");
                if (!new[] { "0", "1", "yes", "no", "true", "false", "on", "off" }.Contains(values["verified"].ToLowerInvariant()))
                    throw new FormatException("verified 应为 yes 或 no。");
            }

            private void Bound(string section, string name, int low, int high)
            {
                int value = ParseInt(entries[section][name]);
                if (value < low || value > high) throw new FormatException(name + " 超出允许范围。");
            }

            internal static int[] Numbers(string input)
            {
                return input.Split(new[] {',', '，'}, StringSplitOptions.None).Select(ParseInt).ToArray();
            }

            internal static void CheckPlane(int[] p, int width, int height)
            {
                if (p.Length != 4 || p[0] < 0 || p[0] >= width || p[1] < 0 || p[1] >= height ||
                    p[2] < 4 || p[2] >= p[3] || p[3] > Math.Min(width, height)/2)
                    throw new FormatException("中心应在原图内，且 4 ≤ 最小半径 < 最大半径 ≤ 短边的一半。");
            }

            internal static void CheckHsv(int[] values)
            {
                if (values.Length != 6 && values.Length != 12) throw new FormatException("每段 HSV 需要六个整数。");
                for (int i = 0; i < values.Length; i += 6)
                    for (int c = 0; c < 3; c++)
                        if (values[i+c] < 0 || values[i+c] > values[i+c+3] || values[i+c+3] > (c == 0 ? 179 : 255))
                            throw new FormatException("HSV 上下限无效。H 为 0–179，S/V 为 0–255。");
            }

            internal static int[] Hsv(int r, int g, int b)
            {
                int hi = Math.Max(r, Math.Max(g, b)), delta = hi - Math.Min(r, Math.Min(g, b));
                double h = delta == 0 ? 0 : hi == r ? 30.0*(g-b)/delta :
                    hi == g ? 60 + 30.0*(b-r)/delta : 120 + 30.0*(r-g)/delta;
                return new[] { ((int)Math.Round(h) + 180)%180, hi == 0 ? 0 : (int)Math.Round(255.0*delta/hi), hi };
            }

            internal static int[] SuggestHsv(int[] sample, bool black)
            {
                int hue = sample[0], saturation = Math.Max(0, sample[1] - 55), value = Math.Max(0, sample[2] - 55);
                if (black) return new[] { 0,0,0,179,255,Math.Min(255, sample[2] + 22) };
                const int spread = 10;
                if (hue < spread)
                    return new[] { 0,saturation,value,hue+spread,255,255,180+hue-spread,saturation,value,179,255,255 };
                if (hue + spread > 179)
                    return new[] { 0,saturation,value,hue+spread-180,255,255,hue-spread,saturation,value,179,255,255 };
                return new[] { hue-spread,saturation,value,hue+spread,255,255 };
            }
        }
    }
}
