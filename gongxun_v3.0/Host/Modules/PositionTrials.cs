using System;
using System.Globalization;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal static class PositionModes
    {
        internal const int Encoder = 0, Inertial = 1, Kalman = 2;
        internal static readonly string[] Codes = {"enc","imu","kf"};
        internal static readonly string[] Names = {"编码器定位","纯 IMU 定位","编码器 + IMU 航向卡尔曼"};
        // 固件协议 2 是已移除的惯性融合，不能复用。
        internal static readonly int[] WireModes = {0,1,3};

        internal static string Label(string code)
        {
            return code=="imu" ? "纯 IMU" : code=="kf" ? "航向卡尔曼" : code=="enc" ? "编码器" : "未知来源";
        }
    }

    internal sealed partial class ChassisPage
    {
        private readonly ComboBox positionMode = UI.Select(220,PositionModes.Names);
        private readonly TextBlock modeHint = UI.Text("",12,UI.Muted);
        private readonly Expander trials = new Expander { Foreground=UI.Light, Margin=new Thickness(0,4,0,8) };
        private readonly TrialRow[] rows = new TrialRow[PositionModes.Codes.Length];
        private string comparisonKey;
        private TrialBook trialBook;
        private Func<long> distanceClock;
        private long distanceSentAt, distanceMotionVersion;
        private Frame distanceRequest, distanceCompletion;
        private uint distanceDraftHash;
        private uint? distanceBoardHash;
        private bool distanceStarted;
        private TrialRow distanceRow;
        private DistanceFit.Sample distanceSample;
        private string recordedTape;
        private bool Experimental { get { return positionMode.SelectedIndex!=PositionModes.Encoder; } }
        internal bool SendingPosition { get; private set; }

        private void BuildPositionMode()
        {
            var row = new WrapPanel { Margin=new Thickness(0,0,0,8) };
            row.Children.Add(UI.Label("定位模式"));
            row.Children.Add(positionMode);
            row.Children.Add(UI.Label("IMU +X"));
            row.Children.Add(mounting);
            row.Children.Add(modeHint);
            View.Children.Add(row);
            positionMode.SelectionChanged += delegate {
                lockHeading.IsChecked = lineXY.IsChecked = true;
                RefreshPositionMode();
                UpdateFit(null);
            };
            mounting.SelectionChanged += delegate { RefreshPositionMode(); };
            RefreshPositionMode();
        }

        private void RefreshPositionMode()
        {
            positionMode.IsEnabled = mounting.IsEnabled = held==null;
            lockHeading.IsEnabled = held==null && !Experimental;
            lineXY.IsEnabled = lockHeading.IsEnabled && lockHeading.IsChecked==true;
            modeHint.Foreground = Experimental ? UI.Gold : UI.Muted;
            modeHint.Text = positionMode.SelectedIndex==PositionModes.Inertial ?
                "加速度积分 · 静置 1 秒，单趟上限 7.5 秒" :
                positionMode.SelectedIndex==PositionModes.Kalman ? "轮算位移 + IMU 航向观测" :
                lockHeading.IsChecked!=true ? "勾选平移保向后可启用 XY 纠偏" :
                lineXY.IsChecked!=true ? "仅保向，定距用轮算" : "轮算位移 + IMU 航向 · 直行纠 Y，横移纠 X";
            if (!Experimental && mounting.SelectedIndex>0)
                modeHint.Text += " · 静置 1 秒后定距，IMU 位移只作对照";
        }

        // Each row holds the last completed run, never an interrupted run or a projected distance.
        private sealed class TrialRow
        {
            private readonly TextBlock estimate = UI.Text("",13,UI.Accent);
            private readonly TextBlock error = UI.Text("",13,UI.Mint);
            internal readonly TextBox Along = UI.Entry("",72);
            internal Frame Completion { get; private set; }
            private readonly TextBox cross = UI.Entry("",72);
            private readonly Button reuse;
            private int target;

            public TrialRow(StackPanel table, int index, Action<TrialRow> reuseTape)
            {
                var name = UI.Text(index==PositionModes.Kalman ? "航向卡尔曼" : PositionModes.Names[index]);
                name.Width=98;
                estimate.Width=195;
                Along.Tag="along_"+PositionModes.Codes[index];
                cross.Tag="cross_"+PositionModes.Codes[index];
                Along.TextChanged += delegate { Calculate(); };
                cross.TextChanged += delegate { Calculate(); };
                reuse=UI.Button("复用卷尺行程",()=>reuseTape(this));
                var row=new WrapPanel { VerticalAlignment=VerticalAlignment.Center };
                foreach (UIElement item in new UIElement[] {name,estimate,UI.Label("卷尺行程"),Along,reuse,
                    UI.Label("终点偏移"),cross,error}) row.Children.Add(item);
                row.Margin=new Thickness(0,4,0,0);
                table.Children.Add(row);
            }

            public void Set(Frame frame, int mm)
            {
                Completion=frame;
                target=mm;
                estimate.Text=frame==null ? "待测试" : "估计 "+frame.Get("delta")+"   最大偏移 "+frame.Get("maxcross");
                Along.Clear();
                cross.Clear();
                Along.IsEnabled=cross.IsEnabled=frame!=null;
                ShowReuse(false);
                Calculate();
            }

            internal void ShowReuse(bool available)
            {
                reuse.Visibility=available ? Visibility.Visible : Visibility.Collapsed;
            }

            private void Calculate()
            {
                decimal distance;
                int offset;
                if (!TryTape(Along.Text,10000,out distance)) {
                    error.Text=Along.Text=="" ? "" : "请输入 0–10000 mm";
                    return;
                }
                decimal diff=distance-target;
                error.Text="行程差 "+diff+" mm";
                if (int.TryParse(cross.Text,out offset) && Math.Abs((long)offset)<=10000)
                    error.Text="终点误差 "+Math.Sqrt((double)(diff*diff)+offset*offset).ToString("0.#")+" mm";
                else if (cross.Text!="") error.Text="偏移范围 ±10000 mm";
            }
        }

        private void BuildTrialTable()
        {
            var table=new StackPanel();
            table.Children.Add(UI.Text("单位 mm · 沿目标方向量行程，垂直方向量偏移。每种模式保留最近一次完成的定距，换方向、目标或限速清表。",12,UI.Muted));
            for (int i=0;i<rows.Length;++i) rows[i]=new TrialRow(table,i,ReuseTrialTape);
            trials.Content=table;
            View.Children.Add(trials);
            ClearTrials();
        }

        private void ClearTrials()
        {
            comparisonKey=null;
            trials.Header="三模式定距对比 · 开启平移保向和 XY 纠偏后，按住定距按钮测试";
            foreach (var row in rows) row.Set(null,0);
        }

        private TrialRow RecordTrial(Frame f)
        {
            int mode=Array.IndexOf(PositionModes.Codes,f.Get("loc")), target, limit, peak;
            string dir=f.Get("dir");
            if (mode<0 || f.Get("line")!="1" || !int.TryParse(f.Get("goal"),out target) || target<=0 ||
                !int.TryParse(f.Get("rpm"),out limit) || limit<=0 ||
                !int.TryParse(f.Get("maxcross"),out peak) || peak<0 ||
                (dir!="f" && dir!="b" && dir!="l" && dir!="r")) return null;
            string key=(dir=="l"?"左移":dir=="r"?"右移":dir=="f"?"前进":"后退")+"   "+target+" mm   "+limit+" RPM";
            if (comparisonKey!=key) ClearTrials();
            comparisonKey=key;
            trials.Header="三模式定距对比 · "+key+"    展开填实测值";
            rows[mode].Set(f,target);
            return rows[mode];
        }

        internal void BindTrialBook(TrialBook book,Func<long> clock)
        {
            trialBook=book;
            distanceClock=clock;
            book.DistanceTapeSource=completion=>DistanceTape(completion,null);
        }

        private void ClearDistanceTape()
        {
            if (distanceRow!=null) distanceRow.ShowReuse(false);
            distanceRequest=distanceCompletion=null;
            distanceRow=null;
            distanceSample=null;
            distanceFitIssue=null;
            recordedTape=null;
            distanceStarted=false;
            if (trialBook!=null) trialBook.InvalidateDistanceTape();
        }

        internal static bool MatchesDistanceCompletion(Frame request,Frame completion)
        {
            if (request==null || request.Type!="move" && request.Type!="locmove" ||
                completion.Type!="MOVE" || completion.Word(1)!="done" ||
                completion.Get("auto")!="0") return false;
            bool path=request.Type=="locmove";
            string mount=request.Word(5);
            return completion.Get("dir")==request.Word(1) && completion.Get("goal")==request.Word(2) &&
                completion.Get("rpm")==request.Word(3) && completion.Get("loc")== (path ? request.Word(4) : "enc") &&
                completion.Get("mount")== (mount=="" ? "0" : mount) && completion.Get("line")== (path ? "1" : "0");
        }

        private bool HasDistanceTape(Frame completion)
        {
            return completion!=null && ReferenceEquals(completion,distanceCompletion) && held==null &&
                hasSerial() && !profile.Busy && profile.Hash==distanceDraftHash &&
                (trialBook==null || trialBook.DistanceMotionVersion==distanceMotionVersion) &&
                (profile.BenchHash ?? profile.BoardHash)==distanceBoardHash;
        }

        private static bool TryTape(string text,int maximum,out decimal value)
        {
            return Decimal.TryParse(text,NumberStyles.AllowLeadingSign|NumberStyles.AllowDecimalPoint|NumberStyles.AllowLeadingWhite|
                NumberStyles.AllowTrailingWhite,CultureInfo.InvariantCulture,out value) && value>=0 && value<=maximum;
        }

        // A completed move can have several destinations. Refuse to select between conflicting entries.
        private string DistanceTape(Frame completion,TextBox destination)
        {
            if (!HasDistanceTape(completion)) return null;
            string fromTable=distanceRow==null || !ReferenceEquals(distanceRow.Completion,completion) ||
                distanceRow.Along==destination ? null : distanceRow.Along.Text;
            string fromFit=distanceSample==null || !fit.Current || tape==destination ? null :
                ReferenceEquals(distanceSample,fit.Pending) ? tape.Text : recordedTape;
            string fromBook=destination==null || trialBook==null ? null : trialBook.ReadDistanceTape(completion);
            decimal? selected=null;
            foreach (string input in new[]{fromTable,fromFit,fromBook}) {
                decimal mm;
                if (!TryTape(input,12000,out mm) || mm==0) continue;
                if (selected.HasValue && selected.Value!=mm) return null;
                selected=mm;
            }
            return selected.HasValue ? selected.Value.ToString(CultureInfo.InvariantCulture) : null;
        }

        private string CopyDistanceTape(TextBox destination,int maximum)
        {
            if (!String.IsNullOrWhiteSpace(destination.Text)) return "卷尺栏已有内容，请清空后再复用。";
            string value=DistanceTape(distanceCompletion,destination);
            decimal mm;
            if (!TryTape(value,maximum,out mm)) return "尚无本次定距可复用的卷尺值，请检查来源、单位与数值是否一致。";
            destination.Text=value;
            destination.Focus();
            return null;
        }

        private void ReuseTrialTape(TrialRow row)
        {
            if (row!=distanceRow) return;
            Note.Text=CopyDistanceTape(row.Along,10000) ?? "已填入本次定距的卷尺行程。";
        }
    }
}
