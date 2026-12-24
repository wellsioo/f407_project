using System;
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
            private readonly TextBox along = UI.Entry("",72), cross = UI.Entry("",72);
            private int target;

            public TrialRow(StackPanel table, int index)
            {
                var name = UI.Text(index==PositionModes.Kalman ? "航向卡尔曼" : PositionModes.Names[index]);
                name.Width=98;
                estimate.Width=195;
                along.Tag="along_"+PositionModes.Codes[index];
                cross.Tag="cross_"+PositionModes.Codes[index];
                along.TextChanged += delegate { Calculate(); };
                cross.TextChanged += delegate { Calculate(); };
                var row=UI.Row(name,estimate,UI.Label("卷尺行程"),along,UI.Label("终点偏移"),cross,error);
                row.Margin=new Thickness(0,4,0,0);
                table.Children.Add(row);
            }

            public void Set(Frame frame, int mm)
            {
                target=mm;
                estimate.Text=frame==null ? "待测试" : "估计 "+frame.Get("delta")+"   最大偏移 "+frame.Get("maxcross");
                along.Clear();
                cross.Clear();
                along.IsEnabled=cross.IsEnabled=frame!=null;
                Calculate();
            }

            private void Calculate()
            {
                int distance, offset;
                if (!int.TryParse(along.Text,out distance) || distance<0 || distance>10000) {
                    error.Text=along.Text=="" ? "" : "请输入 0–10000 mm";
                    return;
                }
                int diff=distance-target;
                error.Text="行程差 "+diff+" mm";
                if (int.TryParse(cross.Text,out offset) && Math.Abs((long)offset)<=10000)
                    error.Text="终点误差 "+Math.Sqrt(diff*diff+offset*offset).ToString("0.#")+" mm";
                else if (cross.Text!="") error.Text="偏移范围 ±10000 mm";
            }
        }

        private void BuildTrialTable()
        {
            var table=new StackPanel();
            table.Children.Add(UI.Text("单位 mm · 沿目标方向量行程，垂直方向量偏移。每种模式保留最近一次完成的定距，换方向、目标或限速清表。",12,UI.Muted));
            for (int i=0;i<rows.Length;++i) rows[i]=new TrialRow(table,i);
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

        private void RecordTrial(Frame f)
        {
            int mode=Array.IndexOf(PositionModes.Codes,f.Get("loc")), target, limit, peak;
            string dir=f.Get("dir");
            if (mode<0 || f.Get("line")!="1" || !int.TryParse(f.Get("goal"),out target) || target<=0 ||
                !int.TryParse(f.Get("rpm"),out limit) || limit<=0 ||
                !int.TryParse(f.Get("maxcross"),out peak) || peak<0 ||
                (dir!="f" && dir!="b" && dir!="l" && dir!="r")) return;
            string key=(dir=="l"?"左移":dir=="r"?"右移":dir=="f"?"前进":"后退")+"   "+target+" mm   "+limit+" RPM";
            if (comparisonKey!=key) ClearTrials();
            comparisonKey=key;
            trials.Header="三模式定距对比 · "+key+"    展开填实测值";
            rows[mode].Set(f,target);
        }
    }
}
