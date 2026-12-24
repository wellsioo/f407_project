using System;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    // Display only. Never feed the acceleration estimate back to DistanceFit or the motor bus.
    internal static class InertialComparison
    {
        internal static string Status(string state)
        {
            switch (state) {
                case "invalid": return "惯性采样失效，请检查帧间隔、姿态和振动";
                case "disagree": return "轮算与惯性偏差过大或轮程越界，请检查 +X 方向、打滑和漂移";
                case "limit": return "达到 7.5 秒保护时限，请缩短距离";
                case "ready": return "可测，起步前须静止";
                case "busy": return "请先停稳底盘，再开始测量";
                case "rest": return "请静置 1 秒";
                case "frames": return "检查加速度、角速度和角度三种帧及输出频率";
                case "gap": return "采样中断或校验错误";
                case "mount": return "检查模块是否正面朝上、安装倾角或冲击";
                case "end": return "末段振动或未停稳";
                case "long": return "超过 8 秒，缩短测试距离";
                case "turn": return "转角超过 10°";
                case "drift": return "末速度残差过大，检查振动和安装";
                case "reset": return "采集被重置";
                default: return "本次无惯性数据";
            }
        }

        internal static string Pair(long x, long y, int orientation)
        {
            switch (orientation) {
                case 2: return "(" + (-y) + ", " + x + ")";
                case 3: return "(" + (-x) + ", " + (-y) + ")";
                case 4: return "(" + y + ", " + (-x) + ")";
                default: return "(" + x + ", " + y + ")";
            }
        }

        internal static string Estimate(Frame f, int orientation)
        {
            int x,y,rx,ry;
            if (f.Get("xy") != "ok") return "惯性未采纳 · " + Status(f.Get("xy"));
            if (!int.TryParse(f.Get("ix"),out x) || !int.TryParse(f.Get("iy"),out y) ||
                !int.TryParse(f.Get("rawx"),out rx) || !int.TryParse(f.Get("rawy"),out ry))
                return "惯性数据不完整";
            return (orientation <= 0 ? "模块轴" : "车体轴") + "实时积分 " + Pair(rx,ry,orientation) +
                "    停车修正后 " + Pair(x,y,orientation) + " mm";
        }

        internal static string Summary(Frame f, int orientation)
        {
            int delta,cross;
            string dir = f.Get("dir");
            bool legacy = f.Get("loc")=="—";
            if (!int.TryParse(f.Get(legacy?"delta":"wheel"),out delta) || !int.TryParse(f.Get(legacy?"cross":"wcross"),out cross) ||
                (dir!="l" && dir!="r" && dir!="f" && dir!="b")) return "缺少轮算坐标";
            long along = (dir=="b" || dir=="r") ? -(long)delta : delta;
            string wheels = (dir=="f" || dir=="b") ? Pair(along,cross,1) : Pair(cross,along,1);
            int peak;
            string yaw = int.TryParse(f.Get("peak"),out peak) && peak>=0 ?
                "    最大偏航 " + f.Scaled("peak",1000,"°") : "";
            string source=f.Get("loc");
            string info=source=="imu" ? "    控制取实时积分" : source=="fuse" ? "    控制取 70% 轮算 + 30% 实时积分" : "";
            return "轮算 " + wheels + " mm    " + Estimate(f,orientation) + yaw + info;
        }
    }

    internal sealed partial class ChassisPage
    {
        private readonly ComboBox mounting = UI.Select(112,"方向待核对","朝车头","朝车左","朝车尾","朝车右");
        private readonly TextBlock xyStatus = UI.Text("",12,UI.Muted);
        private readonly TextBlock xyResult = UI.Text("",13,UI.Accent);
        private Frame lastComparison;
        private Button measureXY;
        private readonly TextBlock manualXY = UI.Text("",13,UI.Accent);
        private Frame lastManual;
        private bool measuring, awaitingXY;
        private long pollXY, xyClock, xyDeadline;

        private void BuildComparison()
        {
            mounting.ToolTip = "模块水平正面向上。按 +X 箭头选择方向，纯 IMU 和融合控制都使用此方向。";
            mounting.SelectionChanged += delegate { ShowComparison(lastComparison); ShowManualXY(); };
            var row = new WrapPanel { Margin = new Thickness(0,0,0,4) };
            measureXY = UI.Button("IMU 测 X/Y",delegate {
                if (!hasSerial() || profile.Busy || held!=null || awaitingXY) {
                    manualXY.Text="请连接串口，停稳后测量。";
                    return;
                }
                if (!Send(measuring ? "xy end" : "xy start")) return;
                awaitingXY=true;
                xyDeadline=xyClock+1200;
                measureXY.IsEnabled=false;
                manualXY.Text="等候 IMU 数据…";
            },true);
            measureXY.ToolTip="先开启 IMU 并静置 1 秒。只测量，不发运动命令。停稳后结束，最长 7.5 秒。";
            row.Children.Add(measureXY);
            row.Children.Add(UI.Label("X 前正 / Y 左正 · 独立测量，不启动底盘"));
            row.Children.Add(xyStatus);
            View.Children.Add(row);
            manualXY.TextWrapping = TextWrapping.Wrap;
            View.Children.Add(manualXY);
            xyResult.TextWrapping = TextWrapping.Wrap;
            View.Children.Add(xyResult);
            ShowComparison(null);
        }

        private void ResetManualXY()
        {
            measuring=awaitingXY=false;
            lastManual=null;
            measureXY.IsEnabled=true;
            measureXY.Content="IMU 测 X/Y";
            manualXY.Text="";
        }

        private void PollManualXY(long now)
        {
            xyClock=now;
            if (!measuring && !awaitingXY) return;
            if (now>=xyDeadline || !hasSerial()) {
                ResetManualXY();
                manualXY.Text="IMU 测量回包超时，请核对固件和串口。";
            } else if (measuring && !awaitingXY && !profile.Busy && now>=pollXY) {
                pollXY=now+150;
                Send("xy read");
            }
        }

        private void ReceiveManualXY(Frame frame,long now)
        {
            lastManual=frame;
            awaitingXY=false;
            measuring=frame.Get("xy")=="live";
            measureXY.Content=measuring ? "结束测量" : "IMU 测 X/Y";
            measureXY.IsEnabled=true;
            xyDeadline=now+1200;
            pollXY=now+150;
            ShowManualXY();
        }

        private void ShowManualXY()
        {
            var f=lastManual;
            if (f==null) return;
            int x,y,vx,vy,axis=mounting.SelectedIndex;
            string state=f.Get("xy");
            if (state!="live" && state!="ok" && state!="end" && state!="drift") {
                manualXY.Text="IMU · "+InertialComparison.Status(state);
                return;
            }
            if (!int.TryParse(f.Get("rawx"),out x) || !int.TryParse(f.Get("rawy"),out y) ||
                !int.TryParse(f.Get("vx"),out vx) || !int.TryParse(f.Get("vy"),out vy)) {
                manualXY.Text="IMU 数据不完整";
                return;
            }
            bool swap=axis==2 || axis==4;
            string peak=f.Get("px")=="—" ? "" : "    原始峰值 |X| "+f.Get(swap?"py":"px")+
                " / |Y| "+f.Get(swap?"px":"py")+" mm";
            string length = "    原始位移量 "+Math.Sqrt((double)x*x+(double)y*y).ToString("0.#")+" mm";
            manualXY.Text="独立测量 "+f.Scaled("ms",1000," s")+"    "+
                (state=="ok" ? InertialComparison.Estimate(f,axis) :
                 (axis==0 ? "模块轴" : "车体轴")+"原始位移 "+InertialComparison.Pair(x,y,axis)+" mm")+
                length+"    速度 "+InertialComparison.Pair(vx,vy,axis)+" mm/s"+peak+
                (measuring ? "    停稳后结束，最长 7.5 秒" :
                  state=="ok" ? "    请核对起止均静止" : "    未校正 · "+InertialComparison.Status(state));
        }

        private void ShowComparison(Frame f)
        {
            lastComparison = f;
            int axis;
            xyResult.Text = f==null ? "" : InertialComparison.Summary(f,
                int.TryParse(f.Get("mount"),out axis) && axis>0 ? axis : mounting.SelectedIndex);
            xyResult.Visibility = f==null ? Visibility.Collapsed : Visibility.Visible;
        }
    }
}
