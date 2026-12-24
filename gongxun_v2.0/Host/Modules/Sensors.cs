using System;
using System.Collections.Generic;
using System.Globalization;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Shapes;

namespace Gongxun.Host
{
    internal sealed class ImuPage : Module
    {
        private readonly TextBlock stream = UI.Text("等待角度和角速度帧",12,UI.Muted);
        private readonly TextBlock probe = UI.Text("静置测试会记录 5 秒内的航向漂移和角速度峰值。",12,UI.Muted);
        private readonly TextBlock relative=UI.Text("点击记为零点，手动左转时相对角应增加。",12,UI.Muted);
        private long? phase, origin;
        private long lastStatus=-1;
        private readonly List<double> history=new List<double>();
        private readonly Polyline curve=new Polyline {Stroke=UI.Mint,StrokeThickness=2};
        private readonly Grid plot=new Grid { Height=74,ClipToBounds=true };
        public ImuPage(Func<string,bool> send) : base(send,"姿态传感器","\uE9D2",434,"USART6   ·   JY901S   /   按模块实际波特率开启接收。曲线显示最近 120 个有效航向样本。")
        {
            var baud=UI.Select(99,"115200","9600","19200","38400","57600","230400","460800","921600");
            Add(UI.Label("模块波特率"),baud,UI.Button("开启并跟踪",delegate {
                if (Send("imu on "+baud.Text)) { ClearReference(); Poll.IsChecked=true; }
            }),Cmd("读姿态","imu"), Cmd("静置测试 5 秒","imu test"),
                UI.Button("记为零点",delegate {
                    origin=phase;
                    if (!phase.HasValue) relative.Text="请开启并跟踪，等两种帧有效再记录。";
                    else ShowRelative();
                }));
            Polling("imu",200);
            Cards("横滚 Roll","俯仰 Pitch","航向 Yaw","Z 轴角速度");
            plot.Children.Add(new Border {Background=UI.Border,Height=1,VerticalAlignment=VerticalAlignment.Center});
            var label=UI.Text("航向   ±180°",11,UI.Muted);
            label.VerticalAlignment=VerticalAlignment.Top;
            plot.Children.Add(label);
            plot.Children.Add(curve);
            plot.SizeChanged+=delegate { Draw(); };
            var box=UI.Box(plot);
            box.Margin=new Thickness(0,0,0,8);
            View.Children.Add(box);
            stream.Margin=new Thickness(0,0,0,4);
            probe.Margin=new Thickness(0,0,0,5);
            probe.TextWrapping=TextWrapping.Wrap;
            View.Children.Add(stream);
            relative.Margin=new Thickness(0,0,0,5);
            View.Children.Add(relative);
            View.Children.Add(probe);
            Footer();
        }
        private void Draw()
        {
            double w=plot.ActualWidth,h=plot.ActualHeight;
            var points=new PointCollection();
            for(int i=0;i<history.Count;i++)
                points.Add(new Point(i*w/119.0,(180.0-history[i])*h/360.0));
            curve.Points=points;
        }
        private void ClearReference()
        {
            phase=origin=null;
            lastStatus=-1;
            relative.Text="点击记为零点，手动左转时相对角应增加。";
            relative.Foreground=UI.Muted;
        }
        private void ShowRelative()
        {
            if (!origin.HasValue || !phase.HasValue) return;
            relative.Foreground=UI.Mint;
            relative.Text="相对零点 "+((phase.Value-origin.Value)/1000.0).ToString("+0.00;-0.00;0.00",CultureInfo.InvariantCulture)+
                "°     俯视左转为正，右转为负。仅供上位机测量。";
        }
        public override void Tick(long now)
        {
            base.Tick(now);
            if (lastStatus>=0 && now-lastStatus>800) {
                ClearReference();
                stream.Text="帧状态已过期，请重新读取。";
                stream.Foreground=UI.Gold;
            }
        }
        private void ClearPlot() { history.Clear(); Draw(); }
        private string epoch="",lastAngle="";
        public override void Reset()
        {
            base.Reset();
            ClearPlot();
            ClearReference();
            epoch=lastAngle="";
            stream.Text="等待角度和角速度帧";
            probe.Text="保持车身静止 5 秒，分别比较电机断电和上电时的波动。";
        }
        public override void Receive(Frame f,long now)
        {
            if (f.Type=="IMUSTAT") {
                long sample=0;
                bool ready=f.Get("ready")=="1" && long.TryParse(f.Get("phase_md"),out sample);
                if (!ready) ClearReference();
                else {
                    lastStatus=now;
                    phase=sample;
                    ShowRelative();
                }
                stream.Foreground=ready ? UI.Mint : UI.Gold;
                stream.Text=(ready?"两种帧均有效":"等待新帧")+"     航向帧龄 "+f.Get("yaw_ms")+
                    " ms     角速度帧龄 "+f.Get("gyro_ms")+" ms     连续航向 "+f.Scaled("phase_md",1000,"°");
                stream.TextWrapping=TextWrapping.Wrap;
                if (f.Get("accels")!="—") stream.Text+="    加速度 "+f.Get("accels")+" 帧    XY "+InertialComparison.Status(f.Get("xy"));
                return;
            }
            if (f.Type=="PROBE") {
                if (f.Word(1)=="demo") probe.Text="静置测试需连接实车，演示航向会自动变化。";
                else if (f.Word(1)=="done")
                    probe.Text="5 秒漂移 "+f.Scaled("drift_md",1000,"°")+"    峰峰值 "+f.Scaled("span_md",1000,"°")+
                        "    角速度峰值 "+f.Scaled("peak_mdps",1000,"°/s")+"    角度 / 角速度 "+
                        f.Scaled("angles",5,"")+" / "+f.Scaled("gyros",5," Hz")+"    校验错误 "+f.Get("bad");
                else probe.Text=f.Word(1)=="running" ? "采集中，请保持车身静止 5 秒…" : "缺少新鲜角度或角速度，请检查波特率和模块输出。";
                if (f.Word(1)=="done" && f.Get("xy")!="—") probe.Text+="\n静置漂移    "+InertialComparison.Estimate(f,0);
                return;
            }
            if (f.Type!="IMU") return;
            Sample(now);
            if (f.Word(1)=="off")
            {
                Values.Reset(); ClearPlot(); ClearReference(); lastAngle="";
                stream.Text="等待角度和角速度帧";
                Note.Text="USART6 未开启，选择模块波特率后点击开启接收。";
                return;
            }
            bool fresh=f.Get("angle_fresh")=="1";
            string[] names={"roll_md","pitch_md","yaw_md"};
            for(int i=0;i<3;i++) Values[i]=fresh?f.Scaled(names[i],1000,"°"):"—";
            Values[3]=f.Get("gyro_fresh")=="1"?f.Scaled("gyro_z_mdps",1000,"°/s"):"—";
            Note.Text="USART6   /   "+f.Get("baud")+" bps        有效帧  "+f.Get("frames")+"        校验错误  "+f.Get("bad")+
                      "        "+(fresh?"航向有效":"未收到新角度")+"   ·   "+(f.Get("gyro_fresh")=="1"?"角速度有效":"未收到新角速度");
            if (!fresh || epoch!=f.Get("epoch")) { ClearPlot(); ClearReference(); lastAngle=""; }
            epoch=f.Get("epoch");
            int yaw;
            if (fresh && lastAngle!=f.Get("angles") && int.TryParse(f.Get("yaw_md"),out yaw))
            {
                lastAngle=f.Get("angles");
                history.Add(yaw/1000.0);
                if (history.Count>120) history.RemoveAt(0);
                Draw();
            }
        }
    }
}
