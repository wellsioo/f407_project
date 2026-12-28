using System;
using System.Diagnostics;
using System.Collections.Generic;
using System.Text.RegularExpressions;
using System.Windows;
using System.Windows.Controls;
using System.IO;
using System.Threading.Tasks;

namespace Gongxun.Host
{
    // HTTP 只读。SSH 在独立窗口认证，调试台不接触口令。
    internal sealed class FieldLink : StackPanel
    {
        private readonly TextBox target=UI.Entry("luffy@luffy.local",218), uart=UI.Entry("/dev/ttyAMA0",154), lidar=UI.Entry("/dev/ttyUSB0",154);
        private readonly TextBlock info=UI.Text("",13,UI.Accent), message=UI.Text("",13,UI.Gold), age=UI.Text("",13,UI.Muted);
        private readonly TextBlock raw=UI.Text("",12,UI.Muted);
        private readonly StackPanel preview=new StackPanel();
        private readonly Image image=new Image {MaxHeight=220,HorizontalAlignment=HorizontalAlignment.Left};
        private readonly CheckBox live=new CheckBox {Content="显示实时画面",VerticalAlignment=VerticalAlignment.Center};
        private readonly ComboBox camera=UI.Select(110,"夹爪相机","前摄");
        private readonly Func<string> locked;
        private long next;
        private bool fetching;
        private int generation;

        internal FieldLink(Func<string> interlock)
        {
            locked=interlock;
            message.TextWrapping=info.TextWrapping=TextWrapping.Wrap;
            Children.Add(UI.Row(UI.Label("用户名@地址"),target,UI.Button("检查设备与依赖",()=>Launch("check")),
                UI.Button("仅建隧道",()=>Launch("tunnel")),UI.Button("读取状态",Read)));
            Children.Add(UI.Text("已运行同一服务时仅建隧道。首次使用先停占用 U10、双摄或雷达的其他进程。",13,UI.Muted));
            var controls=new WrapPanel {Margin=new Thickness(0,10,0,8)};
            foreach(var x in new UIElement[]{UI.Label("U10"),uart,UI.Label("雷达"),lidar,
                UI.Button("上传并启动 Q/R",()=>Launch("full"),true),UI.Button("仅雷达与串口",()=>Launch("radar")),
                UI.Button("双摄网页与录像",Browse)}) controls.Children.Add(x);
            Children.Add(controls);
            message.Text="需 SSH 登录。每次上传到新的用户目录，不改自启。保持 SSH 窗口开启。";
            Children.Add(message);
            Children.Add(info);
            raw.TextWrapping=TextWrapping.Wrap;
            Children.Add(new Expander {Header="原始状态与错误详情",Content=raw,Margin=new Thickness(0,6,0,4)});
            var bar=new WrapPanel();
            bar.Margin=new Thickness(0,8,0,8);
            bar.Children.Add(camera);
            bar.Children.Add(live);
            preview.Children.Add(bar);
            age.TextWrapping=TextWrapping.Wrap;
            preview.Children.Add(age);
            preview.Children.Add(image);
            camera.SelectionChanged+=delegate {InvalidateFrame();};
            live.Unchecked+=delegate {InvalidateFrame();};
            preview.IsVisibleChanged+=delegate {if (!preview.IsVisible) InvalidateFrame();};
            InvalidateFrame();
        }

        private void Browse()
        {
            try {Process.Start(new ProcessStartInfo("http://127.0.0.1:8765/"){UseShellExecute=true});}
            catch(Exception e) {message.Text=e.Message;}
        }

        private void Launch(string mode)
        {
            string problem=locked();
            if (problem!=null) {message.Text=problem;return;}
            if (!Regex.IsMatch(target.Text,@"\A[A-Za-z0-9_][A-Za-z0-9_.-]{0,31}@[A-Za-z0-9][A-Za-z0-9.-]{0,126}\z") ||
                !Regex.IsMatch(uart.Text,@"\A/dev/[A-Za-z0-9_./:-]+\z") || !Regex.IsMatch(lidar.Text,@"\A/dev/[A-Za-z0-9_./:-]+\z") ||
                uart.Text==lidar.Text) {message.Text="请核对用户名@主机及两个不同的 /dev/ 设备。";return;}
            try {
                string file=Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"Tools","start_field.ps1");
                if (!File.Exists(file)) throw new IOException("请从 v3 工程目录运行上位机，并保留 Tools 和 Pi 目录。");
                var process=new ProcessStartInfo("powershell.exe","-NoProfile -NoExit -ExecutionPolicy RemoteSigned -File \""+file+
                    "\" -Target "+target.Text+" -Mode "+mode+" -Uart "+uart.Text+" -Radar "+lidar.Text);
                process.UseShellExecute=true;
                Process.Start(process);
                message.Text="在 SSH 窗口核对主机并登录。启动后点「读取状态」。结束现场服务用 Ctrl+C。";
            } catch(Exception e) {message.Text=e.Message;}
        }

        // UART 计数来自派端。近期收到请求不能证明 F407 收到对应答复。
        internal static string Summary(string body)
        {
            var fields=new Dictionary<string,string>();
            foreach(string line in body.Split('\n')) {
                int split=line.IndexOf('=');
                if (split>0) fields[line.Substring(0,split)]=line.Substring(split+1).Trim();
            }
            Func<string,string> get=k=>fields.ContainsKey(k)?fields[k]:"—";
            if (get("service")!="gongxun-field-v1") throw new FormatException("本机 8765 端口未返回 v3 现场服务状态。");
            Func<string,string> verified=k=>get(k).StartsWith("verified=1 ",StringComparison.Ordinal)?"已标定":"未确认";
            Func<string,string> frame=k=>{
                int ageMs;
                return int.TryParse(get(k+"_age_ms"),out ageMs) && ageMs>=0 ? ageMs+" ms" : "无帧";
            };
            string link=get("uart")!="open"?"未打开":get("uart_recent")!="1"?"近期未收到主控帧":
                get("uart_business")=="1"?"近期收到业务请求":"近期仅有心跳";
            string cameras=get("mode")=="radar-only"?"仅雷达与串口，摄像头未启动":
                "前摄帧龄 "+frame("front")+"    夹爪帧龄 "+frame("hand")+"    视觉标定"+(get("camera_verified")=="1"?"已确认":"未确认");
            return "U10  "+get("uart_port")+"    "+link+"    派端收 / 发 "+get("uart_counts")+
                "\n雷达  "+get("radar_port")+"    启停区 1 "+verified("radar_zone1")+"    启停区 2 "+verified("radar_zone2")+
                "\n"+cameras+"\n最近请求  "+get("request")+"    最近应答  "+get("result");
        }

        private bool reading;
        private async void Read()
        {
            if (reading) return;
            reading=true;
            raw.Text=message.Text="";
            info.Text="正在读取…";
            try {
                raw.Text=await Task.Run(()=>CameraLab.Request("/status",null,null).Text);
                info.Text=Summary(raw.Text);
                message.Text=DateTime.Now.ToString("HH:mm:ss")+"  读取快照。请在主控侧核对本轮应答，历史记录可能来自上一趟。";
            } catch(Exception e) {info.Text=e.Message;}
            finally {reading=false;}
        }

        internal void AttachPreview(StackPanel panel) {panel.Children.Add(preview);}
        internal void DetachPreview()
        {
            var parent=preview.Parent as Panel;
            if (parent!=null) parent.Children.Remove(preview);
            InvalidateFrame();
        }
        private void InvalidateFrame()
        {
            generation++; image.Source=null; image.Visibility=Visibility.Collapsed; age.Text=""; next=0;
        }
        internal async void Tick(long now)
        {
            if (fetching || !preview.IsVisible || live.IsChecked!=true || now<next) return;
            next=now+220;
            int token=generation;
            string path=camera.SelectedIndex==0?"/hand.jpg":"/front.jpg";
            fetching=true;
            try {
                var frame=await Task.Run(()=>CameraLab.CameraFrame.Decode(CameraLab.Request(path,null,null)));
                if (generation!=token) return;
                age.Text="    帧 "+frame.Number+"   发送时帧龄 "+frame.Age+" ms";
                image.Source=frame.Image; image.Visibility=Visibility.Visible;
            } catch(Exception) {
                if (generation==token) {InvalidateFrame(); age.Text="    未收到新画面，检查相机与隧道。"; next=now+1500;}
            } finally {fetching=false;}
        }
    }
}
