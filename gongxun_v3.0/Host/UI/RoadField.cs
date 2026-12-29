using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Shapes;

namespace Gongxun.Host
{
    internal sealed partial class RoadDesk
    {
        private bool online,fetching,connectingPi;
        private DateTime nextImage;
        private string endpoint;
        private readonly Image preview=new Image {Stretch=Stretch.Uniform,MaxHeight=390};
        private readonly ComboBox camera=UI.Select(110,"夹爪相机","前摄");
        private readonly TextBlock poseLabel=UI.Label("位置未知"),videoLabel=UI.Label("等待连接"),planLabel=UI.Text("选择封闭路段",14,UI.Mint);
        private readonly Canvas map=new Canvas {Width=520,Height=520,Background=UI.Panel};
        private readonly TextBox code=UI.Entry("",215);
        private readonly ComboBox zone=UI.Select(85,"1 区","2 区");
        private readonly HashSet<int> blocked=new HashSet<int>();
        private string[] plan,display;
        private Point? location;
        private int revision;
        private static readonly int[] xs={350,1200,2125},ys={2100,1200,350};

        private static byte[] Download(string url,bool post=false)
        {
            var req=(HttpWebRequest)WebRequest.Create(url);
            if(post){req.Method="POST";req.ContentLength=0;}
            req.Proxy=null; req.AllowAutoRedirect=false;
            req.Timeout=url.EndsWith("/qr")?7500:3000;
            req.ReadWriteTimeout=3000;
            try {
                using(var response=req.GetResponse())
                using(var s=response.GetResponseStream())
                using(var buffer=new MemoryStream()) {
                    s.CopyTo(buffer);return buffer.ToArray();
                }
            } catch(WebException e) {
                if(e.Response==null)throw;
                using(var reader=new StreamReader(e.Response.GetResponseStream()))throw new IOException(reader.ReadToEnd());
            }
        }
        internal static Tuple<string,string> ProbeRoad(string host, int port=8766)
        {
            if(Uri.CheckHostName(host)==UriHostNameType.Unknown)throw new IOException("请填写主机名或 IP");
            IPAddress literal;
            var addresses=IPAddress.TryParse(host,out literal)?new[]{literal}:Dns.GetHostAddresses(host);
            WebException failure=null;
            // The Pi service listens on IPv4. A .local name can also advertise IPv6 addresses.
            foreach(var ip in addresses.Distinct().OrderBy(ip=>ip.AddressFamily!=AddressFamily.InterNetwork)) {
                string url=new UriBuilder(Uri.UriSchemeHttp,ip.ToString(),port).Uri.GetLeftPart(UriPartial.Authority);
                try {
                    string info=Encoding.UTF8.GetString(Download(url+"/status")).Trim();
                    if(!info.StartsWith("ROAD 1 ",StringComparison.Ordinal))throw new IOException("未找到无雷达服务");
                    return Tuple.Create(url,info);
                } catch(WebException e) {failure=e;}
            }
            throw new IOException("树莓派 "+host+" 的 "+port+" 端口未响应"+(failure==null?"":" · "+failure.Message),failure);
        }
        private async Task ConnectPi()
        {
            if(owner!=null || connectingPi)return;
            connectingPi=true;
            try {
                string host=address.Text.Trim();
                journal.Line("PI-TX  /status");
                var reply=await Task.Run(()=>ProbeRoad(host));
                journal.Line("PI  "+reply.Item2);
                if(endpoint!=reply.Item1)InvalidatePlan();
                endpoint=reply.Item1;online=true;
                trayStatus.Text="树莓派车槽 · 请点读取记录";
                network.Text=reply.Item2=="ROAD 1 cameras=1"?"树莓派 · 双摄在线":"树莓派 · 相机待就绪";
                SaveSettings();Note("已连接 "+host+" · "+endpoint);
            } catch(Exception e){online=false;network.Text="树莓派离线";Note(e.Message);}
            finally {connectingPi=false;}
        }
        private async Task<string> Request(string path)
        {
            if(!online)throw new IOException("请连接树莓派");
            var ct=owner.Token;ct.ThrowIfCancellationRequested();
            string url=endpoint+path;
            journal.Line("PI-TX  "+path);
            bool update=path.StartsWith("/tray?");
            if(update)trayStatus.Text="车槽变更待确认 · 如通信中断请读回并核对实物";
            string reply;
            try {reply=await Task.Run(()=>Encoding.UTF8.GetString(Download(url,update)).Trim());}
            catch(IOException e) {
                if(path=="/tray" && e.Message.Contains("未知请求"))
                    throw new IOException("树莓派服务缺少车槽记录接口，请先更新派端程序");
                throw;
            }
            journal.Line("PI  "+reply);
            if(update || path=="/tray")ShowTray(RoadRun.TrayDigits(reply));
            ct.ThrowIfCancellationRequested();Log("PI  "+reply,false);return reply;
        }
        private async void Preview()
        {
            if(fetching || DateTime.UtcNow<nextImage)return;
            fetching=true;
            bool raw=selected==2;
            string url=endpoint+(raw || camera.SelectedIndex==0?"/hand.jpg":"/front.jpg");
            try {
                var bitmap=await Task.Run(()=>{
                    var img=new BitmapImage();
                    using(var stream=new MemoryStream(Download(url))) {
                        img.BeginInit();img.CacheOption=BitmapCacheOption.OnLoad;img.StreamSource=stream;img.EndInit();img.Freeze();
                    }
                    return img;
                });
                if(online && raw)rawPreview.Source=bitmap;
                else if(online){preview.Source=bitmap;videoLabel.Text="接收 "+DateTime.Now.ToString("HH:mm:ss.fff");}
            } catch(Exception e){if(raw)rawPreview.Source=null;else preview.Source=null;videoLabel.Text="无新帧";videoLabel.ToolTip=e.Message;}
            finally {fetching=false;nextImage=DateTime.UtcNow.AddMilliseconds(145);}
        }
        private void InvalidatePlan()
        {
            revision++;plan=null;display=null;planLabel.Text="待规划";
            Draw();
        }
        private static double X(double x) {return 20+x/5;}
        private static double Y(double y) {return 500-y/5;}
        private void Put(UIElement item,double x,double y)
        {
            Canvas.SetLeft(item,x);Canvas.SetTop(item,y);map.Children.Add(item);
        }
        private void Line(double x,double y,double a,double b,Brush color,double width)
        {
            map.Children.Add(new Line {X1=X(x),Y1=Y(y),X2=X(a),Y2=Y(b),Stroke=color,StrokeThickness=width});
        }
        private void Draw()
        {
            rawStart.Text="起点 "+(zone.SelectedIndex+1)+" 区 · "+
                (blocked.Count==0?"未封路":"封路 "+string.Join("、",blocked.OrderBy(n=>n)))+
                " · 在「数据与比赛」修改";
            rawGap.Text=ApproachInfo(p);
            map.Children.Clear();
            for(int i=0;i<12;i++) {
                bool h=i<6;
                int col=h?i%2:(i-6)%3,row=h?i/2:(i-6)/3;
                int x=xs[col],y=ys[row],a=xs[col+(h?1:0)],b=ys[row+(h?0:1)];
                bool closed=blocked.Contains(i+1);
                Line(x,y,a,b,closed?UI.Red:UI.Border,16);
            }
            if(display!=null) {
                Point? last=null;
                foreach(string s in display) {
                    Frame f=new Frame(s);
                    if(f.Type!="MOVE" && f.Type!="START")continue;
                    Point q=new Point(int.Parse(f.Word(1)),int.Parse(f.Word(2)));
                    if(last.HasValue)Line(last.Value.X,last.Value.Y,q.X,q.Y,UI.Mint,4);
                    last=q;
                }
            }
            for(int i=0;i<12;i++) {
                int id=i+1,col=i<6?i%2:(i-6)%3,row=i<6?i/2:(i-6)/3;
                double x=i<6?(xs[col]+xs[col+1])/2.0:xs[col],y=i<6?ys[row]:(ys[row]+ys[row+1])/2.0;
                var button=UI.Button(id.ToString("00"),()=>{
                    if(owner!=null)return;
                    if(!blocked.Add(id))blocked.Remove(id);
                    InvalidatePlan();
                });
                button.Width=46;button.Padding=new Thickness(2);button.FontSize=16;
                button.Background=blocked.Contains(id)?UI.Color("#BB3240"):UI.Subtle;
                Put(button,X(x)-23,Y(y)-16);
            }
            Put(UI.Text("取物区",17),234,22);Put(UI.Text("粗加工",17),234,461);
            Put(UI.Text("结果区",17),15,248);Put(UI.Text("扫码",17),462,248);
            Put(UI.Text("起点 "+(zone.SelectedIndex+1),14,UI.Accent),435,zone.SelectedIndex==0?18:479);
            if(location.HasValue)Put(new Ellipse {Width=20,Height=20,Fill=UI.Gold,Stroke=UI.Light,StrokeThickness=3},
                X(location.Value.X)-10,Y(location.Value.Y)-10);
        }
        private void Pose(double x,double y,double yaw)
        {
            location=new Point(x,y);
            poseLabel.Text=String.Format("卡尔曼估计 / 工位校正    X {0:F0}   Y {1:F0} mm   航向 {2:F1}°",x,y,yaw);
            Draw();
        }
        internal static string PlanPath(RaceProfile p,int start,IEnumerable<int> closed,string task,bool toRaw)
        {
            string docks=string.Join(";",Enumerable.Range(0,4).Select(i=>p["dock["+i+"].x"].Value+","+p["dock["+i+"].y"].Value));
            return (toRaw?"/to-raw":"/plan")+"?zone="+start+"&blocked="+string.Join(",",closed.OrderBy(n=>n))+
                   "&body_mm="+p["body_mm"].Value+"&margin_mm="+p["margin_mm"].Value+"&yaw_limit="+p["yaw_limit"].Value+
                   "&docks="+Uri.EscapeDataString(docks)+(toRaw?"&approach=1":"&code="+Uri.EscapeDataString(task));
        }
        private async Task<string[]> Plan(string task,bool toRaw=false)
        {
            int ticket=revision;
            string path=PlanPath(p,zone.SelectedIndex+1,blocked,task,toRaw);
            string[] lines=(await Request(path)).Split(new[]{'\r','\n'},StringSplitOptions.RemoveEmptyEntries);
            if(ticket!=revision || lines.Length<2 || !lines[0].StartsWith("START "))throw new IOException("路线无效或配置已改变");
            if(toRaw)RoadRun.CheckRawRoute(lines,zone.SelectedIndex+1,p["dock[1].x"].Value,p["dock[1].y"].Value);
            display=lines;Draw();
            planLabel.Text=toRaw?"起点 → 转盘区":task==""?"前往扫码区":"两轮路线 · "+lines.Count(s=>s.StartsWith("MOVE "))+" 个移动步骤";
            return lines;
        }
        private async Task Scan(RoadRun run)
        {
            InvalidatePlan();code.Clear();
            await run.Execute(await Plan(""));
            camera.SelectedIndex=1;
            code.Text=await Request("/qr");
            plan=await Plan(code.Text);
            Note("扫码完成 · 核对路线后点击正式开始");
        }
        private async Task Start(RoadRun run)
        {
            if(plan==null)throw new IOException("请先扫码或在扫码位生成路线");
            if(!online)throw new IOException("请先连接树莓派");
            run.CheckAlignment();
            run.CheckFixed();
            await run.CheckEmptyTray();
            string[] steps=plan;plan=null;
            planLabel.Text="运行中 · "+code.Text;
            await run.Execute(steps);
            planLabel.Text="两轮指令已完成 · 请核对落料";
        }
        private FrameworkElement Dashboard()
        {
            zone.SelectedIndex=p["zone"].Value-1;
            code.TextChanged+=delegate {InvalidatePlan();};
            zone.SelectionChanged+=delegate {
                if(zone.SelectedIndex>=0) {
                    p["zone"].Value=zone.SelectedIndex+1;
                    inputs["zone"].Text=p["zone"].Value.ToString();
                    location=null;poseLabel.Text="位置未知";
                    InvalidatePlan();
                }
            };
            var d=new DockPanel();
            Top(d,Row(zone,UI.Button("清除封路",()=>{if(owner==null){blocked.Clear();InvalidatePlan();}}),
                UI.Button("前往扫码区并扫码",()=>Run("前往扫码",Scan)),code,
                UI.Button("从扫码位规划",()=>Run("规划",async r=>{
                    if(code.Text.Trim()=="")code.Text=await Request("/qr");
                    plan=await Plan(code.Text.Trim());
                },false)),UI.Button("正式开始",()=>Run("比赛",Start),true)));
            var grid=new Grid();
            grid.ColumnDefinitions.Add(new ColumnDefinition());grid.ColumnDefinitions.Add(new ColumnDefinition());
            var left=new DockPanel {Margin=new Thickness(0,0,14,0)};
            Top(left,Row(planLabel,UI.Label("    点编号封路 · 红色封闭 · 绿色路线")));
            left.Children.Add(new Viewbox {Child=map});
            var right=new DockPanel();
            Top(right,Row(camera,videoLabel));Top(right,Row(poseLabel));
            right.Children.Add(UI.Box(preview));
            grid.Children.Add(left); Grid.SetColumn(right,1);grid.Children.Add(right);
            d.Children.Add(grid);
            Draw();return d;
        }
    }
}
