using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Markup;
using System.Windows.Threading;

namespace Gongxun.Host
{
    internal sealed partial class RoadDesk
    {
        public readonly Window Window;
        private readonly RaceProfile p=new RaceProfile();
        private readonly LiveTuning tuning;
        private readonly ComboBox ports=new ComboBox {Width=115,IsEditable=true};
        private readonly TextBox address=UI.Entry("luffy.local",190);
        private readonly TextBox logs=UI.Entry("",double.NaN);
        private readonly TextBlock status=UI.Text("串口未连接",14), network=UI.Text("树莓派离线",14,UI.Muted),
            activity=UI.Text("就绪",14,UI.Mint), message=UI.Text("",13,UI.Gold);
        private readonly ContentControl page=new ContentControl {HorizontalContentAlignment=HorizontalAlignment.Stretch,VerticalContentAlignment=VerticalAlignment.Stretch};
        private readonly List<Button> tabs=new List<Button>();
        private readonly DispatcherTimer timer=new DispatcherTimer {Interval=TimeSpan.FromMilliseconds(50)};
        private SerialLink link;
        private CancellationTokenSource owner;
        private TaskCompletionSource<Frame> wait;
        private Frame motion;
        private RoadRun activeRun;
        private DateTime nextNav;
        private string expect;
        private bool opening,keeping;
        private DateTime nextKeep;
        private uint? applied;
        private readonly string root;
        private readonly bool testing;
        private readonly RoadSessionLog journal;
        private readonly TextBlock logState=UI.Label("本次记录自动保存，退出后压缩");
        internal string LogArchive { get { return journal.Archive; } }
        private void Snapshot(string reason)
        {
            journal.Snapshot(reason,p,extra.Select(x=>"# road."+x.Key+"="+x.Value.Text));
        }
        private int selected;
        private readonly FrameworkElement[] pages;
        private string local { get { return Path.Combine(root,"Build",testing?"RoadDeskTest":"RoadDesk"); } }
        private string localProfile { get { return Path.Combine(local,"current.gx2"); } }

        private readonly Func<SerialLink> create;
        public RoadDesk(string folder, Func<SerialLink> factory=null)
        {
            root=folder; testing=factory!=null; create=factory??(()=>new SerialLink());
            using(Stream s=Assembly.GetExecutingAssembly().GetManifestResourceStream("Shell.xaml"))
                Window=(Window)XamlReader.Load(s);
            Window.Title="工创搬运车   /   F407    ·    路段联调";
            Window.MinWidth=Math.Min(880,SystemParameters.WorkArea.Width);
            Window.MinHeight=Math.Min(540,SystemParameters.WorkArea.Height);
            Window.Width=Math.Min(1200,SystemParameters.WorkArea.Width);
            Window.Height=Math.Min(790,SystemParameters.WorkArea.Height);
            var shell=new DockPanel {Margin=new Thickness(20,14,20,14),Background=Window.Background};
            Window.Content=shell;
            var header=new DockPanel();
            var stop=UI.Button("急停    Esc",Stop);
            stop.FontSize=18; stop.FontWeight=FontWeights.Bold;
            stop.Background=UI.Color("#BE263B"); stop.MinWidth=155; stop.MinHeight=46;
            DockPanel.SetDock(stop,Dock.Right); header.Children.Add(stop);
            header.Children.Add(UI.Row(UI.Text("GX   /   F407      ",20,UI.Mint),status,UI.Label("    ·    "),network,UI.Label("    ·    ")));
            header.Children.Add(activity);
            Top(shell,header);
            var bar=new WrapPanel {Margin=new Thickness(0,16,0,12)};
            Top(shell,bar);
            message.Margin=new Thickness(0,10,0,0);
            DockPanel.SetDock(message,Dock.Bottom); shell.Children.Add(message);
            shell.Children.Add(page);
            logs.IsReadOnly=true; logs.AcceptsReturn=true;
            logs.VerticalScrollBarVisibility=logs.HorizontalScrollBarVisibility=ScrollBarVisibility.Auto;
            logs.FontSize=13;
            Directory.CreateDirectory(local);
            journal=new RoadSessionLog(local);
            string pack=Path.Combine(root,"Calibration","road-fixed","FixedTray-528.gx2");
            if(!File.Exists(pack))pack=Path.Combine(root,"Calibration","road-20261229","Emm-lift160-2055036229.gx2");
            string file=File.Exists(localProfile)?localProfile:pack;
            try { p.Load(file); Note("载入 "+file); }
            catch(Exception e) { file=pack; p.Load(pack); Note("本地档案无效，已载入实车原档 · "+e.Message); }
            p["road_mode"].Value=1;
            tuning=new LiveTuning(p,Manual,Note,()=>Select(0));
            // Load the packaged vision calibration on first launch. Local edits in desk.ini take priority.
            foreach(var pair in VisionSettings(file))saved[pair.Key]=pair.Value;
            ReadSettings();
            if(!testing)RefreshPorts();
            pages=new FrameworkElement[]{Connections(),tuning.View,Calibration(),Dashboard(),LogPage()};
            Snapshot("启动");
            string[] titles={"串口与网络","独立调试","参数标定","数据与比赛","日志"};
            for(int i=0;i<titles.Length;i++) {
                int n=i; var b=UI.Button(titles[n],()=>Select(n)); b.MinWidth=112;
                tabs.Add(b);bar.Children.Add(b);
            }
            Select(0);
            Window.PreviewKeyDown+=(s,e)=>{if(e.Key==Key.Escape) {e.Handled=true;Stop();}};
            Window.Closing+=delegate {timer.Stop();Disconnect();};
            Window.Closed+=delegate {journal.Dispose();};
            timer.Tick+=delegate {
                if(journal.Failure!=null && logState.ToolTip==null) {
                    logState.Text="自动记录失败 · "+journal.Failure;
                    logState.ToolTip=logState.Text;
                    Note(logState.Text);
                }
                if(keeping && DateTime.UtcNow>=nextKeep) {
                    nextKeep=DateTime.UtcNow.AddMilliseconds(95);
                    Send("keep");
                    if((expect=="MOVE done" || expect=="TURN done") && DateTime.UtcNow>=nextNav) {
                        nextNav=DateTime.UtcNow.AddMilliseconds(250);Send("nav");
                    }
                }
                if(selected==1 && link!=null && owner==null) tuning.Tick();
                if((selected==3 || (selected==2 && rawPreview.IsVisible)) && online) Preview();
            };
            timer.Start();
        }
        private static void Top(DockPanel d,UIElement e) { DockPanel.SetDock(e,Dock.Top); d.Children.Add(e); }
        private static WrapPanel Row(params UIElement[] children)
        {
            var row=new WrapPanel {Margin=new Thickness(0,6,0,6)};
            foreach(var child in children) row.Children.Add(child);
            return row;
        }
        private static ScrollViewer Scroll(UIElement e) {return new ScrollViewer {Content=e,VerticalScrollBarVisibility=ScrollBarVisibility.Auto};}
        internal void Select(int i)
        {
            if(selected==1 && i!=1) tuning.Reset();
            if(i==1)tuning.RefreshLimits();
            selected=i;
            page.Content=pages[i];
            for(int n=0;n<tabs.Count;n++) {
                tabs[n].Background=i==n?UI.Mint:UI.Subtle;
                tabs[n].Foreground=i==n?UI.Panel:UI.Light;
            }
        }
        private FrameworkElement Connections()
        {
            var list=new StackPanel();
            list.Children.Add(UI.Text("设备连接",22));
            list.Children.Add(Row(UI.Label("主控串口   115200   "),ports,UI.Button("刷新",RefreshPorts),
                UI.Button("连接主控",async ()=>await Open()),UI.Button("断开",Disconnect)));
            list.Children.Add(Row(UI.Label("树莓派主机 / IP    "),address,
                UI.Button("连接树莓派",async ()=>await ConnectPi())));
            list.Children.Add(Row(UI.Button("一键连接全部设备",async ()=>await Task.WhenAll(Open(),ConnectPi()),true)));
            list.Children.Add(UI.Label("手机热点 · luffy · 现场服务 8766 端口。开机后点击连接即可，不需要输入密码。"));
            list.Children.Add(new Separator {Margin=new Thickness(0,18,0,18)});
            list.Children.Add(UI.Text("机械臂",19));
            list.Children.Add(Row(UI.Button("确认已上电，可以开始运动",ConfirmPowerReady,true),
                UI.Button("返回上电初始姿态",()=>Run("返回上电姿态",async r=>{
                    await Exchange("cfg origin "+p.Hash,"DATUM state=origin");await r.Fold();}))));
            list.Children.Add(UI.Label("确认上电保留已有坐标，不回零、不写 Flash。未标定零点时，以当前位置作为本次收车位。"));
            list.Children.Add(UI.Label("若需从永久零位恢复坐标，请先确认各电机距收车标记不足半圈。单圈编码器无法判断整圈差异。"));
            list.Children.Add(Row(UI.Button("读取主控状态",()=>Send("cfg info")),UI.Button("读取 IMU",()=>Send("imu")),UI.Button("读取上电轮位",()=>Send("wheelorigin"))));
            return Scroll(UI.Box(list));
        }
        private void ConfirmPowerReady()
        {
            Run("确认上电",async r=>{
                Frame reply;
                try {reply=await Exchange("cfg confirm "+p.Hash,"DATUM state=ready");}
                catch(IOException e) {
                    if(e.Message.Contains("reason=busy_or_value"))
                        throw new IOException("主控忙或固件不支持 cfg confirm，请核对固件版本。"+e.Message);
                    if(e.Message.Contains("reason=direction_unknown"))
                        throw new IOException("请先在参数标定页核对回零方向位。"+e.Message);
                    throw;
                }
                if(reply.Get("refs")!="7")throw new InvalidDataException("三轴相对坐标未全部建立，请查看日志");
                Note("已确认上电，可以开始调试 · 未执行回零");
            });
        }
        private FrameworkElement LogPage()
        {
            var d=new DockPanel();
            Top(d,Row(UI.Button("打开日志目录",()=>{
                try {
                    var day=Path.GetDirectoryName(journal.Folder);
                    System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo(day) {UseShellExecute=true});
                } catch(Exception e) {Note(e.Message);}
            },true),UI.Button("清空显示",()=>logs.Clear()),UI.Button("导出日志",()=>{
                var file=new Microsoft.Win32.SaveFileDialog {Filter="日志|*.log",FileName="GX-"+DateTime.Now.ToString("yyyyMMdd-HHmmss")+".log"};
                if(file.ShowDialog()==true) try {File.WriteAllText(file.FileName,logs.Text);}catch(Exception e){Note(e.Message);}
            }),logState));
            d.Children.Add(logs);return d;
        }
        private void Log(string text,bool record=true)
        {
            if(record)journal.Line(text);
            bool visible=selected==4;
            double offset=logs.VerticalOffset;
            double horizontal=logs.HorizontalOffset;
            bool follow=visible && logs.ExtentHeight-logs.ViewportHeight-offset<=1;
            if(logs.Text.Length>240000) {
                int cut=logs.Text.IndexOf('\n',60000)+1;
                if(cut==0)cut=60000;
                if(visible && !follow) {
                    Rect nextTop=logs.GetRectFromCharacterIndex(cut);
                    if(!nextTop.IsEmpty)offset=Math.Max(0,-nextTop.Top);
                }
                int start=Math.Max(0,logs.SelectionStart-cut);
                int end=Math.Max(0,logs.SelectionStart+logs.SelectionLength-cut);
                logs.Text=logs.Text.Substring(cut);
                logs.Select(start,end-start);
            }
            logs.AppendText(DateTime.Now.ToString("HH:mm:ss.fff")+"   "+text+"\r\n");
            if(follow) logs.ScrollToEnd();
            else if(visible) {
                logs.ScrollToVerticalOffset(offset);
                logs.ScrollToHorizontalOffset(horizontal);
            }
        }
        private void Note(string text)
        {
            message.Text=text;message.ToolTip=text;Log(text);
            if(selected==2 && owner!=null)rawStatus.Text=text;
        }
        private void RefreshPorts()
        {
            string name=ports.Text; ports.ItemsSource=SerialLink.GetPortNames();
            if(name!="") ports.Text=name;
            else if(ports.Items.Count>0) ports.SelectedIndex=0;
        }
        internal async Task Open()
        {
            if(opening || link!=null || owner!=null)return;
            string port=ports.Text.Trim();
            if(port.Length==0){Note("请选择串口。");return;}
            opening=true;
            ports.IsEnabled=false;
            var session=create();
            Action<Action> ui=a=>Window.Dispatcher.BeginInvoke(new Action(()=>{if(link==session)a();}));
            session.Transmitted+=s=>journal.Line("TX  "+s);
            session.Received+=s=>{journal.Line("RX  "+s);ui(()=>Receive(s));};
            session.Sent+=s=>{if(s!="keep")ui(()=>Log("TX  "+s,false));};
            session.Failed+=s=>{journal.Line("LINK  "+s);ui(()=>{Disconnect();Note("串口断开 · "+s);});};
            try {
                await Task.Run(()=>session.Open(port,115200));
                if(!opening || !timer.IsEnabled) {session.Dispose();return;}
                link=session; ports.Text=port; status.Text=port+" 已打开";SaveSettings();
                journal.Line("LINK  已打开 "+port+" 115200");
                Send("cfg info");
            } catch(Exception e) {session.Dispose(); Note("串口 · "+e.Message);}
            finally {opening=false;ports.IsEnabled=link==null;}
        }
        private void Disconnect()
        {
            opening=false;
            if(link!=null || owner!=null) Stop();
            if(link!=null) {link.Dispose();journal.Line("LINK  已断开");}
            link=null;applied=null;online=false;ShowRawFrame(null);network.Text="树莓派离线";
            ports.IsEnabled=true;
            status.Text="串口未连接";InvalidatePlan();
        }
        internal void Stop()
        {
            keeping=false;
            if(owner!=null)owner.Cancel();
            if(wait!=null)wait.TrySetCanceled();
            tuning.Reset();InvalidatePlan();
            bool sent=link!=null && Send("stop");
            if(sent)Send("pwm off");
            activity.Text=sent?"已请求急停":"未连接主控";
            Note(sent?"已清除待执行动作，等待主控停车回包":"主控未连接，无法发送急停");
        }
        private bool Send(string s)
        {
            if(link==null) {Note("串口未连接");return false;}
            try {link.Send(s);return true;}catch(Exception e){Note(e.Message);return false;}
        }
        private bool Manual(string s)
        {
            if(s=="stop")return Send(s);
            if(owner!=null)return false;
            bool control=s!="keep" && s!="nav" && !s.EndsWith(" read");
            if(control && applied!=p.Hash) {
                Note("请在参数标定页一键下发，或在通信页确认归零");return false;
            }
            if(control)InvalidatePlan();
            return Send(s);
        }
        private void Receive(string s)
        {
            Log("RX  "+s,false);
            var f=new Frame(s);
            if(selected==1)tuning.Receive(s);
            if(s.StartsWith("PARAM state=info ")) {
                applied=f.Get("hash")==p.Hash.ToString() && f.Get("teach")=="1" ? (uint?)p.Hash:null;
                status.Text=ports.Text+(applied.HasValue?" · 参数一致":" · 待同步");
                Note("主控已应答 · 上电基准 "+f.Get("lastdatum")+" · 参数 "+f.Get("hash"));
            }
            if(s.StartsWith("ERR ") || s.StartsWith("STOP ")) Note(s);
            if(s.Contains("overload")) {
                tuning.Reset();
                InvalidatePlan();
                Note("过载 · 动作已撤销，保留编码器信息 · "+s);
            }
            if(f.Type=="NAV" && activeRun!=null && keeping) activeRun.Navigation(f);
            if(s.StartsWith("BOOT ")) {
                applied=null;InvalidatePlan();
                if(owner!=null)Stop();
            }
            if(wait==null)return;
            if(s.StartsWith("ERR ")) {wait.TrySetException(new IOException(s));return;}
            if(s.StartsWith("STOP ") && motion!=null) {wait.TrySetResult(motion);return;}
            if(s!=expect && !s.StartsWith(expect+" ",StringComparison.Ordinal))return;
            if(expect=="MOVE done" || expect=="TURN done")motion=f;
            else wait.TrySetResult(f);
        }
        private async Task<Frame> Exchange(string cmd,string prefix)
        {
            var ct=owner.Token;ct.ThrowIfCancellationRequested();
            if(wait!=null)throw new InvalidOperationException("正在等上一条回包");
            if(cmd=="cfg begin")Snapshot("下发前");
            bool target=cmd.StartsWith("arm ") && cmd.Contains(" target ");
            bool travel=prefix=="MOVE done" || prefix=="TURN done";
            int timeout=travel?68000:5500;
            if(target) {
                string[] args=cmd.Split(' ');
                timeout=RoadRun.AxisWaitMs(p,int.Parse(args[1]),int.Parse(args[4]));
            }
            wait=new TaskCompletionSource<Frame>();expect=prefix;motion=null;
            keeping=travel || target;
            try {
                if(!Send(cmd))throw new IOException("命令未发送");
                var result=wait.Task;
                if(await Task.WhenAny(result,Task.Delay(timeout,ct))!=result) {
                    ct.ThrowIfCancellationRequested();
                    if(keeping)Send("stop");
                    throw new TimeoutException("等待 "+prefix+" 超时");
                }
                ct.ThrowIfCancellationRequested();
                return await result;
            } finally {wait=null;keeping=false;motion=null;}
        }
        internal async void Run(string label,Func<RoadRun,Task> work,bool sync=true)
        {
            if(owner!=null || opening){Note("正在执行 "+activity.Text);return;}
            if(link==null && sync){Note("请先连接主控");return;}
            if(label!="比赛" && label!="规划" && label!="前往扫码")InvalidatePlan();
            var scope=new CancellationTokenSource();owner=scope;
            activity.Text=label;pages[2].IsEnabled=false;pages[1].IsEnabled=false;zone.IsEnabled=false;code.IsReadOnly=true;
            try {
                journal.Line("BEGIN  "+label);
                Snapshot("动作 "+label);
                var run=activeRun=new RoadRun(p,Values(),Exchange,Request,Note,Pose,scope.Token);
                if(sync && applied!=p.Hash) {await run.Upload(false);Synced();}
                await work(run);scope.Token.ThrowIfCancellationRequested();
                Snapshot("完成 "+label);
                activity.Text=label+" · 完成";journal.Line("DONE  "+label);
            } catch(OperationCanceledException) {Log("已取消 "+label);}
            catch(Exception e) {activity.Text=label+" · 未完成";journal.Line("FAILED  "+label);Note(e.GetBaseException().Message);}
            finally {activeRun=null;owner=null;scope.Dispose();pages[1].IsEnabled=pages[2].IsEnabled=true;zone.IsEnabled=true;code.IsReadOnly=false;}
        }
        private void Synced()
        {
            applied=p.Hash;status.Text=ports.Text+" · 参数一致";tuning.RefreshLimits();
        }
    }
}
