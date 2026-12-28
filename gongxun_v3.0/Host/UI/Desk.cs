using System;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Diagnostics;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Markup;
using System.Windows.Media;
using System.Windows.Shapes;
using System.Windows.Threading;
using System.Collections.Generic;

namespace Gongxun.Host
{
    // At most one session is active. A disconnected worker can only publish to
    // its original inbox. No queued commands or samples carry over to a new link.
    internal sealed class Inbox
    {
        internal sealed class Line
        {
            public DateTime Time=DateTime.Now;
            public string Kind,Text;
        }
        private readonly Queue<Line> pending=new Queue<Line>();
        private int dropped;
        private string failure;
        public void Put(string kind,string text)
        {
            lock(pending)
            {
                if(pending.Count>=4096) {pending.Dequeue(); dropped++;}
                pending.Enqueue(new Line{Kind=kind,Text=text});
            }
        }
        public void Fail(string message) {lock(pending) failure=message;}
        public List<Line> Take(out string error)
        {
            lock(pending)
            {
                var result=new List<Line>();
                if(dropped>0) result.Add(new Line {Kind="ERR",Text="显示队列过载，已丢弃 "+dropped+" 行"});
                dropped=0;
                while(result.Count<250 && pending.Count>0) result.Add(pending.Dequeue());
                error=pending.Count==0?failure:null;
                return result;
            }
        }
    }

    internal sealed partial class Desk
    {
        internal readonly Window Window;
        internal readonly Terminal Console;
        internal readonly Module[] Pages;
        private readonly List<Button> buttons=new List<Button>();
        private readonly Stopwatch clock=Stopwatch.StartNew();
        private readonly DispatcherTimer ticker=new DispatcherTimer();
        private readonly ComboBox ports,baud;
        private readonly Button connect,demo;
        private readonly RowDefinition row;
        private readonly Func<string[]> listPorts;
        private readonly Func<SerialLink> createLink;
        private readonly string[] baudRates={"9600","19200","38400","57600","115200","230400","460800","921600"};
        private int active;
        private string source="本机";
        private string currentPort;
        private bool busy,closing;
        private SerialLink link;
        private readonly ChassisPage chassis;
        private readonly ArmPage arm;
        private readonly ServoPage servo;
        private readonly StepperPage stepper;
        private readonly RacePage race;
        private readonly CalibrationPage calibration;
        private readonly RaceProfile profile;
        private readonly ScoreboardPage scoreboard;
        private readonly PiPage pi;
        private readonly FpPage fp;
        private readonly SurveyPage survey;
        private readonly ProcessDropPage processDrop;
        private readonly Workbench home;
        private Inbox inbox;
        private BenchDemo simulator;
        private long nextScan;
        internal bool Connected { get { return !busy && (link!=null || simulator!=null); } }

        public T Find<T>(string key) where T:class
        {
            return (T)Window.FindName(key);
        }

        public Desk() : this(SerialLink.GetPortNames,()=>new SerialLink()) { LoadPreference(); }

        internal Desk(Func<string[]> enumerate,Func<SerialLink> factory)
        {
            listPorts=enumerate;
            createLink=factory;
            using(Stream layout=Assembly.GetExecutingAssembly().GetManifestResourceStream("Shell.xaml"))
                Window=(Window)XamlReader.Load(layout);
            var work=SystemParameters.WorkArea;
            Window.MinHeight=Math.Min(work.Height,Window.MinHeight);
            Window.MinWidth=Math.Min(work.Width,Window.MinWidth);
            Window.Height=Math.Min(work.Height,Window.Height);
            Window.Width=Math.Min(work.Width,Window.Width);
            ports=Find<ComboBox>("Ports");
            baud=Find<ComboBox>("Baud"); baud.ItemsSource=baudRates; baud.SelectedItem="115200";
            connect=Find<Button>("Connect");
            demo=Find<Button>("Demo");
            row=Find<RowDefinition>("PanelRow");
            Console=new Terminal(this);
            arm = new ArmPage(Send, () => Connected && link != null);
            profile = new RaceProfile();
            Func<bool> live = () => Connected && link != null;
            calibration = new CalibrationPage(line => SendCore(line, true), live, profile);
            arm.BindTeaching(profile, calibration.Sync);
            calibration.Reported += delegate(string message, bool error) {
                if (Pages != null && Pages[active] == arm) arm.TeachingResult(message, error);
            };
            chassis = new ChassisPage(Send, live, profile, calibration.Sync);
            servo = new ServoPage(Send, profile, () => clock.ElapsedMilliseconds);
            stepper = new StepperPage(Send, live, chassis.SetWheelSign, profile, () => clock.ElapsedMilliseconds);
            scoreboard = new ScoreboardPage(Send, live, profile);
            fp = new FpPage(Send, live, () => clock.ElapsedMilliseconds, profile, calibration.Sync.Board);
            survey = new SurveyPage(Send, live, () => clock.ElapsedMilliseconds, profile);
            pi = new PiPage(Send, live, () => clock.ElapsedMilliseconds);
            race = new RacePage(Send, live, profile, text =>
                Console.Add(DateTime.Now, "电脑演练", "SIM", text), () => clock.ElapsedMilliseconds);
            processDrop = new ProcessDropPage(Send,live,profile);
            chassis.BindDock(processDrop,()=>clock.ElapsedMilliseconds);
            home=new Workbench(profile,race.TaskEditor,OpenModule,OpenTrial,
                chassis,arm,servo,race,calibration,pi,fp,OpenFieldTask);
            Pages=new Module[] {
                new MonitorPage(Send), new PortPage(Send), new ImuPage(Send),
                stepper, servo, new TaskPage(Send), chassis, arm, fp, race, calibration, scoreboard, pi, survey, processDrop, home
            };
            foreach (var page in new Module[] { chassis, arm, servo })
                page.AddShortcut("现场采点", () => {
                    survey.FromControl(page==chassis ? 0 : page==arm ? 1 : 2, () => ShowPage(Array.IndexOf(Pages,page)));
                    ShowPage(Array.IndexOf(Pages,survey));
                });
            ConfigureFieldDesk();
            Group("任务工作台",home,chassis,processDrop,race);
            Group("硬件调试",Pages[2],stepper,arm,servo,scoreboard);
            Group("参数与任务",calibration,survey,Pages[5]);
            Group("通信与诊断",fp,pi,Pages[1],Pages[0]);
            CollapseTools();
            Window.SizeChanged+=delegate {FitPanel();};
            OpenModule(home);
            Find<Button>("StopAll").Click+=delegate { StopAll(); };
            connect.Click+=delegate {if(link==null) Open(); else Disconnect("串口已关闭");};
            demo.Click+=delegate {if(simulator==null) StartDemo(); else Disconnect("演示已结束");};
            Find<Button>("Refresh").Click+=delegate {Refresh(true);};
            Window.Deactivated += delegate { stepper.StopSpin(); chassis.Stop(); arm.Leave(); processDrop.Stop(); };
            Window.PreviewKeyDown += delegate(object sender,System.Windows.Input.KeyEventArgs e) {
                if (e.Key!=System.Windows.Input.Key.Escape) return;
                e.Handled=true;
                if (!e.IsRepeat) StopAll();
            };
            Window.Closing+=delegate {
                race.LeaveRun();
                fp.LeaveRun();
                processDrop.Stop();
                stepper.StopSpin();
                chassis.Stop(); arm.Leave();
                closing=true; ticker.Stop();
                if (link!=null) link.Dispose();
            };
            Refresh(true);
            Paint();
            ticker.Interval=TimeSpan.FromMilliseconds(60);
            ticker.Tick+=delegate {Tick();};
            ticker.Start();
        }

        private void StopAll()
        {
            var page=Pages[active];
            if (page==race) { race.Stop(); return; }
            if (!Connected) { Notify("串口未连接，无法请求实车停止。",true); return; }
            if (page==fp && simulator==null) fp.CancelLease();
            if (page==processDrop && processDrop.Active) { processDrop.Stop(); return; }
            if (page==arm && simulator==null) { arm.RequestStop(); return; }
            if (page==chassis) chassis.CancelHold();
            // SendCore 同时清理巡检、单轮续期、示教和参数传输。
            Send("stop");
        }

        private void OpenModule(Module page) { ShowPage(Array.IndexOf(Pages,page)); }

        private void OpenTrial(int number)
        {
            OpenModule(race);
            if (Pages[active]!=race) return;
            race.SelectTask(number);
            RefreshGuide();
        }

        private void Group(string title,params Module[] members)
        {
            var nav=Find<StackPanel>("Navigation");
            nav.Children.Add(UI.Text(title,11,UI.Muted));
            foreach(var member in members) Register(Array.IndexOf(Pages,member));
        }

        private void Register(int index)
        {
            var nav=Find<StackPanel>("Navigation");
            var page=Pages[index];
            var icon=UI.Text(page.Icon,16); icon.FontFamily=new FontFamily("Segoe MDL2 Assets");
            icon.Margin=new Thickness(0,0,11,0);
            var label=UI.Text(page.Title,14);
            var button=UI.Button("",()=>ShowPage(index));
            button.Tag=index;
            button.Content=UI.Row(icon,label);
            button.HorizontalContentAlignment=HorizontalAlignment.Left;
            button.MinHeight=40; button.Margin=new Thickness(0,2,0,2);
            button.Padding=new Thickness(11,5,4,5);
            button.BorderBrush=Brushes.Transparent;
            buttons.Add(button);
            nav.Children.Add(button);
        }

        internal void ShowPage(int page)
        {
            if (page!=active && (radarLab.Pending || cameraLab.Pending)) {
                Notify("正在与树莓派传输，请等待请求结束再切页。",true);
                return;
            }
            if (page!=active && Pages[active]==race) race.LeaveRun();
            if (page!=active && Pages[active]==fp) fp.LeaveRun();
            if (page!=active && Pages[active]==processDrop) processDrop.Stop();
            if (page != active && Pages[active] == survey) survey.Cancel("已取消未完成的采点。");
            if (page != active) { chassis.Stop(); if (Pages[active]==arm) arm.Leave(); }
            if (page != active && Pages[active] == stepper) { stepper.StopSpin(); stepper.Disarm(); }
            if (page != active && Pages[active] == servo) servo.ClearTrial();
            if (page != active && Pages[active] == pi && pi.Active) pi.Cancel(true);
            active=page;
            SetWorkspace(Pages[page]);
            if (Pages[page]==home) { home.Refresh(clock.ElapsedMilliseconds); home.Recent.Text=book.LastSaved; }
            if (Pages[page]==race) race.ShowAllTasks();
            if (Pages[active] == calibration) calibration.RefreshDraft();
            if (Pages[active] is ServoPage) ((ServoPage)Pages[active]).LoadEndpoint();
            foreach(var item in buttons)
            {
                bool selected=(int)item.Tag==page;
                item.Background=selected?UI.Current:Brushes.Transparent;
                foreach(TextBlock label in ((StackPanel)item.Content).Children)
                    label.Foreground=selected?UI.Mint:UI.Light;
                if (selected) item.BringIntoView();
            }
            var host=Find<StackPanel>("PageHost");
            host.Children.Clear();
            host.Children.Add(Pages[page].View);
            EnablePage();
            Find<ScrollViewer>("PageScroll").ScrollToTop();
            FitPanel();
            ArrangeLog();
            RefreshGuide();
        }

        private void EnablePage()
        {
            Find<Button>("StopAll").IsEnabled=Connected || Pages[active]==race;
            bool offline = Pages[active] == home || Pages[active] == race || Pages[active] == calibration || Pages[active] == scoreboard || Pages[active] == pi || Pages[active] == fp;
            Find<StackPanel>("PageHost").IsEnabled = !busy && (Connected || offline);
            calibration.EnableControls();
            if (Pages[active] == chassis) chassis.RefreshCalibration();
            scoreboard.EnableControls();
            pi.EnableControls();
            fp.EnableControls();
            race.EnableControls();
        }

        private void FitPanel()
        {
            bool compact=Window.ActualWidth>0 && Window.ActualWidth<1100;
            Find<TextBlock>("SerialFormat").Visibility=compact?Visibility.Collapsed:Visibility.Visible;
            connect.Margin=new Thickness(compact?10:0,0,0,0);
            ports.Width=compact?88:126;
            baud.Width=compact?94:105;
            connect.Width=compact?90:100;
            Find<TextBlock>("PortLabel").Visibility=Find<TextBlock>("BaudLabel").Visibility=compact?Visibility.Collapsed:Visibility.Visible;
            ports.ToolTip="串口"; baud.ToolTip="波特率";
            foreach(var item in shortcuts.Children.OfType<Button>()) {
                item.MinHeight=Window.ActualHeight<720 ? 28 : 34;
                item.Padding=new Thickness(9,3,3,3);
            }
            double available=Window.ActualHeight>0?Window.ActualHeight:Window.Height;
            row.MaxHeight=Math.Max(row.MinHeight,available-(logFolded?105:350));
            bool shortWindow=available<870;
            foreach(var button in buttons) {
                button.MinHeight = available < 690 ? 28 : shortWindow ? 33 : 40;
                button.Padding = new Thickness(11, shortWindow ? 2 : 5, 4, shortWindow ? 2 : 5);
                button.Margin = new Thickness(0, shortWindow ? 1 : 2, 0, shortWindow ? 1 : 2);
            }
            foreach(var label in Find<StackPanel>("Navigation").Children.OfType<TextBlock>())
                label.Margin=new Thickness(11,shortWindow?7:14,0,shortWindow?3:7);
        }

        public void Notify(string text,bool error=false)
        {
            var line=Find<TextBlock>("Notice");
            line.Text=text; line.ToolTip=text;
            if (error) { lastProblem=text; problemUntil=clock.ElapsedMilliseconds+7000; }
            line.Foreground=error?UI.Red:UI.Muted;
        }

        private void Refresh(bool explicitRefresh)
        {
            if(link!=null || busy || simulator!=null) return;
            nextScan=clock.ElapsedMilliseconds+1800;
            try
            {
                var found=listPorts();
                string previous=ports.SelectedItem as string;
                var names=found.Length==0?new[]{"未发现串口"}:found;
                if (!explicitRefresh && names.SequenceEqual(ports.Items.Cast<string>())) return;
                ports.ItemsSource=names;
                ports.SelectedItem=names.Contains(previous)?previous:names[0];
                ports.IsEnabled=connect.IsEnabled=found.Length>0;
                Notify(found.Length==0?"未检测到串口   ·   接入设备后自动刷新":"检测到 "+found.Length+" 个串口   ·   请选择无线 DAP 对应的 COM 口");
            }
            catch(Exception ex) {Notify("枚举串口失败  "+ex.Message,true);}
        }

        private void Paint()
        {
            bool live=simulator!=null,connected=Connected;
            ports.IsEnabled=!connected && !busy && ports.SelectedItem!=null && ports.SelectedItem.ToString()!="未发现串口";
            baud.IsEnabled=Find<Button>("Refresh").IsEnabled=!connected && !busy;
            connect.IsEnabled=!busy && !live && (link!=null || ports.IsEnabled);
            connect.Content=busy?"正在连接":link==null?"打开串口":"关闭串口";
            demo.IsEnabled=!busy && link==null;
            demo.Content=live?"退出演示":"▷   离线演示";
            demo.Foreground=live?UI.Gold:UI.Light;
            string state=busy?"连接中":live?"演示模式 · 模拟数据":connected?"已打开  "+currentPort:"未连接";
            Brush color=busy || live?UI.Gold:connected?UI.Mint:UI.Muted;
            Find<TextBlock>("Connection").Text=state;
            Find<TextBlock>("Connection").Foreground=color;
            Find<Ellipse>("StateDot").Fill=color;
            Find<Button>("Send").IsEnabled=connected;
            EnablePage();
            Console.Update(true);
        }

        private async void Open()
        {
            if (busy || Connected || !ports.IsEnabled) return;
            string name=(string)ports.SelectedItem;
            int rate=int.Parse((string)baud.SelectedItem);
            var current=createLink();
            var queue=new Inbox();
            current.Received+=text=>queue.Put("RX",text);
            current.Sent+=text=>queue.Put("TX",text);
            current.Failed+=queue.Fail;
            currentPort=name;
            link=current; busy=true;
            Paint();
            try
            {
                await Task.Run(()=>current.Open(name,rate));
                if(closing || current!=link) return;
                inbox=queue;
                source=name+"@"+rate;
                ResetPages();
                Message("串口已打开  "+source+"  8N1    ·    可发送 ping 验证主控");
            }
            catch(Exception ex)
            {
                current.Dispose(); link=null;
                if(!closing) Message("无法打开 "+name+"，请检查占用或连接。"+ex.Message,true);
            }
            finally
            {
                busy=false;
                if(!closing) Paint();
            }
        }

        private void ResetPages()
        {
            chassis.Dock.Clear();
            book.ResetSession();
            foreach(var page in Pages) page.Reset();
        }

        internal void StartDemo()
        {
            if(busy || Connected) return;
            source="演示";
            ResetPages();
            simulator=new BenchDemo(text=>Accept(DateTime.Now,"RX",text));
            Paint();
            Message("离线演示已开启    ·    全部回包为模拟数据，不访问真实串口");
            simulator.Start();
            if (clock.ElapsedMilliseconds>=guideDue) RefreshGuide();
            Console.Update();
        }

        internal void Disconnect(string reason,bool error=false)
        {
            race.LeaveRun();
            fp.LeaveRun();
            processDrop.Stop();
            stepper.StopSpin();
            chassis.Stop(); arm.Leave();
            var old=link;
            link=null; inbox=null; simulator=null;
            if(old!=null) Task.Run(()=>old.Dispose());
            Message(reason,error);
            source="本机";
            ResetPages();
            Paint();
            nextScan=clock.ElapsedMilliseconds+1000;
        }

        private void Message(string text,bool error=false)
        {
            Console.Add(DateTime.Now,source,error?"ERR":"SYS",text);
            Notify(text,error);
        }

        internal bool Send(string line)
        {
            return SendCore(line, false);
        }

        private bool SendCore(string line, bool calibrationRequest)
        {
            if (!Connected) {Notify("请先打开串口或进入离线演示。",true); return false;}
            if (!Protocol.IsCommand(line))
            { Notify("指令须为 1 至 79 个可打印 ASCII 字符，末尾自动添加 CRLF。",true);return false; }
            var request=new Frame(line);
            if ((radarLab.Pending || cameraLab.Pending) && request.Type!="stop" && line!="race stop" &&
                line!="fp stop" && line!="pwm off" && line!="drop stop" && request.Type!="ping") {
                Notify("树莓派标定或取图尚未结束。",true);return false;
            }
            if (request.Type=="drop" && (Pages[active]!=processDrop || !processDrop.Sending || simulator!=null)) {
                Notify("请在抓放分步调试页准备后使用分步或连跑按钮。",true);
                return false;
            }
            if (request.Type=="race" && (request.Word(1)=="segment" || request.Word(1)=="chassis" || request.Word(1)=="survey" || request.Word(1)=="stow") &&
                (Pages[active]!=race || !race.SendingRemote || simulator!=null)) {
                Notify("请在整场与单件页使用分段准备或空场底盘准备。",true);
                return false;
            }
            if ((request.Type=="locmove" || request.Type=="locmanual") &&
                (!chassis.SendingPosition || Pages[active]!=chassis || simulator!=null)) {
                Notify("请在底盘控制页选定位模式，按住方向键测试。",true);
                return false;
            }
            if (request.Type=="race" && (request.Word(1)=="go" || request.Word(1)=="beat") &&
                (Pages[active]!=race || !race.SendingRemote || simulator!=null)) {
                Notify("请在整场与单件页点击“上位机启动”。",true);
                return false;
            }
            if (line.TrimStart().StartsWith("spin ",StringComparison.Ordinal) &&
                (!stepper.SendingSpin || Pages[active]!=stepper || simulator!=null)) {
                Notify("单轮定圈须在步进电机页确认架空并按住方向键。",true);
                return false;
            }
            if (stepper.Spinning && !stepper.SendingSpin && line.Trim()!="stop" && line.Trim()!="keep") {
                Notify("单轮定圈进行中，请先松开或按 Esc。",true);
                return false;
            }
            bool isArm=request.Type=="arm";
            bool isFold=request.Type=="fold";
            bool fpStop=request.Type=="fp" && request.Words.Length==2 && request.Word(1)=="stop";
            if (request.Type=="fp") {
                if ((request.Word(1)=="go" || request.Word(1)=="beat") &&
                    (Pages[active]!=fp || !fp.SendingRemote || simulator!=null)) {
                    Notify("请从树莓派 FP 页面点击“上位机启动”。",true);
                    return false;
                }
                string problem=fp.Problem(request);
                if (problem!=null) { Notify(problem,true); return false; }
                if (fpStop) line="fp stop";
            }
            if (stepper.Scanning && (line.Trim()=="pwm off" || line.Trim()=="race stop")) stepper.Disarm();
            if (!fpStop && stepper.Scanning && request.Type != "zdt" && request.Type != "stop") {
                Notify("请先取消七轴巡检，或等巡检结束。",true);
                return false;
            }
            if (stepper.CapturingEncoder && (request.Type=="zdt" || request.Type=="wheels" || request.Type=="jog")) {
                Notify("等单轮编码器读数返回，或先取消本轮测量。",true);
                return false;
            }
            if (line.Trim()=="stop") {
                survey.Cancel("已取消未完成的采点。");
                if (pi.Active) pi.Cancel(false);
                stepper.Disarm();
                servo.ClearTrial();
                if (Pages[active]==arm || arm.Moving) arm.Disarm();
                calibration.Sync.Cancel(false);
            }
            else if (!fpStop && profile.Busy && !calibrationRequest && line.Trim()!="keep") {
                Notify("正在传输参数或读取三轴，请等待完成。停止指令仍然有效。",true);
                return false;
            }
            else if (!fpStop && arm.Moving && line.Trim()!="keep") {
                Notify("机械臂正在运动，请先停止或等候到位。",true);
                return false;
            } else if (isArm && !(calibrationRequest && request.Word(2) == "read")) {
                if (Pages[active]==arm && request.Word(1)==arm.Id) {
                    if (!arm.Begin(request,clock.ElapsedMilliseconds)) {
                        Notify(arm.BeginProblem ??
                            "请核对所选轴和参数。实机运动须先读取状态、解锁，等当前指令完成。",true);
                        return false;
                    }
                } else if (request.Word(2)!="read") {
                    Notify("请在机械臂调试页选择相应轴，再发送此指令。",true);
                    return false;
                }
            }
            if (isFold) {
                string problem=Pages[active]==arm ? arm.FoldProblem(request) : "请在机械臂调试页运行收车。";
                if (problem!=null) { Notify(problem,true); return false; }
                var original=link;
                var answer=MessageBox.Show(Window,arm.FoldConfirmation(request),"确认回收车姿态",
                    MessageBoxButton.OKCancel,MessageBoxImage.Warning,MessageBoxResult.Cancel);
                if (answer!=MessageBoxResult.OK || !Connected || link!=original || Pages[active]!=arm) return false;
                problem=arm.FoldProblem(request);
                if (problem!=null) { Notify(problem,true); return false; }
                arm.BeginFold(clock.ElapsedMilliseconds);
            }
            if (request.Type=="fp") {
                string prompt=fp.Confirmation(request);
                if (prompt!=null) {
                    var original=link;
                    var answer=MessageBox.Show(Window,prompt,"确认 FP 实车操作",MessageBoxButton.OKCancel,
                        MessageBoxImage.Warning, MessageBoxResult.Cancel);
                    if (answer!=MessageBoxResult.OK || !Connected || link!=original) return false;
                    string problem=fp.Problem(request);
                    if (problem!=null) { Notify(problem,true); return false; }
                }
            }
            if (simulator == null && request.Type == "race" &&
                (request.Word(1) == "ready" || request.Word(1) == "trial" || request.Word(1) == "blind" ||
                 request.Word(1) == "chassis" || request.Word(1)=="survey" || request.Word(1)=="segment"))
            {
                bool single = request.Word(1) == "trial" || request.Word(1) == "blind";
                bool blind = request.Word(1) == "blind";
                bool segment = request.Word(1)=="segment";
                bool surveyRun=request.Word(1)=="survey";
                bool bareChassis = surveyRun || request.Word(1) == "chassis" || segment;
                int words = request.Words.Length;
                int mount;
                bool mountOk = int.TryParse(request.Word(bareChassis ? 4 : 2),out mount)
                               && mount>=1 && mount<=4;
                bool mountedReady = !single && !bareChassis && words==4 && mountOk;
                int n = 0;
                if ((words != (single ? 5 : segment ? 11 : bareChassis ? 9 : 3) && !mountedReady) ||
                    (bareChassis && !segment && request.Word(3) != "pc") ||
                    (single && (!int.TryParse(request.Word(2), out n) || n < 1 || n > 24)) ||
                    request.Word(single ? 4 : mountedReady ? 3 : 2) != profile.Hash.ToString())
                {
                    Notify("请核对实车准备指令及当前档案校验值。",true);
                    return false;
                }
                string problem = bareChassis ? (profile.BenchSynced ? null :
                    "请先临时应用示教参数或整表，让主控使用当前启停区、工位和底盘参数。") : profile.StartProblem(n, blind);
                if (problem != null) { Notify(problem,true); return false; }
                if (bareChassis) {
                    var original=link;
                    var answer=MessageBox.Show(Window,
                        (segment ? race.SegmentLabel()+"\n请把车中心放在所选出发点，核对 IMU 安装方向。\n" :
                        race.MotionLabel()+"\n将从启停区 " + profile["zone"].Value + " 实车出发，经过扫码、原料、加工、暂存工位后回到起点。\n请把车摆在启停区中心，车头朝扫码侧（+X）。\n") +
                        "按场地图看，车头在原料区朝右、粗加工区朝左、暂存区朝上，让车左侧对准工位。\n"+
                        (surveyRun ? "请确认三轴收拢、雷达伸出到位、车静止且车道无人。按 300 mm 以上外廓核算。先扫描，不发车。核实柱位后单独收回。\n" :
                        "途中会原地转向。按起点提示摆车，收好机械臂和雷达，确认线束不外伸。\n" +
                        "本次没有雷达避障。确认仅进入准备，清空车道后点“上位机启动”。\n")+
                        "保持本页打开，按 Esc 或点停止，断联会请求停车。",
                        surveyRun?"确认带柱巡航预检":"确认空场底盘实车测试",MessageBoxButton.OKCancel,MessageBoxImage.Warning,MessageBoxResult.Cancel);
                    if (answer!=MessageBoxResult.OK || !Connected || link!=original || !profile.BenchSynced ||
                        Pages[active]!=race || request.Word(2)!=profile.Hash.ToString()) return false;
                }
            }
            if (simulator == null && request.Type == "cfg" &&
                (request.Word(1) == "pulse" || request.Word(1) == "hold") && !profile.CanSendServo(request))
            {
                Notify("请先临时应用示教参数或整表，确认舵机插座和脉宽未超限。",true);
                return false;
            }
            if(simulator==null && Protocol.IsPulse(line))
            {
                int port, us;
                bool repeat = Pages[active] == servo && request.Type == "cfg" && request.Word(1) == "pulse" &&
                    int.TryParse(request.Word(2), out port) && int.TryParse(request.Word(3), out us) && servo.CanRepeat(port, us);
                if (!repeat) {
                    var original=link;
                    bool shortSession = Pages[active] == servo && servo.WantsFine;
                    string prompt = "将发送 "+line+" 。舵机可能立即动作。请先确认线序、行程和机构状态。";
                    if (shortSession) prompt += "\n本目标 45 秒内可逐次点击测试，单次变化不超过 50 µs 时不再弹窗。";
                    var answer=MessageBox.Show(Window,prompt, "确认舵机测试",MessageBoxButton.OKCancel,
                        MessageBoxImage.Warning,MessageBoxResult.Cancel);
                    if(answer!=MessageBoxResult.OK || !Connected || link!=original) return false;
                    if (request.Type == "cfg" && !profile.CanSendServo(request)) return false;
                    if (shortSession) servo.ConfirmFine();
                    else servo.ClearTrial();
                }
            }
            try
            {
                if(simulator!=null) {Accept(DateTime.Now,"TX",line); simulator.Send(line);}
                else {
                    link.Send(line);
                    chassis.Dock.Sent(request,clock.ElapsedMilliseconds);
                    book.Sent(request,clock.ElapsedMilliseconds);
                    if (request.Type=="fp") fp.Sent(request);
                }
                return true;
            }
            catch(Exception ex) {
                if (isArm || isFold) arm.Fail("机械臂指令未发出。请检查串口连接。");
                Message("发送失败  "+ex.Message,true); return false;
            }
        }

        internal void Accept(DateTime when,string kind,string text)
        {
            Console.Add(when,source,kind,text);
            if(kind=="ERR") {Notify(text,true);return;}
            if(kind!="RX") return;
            var f=new Frame(text);
            if(f.Type=="BOOT") { arm.Leave(); ResetPages(); }
            if(f.Type=="ERR") Notify("主控返回错误    "+text,true);
            if(f.Type!="ERR" && f.Type!="ALIVE" && Find<TextBlock>("Notice").Foreground==UI.Red)
                Notify(source+"    ·    已收到 "+f.Type+" 回包");
            if(f.Type=="PONG") Notify("PONG    ·    "+source+" 收发正常");
            if(f.Type=="GONGXUN") Notify(source+"    ·    "+f.Word(1)+"    ·    "+f.Get("clock")+"    ·    复位标志 "+f.Get("reset_csr"));
            long now=clock.ElapsedMilliseconds;
            // 排队后才绘制的状态保留原接收时间，防止过期回包短暂解锁结束动作。
            long receivedAt = f.Type=="MOVE" || f.Type=="MANUAL" || f.Type=="FP" || f.Type=="RACE" || f.Type=="FIELD" || f.Type=="SIGHT" || f.Type=="DROP" ? now-Math.Max(0L,(long)(DateTime.Now-when).TotalMilliseconds) : now;
            if(link!=null && simulator==null) chassis.Dock.Receive(f,now-Math.Max(0L,(long)(DateTime.Now-when).TotalMilliseconds));
            if(link!=null && simulator==null) book.Receive(f,now-Math.Max(0L,(long)(DateTime.Now-when).TotalMilliseconds));
            foreach(var page in Pages) page.Receive(f,page==fp || page==race || page==processDrop || page==chassis || f.Type=="FIELD" ? receivedAt : now);
        }

        internal void Tick()
        {
            if(closing) return;
            chassis.PaintDock();
            fieldLink.Tick(clock.ElapsedMilliseconds);
            if(inbox!=null)
            {
                string error;
                var batch=inbox.Take(out error);
                foreach(var line in batch) Accept(line.Time,line.Kind,line.Text);
                if(error!=null) Disconnect("串口已断开  "+error,true);
            }
            if(simulator!=null) simulator.Tick();
            calibration.Sync.Tick();
            if (Pages[active] == scoreboard) scoreboard.EnableControls();
            if (Connected || Pages[active] == race) Pages[active].Tick(clock.ElapsedMilliseconds);
            if (Connected && Pages[active]!=fp) fp.Tick(clock.ElapsedMilliseconds);
            if (!Connected && !busy && !ports.IsDropDownOpen && clock.ElapsedMilliseconds>=nextScan) Refresh(false);
            if (clock.ElapsedMilliseconds>=guideDue) RefreshGuide();
            Console.Update();
        }
    }
}
