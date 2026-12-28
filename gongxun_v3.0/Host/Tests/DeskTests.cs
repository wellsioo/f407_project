using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Threading;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Threading;

namespace Gongxun.Host
{
    internal static class DeskTests
    {
        private static readonly string Folder=AppDomain.CurrentDomain.BaseDirectory;
        private static bool capture;

        private static void Check(bool condition,string message)
        {
            if(!condition) throw new Exception("Desk: "+message);
        }

        private static void Click(Button b)
        {
            Check(b.IsEnabled,"inactive button: "+b.Content);
            b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        }

        private static void Render(Desk desk,string name)
        {
            desk.Tick();
            desk.Window.UpdateLayout();
            desk.Window.Dispatcher.Invoke(DispatcherPriority.ApplicationIdle,new Action(delegate {}));
            if(!capture) return;
            var element=(FrameworkElement)desk.Window.Content;
            var bitmap=new RenderTargetBitmap((int)element.ActualWidth,(int)element.ActualHeight,96,96,PixelFormats.Pbgra32);
            bitmap.Render(element);
            var image=new PngBitmapEncoder();
            image.Frames.Add(BitmapFrame.Create(bitmap));
            using(var stream=File.Create(Path.Combine(Folder,name+".png"))) image.Save(stream);
        }

        private static bool Has(Desk desk,string text)
        {
            return desk.Find<ListBox>("Log").Items.Cast<Entry>().Any(v=>v.Text.Contains(text));
        }

        private static void ActionButton(Desk desk,string title)
        {
            var panel=(StackPanel)desk.Find<StackPanel>("PageHost").Children[0];
            var actions=(WrapPanel)panel.Children[1];
            Click(actions.Children.OfType<Button>().Single(b=>(string)b.Content==title));
        }

        private static void TestProtocol()
        {
            Check(!Protocol.IsCommand("ping\npwm 1 1500"),"embedded newline");
            Check(!Protocol.IsCommand("中文") && !Protocol.IsCommand(new string('x',80)),"ASCII length");
            Check(Protocol.IsCommand("ping")&& Protocol.IsCommand(new string('x',79)),"valid command");
            Check(Protocol.IsPulse("  pwm   1 1500") && !Protocol.IsPulse("pwm off") &&
                !Protocol.IsPulse("pwm status"),"pulse guard");
            Check(Frame.RunTime("3601000")=="01:00:01","ms conversion");
            Check(new Frame("IMU yaw_md=-42005").Scaled("yaw_md",1000,"")=="-42.01","millidegrees");
            var queue=new Inbox();
            for(int i=0;i<4500;i++) queue.Put("RX","x");
            queue.Fail("unplugged");
            string error;
            var rows=queue.Take(out error);
            Check(error==null && rows[0].Kind=="ERR" && rows[0].Text.Contains("404"),"bounded inbox");
            while(error==null) queue.Take(out error);
            Check(error=="unplugged","inbox disconnect");
        }

        private static void TestChassisPidXY()
        {
            var p = new RaceProfile();
            var sent = new List<string>();
            Func<string,bool> send = s=>{ sent.Add(s); return true; };
            var page = new ChassisPage(send,()=>true,p,new RaceSync(p,send,(s,failed)=>{}));
            Func<string,Button> button = label=>Child<Button>(page.View,b=>(string)b.Content==label);
            Func<string,TextBox> gain = key=>Child<TextBox>(page.View,b=>(string)b.Tag==key);
            gain("kp100").Text="20";
            gain("ki100").Text="0.05";
            Click(button("应用平移保向"));
            Check(sent.Single()=="gain lock 2000 5 16" && p["ki100"].Value==0,"PID waits for ACK");
            page.Receive(new Frame("GAIN lock p100=2000 i100=6 d100=16"),1);
            Check(p["ki100"].Value==0,"wrong I rejected");
            page.Receive(new Frame("GAIN lock p100=2000 i100=5 d100=16"),2);
            Check(p["ki100"].Value==5 && p["kp100"].Value==2000,"PID applied");
            gain("turn_ki100").Text="0.1";
            Click(button("应用定角转动"));
            Check(sent.Last()=="gain turn 160 10 18","turn gain");
            page.Receive(new Frame("GAIN turn p100=160 i100=10 d100=18"),3);
            Check(p["turn_ki100"].Value==10 && p["ki100"].Value==5,"independent gain draft");
            sent.Clear();
            Click(button("IMU 测 X/Y"));
            page.Receive(new Frame("IMUXY xy=live ms=10 rawx=0 rawy=0 vx=0 vy=0"),10);
            page.Tick(170);
            page.Receive(new Frame("IMUXY xy=live ms=180 rawx=-3 rawy=24 vx=-15 vy=50"),180);
            Check(Child<TextBlock>(page.View,b=>b.Text.Contains("原始位移 (-3, 24)"))!=null,"live IMU XY");
            Click(button("结束测量"));
            page.Receive(new Frame("IMUXY xy=ok ms=1500 rawx=-2 rawy=36 vx=2 vy=8 ix=-4 iy=30"),1500);
            Check(Child<TextBlock>(page.View,b=>b.Text.Contains("停车修正后 (-4, 30)"))!=null,"IMU endpoint");
            page.Receive(new Frame("IMUXY xy=ok ms=7510 rawx=31 rawy=3 vx=4 vy=-7 ix=14 iy=31"),1510);
            Check(Child<TextBlock>(page.View,b=>b.Text.Contains("实时积分 (31, 3)") && b.Text.Contains("停车修正后 (14, 31)"))!=null,"static trial separates control estimate and endpoint");
            page.Receive(new Frame("WHEEL id=3 rpm=28"),1520);
            page.Tick(2200);
            Check(HasReadout(page.View,"上次转速 28 RPM"),"mark old wheel speeds");
            Check(sent.SequenceEqual(new[]{"xy start","xy read","xy end"}),"only IMU measurement commands");
            page.Receive(new Frame("NAV move ok=1 goal=500 delta=120 err=380 out=0 line=1 cross=-20 maxcross=25 along=-120 trim=4200 i_mrpm=500"),1700);
            Check(Child<TextBlock>(page.View,b=>b.Text.Contains("轮算 X -20 / Y -120") && b.Text.Contains("X 修正 4.2 RPM"))!=null,"signed wheel estimate");
            Check(Child<TextBlock>(page.View,b=>b.Text.Contains("积分修正 0.5 RPM"))!=null,"integral telemetry");
            page.Receive(new Frame("KF frames=6 x=-20 y=-120 yaw_md=-350 imu_md=-340 wheel_md=-500"),1701);
            Check(Child<TextBlock>(page.View,b=>b.ToolTip is string &&
                  ((string)b.ToolTip).Contains("X -20 mm") && ((string)b.ToolTip).Contains("四轮整帧 6"))!=null,
                  "EKF diagnostic frame");
            var mode=Child<ComboBox>(page.View,b=>b.Items.Contains("纯 IMU 定位"));
            var mount=Child<ComboBox>(page.View,b=>b.Items.Contains("朝车右"));
            sent.Clear();
            mode.SelectedIndex=1;
            Check(page.MotionCommand("l",false,true)==null,"unknown mount blocks experimental motion");
            mount.SelectedIndex=2;
            Check(page.MotionCommand("l",false,true)=="locmove l 1000 60 imu 2","IMU distance command");
            mode.SelectedIndex=2;
            Check(page.MotionCommand("f",false,false)=="locmanual f 20 kf 2","Kalman manual command");
            Check(page.MotionCommand("ccw",true,false)=="turn ccw 30 25","turn unaffected");
            mode.SelectedIndex=0;
            Check(page.MotionCommand("r",false,true)=="locmove r 1000 60 enc 2" && sent.Count==0,"encoder switch does not start motors");
            var travel=Child<TextBox>(page.View,b=>(string)b.Tag=="moveDistance");
            Click(button("3000"));
            Check(travel.Text=="3000" && page.MotionCommand("r",false,true)=="locmove r 3000 60 enc 2",
                  "long right strafe keeps encoder control");
            page.Receive(new Frame("DXY live ex=4 ey=-1430 ix=364 iy=-1420"),1721);
            Check(HasReadout(page.View,"相对本次起点    编码器 X 4 mm    Y -1430 mm\nIMU    X 364 mm    Y -1420 mm"),"live independent displacement");
            page.Receive(new Frame("DXY last ex=5 ey=-3001 xy=gap"),1722);
            Check(HasReadout(page.View,"末次相对位移    编码器 X 5 mm    Y -3001 mm\nIMU    采样中断或校验错误"),"encoder position survives IMU loss");
            page.Receive(new Frame("NAV move ok=1 line=1 lateral=0 along=300 cross=7 maxcross=8 trim=-1000 loc=kf"),1720);
            Check(Child<TextBlock>(page.View,b=>b.Text.Contains("航向卡尔曼 X 300 / Y 7") && b.Text.Contains("Y 修正 -1 RPM"))!=null,"front travel corrects Y");
            string done="MOVE done goal=500 rpm=60 line=1 maxcross=23 delta=501 wheel=480 wcross=12 loc=";
            page.Receive(new Frame(done+"imu dir=l"),1800);
            Check(Child<TextBlock>(page.View,b=>b.Text.Contains("轮算 (12, 480)"))!=null,"independent wheel reference");
            gain("along_imu").Text="470";
            gain("cross_imu").Text="-40";
            page.Receive(new Frame(done+"kf dir=l"),1900);
            Check(Child<TextBlock>(page.View,b=>b.Text=="终点误差 50 mm")!=null,"compare ground truth across modes");
            page.Receive(new Frame(done+"enc dir=r"),2000);
            Check(!gain("along_imu").IsEnabled && gain("along_imu").Text=="" && gain("along_enc").IsEnabled,"reset on direction change");
            page.Receive(new Frame("ERR LOC disagree"),2100);
            page.Receive(new Frame("TRAVEL lock loc=imu dir=f rpm=20 peak=30 delta=4"),2101);
            page.Receive(new Frame("STOP frames sent"),2102);
            Check(Child<TextBlock>(page.View,b=>b.Text.StartsWith("定位测试中止"))!=null,"show location fault");
            mode.SelectedIndex=1;
            page.Reset();
            Check(mode.SelectedIndex==0 && mount.SelectedIndex==0,"reset experimental selection");
            System.Console.WriteLine("PASS WPF XY mode switch, orientation, travel command, wheel comparison, tape error and reset");
            System.Console.WriteLine("PASS WPF PID, IMU-only XY no motion, lateral feedback");
        }

        private static void TestWheelEncoder()
        {
            var sent = new List<string>();
            long now = 10;
            var page = new StepperPage(s=>{sent.Add(s);return true;},()=>true,(i,forward)=>{},new RaceProfile(),()=>now);
            var start = Child<Button>(page.View,b=>(string)b.Content=="读编码器起点");
            var end = Child<Button>(page.View,b=>(string)b.Content=="读编码器终点");
            var wheel = Child<ComboBox>(page.View,b=>b.Items.Contains("1 左前"));
            Click(start);
            Check(sent.Last()=="zdt 1 speed" && !end.IsEnabled, "start waits for wheel speed");
            page.Receive(new Frame("ZDT id=2 cmd=35 raw=0"),now);
            Check(sent.Count==1,"wrong wheel ignored");
            page.Receive(new Frame("ZDT id=1 cmd=35 raw=1"),now);
            Check(!end.IsEnabled && start.IsEnabled,"moving wheel cannot set position baseline");
            Click(start);
            page.Receive(new Frame("ZDT id=1 cmd=35 raw=0"),now);
            Check(sent.Last()=="zdt 1 pos","read cumulative position");
            page.Receive(new Frame("ZDT id=1 cmd=36 raw=10000"),now);
            Check(end.IsEnabled,"second read enabled after baseline");
            Click(end);
            page.Receive(new Frame("ZDT id=1 cmd=35 raw=0"),now);
            page.Receive(new Frame("ZDT id=1 cmd=36 raw=-317680"),now);
            Check(HasReadout(page.View,"1 左前    65536 计数/轮圈    偏差 0.0%"),"five wheel turns across signed zero");
            wheel.SelectedIndex=1;
            Click(start);
            page.Receive(new Frame("ZDT id=2 cmd=35 raw=0"),now);
            page.Receive(new Frame("ZDT id=2 cmd=36 raw=0"),now);
            wheel.SelectedIndex=2;
            Check(!end.IsEnabled,"never pair reads across wheel selection");
            Click(start);
            now+=1501;
            page.Tick(now);
            Check(start.IsEnabled && !end.IsEnabled && sent.All(s=>s.StartsWith("zdt ") &&
                (s.EndsWith(" speed") || s.EndsWith(" pos"))),"timeout exits cleanly and no motor write is sent");
            System.Console.WriteLine("PASS single-wheel encoder check: stationary samples, signed delta, stale and wrong wheel guards");
            var raised=Child<CheckBox>(page.View,b=>((string)b.Content).Contains("四轮已架空"));
            var profile=new RaceProfile();
            var confirm=Child<Button>(page.View,b=>(string)b.Content=="按实转圈数核算");
            wheel.SelectedIndex=1;
            Check(!page.BeginSpin(true,true,profile),"spin must be armed");
            raised.IsChecked=true;
            Check(!page.BeginSpin(true,false,profile),"no demo spin");
            Check(page.BeginSpin(true,true,profile) && sent.Last()=="spin 2 - 1 30" && !start.IsEnabled &&
                !wheel.IsEnabled && raised.IsChecked==false && !confirm.IsEnabled,"mirrored wheel, lock inputs");
            page.Receive(new Frame("SPIN begin id=2 dir=- turns=1 rpm=30 ppr=3200 pos=100"),now);
            page.Receive(new Frame("WHEEL id=2 rpm=-30"),now);
            page.Receive(new Frame("WHEEL id=2 pos=-32668"),now);
            Check(page.Spinning && !confirm.IsEnabled,"intermediate position cannot be recorded");
            page.Receive(new Frame("SPIN end id=2 dir=- turns=1 rpm=30 ppr=3200 pos=-65436"),now);
            page.Receive(new Frame("STOP frames sent; verify wheel speed"),now);
            Check(!page.Spinning && confirm.IsEnabled && wheel.IsEnabled &&
                HasReadout(page.View,"2 右前    指令 1 圈    反馈 1.0000 圈    Δ -65536"),"automatic delta");
            Click(confirm);
            Check(HasReadout(page.View,"2 右前    65536 计数/轮圈    偏差 0.0%"),"physical turn confirmation");
            raised.IsChecked=true;
            Check(page.BeginSpin(false,true,profile) && sent.Last()=="spin 2 + 1 30","reverse");
            page.Receive(new Frame("SPIN begin id=1 dir=+ turns=1 rpm=30 ppr=3200 pos=0"),now);
            Check(!page.Spinning && sent.Last()=="stop" && !confirm.IsEnabled,"foreign wheel stops measurement");
            raised.IsChecked=true;
            Check(page.BeginSpin(false,true,profile),"test partial travel");
            page.Receive(new Frame("SPIN begin id=2 dir=+ turns=1 rpm=30 ppr=3200 pos=0"),now);
            page.Receive(new Frame("SPIN end id=2 dir=+ turns=1 rpm=30 ppr=3200 pos=32768"),now);
            Check(!page.Spinning && !confirm.IsEnabled,"short run cannot calibrate");
            raised.IsChecked=true;
            Check(page.BeginSpin(false,true,profile),"start before release");
            page.Tick(now+60);
            Check(!page.Spinning && sent.Last()=="stop","no mouse capture stops motor");
            System.Console.WriteLine("PASS powered wheel check: arming, direction, signed readings, confirmation, cancel");
        }

        private static void TestSurvey()
        {
            var commands=new List<string>();
            var page=new SurveyPage(s=>{commands.Add(s);return true;},()=>true,()=>100,new RaceProfile());
            var actions=(WrapPanel)page.View.Children[1];
            var save=actions.Children.OfType<Button>().Single(b=>(string)b.Content=="采点并保存");
            var kind=actions.Children.OfType<ComboBox>().First();
            Click(save);
            page.Receive(new Frame("ZDT id=1 cmd=35 raw=12"),1);
            Check(commands.SequenceEqual(new[] {"zdt 1 speed"}) && save.IsEnabled,"survey rejects moving wheel");
            commands.Clear();
            Click(save);
            for (int i=1;i<=4;i++) {
                Check(commands.Last()=="zdt "+i+" speed","survey speed request");
                page.Receive(new Frame("ZDT id="+i+" cmd=35 raw=0"),2*i);
                Check(commands.Last()=="zdt "+i+" pos","survey position request");
                page.Receive(new Frame("ZDT id="+i+" cmd=36 raw="+(10*i)),2*i+1);
            }
            page.Receive(new Frame("IMU angle_fresh=1 yaw_md=-42000"),10);
            kind.SelectedIndex=2;
            Click(save);
            Check(commands.Last()=="pwm status","survey PWM read only");
            page.Receive(new Frame("PWMSTAT mask=2 claw=1220 radar=1850 tray=0"),11);
            var csv=Directory.GetFiles(Path.Combine(Folder,"现场记录"),"*.csv")
                .OrderByDescending(File.GetLastWriteTimeUtc).First();
            var rows=File.ReadAllLines(csv);
            Check(rows.Length==3 && rows[1].Contains("\"10\",\"20\",\"30\",\"40\",\"-42000\"") &&
                rows[2].Contains("\"1220\",\"1850\",\"\",\"2\""),"survey saves raw positions and last PWM");
            System.Console.WriteLine("PASS field survey: stopped wheels, raw encoder tags and PWM CSV");
        }

        private static void Exercise(Desk d)
        {
            var log=d.Find<ListBox>("Log");
            var command=d.Find<TextBox>("Command");
            var demo=d.Find<Button>("Demo");
            Render(d,"start");
            Check(d.Pages.Length==16 && d.Find<StackPanel>("PageHost").Children[0]==d.Pages[15].View,
                "workbench is home without reindexing legacy modules");
            Check(d.Find<StackPanel>("Navigation").Children.OfType<Button>().Select(b=>(int)b.Tag)
                .OrderBy(i=>i).SequenceEqual(Enumerable.Range(0,16)),"each module registered exactly once");
            string report="service=gongxun-field-v1\nuart=open\nuart_recent=1\nuart_business=0\nradar_zone1=verified=1 swap=1\nfront_age_ms=42\n";
            string summary=FieldLink.Summary(report);
            Check(summary.Contains("仅有心跳") && summary.Contains("区 1 已标定") && summary.Contains("区 2 未确认") &&
                summary.Contains("前摄帧龄 42 ms") && summary.Contains("夹爪帧龄 无帧"),"service snapshot distinguishes unknown and heartbeat");
            var shortcuts=d.Find<StackPanel>("Navigation").Children.OfType<StackPanel>().First();
            foreach (string name in new[]{"雷达标定","设备连接","相机标定","原料抓取","雷达标定"}) {
                Click(shortcuts.Children.OfType<Button>().First(b=>b.Content.ToString().Contains(name)));
                Render(d,"field-"+name);
            }
            Click(d.Find<Button>("FoldLog"));
            Check(d.Find<Border>("LogPanel").Visibility==Visibility.Visible,"field logs available");
            d.ShowPage(15);
            double[] delta=RingAlignment.Compare(new[]{new Point(0,0),new Point(10,0),new Point(20,0)},
                new[]{new Point(0,2),new Point(0,22),new Point(0,42)});
            Check(Math.Abs(delta[0]+10)<.01 && Math.Abs(delta[1]-22)<.01 && Math.Abs(delta[2]-90)<.01 &&
                Math.Abs(delta[3]-2)<.01 && delta[4]<.01,"three-ring pixel transform");
            var home=d.Pages[15].View;
            var guided=d.Find<CheckBox>("Guided");
            guided.IsChecked=false;
            Check(d.Find<Border>("GuideBar").Visibility==Visibility.Collapsed,"compact view");
            guided.IsChecked=true;
            Click(shortcuts.Children.OfType<Button>().First(b=>b.Content.ToString().Contains("带柱巡航")));
            var jobs=Child<ComboBox>(d.Pages[9].View,b=>b.Tag as string=="job");
            var scan=Child<Button>(d.Pages[9].View,b=>b.Content as string=="② 扫柱并预检全程");
            var leg=Child<Button>(d.Pages[9].View,b=>b.Content as string=="分段准备");
            var full=Child<Button>(d.Pages[9].View,b=>b.Content as string=="空场底盘准备");
            Render(d,"survey-route");
            Check(scan.IsVisible && !leg.IsVisible && !full.IsVisible && !scan.IsEnabled,"survey only, no empty course prompts");
            jobs.SelectedIndex=(int)RacePage.Job.Empty;
            Render(d,"empty-route");
            Check(!scan.IsVisible && !leg.IsVisible && full.IsVisible,"empty course only");
            jobs.SelectedIndex=(int)RacePage.Job.Segment;
            Render(d,"segment-route");
            Check(!scan.IsVisible && leg.IsVisible && !full.IsVisible,"segment only");
            d.ShowPage(15);
            var editor=Child<TextBox>(home,b=>b.MaxLength==15);
            editor.Text="156+213+516+231";
            Check(((RacePage)d.Pages[9]).TaskEditor.Text==editor.Text,"shared task code");
            editor.Text="156+123+516+231";
            Click(Child<Button>(home,b=>(string)b.Content=="空场分段"));
            Check(d.Find<StackPanel>("PageHost").Children[0]==d.Pages[9].View,"segment route");
            Check(!Child<Button>(d.Pages[9].View,b=>(string)b.Content=="分段准备").IsEnabled,"offline segment locked");
            d.ShowPage(15);
            var batch=Child<ComboBox>(home,b=>b.Items.Contains("第 2 批"));
            var item=Child<ComboBox>(home,b=>b.Items.Contains("第 3 件"));
            string[] entries={"取料单件","加工放置","加工取回","暂存或码垛"};
            for (int n=0;n<24;n++) {
                batch.SelectedIndex=n/12;
                item.SelectedIndex=n%3;
                Click(Child<Button>(home,b=>(string)b.Content==entries[(n%12)/3]));
                var trial=Child<ComboBox>(d.Pages[9].View,b=>b.Items.Count==24);
                Check(trial.SelectedIndex==n,"batch and item mapped to "+n);
                Check(!Child<Button>(d.Pages[9].View,b=>(string)b.Content=="单件准备").IsEnabled,"offline task locked");
                if (n==0) Render(d,"pick");
                d.ShowPage(15);
            }
            Click(Child<Button>(home,b=>(string)b.Content=="粗加工六步"));
            Check(d.Find<StackPanel>("PageHost").Children[0]==d.Pages[14].View,"drop route");
            d.ShowPage(0);
            System.Console.WriteLine("PASS workbench navigation, trial selection, offline guards");
            Check(!d.Connected && !d.Send("ping"),"disconnected send");
            Click(demo);
            Check(d.Connected && Has(d,"GONGXUN v3.0 BENCH") && !d.Find<Button>("Connect").IsEnabled,"demo isolation");
            command.Text="ping"; Click(d.Find<Button>("Send"));
            Check(command.Text=="" && Has(d,"PONG"),"manual command");
            d.Send("status");
            Thread.Sleep(1050);
            Render(d,"monitor");
            d.ShowPage(1);
            d.Send("ports");
            Check(Has(d,"UART6 baud="),"port rows");
            Render(d,"ports");
            d.ShowPage(2); ActionButton(d,"开启并跟踪");
            Check(Has(d,"imu on 115200"),"IMU default rate");
            for(int n=0;n<36;n++) d.Accept(DateTime.Now,"RX","IMU baud=115200 frames=37 angles="+n+
                " bad=0 angle_fresh=1 gyro_fresh=1 roll_md=1600 pitch_md=-1700 yaw_md="+(int)(82000*Math.Sin(n*0.3))+
                " gyro_z_mdps=2590 epoch=1");
            Thread.Sleep(150);
            d.Send("imu");
            Check(Has(d,"angle_fresh=1"),"imu sample");
            Render(d,"imu");
            d.ShowPage(3); ActionButton(d,"状态"); Check(Has(d,"ZDT id=1 cmd=3A raw=2"),"motor");
            Render(d,"motor");
            d.ShowPage(4); d.Send("pwm 1 1500"); Check(Has(d,"ERR PWM"),"locked PWM"); Render(d,"servo");
            d.ShowPage(5); ActionButton(d,"提交校验"); Check(Has(d,"storage2=213"),"task");
            Render(d,"task");
            d.ShowPage(6);
            ActionButton(d,"应用轮向");
            Check(!Has(d,"signs +-+-"),"demo must not send chassis commands");
            Render(d,"chassis");
            d.ShowPage(7);
            ActionButton(d,"读取状态");
            Check(HasReadout(d.Pages[7].View, "8192"),"arm demo read");
            Render(d,"arm");
            Check(!d.Send("arm 5 jog +32 10"),"demo accepted arm movement");
            d.ShowPage(8);
            Check(!d.Send("fp listen") && !Child<Button>(d.Pages[8].View,b=>(string)b.Content=="只读监听 60 s").IsEnabled,
                "no FP data in demo");
            d.ShowPage(9);
            Check(!Child<Button>(d.Pages[9].View,b=>(string)b.Content=="空场底盘准备").IsEnabled,
                "offline demo does not arm the real chassis");
            ActionButton(d,"电脑模拟");
            WaitUntil(d,()=>Has(d,"RACE mode=dry"));
            d.Accept(DateTime.Now, "RX", "RACE mode=dry state=running stage=put_process batch=1 item=2 action=aim color=5 from=tray2 to=process2 pick=3 put=1 ms=23000 code=156+123+516+231 error=- x=1200 y=350 posts=1 budget_ms=60400");
            Render(d,"race");
            for (int i=0; i<160; ++i) d.Pages[9].Tick(1000000L+150L*i);
            Check(HasReadout(d.Pages[9].View,"演练    流程完成，预计超时"),
                  "late estimated finish must be highlighted independently of dry-run time");
            Render(d,"race-estimate");
            ActionButton(d,"电脑模拟");
            ActionButton(d,"停止");
            d.ShowPage(10);
            Render(d,"calibration");
            var groups = Child<ComboBox>(d.Pages[10].View,b=>b.Items.Contains("三轴软限位"));
            groups.SelectedIndex=2;
            Render(d,"calibration-arm");
            groups.SelectedIndex=Array.IndexOf(new RaceProfile().Groups,"视觉纠偏");
            Render(d,"calibration-vision");
            groups.SelectedIndex=1;
            Render(d,"calibration-wheel");
            var diameter = Child<TextBox>(d.Pages[10].View,b => (string)b.Tag == "diameter_um");
            Check(diameter.Text == "76","millimeters");
            Click(Child<Button>(diameter.Parent,b => (string)b.Content=="+"));
            Check(diameter.Text == "76.1", "diameter nudge");
            Click(Child<Button>(diameter.Parent,b => (string)b.Content=="−"));
            Check(diameter.Text == "76", "diameter undo");
            d.ShowPage(11);
            ActionButton(d,"本地预览");
            Render(d,"screen");
            d.ShowPage(12);
            Check(!Child<Button>(d.Pages[12].View,b=>(string)b.Content=="一键自检").IsEnabled,
                "demo cannot claim Pi test results");
            Render(d,"pi-check");
            d.ShowPage(7);
            Click(d.Find<Button>("Pause"));
            int seen=log.Items.Count;
            d.Send("ping"); Check(log.Items.Count==seen,"paused");
            Click(d.Find<Button>("Pause")); Check(log.Items.Count==seen+2,"resumed");
            var filter=d.Find<TextBox>("Filter");
            filter.Text="PONG"; Check(log.Items.Count==2,"search");
            string file=Path.Combine(Folder,"terminal-test.txt");
            d.Console.Save(file); Check(File.ReadAllText(file).Contains("演示\tRX\tTASK"),"unfiltered labeled export");
            filter.Text="";
            d.Window.Width=960; d.Window.Height=600;
            d.ShowPage(15); Render(d,"home-small");
            var connect=d.Find<Button>("Connect");
            var state=d.Find<TextBlock>("Connection");
            Check(connect.TranslatePoint(new Point(connect.ActualWidth,0),d.Window).X <
                state.TranslatePoint(new Point(0,0),d.Window).X-8,"serial button clears status at minimum width");
            d.ShowPage(14); Render(d,"transfer-small");
            d.ShowPage(3); Render(d,"small");
            d.ShowPage(7); Render(d,"arm-small");
            d.ShowPage(8); Render(d,"fp-small");
            d.ShowPage(9); Render(d,"race-small");
            d.ShowPage(10); Render(d,"calibration-small");
            d.ShowPage(11); Render(d,"screen-small");
            d.ShowPage(12); Render(d,"pi-check-small");
            Click(demo);
            Check(!d.Connected && !d.Send("ping"),"demo shutdown");
            Click(d.Find<Button>("Clear"));
            Check(log.Items.Count==0,"clear");
            for(int i=0;i<10030;i++) d.Accept(DateTime.Now,"RX","ALIVE "+i);
            Check(log.Items.Count<=10000 && Has(d,"ALIVE 10029"),"history limit");
            d.Window.Close();
        }

        private static void WaitUntil(Desk desk,Func<bool> ready)
        {
            var elapsed=System.Diagnostics.Stopwatch.StartNew();
            while(!ready() && elapsed.ElapsedMilliseconds<3000)
            {
                desk.Window.Dispatcher.Invoke(DispatcherPriority.ApplicationIdle,new Action(delegate {}));
                desk.Tick();
                Thread.Sleep(10);
            }
            Check(ready(),"timed out waiting for serial UI");
        }

        private static bool HasReadout(DependencyObject parent, string expected)
        {
            var text = parent as TextBlock;
            if (text != null && text.Text == expected) return true;
            foreach (DependencyObject child in LogicalTreeHelper.GetChildren(parent).OfType<DependencyObject>())
                if (HasReadout(child, expected)) return true;
            return false;
        }

        private static T Child<T>(DependencyObject parent, Func<T,bool> match) where T:DependencyObject
        {
            var current=parent as T;
            if (current!=null && match(current)) return current;
            foreach (var child in LogicalTreeHelper.GetChildren(parent).OfType<DependencyObject>()) {
                var found=Child(child,match);
                if (found!=null) return found;
            }
            return null;
        }

        private static void TestArm(Desk d, LinkTests.Fake fake)
        {
            Check(!d.Send("arm 5 jog +32 10"),"terminal bypassed arm page");
            d.ShowPage(7);
            var arm=(ArmPage)d.Pages[7];
            var view=arm.View;
            var unlock=Child<CheckBox>(view,box=>true);
            var axis=Child<ComboBox>(view,box=>true);
            Func<string,Button> find=caption=>Child<Button>(view,b=>caption==(string)b.Content);
            var jog=find("+  CW");
            var go=find("到 A");
            Check(!jog.IsEnabled && !unlock.IsEnabled && !go.IsEnabled,"arm defaults unlocked");
            const string sample=" rpm=0 flags=771 micro=16 ppr=3200 response=1 options=6 pulse_mode=2 ";
            ActionButton(d,"读取状态");
            WaitUntil(d,()=>fake.Writes.Contains("arm 5 read\r\n"));
            fake.Input.Enqueue("ARM id=6 state=read pos=999"+sample+"rel=NA a=NA b=NA\r\n"+
                               "ARM id=5 state=read pos=-231"+sample+"rel=NA a=NA b=NA\r\n");
            WaitUntil(d,()=>HasReadout(view,"-231") && unlock.IsEnabled);
            Check(!HasReadout(view,"999") && !go.IsEnabled && !d.Send("arm 5 jog +32 10"),"address or unlock");
            Click(find("设参考点"));
            WaitUntil(d,()=>fake.Writes.Contains("arm 5 zero\r\n"));
            fake.Input.Enqueue("ARM id=5 state=zero pos=-231"+sample+"rel=0 a=NA b=NA\r\n");
            WaitUntil(d,()=>find("记 A").IsEnabled);
            int countBefore = fake.Writes.Count;
            Click(find("128"));
            Click(find("20"));
            Click(find("32"));
            Click(find("10"));
            Check(fake.Writes.Count==countBefore, "presets must not move");
            Click(find("当前位置填上限"));
            WaitUntil(d,()=>fake.Writes.Count>countBefore && fake.Writes.Last()=="arm 5 read\r\n");
            Check(!jog.IsEnabled && !axis.IsEnabled, "limit capture locks controls");
            fake.Input.Enqueue("ARM id=5 state=read pos=-231"+sample+"rel=5000 a=NA b=NA\r\n");
            WaitUntil(d,()=>axis.IsEnabled && HasReadout(view,"5 回转 上限 已填入 5000 脉冲。请确认与机械端点留有制动余量。"));
            unlock.IsChecked=true;
            Check(!go.IsEnabled && !d.Send("arm 5 goto a 10") && !d.Send("arm 6 jog +32 10") &&
                  !d.Send("arm 5 jog +257 10") && !d.Send("arm 5 jog +32 31"),"arm guards");
            Click(jog);
            Check(!jog.IsEnabled && !d.Send("arm 5 jog +32 10"),"arm overlap");
            WaitUntil(d,()=>fake.Writes.Contains("arm 5 jog +32 10\r\n") && fake.Writes.Contains("keep\r\n"));
            fake.Input.Enqueue("ARM id=5 state=moving pos=110 rpm=9 flags=769 micro=16 ppr=3200 response=1 options=6 pulse_mode=2 rel=17 a=NA b=NA\r\n");
            WaitUntil(d,()=>HasReadout(view,"110") && !jog.IsEnabled);
            fake.Input.Enqueue("ARM id=5 state=done pos=424"+sample+"rel=32 a=NA b=NA\r\n");
            WaitUntil(d,()=>HasReadout(view,"424") && jog.IsEnabled);
            Click(find("记 A"));
            WaitUntil(d,()=>fake.Writes.Contains("arm 5 mark a\r\n"));
            fake.Input.Enqueue("ARM id=5 state=mark pos=424"+sample+"rel=32 a=32 b=NA\r\n");
            WaitUntil(d,()=>go.IsEnabled);
            Click(go);
            WaitUntil(d,()=>fake.Writes.Contains("arm 5 goto a 10\r\n"));
            axis.SelectedIndex=1;
            WaitUntil(d,()=>fake.Writes.Contains("stop\r\n"));
            Check(!jog.IsEnabled && !unlock.IsEnabled && !HasReadout(view,"424"),"axis switch did not stop and clear");
            fake.Input.Enqueue("ARM id=5 state=done pos=424"+sample+"rel=32 a=32 b=NA\r\n");
            ActionButton(d,"读取状态");
            WaitUntil(d,()=>fake.Writes.Contains("arm 6 read\r\n"));
            fake.Input.Enqueue("ARM id=6 state=read pos=-192"+sample+"rel=0 a=NA b=NA\r\n");
            WaitUntil(d,()=>HasReadout(view,"-192") && unlock.IsEnabled);
            unlock.IsChecked=true;
            Click(find("−  CCW"));
            WaitUntil(d,()=>fake.Writes.Contains("arm 6 jog -32 10\r\n"));
            arm.Tick(100000000);
            WaitUntil(d,()=>fake.Writes.Count(v=>v=="stop\r\n")==2);
            Check(!jog.IsEnabled && unlock.IsChecked==false && !arm.Moving,"lost feedback");
            axis.SelectedIndex=2;
            ActionButton(d,"读取状态");
            WaitUntil(d,()=>fake.Writes.Contains("arm 7 read\r\n"));
            fake.Input.Enqueue("ERR ARM id=7 reason=limit\r\n");
            WaitUntil(d,()=>HasReadout(view,"轴 7   检查限位和本次行程   ·   limit"));
            ActionButton(d,"读取状态");
            WaitUntil(d,()=>fake.Writes.Count(v=>v=="arm 7 read\r\n")==2);
            fake.Input.Enqueue("ARM id=7 state=read pos=458"+sample+"rel=77 a=NA b=100\r\n");
            WaitUntil(d,()=>HasReadout(view,"458") && unlock.IsEnabled);
            unlock.IsChecked=true;
            Check(d.Send("arm 7 goto b 10"),"unlocked terminal motion");
            WaitUntil(d,()=>fake.Writes.Contains("arm 7 goto b 10\r\n"));
            d.ShowPage(0);
            WaitUntil(d,()=>fake.Writes.Count(v=>v=="stop\r\n")==3);
            Check(!arm.Moving && unlock.IsChecked==false,"leaving page did not disarm");

            d.ShowPage(7);
            foreach (var invalid in new[] {
                sample.Replace("response=1", "response=3"),
                sample.Replace("micro=16", "micro=8"),
                sample.Replace("ppr=3200", "ppr=1600"),
                sample.Replace("flags=771", "flags=775"),
                sample.Replace("options=6", "options=2"),
                sample.Replace("pulse_mode=2", "pulse_mode=4"),
                sample.Replace("rpm=0", "rpm=1")
            }) {
                int before=fake.Writes.Count;
                Click(find("读取状态"));
                WaitUntil(d,()=>fake.Writes.Count>before);
                fake.Input.Enqueue("ARM id=7 state=read pos=0"+invalid+"rel=0 a=1 b=NA\r\n");
                WaitUntil(d,()=>find("读取状态").IsEnabled);
                Check(!unlock.IsEnabled && !jog.IsEnabled,"unexpected unlock "+invalid);
            }
            int previous=fake.Writes.Count;
            Click(find("读取状态"));
            WaitUntil(d,()=>fake.Writes.Count>previous);
            fake.Input.Enqueue("ARM id=7 state=read pos=65536"+sample.Replace("options=6","options=1030")+"rel=3200 a=1 b=NA\r\n");
            WaitUntil(d,()=>unlock.IsEnabled);
            // Continuous run keeps unlock and teaching marks across normal stop + auto-read.
            unlock.IsChecked=true;
            var runPlus=find("按住 + CW");
            Check(runPlus!=null && runPlus.IsEnabled,"hold run button missing or disabled");
            int runBefore=fake.Writes.Count;
            Check(d.Send("arm 7 run + 10"),"terminal run blocked");
            WaitUntil(d,()=>fake.Writes.Skip(runBefore).Contains("arm 7 run + 10\r\n"));
            fake.Input.Enqueue("ARM id=7 state=moving pos=66000"+sample.Replace("rpm=0","rpm=10").Replace("options=6","options=1030")+"rel=3223 a=1 b=NA\r\n");
            WaitUntil(d,()=>HasReadout(view,"66000") && arm.Moving);
            // Trigger graceful stop path via public Tick/Receive check after clear stays intact.
            fake.Input.Enqueue("ARM id=7 state=done pos=66100"+sample.Replace("options=6","options=1030")+"rel=3228 a=1 b=NA\r\n");
            WaitUntil(d,()=>!arm.Moving && find("读取状态").IsEnabled && unlock.IsChecked==true);
            Click(find("清除本轴"));
            WaitUntil(d,()=>fake.Writes.Contains("arm 7 clear\r\n"));
            fake.Input.Enqueue("ARM id=7 state=clear\r\n");
            WaitUntil(d,()=>find("读取状态").IsEnabled && !unlock.IsEnabled);
            Check(!HasReadout(view,"65536") && !go.IsEnabled,"clear retained stale arm data");

            var fold=find("一键回收车姿态");
            Check(fold!=null && fold.IsEnabled && !d.Send("fold 0 10"),"fold requires the applied profile");
            int keepBefore=fake.Writes.Count(v=>v=="keep\r\n");
            const long foldAt=10000000;
            arm.BeginFold(foldAt);
            arm.Receive(new Frame("FOLD state=moving id=7 reason=-"),foldAt+120);
            arm.Tick(foldAt+120);
            WaitUntil(d,()=>fake.Writes.Count(v=>v=="keep\r\n")>keepBefore);
            Check(arm.Moving && !fold.IsEnabled && !find("读取状态").IsEnabled,"fold must hold control");
            arm.Receive(new Frame("FOLD state=done id=0 reason=-"),foldAt+160);
            Check(!arm.Moving && fold.IsEnabled && HasReadout(view,"主控已确认三轴到达收车姿态。"),
                "fold completion did not restore controls");

            var profile=new RaceProfile();
            var sent=new List<string>();
            ArmPage manual=null;
            manual=new ArmPage(command=>{
                if (command!="stop" && !manual.Begin(new Frame(command),100)) return false;
                sent.Add(command);
                return true;
            },()=>true);
            manual.BindTeaching(profile,new RaceSync(profile,_=>true,(message,error)=>{}));
            manual.Begin(new Frame("arm 5 read"),90);
            manual.Receive(new Frame("ARM id=5 state=read pos=0"+sample+"rel=5 a=NA b=NA"),95);
            Child<CheckBox>(manual.View,box=>true).IsChecked=true;
            var move=Child<Button>(manual.View,b=>(string)b.Content=="移到目标");
            var target=Child<TextBox>(manual.View,b=>(string)b.Tag=="armTarget");
            target.Text="+20";
            Click(move);
            Check(sent.Count==0 && manual.BeginProblem.Contains("临时应用示教参数"),"do not send absolute target without confirmed limits");
            profile.BenchHash=profile.Hash;
            target.Text="100000";
            Click(move);
            Check(sent.Count==0 && manual.BeginProblem.Contains("超出"),"preview rejects absolute target outside confirmed limits");
            target.Text="+20";
            Click(move);
            Check(sent.Single()=="arm 5 target +20 10" && manual.Moving,"accepted absolute target keeps motion state");
            manual.Receive(new Frame("ERR ARM id=5 reason=low_lift rel=5 lo=-6400 hi=6400 target=20 refused=1"),120);
            Check(sent.Count==1 && move.IsEnabled,"preflight refusal should allow retry without stop or unlocking again");
            Check(!manual.Moving && Child<TextBlock>(manual.View,
                block=>block.Text.Contains("当前位置 5   ·   目标 20   ·   本次范围 -6400 到 6400（脉冲）"))!=null,
                "rejected absolute target keeps reported details");
            Child<ComboBox>(manual.View,b=>true).SelectedIndex=1;
            profile.Edit(profile["drive_x[5]"],"1");
            profile.BenchHash=profile.Hash;
            manual.Begin(new Frame("arm 6 read"),140);
            manual.Receive(new Frame("ARM id=6 state=read pos=0"+sample.Replace("options=6","options=4")+"rel=-1300 a=NA b=NA"),150);
            var consent=Child<CheckBox>(manual.View,b=>b.Content.ToString().Contains("空爪在车外"));
            var descend=Child<Button>(manual.View,b=>(string)b.Content=="粗加工示教 · 下探一步");
            Child<CheckBox>(manual.View,b=>true).IsChecked=true;
            Check(!descend.IsEnabled && consent.IsEnabled && !manual.Begin(new Frame("arm 6 teach -32 5"),160),"teach requires explicit clearance");
            consent.IsChecked=true;
            Click(descend);
            Check(sent.Last()=="arm 6 teach -32 5" && manual.Moving,"bounded station descent");
            manual.Receive(new Frame("ARM id=6 state=done pos=-655"+sample.Replace("options=6","options=4")+"rel=-1332 a=NA b=NA"),190);
            Check(!descend.IsEnabled && !manual.Moving && consent.IsChecked==false,"one-shot consent");
            Console.WriteLine("PASS WPF X mode and single-step station teaching");
        }

        private static void TestRaceUi(Desk d, LinkTests.Fake fake)
        {
            const string code="156+123+516+231";
            var profile = new RaceProfile();
            d.ShowPage(10);
            var page = (CalibrationPage)d.Pages[10];
            var group = Child<ComboBox>(page.View,b=>b.Items.Contains("转盘与车槽"));
            group.SelectedIndex=Array.IndexOf(profile.Groups,"三轴软限位");
            var mode=Child<ComboBox>(page.View,b=>(string)b.Tag=="drive_x[4]");
            Check(mode.SelectedIndex==0 && mode.Items.Contains("X"),"5-axis firmware selector");
            mode.SelectedIndex=1;
            mode.SelectedIndex=0;
            group.SelectedIndex = 3;
            var pose = Child<ComboBox>(page.View,b=>b.Items.Contains("加工 1"));
            pose.SelectedIndex = 6;
            Check(group.Text == "粗加工工位","selected point changes displayed group");
            Click(Child<Button>(page.View,b=>(string)b.Content=="临时应用整表"));
            WaitUntil(d,()=>fake.Writes.Contains("cfg begin\r\n"));
            Check(!d.Send("manual f 20") && !d.Send("cfg set zone 2"),"sync blocks other commands");
            string header=" count="+profile.Fields.Count+" hash="+profile.Hash+" applied=1\r\n";
            fake.Input.Enqueue("PARAM state=begin"+header);
            foreach (var f in profile.Fields) {
                string cmd="cfg set "+f.Key+" "+f.Value+"\r\n";
                WaitUntil(d,()=>fake.Writes.Contains(cmd));
                fake.Input.Enqueue("PARAM state=set key="+f.Key+" value="+f.Value+"\r\n");
            }
            WaitUntil(d,()=>fake.Writes.Contains("cfg apply "+profile.Hash+"\r\n"));
            fake.Input.Enqueue("PARAM state=applied"+header);
            WaitUntil(d,()=>HasReadout(page.View,"主控已应用 "+profile.Fields.Count+
                " 项参数，校验值 "+profile.Hash+"。本次仅写 RAM，断电保留请点“保存到主控（断电保留）”。"));
            d.ShowPage(11);
            var test=Child<Button>(d.Pages[11].View,b=>(string)b.Content=="写屏并读回");
            Click(test);
            WaitUntil(d,()=>fake.Writes.Contains("screen test "+code+" 12 12\r\n"));
            Check(!test.IsEnabled,"one screen request");
            fake.Input.Enqueue("SCREEN state=writing port=4 baud=115200\r\nSCREEN state=verified fields=6\r\n");
            WaitUntil(d,()=>test.IsEnabled && HasReadout(d.Pages[11].View,"6 个文本控件均已读回。请实测字高和遮挡。"));
            d.ShowPage(9);
            ((RacePage)d.Pages[9]).SelectTask(1);
            Click(Child<Button>(d.Pages[9].View,b=>(string)b.Content=="只读观察 15 s"));
            WaitUntil(d,()=>fake.Writes.Contains("sight 1 src "+code+" "+profile.Hash+"\r\n"));
            string sample = "RACE mode=look state=running stage=raw batch=1 item=1 action=aim color=1 "+
                "from=raw1 to=tray1 pick=0 put=0 ms=1250 code="+code+" error=- x=2250 y=2250 posts=0\r\n";
            fake.Input.Enqueue(sample+
                "SIGHT action=aim place=raw1 want=1 got=1 slot=1 dx=-8 dy=5 frame=82 age=45 confidence=93 stable=1 good=0 need=3 reason=offset\r\n");
            WaitUntil(d,()=>Child<TextBlock>(d.Pages[9].View,t=>t.Text.Contains("偏差 (-8, 5) px"))!=null);
            if (capture) {
                // 模拟串口测试没有打开窗口，先在内存中安排布局再截图。
                var root = (FrameworkElement)d.Window.Content;
                root.Measure(new Size(1200,760));
                root.Arrange(new Rect(0,0,1200,760));
                Render(d,"sight");
            }
            fake.Input.Enqueue(sample.Replace("state=running","state=done"));
            WaitUntil(d,()=>Child<Button>(d.Pages[9].View,b=>(string)b.Content=="整场准备").IsEnabled);
            ((RacePage)d.Pages[9]).ChooseJob(RacePage.Job.Empty);
            var chassis = Child<Button>(d.Pages[9].View,b=>(string)b.Content=="空场底盘准备");
            var go = Child<Button>(d.Pages[9].View,b=>(string)b.Content=="上位机启动");
            Check(chassis.IsEnabled,"real chassis test entry");
            Check(!d.Send("race chassis "+profile.Hash),"reject legacy preparation");
            Check(!go.IsEnabled && !d.Send("race go "+profile.Hash+" 2"),"no unarmed start");
            fake.Input.Enqueue("RACE mode=chassis state=armed stage=check ready=1 pi=0 imu=1 release=1 screen=off error=- zone=2 boot=0\r\n");
            WaitUntil(d,()=>!chassis.IsEnabled && !go.IsEnabled && HasReadout(d.Pages[9].View,"本轮 2 区    请更新主控固件，当前版本不支持上位机启动"));
            string armed="RACE mode=chassis state=armed stage=check ready=1 pi=0 imu=1 screen=off error=- zone=1 hash="+profile.Hash+" ticket=17\r\n";
            fake.Input.Enqueue(armed);
            WaitUntil(d,()=>!go.IsEnabled && HasReadout(d.Pages[9].View,"本轮 1 区    请更新主控固件，当前版本不支持左侧对站"));
            armed=armed.Replace("ticket=17","face=left ticket=17");
            fake.Input.Enqueue(armed);
            WaitUntil(d,()=>!go.IsEnabled && HasReadout(d.Pages[9].View,"本轮 1 区    请更新主控固件，当前版本不支持切换控制方式"));
            armed=armed.Replace("ticket=17","setup=pose-60-30-3-0 ticket=17");
            fake.Input.Enqueue(armed.Replace("ready=1","ready=0").Replace("imu=1","imu=0"));
            WaitUntil(d,()=>!go.IsEnabled && HasReadout(d.Pages[9].View,"本轮 1 区    等待 IMU 在线"));
            fake.Input.Enqueue(armed);
            WaitUntil(d,()=>go.IsEnabled && HasReadout(d.Pages[9].View,"本轮 1 区    IMU 在线，清空车道后点“上位机启动”"));
            Check(!fake.Writes.Any(x=>x.StartsWith("race go ")),"prepare cannot launch");
            Click(go);
            Check(!go.IsEnabled,"no repeated launch");
            WaitUntil(d,()=>fake.Writes.Contains("race go "+profile.Hash+" 17\r\n"));
            fake.Input.Enqueue("RACE mode=chassis state=running stage=go_qr x=2250 y=2250\r\n");
            WaitUntil(d,()=>fake.Writes.Contains("race beat 17\r\n"));
            fake.Input.Enqueue("RACE mode=chassis state=done stage=finish batch=2 pick=0 put=0 ms=62000 error=- x=2250 y=150\r\n");
            WaitUntil(d,()=>chassis.IsEnabled && HasReadout(d.Pages[9].View,"最近完成路径点  (2250, 150) mm"));
            fake.Input.Enqueue(armed.Replace("ticket=17","ticket=18"));
            WaitUntil(d,()=>go.IsEnabled);
            Click(go);
            WaitUntil(d,()=>fake.Writes.Contains("race go "+profile.Hash+" 18\r\n"));
            int stopCount=fake.Writes.Count(x=>x=="stop\r\n");
            d.ShowPage(11);
            WaitUntil(d,()=>fake.Writes.Count(x=>x=="stop\r\n")>stopCount);
            fake.Input.Enqueue("RACE mode=chassis state=fault stage=go_qr error=canceled\r\n");
            d.ShowPage(9);
            WaitUntil(d,()=>chassis.IsEnabled && !go.IsEnabled);
            System.Console.WriteLine("PASS WPF chassis host start, old firmware guard, heartbeat and page exit");
            Render(d,"segment");
            Check(!d.Send("race segment "+profile.Hash+" 1 3 60 0 0 0"),"reject raw segment");
            var requests=new List<string>();
            profile.BenchHash=profile.Hash;
            var routePage=new RacePage(s=>{requests.Add(s);return true;},()=>true,profile,s=>{},()=>100L);
            routePage.ChooseJob(RacePage.Job.Segment);
            var prepareLeg=Child<Button>(routePage.View,b=>(string)b.Content=="分段准备");
            var launchLeg=Child<Button>(routePage.View,b=>(string)b.Content=="上位机启动");
            var segmentMode=Child<ComboBox>(routePage.View,b=>(string)b.Tag=="segmentMode");
            Check(segmentMode.SelectedIndex==PositionModes.Kalman && !segmentMode.Items.Contains("融合定位"),"Kalman segment default");
            Click(prepareLeg);
            Check(requests.Single()=="race segment "+profile.Hash+" 1 3 60 3 0 0 pose 30","Kalman segment without IMU XY mount");
            routePage.Receive(new Frame(armed.Trim().Replace("pose-60-30-3-0","pose-60-30-2-0")+" leg=1-3-60-2-0-0"),100);
            Check(!launchLeg.IsEnabled,"old fused firmware cannot launch the Kalman selection");
            routePage.Receive(new Frame(armed.Trim()+" leg=1-3-60-3-0-0"),100);
            Check(launchLeg.IsEnabled,"matched Kalman segment arms");
            routePage.Receive(new Frame("RACE mode=chassis state=done stage=finish ctl=pose src=3 px=2125 py=1200 gx=2125 gy=1200"),100);
            Check(Child<TextBlock>(routePage.View,b=>b.Text.Contains("坐标闭环 · 航向卡尔曼"))!=null,"Kalman control readout");
            requests.Clear();
            var surveyPage=new RacePage(s=>{requests.Add(s);return true;},()=>true,profile,s=>{},()=>100L);
            surveyPage.ChooseJob(RacePage.Job.Survey);
            var stow=Child<Button>(surveyPage.View,b=>(string)b.Content=="③ 核图后收回");
            Click(Child<Button>(surveyPage.View,b=>(string)b.Content=="② 扫柱并预检全程"));
            Check(requests.Single()=="race survey "+profile.Hash+" pc 60 3 0 pose 30","survey preflight only");
            surveyPage.Receive(new Frame(armed.Trim().Replace("ready=1","ready=0")+" survey=review posts=1 maprun=40"),100);
            string map="FIELD mode=chassis state=idle run=39 t=99 zone=1 x=2250 y=2250 yaw_md=0 imu=0 n=1 p=4B04B0";
            surveyPage.Receive(new Frame(map),100);
            surveyPage.EnableControls();
            Check(!stow.IsEnabled,"old map blocked");
            surveyPage.ChooseJob(RacePage.Job.Empty);
            Check(surveyPage.NavigationTitle=="带柱巡航与地图","cannot change mode while checking survey");
            surveyPage.Receive(new Frame(map.Replace("run=39","run=40")),100);
            surveyPage.EnableControls();
            Check(stow.IsEnabled && !Child<Button>(surveyPage.View,b=>(string)b.Content=="上位机启动").IsEnabled,"same map only permits stow");
            requests.Clear();
            segmentMode.SelectedIndex=PositionModes.Inertial;
            Click(prepareLeg);
            Check(requests.Count==0,"require IMU mounting");
            Child<ComboBox>(routePage.View,b=>(string)b.Tag=="segmentMount").SelectedIndex=1;
            Click(prepareLeg);
            Check(requests.Single()=="race segment "+profile.Hash+" 1 3 60 1 1 0 pose 30","segment preparation");
            armed=armed.Replace("pose-60-30-3-0","pose-60-30-1-1");
            routePage.Receive(new Frame(armed.Trim().Replace("pose-60","line-60")+" leg=1-3-60-1-1-0"),100);
            Check(!launchLeg.IsEnabled,"reject wrong controller");
            routePage.Receive(new Frame(armed.Trim()+" leg=1-3-60-2-1-0"),100);
            Check(!launchLeg.IsEnabled,"reject stale route");
            routePage.Receive(new Frame(armed.Trim()+" leg=1-3-60-1-1-0"),100);
            Check(launchLeg.IsEnabled,"match segment");
            Click(launchLeg);
            Check(requests.Count==2 && requests.Last()=="race go "+profile.Hash+" 17","segment launch");
            routePage.Receive(new Frame("MOVE done dir=b goal=125 delta=127 err=-2 loc=imu cross=0 wheel=126"),101);
            Check(HasReadout(routePage.View,"最近一段  后退   纯 IMU   目标 125 mm   估计 127 mm   超出 2 mm   上限 "+profile["arrival_mm"].Value+" mm   横偏 0 mm   轮算 126 mm"),"segment results");
            routePage.Receive(new Frame("RACE mode=chassis state=running stage=go_qr x=2125 y=2250 ex=2130 ey=1700 ix=2134 iy=1712"),102);
            Check(HasReadout(routePage.View,"估算位置    编码器 X 2130 mm    Y 1700 mm\nIMU    X 2134 mm    Y 1712 mm"),"live sensor coordinates");
            Check(HasReadout(routePage.View,"最近完成路径点  (2125, 2250) mm"),"planned waypoint retained");
            routePage.Receive(new Frame("RACE mode=chassis state=running stage=go_qr ex=2130 ey=1670 ixy=gap"),103);
            Check(HasReadout(routePage.View,"估算位置    编码器 X 2130 mm    Y 1670 mm\nIMU    采样中断或校验错误"),"no stale IMU position");
            routePage.Receive(new Frame("RACE mode=chassis state=running stage=go_process action=turn x=1200 y=1200 head10=850 aimdeg=180"),104);
            Check(HasReadout(routePage.View,"最近完成路径点  (1200, 1200) mm    车头 "+85.0.ToString("0.0")+"°  转向中，目标 180°    目标车左 ↓ −Y"),"turn readout");
            Child<ComboBox>(routePage.View,b=>(string)b.Tag=="segmentFrom").SelectedIndex=4;
            Child<ComboBox>(routePage.View,b=>(string)b.Tag=="segmentTo").SelectedIndex=5;
            Check(routePage.SegmentLabel().Contains("车头← −X") && routePage.SegmentLabel().Contains("车头↑ +Y"),"dock orientation prompt");
            routePage.Receive(new Frame("RACE mode=chassis state=done stage=finish ex=2140 ey=1197 ctl=pose src=1 px=2122 py=1201 gx=2125 gy=1200"),105);
            Check(Child<TextBlock>(routePage.View,b=>b.Text.Contains("误差 ΔX 3 / ΔY -1 mm"))!=null,"field pose residual");
            Child<ComboBox>(routePage.View,b=>(string)b.Tag=="chassisControl").SelectedIndex=1;
            Child<TextBox>(routePage.View,b=>(string)b.Tag=="turnRpm").Text="45";
            routePage.ChooseJob(RacePage.Job.Empty);
            Click(Child<Button>(routePage.View,b=>(string)b.Content=="空场底盘准备"));
            Check(requests.Last()=="race chassis "+profile.Hash+" pc 60 1 1 line 45","full route control selection");
            profile.BoardHash=profile.Hash;
            routePage.Receive(new Frame("RACE mode=trial state=armed ready=1 hash="+profile.Hash+" ticket=24"),107);
            Check(!launchLeg.IsEnabled,"single ticket cannot start from empty course");
            routePage.Receive(new Frame("RACE mode=trial state=done"),107);
            routePage.ChooseJob(RacePage.Job.Single);
            routePage.Receive(new Frame("RACE mode=trial state=armed stage=check ready=1 pi=1 imu=1 screen=ok zone=1 hash="+profile.Hash+" ticket=25"),108);
            Check(launchLeg.IsEnabled,"Q/R single starts from host");
            Click(launchLeg);
            Check(requests.Last()=="race go "+profile.Hash+" 25","Q/R single host go");
            routePage.Receive(new Frame("RACE mode=trial state=running stage=put_process x=1200 y=350"),109);
            routePage.Tick(350);
            Check(requests.Contains("race beat 25"),"Q/R single host beat");
            routePage.Stop();
            System.Console.WriteLine("PASS WPF segment mode, IMU mount, ticket, motion and arrival feedback");
            Click(Child<Button>(d.Pages[9].View,b=>(string)b.Content=="整场准备"));
            Check(!d.Send("race ready "+profile.Hash) && !d.Send("race trial 22 "+code+" "+profile.Hash),
                  "terminal obeys the same calibration checklist");
            Check(!fake.Writes.Any(x=>x.StartsWith("race ready") || x.StartsWith("race trial")),
                  "unmeasured profile blocked");
            ActionButton(d,"板端模拟");
            WaitUntil(d,()=>fake.Writes.Contains("race dry "+code+" 1\r\n"));
            d.ShowPage(11);
            fake.Input.Enqueue("RACE mode=dry state=running stage=qr code="+code+" pick=0 put=0\r\n");
            WaitUntil(d,()=>!test.IsEnabled);
            fake.Input.Enqueue("RACE mode=dry state=done stage=finish code="+code+" pick=12 put=12\r\n");
            WaitUntil(d,()=>test.IsEnabled);
            fake.Input.Enqueue("FAULT state=saved seq=3 code=E18 error=cross_track stage=go_process action=drive batch=1 item=0 pick=3 put=0 ms=24000 x=1200 y=2100 tol=2\r\n");
            WaitUntil(d,()=>Child<TextBlock>(d.Pages[9].View,t=>t.Text.Contains("E18"))!=null);
            fake.Input.Enqueue("BOOT GONGXUN v3.0\r\n");
            WaitUntil(d,()=>!test.IsEnabled);
            System.Console.WriteLine("PASS WPF mock serial: profile, screen, rehearsal, interlocks and reboot");
        }

        private static void TestProcessDropUi(Desk d)
        {
            var profile=new RaceProfile();
            profile["axis[0].max"].Value=6400;
            profile["axis[1].min"].Value=-12000;
            profile["pose[1].rotate"].Value=50;
            profile["pose[1].lift"].Value=-1000;
            profile["pose[1].reach"].Value=3662;
            profile["pose[5].rotate"].Value=5014;
            profile["pose[5].lift"].Value=-11300;
            profile["pose[5].reach"].Value=1140;
            profile["tray_depth"].Value=1200;
            profile.BenchHash=profile.Hash;
            var requests=new List<string>();
            var page=new ProcessDropPage(s=>{requests.Add(s);return true;},()=>true,profile);
            var begin=Child<Button>(page.View,b=>(string)b.Content=="核对起始姿态");
            var view=Child<Button>(page.View,b=>(string)b.Content=="1 空爪到环上方");
            var align=Child<Button>(page.View,b=>(string)b.Content=="2 看环纠偏");
            var continueAll=Child<Button>(page.View,b=>(string)b.Content=="连续执行剩余步骤");
            var confirmAll=Child<CheckBox>(page.View,b=>((string)b.Content).Contains("可连续执行"));
            Check(!begin.IsEnabled && !view.IsEnabled && !continueAll.IsEnabled,"before fold confirmation");
            Child<CheckBox>(page.View,b=>((string)b.Content).Contains("车已停稳")).IsChecked=true;
            var trayHeight=Child<TextBox>(page.View,b=>(string)b.Tag=="dropPose01");
            trayHeight.Text="-11300";
            Click(begin);
            Check(requests.Count==0 && Child<TextBlock>(page.View,
                block=>block.Text.Contains("超过下降极限 10100 脉冲"))!=null,"temporary target cannot lower tray protection");
            trayHeight.Text="-1000";
            Child<TextBox>(page.View,b=>(string)b.Tag=="dropRpm5").Text="90";
            Child<TextBox>(page.View,b=>(string)b.Tag=="dropRpm7").Text="25";
            Click(begin);
            Check(requests.Single()=="drop begin "+profile.Hash+" 1 2 1 90 10 25 50 -1000 3662 5014 -11300 1140",
                "slot 1 to ring 2, independent axis speeds and both calibrated poses");
            page.Receive(new Frame("DROP state=working id=91 step=0 next=0 phase=wheels"),10);
            page.Receive(new Frame("DROP state=ready id=91 step=0 next=1"),30);
            Check(view.IsEnabled && !align.IsEnabled,"only next stage enabled");
            Click(view);
            Check(requests.Last()=="drop step 91 1","single explicit step");
            page.Receive(new Frame("DROP state=ready id=91 step=0 next=1"),32);
            Check(!view.IsEnabled && !align.IsEnabled,"stale ready cannot advance");
            page.Receive(new Frame("DROP state=ready id=91 step=1 next=2 mask=7 t5=5014 p5=5013 t6=0 p6=0 t7=1140 p7=1140"),40);
            Check(align.IsEnabled && !view.IsEnabled,"waiting for align click");
            Check(Child<TextBlock>(page.View,b=>b.Text.Contains("5轴 5014 / 5013"))!=null,"target and encoder feedback");
            page.Tick(50);
            Check(requests.Contains("drop beat 91") && !requests.Contains("drop step 91 2"),"heartbeat cannot advance");
            Check(!continueAll.IsEnabled,"explicit confirmation required");
            confirmAll.IsChecked=true;
            Click(continueAll);
            Check(!align.IsEnabled && requests.Last()=="drop step 91 2","single auto start request");
            page.Receive(new Frame("DROP state=ready id=91 step=1 next=2"),55);
            page.Tick(60);
            Check(!requests.Contains("drop step 91 3"),"auto waits for matched ready");
            page.Receive(new Frame("DROP state=ready id=91 step=2 next=3"),65);
            page.Tick(70);
            Check(requests.Last()=="drop step 91 3","explicitly confirmed auto continues after readiness");
            page.Stop();
            page.Receive(new Frame("DROP state=ready id=91 step=3 next=4"),75);
            page.Tick(80);
            Check(requests.Last()=="drop stop" && !align.IsEnabled,"explicit stop");
            page.SelectMethod(2);
            page.Tick(100);
            requests.Clear();
            Click(Child<Button>(page.View,b=>(string)b.Content=="只看目标 15 s"));
            Check(requests.Single().StartsWith("sight 1 src ") && !begin.IsEnabled,"source observation only");
            foreach (int i in new[]{1,2,2})
                page.Receive(new Frame("SIGHT place=raw1 frame="+i+" good=3 need=3 reason=ok"),100+50*i);
            Check(Child<TextBlock>(page.View,b=>b.Text.Contains("最长 50 ms"))!=null,"stable source window");
            page.Receive(new Frame("RACE mode=look state=done"),260);
            Check(!page.Active && requests.Count==1,"no movement after observing");
            Child<CheckBox>(page.View,b=>((string)b.Content).Contains("车已停稳")).IsChecked=true;
            Click(begin);
            Check(requests.Last().StartsWith("drop pick "+profile.Hash+" 1 1 1 "), "raw pick from central point");
            page.Stop();
            d.ShowPage(14);
            Check(!d.Send("drop step 91 2"),"block raw movement entry");
            Click(Child<Button>(d.Pages[14].View,b=>(string)b.Content=="载入标定值"));
            Render(d,"process-drop");
            System.Console.WriteLine("PASS WPF process drop: calibrated points, explicit sequence, feedback and stop");
        }

        private static void TestPiUi(Desk d, LinkTests.Fake fake)
        {
            d.ShowPage(12);
            var page = (PiPage)d.Pages[12];
            int before = fake.Writes.Count;
            ActionButton(d,"一键自检");
            WaitUntil(d,()=>fake.Writes.Count > before);
            Check(fake.Writes.Last() == "status\r\n", "query board version first");
            fake.Input.Enqueue("GONGXUN v3.0 BENCH tick_ms=12244\r\n");
            WaitUntil(d,()=>fake.Writes.Last().StartsWith("pidiag "));
            string request = fake.Writes.Last().Trim(), id = new Frame(request).Word(1);
            Check(request == "pidiag "+id+" all_process 1 1", "one-click defaults");
            Action<string> reply = s => fake.Input.Enqueue("PITEST id="+id+" item="+s+"\r\n");
            reply("link state=wait baud=115200");
            reply("link state=ok ms=7");
            reply("map state=wait");
            reply("map state=ok zone=1 count=2");
            reply("qr state=wait");
            reply("qr state=ok code=156+123+516+231");
            reply("ring state=wait");
            reply("ring state=ok place=process slot=1 frame=103 age=31 conf=98 dx=-13 dy=4 hits=3");
            reply("run state=done");
            WaitUntil(d,()=>!page.Active);
            Check(HasReadout(page.View,"GONGXUN v3.0 BENCH"), "Pi check shows the board version");
            Check(HasReadout(page.View,"156+123+516+231") &&
                  Child<TextBlock>(page.View,b=>b.Text.Contains("2 根障碍柱")) != null &&
                  Child<TextBlock>(page.View,b=>b.Text.Contains("(-13, 4) px")) != null,
                  "all Pi results on separate rows");
            Check(fake.Writes.Count == before + 2, "no unsolicited actions in Pi check");
            if (capture) {
                d.Window.ShowInTaskbar = d.Window.ShowActivated = false;
                d.Window.WindowStartupLocation = WindowStartupLocation.Manual;
                d.Window.Left = d.Window.Top = -30000;
                d.Window.Show();
                Render(d,"pi-mock");
            }
            System.Console.WriteLine("PASS DAP -> v3.0 -> Pi check mock link, radar, task code and ring UI");
        }

        private static void TestFpUi(Desk d, LinkTests.Fake fake)
        {
            d.ShowPage(8);
            var page=(FpPage)d.Pages[8];
            var finish=Child<Button>(page.View,b=>(string)b.Content=="确认到站并收雷达");
            Check(Child<TextBox>(page.View,t=>t.Text!="")==null,"FP has no assumed starting pose");
            Check(!d.Send("fp ready 400 500 9000 1") && !d.Send("fp finish") && !d.Send("fp listen more"),
                "terminal bypassed FP guard");
            ActionButton(d,"查询状态");
            WaitUntil(d,()=>fake.Writes.Last()=="fp status\r\n");
            fake.Input.Enqueue(FpTests.Listen.Replace("state=listen","state=idle")+"\r\n");
            WaitUntil(d,()=>HasReadout(page.View,"空闲"));
            ActionButton(d,"只读监听 60 s");
            WaitUntil(d,()=>fake.Writes.Last()=="fp listen\r\n");
            fake.Input.Enqueue(FpTests.Listen+"\r\n");
            WaitUntil(d,()=>HasReadout(page.View,"只读监听"));
            Check(HasReadout(page.View,"定位无效") && !finish.IsEnabled && !d.Send("fp listen"),
                "listening must not permit motion");
            Render(d,"fp-listen");
            int before=fake.Writes.Count;
            d.ShowPage(0); d.Tick(); d.ShowPage(8); d.Tick();
            Check(fake.Writes.Count==before,"switching pages must not stop FP or start motion");
            ActionButton(d,"停止 FP");
            WaitUntil(d,()=>fake.Writes.Last()=="fp stop\r\n");
            fake.Input.Enqueue(FpTests.Listen.Replace("state=listen","state=idle")+"\r\n");
            WaitUntil(d,()=>HasReadout(page.View,"空闲"));
            d.Accept(DateTime.Now,"RX","ERR FP reason=unmeasured");
            Check(Child<TextBlock>(page.View,b=>b.Text.Contains("请确认全部实测项"))!=null,"reason hint");
            fake.Input.Enqueue(FpTests.Running+"\r\n");
            WaitUntil(d,()=>HasReadout(page.View,"执行模式"));
            Check(!finish.IsEnabled && !d.Send("fp finish") && HasReadout(page.View,"3 / 1"),"mid-race lock");
            Render(d,"fp-run");
            d.Accept(DateTime.Now,"RX",FpTests.Terminal);
            Check(finish.IsEnabled,"fresh return stop");
            d.Accept(DateTime.Now.AddSeconds(-2),"RX",FpTests.Terminal);
            Check(!finish.IsEnabled && HasReadout(page.View,"回报过期"),"queued stale packet");
            d.Accept(DateTime.Now,"RX",FpTests.Terminal);
            Check(fake.Writes.Count==before+1,"never auto-finish");
            var profile=new RaceProfile();
            profile.BoardHash=profile.Hash;
            var board=new BoardProfile();
            var writes=new List<string>();
            FpPage remote=null;
            long now=1000;
            remote=new FpPage(line=>{
                var f=new Frame(line);
                Check(remote.Problem(f)==null,"FP remote command guard");
                writes.Add(line);
                remote.Sent(f);
                return true;
            },()=>true,()=>now,profile,board);
            var go=Child<Button>(remote.View,b=>(string)b.Content=="上位机启动");
            string wait=FpTests.Listen.Replace("state=listen","state=wait").Replace("permit=1","permit=0");
            remote.Receive(new Frame(wait),now);
            Check(!go.IsEnabled,"old FP status has no host ticket");
            remote.Receive(new Frame(wait+" ready=1 hash="+profile.Hash+" ticket=91"),now);
            Check(go.IsEnabled,"FP waits for host go when ready");
            Click(go);
            Check(writes.Single()=="fp go "+profile.Hash+" 91","FP uses current ticket");
            remote.Tick(now+=150);
            Check(writes.Last()=="fp beat "+profile.Hash+" 91","FP renews host lease");
            remote.LeaveRun();
            Check(writes.Last()=="fp stop","FP requests stop on page exit");
            System.Console.WriteLine("PASS FP WPF mock: listen, waypoint, arm, page switch, stop, stale and terminal guard");
        }

        private static void TestServoTuning()
        {
            var p = new RaceProfile();
            p.BenchHash = p.Hash;
            p.RememberSockets();
            long now = 0;
            int confirms = 0;
            ServoPage s = null;
            s = new ServoPage(line => {
                var f = new Frame(line);
                Check(p.CanSendServo(f), "pulse envelope");
                if (!s.CanRepeat(int.Parse(f.Word(2)), int.Parse(f.Word(3)))) {
                    confirms++;
                    s.ConfirmFine();
                }
                return true;
            },p,()=>now);
            Func<string,Button> button = title => Child<Button>(s.View,b=>(string)b.Content==title);
            Child<CheckBox>(s.View,c=>true).IsChecked = true;
            var test = button("单路测试 1 s");
            var save = button("记录已测试值");
            var socket = Child<ComboBox>(s.View,c=>c.Items.Count==4);
            var target = Child<ComboBox>(s.View,c=>c.Items.Count==7);
            int[] expectedPorts = { 2, 2, 3, 3, 3, 1, 1 };
            for (int i = 0; i < expectedPorts.Length; ++i) {
                target.SelectedIndex = i;
                Check(socket.SelectedIndex+1 == expectedPorts[i], "servo role selects the real socket");
            }
            target.SelectedIndex = 0;
            Check(confirms == 0, "selecting an endpoint must not produce PWM");
            Click(test);
            s.Receive(new Frame("PARAM state=pulse port=2 us=1200"),now);
            now = 990;
            s.Tick(now);
            Check(!test.IsEnabled && !save.IsEnabled && confirms==1, "one second test");
            now = 1050;
            s.Tick(now);
            Click(button("+10"));
            Click(test);
            Check(confirms==1,"nearby step after explicit confirmation");
            s.Receive(new Frame("PARAM state=pulse port=2 us=1210"),now);
            now = 2200;
            s.Tick(now);
            Click(button("+50"));
            Click(button("+10"));
            Click(test);
            Check(confirms==2,"large step requires approval");
            s.Receive(new Frame("PARAM state=pulse port=2 us=1270"),now);
            now += 46000;
            s.Tick(now);
            Click(test);
            Check(confirms==3,"expired session");
            s.Receive(new Frame("PARAM state=pulse port=2 us=1270"),now);
            now += 1010;
            s.Tick(now);
            Click(save);
            Check(p["open_us"].Value==1270 && p.CanPulse(0),"capture and retain envelope");
            Click(test);
            now += 2300;
            s.Tick(now);
            Check(test.IsEnabled && !save.IsEnabled,"ack timeout");
            s.Receive(new Frame("PARAM state=pulse port=2 us=1270"),now);
            s.Tick(now+1200);
            Check(!save.IsEnabled,"late reply cannot be saved");
            socket.SelectedIndex=0;
            Click(test);
            Check(confirms==4,"foreign socket refused");
            System.Console.WriteLine("PASS servo timed capture, incremental tuning, timeout and socket checks");
        }

        private static void TestSerialUi()
        {
            var fake=new LinkTests.Fake();
            fake.Input.Enqueue("GONGXUN v3.0 BENCH tick_ms=1314 clock=PLL sys=168000000 reset_csr=0C000000\r\nAL");
            fake.Input.Enqueue("IVE 1421\r\n");
            string portName=null;
            int rate=0;
            var d=new Desk(()=>new[]{"COM42"},()=>new SerialLink((name,baud)=>{
                portName=name; rate=baud; return fake;
            }));
            Click(d.Find<Button>("Connect"));
            WaitUntil(d,()=>d.Connected && Has(d,"ALIVE 1421"));
            Check(portName=="COM42" && rate==115200 && fake.Writes.Count==0,"open defaults, no unsolicited write");
            Check(!d.Find<Button>("Demo").IsEnabled,"demo blocked while connected");
            d.ShowPage(0);
            ActionButton(d,"连通测试");
            WaitUntil(d,()=>fake.Writes.Count>0 && Has(d,"ping"));
            Check(fake.Writes.Single()=="ping\r\n","UI to serial write");
            d.ShowPage(15);
            Click(Child<Button>(d.Pages[15].View,b=>(string)b.Content=="取料单件"));
            Check(fake.Writes.Count==1,"selecting a task never starts motion");
            d.ShowPage(15);

            d.ShowPage(3);
            var stepper=(StepperPage)d.Pages[3];
            var scan=Child<Button>(stepper.View,b=>(string)b.Content=="七轴只读巡检");
            Click(scan);
            Check(stepper.Scanning && !d.Send("jog 1 + 32"),"scan excludes jog");
            for (int id=1; id<=7; ++id) {
                string prefix = "zdt " + id + " ";
                WaitUntil(d,()=>fake.Writes.Contains(prefix+"opt\r\n"));
                fake.Input.Enqueue("ZDT id="+id+" cmd=1A raw=6 fw=Emm closed=1 scale=0 step_md=1800\r\n");
                WaitUntil(d,()=>fake.Writes.Contains(prefix+"cfg\r\n"));
                fake.Input.Enqueue("CFG id="+id+" microsteps=16 response=1\r\n");
                WaitUntil(d,()=>fake.Writes.Contains(prefix+"both\r\n"));
                fake.Input.Enqueue("ZDT id="+id+" cmd=3C raw=771\r\n");
                WaitUntil(d,()=>fake.Writes.Contains(prefix+"hb\r\n"));
                fake.Input.Enqueue("ZDT id="+id+" cmd=16 raw=100\r\n");
            }
            WaitUntil(d,()=>!stepper.Scanning && HasReadout(stepper.View,"符合预期"));
            Check(fake.Writes.Count(s=>s.StartsWith("zdt "))==28,"all 7 x 4 motor readings");
            Click(scan);
            Click(scan);
            Check(!stepper.Scanning,"cancel scan");
            Click(Child<Button>(d.Pages[3].View,b=>(string)b.Content=="扫描四轮"));
            WaitUntil(d,()=>fake.Writes.Contains("wheels\r\n"));
            Click(Child<Button>(d.Pages[3].View,b=>(string)b.Content=="本轮正向点动"));
            Check(!fake.Writes.Any(s=>s.StartsWith("jog ")), "jog needs explicit check");
            var raised=Child<CheckBox>(d.Pages[3].View,b=>((string)b.Content).Contains("四轮已架空"));
            Check(!d.Send("spin 1 + 1 30") && !d.Send("  spin 2 - 2 60"),"terminal cannot bypass wheel hold");
            raised.IsChecked=true;
            Click(Child<Button>(d.Pages[3].View,b=>(string)b.Content=="本轮正向点动"));
            WaitUntil(d,()=>fake.Writes.Contains("jog 1 + 32\r\n"));
            Check(raised.IsChecked!=true, "rearm each wheel");
            fake.Input.Enqueue("JOG queued; not arrival\r\nSTOP frames sent; verify wheel speed\r\n");
            WaitUntil(d,()=>Has(d,"JOG queued; not arrival"));
            Click(Child<Button>(d.Pages[3].View,b=>(string)b.Content=="顶部朝前"));
            Check(Child<ComboBox>(d.Pages[3].View,b=>b.Items.Contains("1 左前")).SelectedIndex==1, "wheel recorded");
            d.ShowPage(6);
            ActionButton(d,"应用轮向");
            WaitUntil(d,()=>fake.Writes.Contains("signs +-+-\r\n"));
            fake.Input.Enqueue("SIGNS FL FR RL RR +-+- RAM only\r\n");
            WaitUntil(d,()=>Has(d,"SIGNS FL FR RL RR +-+- RAM only"));
            Check(!fake.Writes.Any(s=>s.StartsWith("manual ")), "applying polarity must not move motors");
            Check(!d.Send("locmove l 500 60 imu 2") && !d.Send("locmanual f 60 kf 0"),"location tests require hold");
            fake.Input.Enqueue("WHEEL id=3 rpm=-24\r\nWHEEL id=4 pos=-123\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"转速 -24 RPM") &&
                            HasReadout(d.Pages[6].View,"位置 -123"));
            ActionButton(d,"开启 IMU");
            WaitUntil(d,()=>fake.Writes.Contains("imu on 115200\r\n") && fake.Writes.Contains("nav\r\n"));
            fake.Input.Enqueue("NAV turn ok=1 yaw=-165000 rate=510 goal=-160000 err=5000 out=7000 delta=25000\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"目标 -160°     已转 25°     误差 5°     旋转分量 7 RPM"));
            fake.Input.Enqueue("TURN done delta=29750 err=250\r\nSTOP frames sent; verify wheel speed\r\nNAV idle ok=1 yaw=0 rate=0\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"定角完成    已转 29.75°    到位误差 0.25°"));
            Click(Child<Button>(d.Pages[6].View,b=>(string)b.Content=="720"));
            Check(Child<TextBox>(d.Pages[6].View,b=>b.Text=="720")!=null, "720 degree preset");
            fake.Input.Enqueue("NAV turn ok=1 yaw=10000 rate=7000 goal=10000 err=360000 out=25000 delta=360000\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"累计目标 720°     已转 360°     误差 360°     旋转分量 25 RPM"));
            fake.Input.Enqueue("TURN done delta=720000 err=0\r\nSTOP frames sent; verify wheel speed\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"定角完成    已转 720°    到位误差 0°"));
            Click(Child<Button>(d.Pages[6].View,b=>(string)b.Content=="应用横移补偿"));
            WaitUntil(d,()=>fake.Writes.Contains("scale 100\r\n"));
            fake.Input.Enqueue("SCALE pct=100 next run\r\n");
            WaitUntil(d,()=>Has(d,"SCALE pct=100 next run"));
            fake.Input.Enqueue("NAV move ok=1 yaw=0 rate=0 goal=1000 err=350 out=0 delta=650\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"目标 1000 mm     已走 650 mm     剩余 350 mm     旋转分量 0 RPM"));
            fake.Input.Enqueue("MOVE done goal=1000 delta=998 err=2\r\nSTOP frames sent; verify wheel speed\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"定距完成    目标 1000 mm    已走 998 mm    到位误差 2 mm"));
            var sample = "MOVE done goal=500 delta=501 err=-1 cross=-32 dir=l xy=ok ix=490 iy=29 rawx=480 rawy=31 peak=410";
            fake.Input.Enqueue(sample+"\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"轮算 (-32, 501) mm    模块轴实时积分 (480, 31)    停车修正后 (490, 29) mm    最大偏航 0.41°"));
            var mount=Child<ComboBox>(d.Pages[6].View,b=>b.Text=="方向待核对");
            mount.SelectedIndex=2;
            Check(HasReadout(d.Pages[6].View,"轮算 (-32, 501) mm    车体轴实时积分 (-31, 480)    停车修正后 (-29, 490) mm    最大偏航 0.41°"),"mount left");
            Check(InertialComparison.Summary(new Frame("MOVE done delta=498 cross=25 dir=r xy=gap"),1)==
                "轮算 (25, -498) mm    惯性未采纳 · 采样中断或校验错误","gap, right");
            Check(InertialComparison.Summary(new Frame("MOVE done delta=498 cross=-12 dir=b xy=ok"),1)==
                "轮算 (-498, -12) mm    惯性数据不完整","malformed, reverse");
            fake.Input.Enqueue("TRAVEL free dir=f rpm=30 peak=4000 delta=-3500\r\nTRAVEL lock dir=f rpm=30 peak=1250 delta=-750\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"前进 30 RPM    最近最大偏角    未保向 4°    保向 1.25°    本次保向末偏 -0.75°"));
            fake.Input.Enqueue("TRAVEL lock dir=l rpm=30 peak=2000 delta=500\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"左移 30 RPM    最近最大偏角    未保向 —    保向 2°    本次保向末偏 0.5°"));
            d.ShowPage(2);
            fake.Input.Enqueue("IMUSTAT ready=1 yaw_ms=20 gyro_ms=30 gyros=100 phase_md=175000\r\n");
            WaitUntil(d,()=>Has(d,"phase_md=175000"));
            ActionButton(d,"记为零点");
            fake.Input.Enqueue("IMUSTAT ready=1 yaw_ms=10 gyro_ms=20 gyros=110 phase_md=265000\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[2].View,"相对零点 +90.00°     俯视左转为正，右转为负。仅供上位机测量。"));
            Check(!fake.Writes.Any(s=>s.StartsWith("turn ") || s.StartsWith("manual ")), "measurement only");
            fake.Input.Enqueue("IMUSTAT ready=0 yaw_ms=151 gyro_ms=20 phase_md=265000\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[2].View,"点击记为零点，手动左转时相对角应增加。"));
            ActionButton(d,"静置测试 5 秒");
            WaitUntil(d,()=>fake.Writes.Contains("imu test\r\n"));
            fake.Input.Enqueue("PROBE done drift_md=60 span_md=120 peak_mdps=1050 angles=500 gyros=500 bad=0\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[2].View,"5 秒漂移 0.06°    峰峰值 0.12°    角速度峰值 1.05°/s    角度 / 角速度 100 / 100 Hz    校验错误 0"));
            TestArm(d,fake);
            TestRaceUi(d,fake);
            TestProcessDropUi(d);
            TestPiUi(d,fake);
            TestFpUi(d,fake);
            d.ShowPage(15);
            int beforeStop=fake.Writes.Count;
            Click(d.Find<Button>("StopAll"));
            WaitUntil(d,()=>fake.Writes.Skip(beforeStop).Contains("stop\r\n"));
            fake.Removed=true;
            WaitUntil(d,()=>!d.Connected && Has(d,"unplugged"));
            Check(!HasReadout(d.Pages[12].View,"156+123+516+231"),"clear Pi results on disconnect");
            Check(HasReadout(d.Pages[8].View,"未测试") && !HasReadout(d.Pages[8].View,"12 / 12"),"clear FP on disconnect");
            Check(!d.Find<Button>("Send").IsEnabled && d.Find<Button>("Demo").IsEnabled,"unplugged state");
            d.Window.Close();
        }

        private static void TestDockStep()
        {
            var dock=new DockStep();
            Check(!DockStep.Valid("l",9) && !DockStep.Valid("cw",4) &&
                  !DockStep.Valid("r",21) && !DockStep.Valid("f",31) &&
                  !DockStep.Valid("run",10),"dock step bounds");
            Action begin=delegate {
                dock.Offer(12,"r",15,123,100);
                dock.Receive(new Frame("DROP state=canceled id=12 step=2"),120);
                dock.Sent(new Frame("fold 123 5"),150);
            };
            Action finish=delegate {
                dock.Receive(new Frame("FOLD state=moving id=5"),200);
                dock.Receive(new Frame("FOLD state=done id=0"),210);
            };
            begin();
            dock.Receive(new Frame("FOLD state=done id=0"),170);
            Check(!dock.Ready,"no fold completion without moving");
            begin(); finish();
            Check(dock.Ready && dock.Amount==15 && dock.Direction=="r","confirm fold before dock");
            dock.Sent(new Frame("stop"),240);
            Check(!dock.Ready,"stop drops suggestion");
            begin(); finish(); dock.Check(123,15210);
            Check(!dock.Ready,"dock timeout");
            begin(); finish(); dock.Check(124,250);
            Check(!dock.Ready,"dock profile changed");
            dock.Offer(12,"r",15,123,100);
            dock.Receive(new Frame("DROP state=canceled id=11 step=2"),120);
            dock.Sent(new Frame("fold 123 5"),150); finish();
            Check(!dock.Ready,"ignore stale cancellation");
        }

        [STAThread]
        public static int Main(string[] args)
        {
            try
            {
                capture=args.Contains("snapshots");
                TestProtocol();
                TestDockStep();
                if (args.Contains("chassis")) {
                    var hardware = new Application {ShutdownMode=ShutdownMode.OnExplicitShutdown};
                    SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(hardware.Dispatcher));
                    TestWheelEncoder();
                    TestChassisPidXY();
                    FieldMapTests.Run();
                    hardware.Shutdown();
                    return 0;
                }
                CameraLabTests.Run();
                RadarLabTests.Run();
                TrialBookTests.Run();
                PiTests.Run();
                FpTests.Run();
                RaceTests.Run(Folder);
                LinkTests.Run();
                System.Console.WriteLine("PASS serial link, queue, parser and pulse guard");
                var app=new Application {ShutdownMode=ShutdownMode.OnExplicitShutdown};
                SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(app.Dispatcher));
                RoadTests.Run(Folder);
                TransferGuideTests.Run();
                TestServoTuning();
                TestWheelEncoder();
                TestChassisPidXY();
                FieldMapTests.Run();
                TestSurvey();
                TestSerialUi();
                System.Console.WriteLine("PASS mock COM42 -> SerialLink -> WPF open, split frame, command and unplug");
                var desk=new Desk();
                desk.Window.ShowInTaskbar=false;
                desk.Window.ShowActivated=false;
                desk.Window.WindowStartupLocation=WindowStartupLocation.Manual;
                desk.Window.Left=-30000;
                desk.Window.Top=-30000;
                desk.Window.Show();
                Exercise(desk);
                app.Shutdown();
                System.Console.WriteLine("PASS WPF demo, race pages, terminal, export, disconnect and limits");
                return 0;
            }
            catch(Exception e) { System.Console.Error.WriteLine(e); return 1; }
        }
    }
}
