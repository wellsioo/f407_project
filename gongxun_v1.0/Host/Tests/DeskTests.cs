using System;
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
            Check(Protocol.IsPulse("  pwm   1 1500") && !Protocol.IsPulse("pwm off"),"pulse guard");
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

        private static void Exercise(Desk d)
        {
            var log=d.Find<ListBox>("Log");
            var command=d.Find<TextBox>("Command");
            var demo=d.Find<Button>("Demo");
            Render(d,"start");
            Check(!d.Connected && !d.Send("ping"),"disconnected send");
            Click(demo);
            Check(d.Connected && Has(d,"GONGXUN v1.0 BENCH") && !d.Find<Button>("Connect").IsEnabled,"demo isolation");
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
            Check(Has(d,"imu on 9600"),"IMU default rate");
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
            d.ShowPage(3); Render(d,"small");
            d.ShowPage(7); Render(d,"arm-small");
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
        }

        private static void TestSerialUi()
        {
            var fake=new LinkTests.Fake();
            fake.Input.Enqueue("GONGXUN v1.0 BENCH tick_ms=1314 clock=PLL sys=168000000 keys=1\r\nAL");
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
            ActionButton(d,"连通测试");
            WaitUntil(d,()=>fake.Writes.Count>0 && Has(d,"ping"));
            Check(fake.Writes.Single()=="ping\r\n","UI to serial write");
            d.ShowPage(6);
            ActionButton(d,"应用轮向");
            WaitUntil(d,()=>fake.Writes.Contains("signs +-+-\r\n"));
            fake.Input.Enqueue("SIGNS FL FR RL RR +-+- RAM only\r\n");
            WaitUntil(d,()=>Has(d,"SIGNS FL FR RL RR +-+- RAM only"));
            Check(!fake.Writes.Any(s=>s.StartsWith("manual ")), "applying polarity must not move motors");
            fake.Input.Enqueue("WHEEL id=3 rpm=-24\r\nWHEEL id=4 pos=-123\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"转速 -24 RPM") &&
                            HasReadout(d.Pages[6].View,"位置 -123"));
            ActionButton(d,"开启 IMU");
            WaitUntil(d,()=>fake.Writes.Contains("imu on 9600\r\n") && fake.Writes.Contains("nav\r\n"));
            fake.Input.Enqueue("NAV turn ok=1 yaw=-165000 rate=510 goal=-160000 err=5000 out=7000 delta=25000\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"目标 -160°     已转 25°     误差 5°     旋转分量 7 RPM"));
            fake.Input.Enqueue("TURN done delta=29750 err=250\r\nSTOP frames sent; verify wheel speed\r\nNAV idle ok=1 yaw=0 rate=0\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"定角完成    已转 29.75°    到位误差 0.25°"));
            Click(Child<Button>(d.Pages[6].View,b=>(string)b.Content=="应用横移补偿"));
            WaitUntil(d,()=>fake.Writes.Contains("scale 100\r\n"));
            fake.Input.Enqueue("SCALE pct=100 next run\r\n");
            WaitUntil(d,()=>Has(d,"SCALE pct=100 next run"));
            fake.Input.Enqueue("NAV move ok=1 yaw=0 rate=0 goal=1000 err=350 out=0 delta=650\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"目标 1000 mm     已走 650 mm     剩余 350 mm     旋转分量 0 RPM"));
            fake.Input.Enqueue("MOVE done goal=1000 delta=998 err=2\r\nSTOP frames sent; verify wheel speed\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[6].View,"定距完成    目标 1000 mm    已走 998 mm    到位误差 2 mm"));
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
            fake.Input.Enqueue("PROBE done drift_md=60 span_md=120 peak_mdps=1050 angles=50 gyros=50 bad=0\r\n");
            WaitUntil(d,()=>HasReadout(d.Pages[2].View,"5 秒漂移 0.06°    峰峰值 0.12°    角速度峰值 1.05°/s    角度 / 角速度 10 / 10 Hz    校验错误 0"));
            TestArm(d,fake);
            fake.Removed=true;
            WaitUntil(d,()=>!d.Connected && Has(d,"unplugged"));
            Check(!d.Find<Button>("Send").IsEnabled && d.Find<Button>("Demo").IsEnabled,"unplugged state");
            d.Window.Close();
        }

        [STAThread]
        public static int Main(string[] args)
        {
            try
            {
                capture=args.Contains("snapshots");
                TestProtocol();
                LinkTests.Run();
                System.Console.WriteLine("PASS serial link, queue, parser and pulse guard");
                var app=new Application {ShutdownMode=ShutdownMode.OnExplicitShutdown};
                SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(app.Dispatcher));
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
                System.Console.WriteLine("PASS WPF demo, eight pages, terminal, export, disconnect and limits");
                return 0;
            }
            catch(Exception e) { System.Console.Error.WriteLine(e); return 1; }
        }
    }
}
