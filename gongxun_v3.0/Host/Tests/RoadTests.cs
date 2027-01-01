using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Threading;

namespace Gongxun.Host
{
    internal static class RoadTests
    {
        private static void Check(bool ok,string text) {if(!ok)throw new Exception("Road: "+text);}
        private static void Pump(Func<bool> ready)
        {
            var end=DateTime.UtcNow.AddSeconds(8);
            while(!ready()) {
                if(DateTime.UtcNow>end)throw new TimeoutException("Road WPF");
                Dispatcher.CurrentDispatcher.Invoke(DispatcherPriority.ApplicationIdle,new Action(()=>{}));
                Thread.Sleep(4);
            }
        }
        private static IEnumerable<T> Children<T>(DependencyObject element) where T:DependencyObject
        {
            if(element is T)yield return element as T;
            for(int i=0;i<VisualTreeHelper.GetChildrenCount(element);i++)
                foreach(var child in Children<T>(VisualTreeHelper.GetChild(element,i)))yield return child;
        }
        private static string EntryText(ZipArchive zip,string file)
        {
            using(var reader=new StreamReader(zip.GetEntry(file).Open(),Encoding.UTF8))
                return reader.ReadToEnd();
        }
        private static void CheckSessionLog(string root,RaceProfile profile)
        {
            var log=new RoadSessionLog(root);
            using(log) {
                log.Snapshot("first",profile,new[]{"# road.pick_tol=60"});
                log.Snapshot("same",profile,new[]{"# road.pick_tol=60"});
                log.Snapshot("camera",profile,new[]{"# road.pick_tol=61"});
                log.Line("TX  keep");
                for(int i=0;i<5000;i++)log.Line("RX  ARM id=7 state=moving flags=769 rpm=70 rel="+i);
                log.Line("PI  TRAY 000");
            }
            Check(log.Failure==null && !Directory.Exists(log.Folder),"verified archive replaces own staging files");
            using(var file=File.OpenRead(log.Archive))
            using(var zip=new ZipArchive(file,ZipArchiveMode.Read)) {
                var raw=EntryText(zip,"session.log");
                Check(raw.Length>240000 && raw.Contains("TX  keep") && raw.Contains("rel=4999") &&
                      raw.Contains("PI  TRAY 000"),"journal exceeds display capacity");
                var packs=zip.Entries.Where(e=>e.Name.EndsWith(".gx2")).ToArray();
                Check(packs.Length==2 && EntryText(zip,packs[1].Name).Contains("# road.pick_tol=61"),
                      "deduplicate repeated snapshots, keep camera-only changes");
                foreach(var entry in packs) {
                    string tmp=Path.Combine(root,"archive-test.gx2");
                    File.WriteAllText(tmp,EntryText(zip,entry.Name),Encoding.UTF8);
                    var loaded=new RaceProfile();
                    loaded.Load(tmp);
                    Check(loaded.Hash==profile.Hash,"snapshot hash imports");
                }
            }
            using(var blocked=new RoadSessionLog(log.Archive)) {
                blocked.Line("failed output path");
                blocked.Dispose();
                Check(blocked.Failure!=null && File.Exists(log.Archive),"storage failure preserves older archive");
            }
        }
        private static void Render(Window w,string file)
        {
            w.UpdateLayout();
            Dispatcher.CurrentDispatcher.Invoke(DispatcherPriority.ApplicationIdle,new Action(()=>{}));
            var root=(FrameworkElement)w.Content;
            var bitmap=new RenderTargetBitmap((int)root.ActualWidth,(int)root.ActualHeight,96,96,PixelFormats.Pbgra32);
            bitmap.Render(root);
            var png=new PngBitmapEncoder();png.Frames.Add(BitmapFrame.Create(bitmap));
            using(var s=File.Create(file))png.Save(s);
        }
        private static void RoadConnection()
        {
            var listener=new TcpListener(IPAddress.Loopback,0);
            listener.Start();
            try {
                int port=((IPEndPoint)listener.LocalEndpoint).Port;
                var response=Task.Run(()=>{
                    using(var client=listener.AcceptTcpClient())
                    using(var stream=client.GetStream())
                    using(var reader=new StreamReader(stream,Encoding.ASCII)) {
                        stream.ReadTimeout=3000;
                        Check(reader.ReadLine()=="GET /status HTTP/1.1","status request");
                        string line;
                        do {line=reader.ReadLine();} while(!String.IsNullOrEmpty(line));
                        byte[] bytes=Encoding.ASCII.GetBytes("HTTP/1.0 200 OK\r\nContent-Length: 16\r\n\r\nROAD 1 cameras=1");
                        stream.Write(bytes,0,bytes.Length);
                    }
                });
                var result=RoadDesk.ProbeRoad("localhost",port);
                response.GetAwaiter().GetResult();
                Check(result.Item1=="http://127.0.0.1:"+port && result.Item2=="ROAD 1 cameras=1","IPv4 road service");
            } finally {listener.Stop();}
        }
        public static void Run(string folder)
        {
            RoadConnection();
            string root=Path.GetFullPath(Path.Combine(folder,"..",".."));
            string testProfileFolder=Path.Combine(root,"Build","RoadDeskTest");
            Directory.CreateDirectory(testProfileFolder);
            string calibration=Directory.GetFiles(Path.Combine(root,"Calibration","process2-20261227"),"*.gx2").Single();
            var profile=new RaceProfile();
            string pack=Path.Combine(root,"Calibration","road-20261229","Emm-lift160-2055036229.gx2");
            profile.Load(pack);
            Check(profile.Hash==2055036229U && profile.Fields.Count==170 &&
                  profile["axis[1].max"].Value==160 && profile["pose[0].lift"].Value==-4550 &&
                  profile["servo[1].low"].Value==200,"packaged road calibration");
            var vision=RoadDesk.VisionSettings(pack);
            Check(vision.Count==22 && vision["target_x"]=="346.2" && vision["pick_tol"]=="60" &&
                  vision["raw_fixed_ms"]=="60","packaged vision calibration");
            string fresh=Path.Combine(testProfileFolder,"fresh-"+Guid.NewGuid().ToString("N"));
            string bundle=Path.Combine(fresh,"Calibration","road-20261229");
            Directory.CreateDirectory(bundle);
            File.Copy(pack,Path.Combine(bundle,Path.GetFileName(pack)));
            var first=new RoadDesk(fresh,()=>{throw new Exception("unexpected connection on startup");});
            first.Window.Close();
            using(var file=File.OpenRead(first.LogArchive))
            using(var zip=new ZipArchive(file,ZipArchiveMode.Read)) {
                string snapshot=EntryText(zip,zip.Entries.Single(e=>e.Name.EndsWith(".gx2")).Name);
                Check(snapshot.Contains("# hash="+profile.Hash) &&
                      vision.All(kv=>snapshot.Contains("# road."+kv.Key+"="+kv.Value)),"first startup loads complete pack");
            }
            profile.Load(calibration);
            Check(profile["servo[1].low"].Value==500,"legacy tray floor preserved on import");
            Check(!profile.Edit(profile["servo[1].low"],"199") &&
                  profile.Edit(profile["servo[1].low"],"200"),"tray low bound");
            for(int slot=0;slot<3;++slot) {
                var field=profile["tray_us["+slot+"]"];
                Check(field.Min==200 && field.Max==3500,"tray position range");
            }
            Check(profile["servo[0].low"].Min==500 && profile["servo[2].low"].Min==500,"other servos unchanged");
            profile.Save(Path.Combine(testProfileFolder,"current.gx2"));
            CheckSessionLog(testProfileFolder,profile);
            var fake=new LinkTests.Fake();
            var desk=new RoadDesk(root,()=>new SerialLink((port,rate)=>fake));
            Window w=desk.Window;
            w.ShowActivated=false;w.ShowInTaskbar=false;w.WindowStartupLocation=WindowStartupLocation.Manual;
            w.Left=-30000;w.Top=-30000;w.Show();
            for(int i=0;i<5;i++) {
                desk.Select(i);Render(w,Path.Combine(folder,"road-"+i+".png"));
                Check(Children<Button>(w).Any(b=>Convert.ToString(b.Content).StartsWith("急停")),"common stop");
                if(i==1)Check(Children<Slider>(w).Count()==6,"six sliders");
                if(i==3)Check(Children<Button>(w).Count(b=>Convert.ToString(b.Content).Length==2 &&
                    Char.IsDigit(Convert.ToString(b.Content)[0]))==12,"12 roads");
            }
            desk.Select(0);w.UpdateLayout();
            var ports=Children<ComboBox>(w).First();
            ports.Text="COM42";
            var opening=desk.Open();Pump(()=>opening.IsCompleted && fake.Writes.Count>0);
            Check(fake.Writes.First()=="cfg info\r\n","no unsolicited motion");
            var portText=ports.Template.FindName("PART_EditableTextBox",ports) as TextBox;
            Check(portText!=null && portText.IsVisible && portText.Text=="COM42" && !ports.IsEnabled,"connected COM is visible");

            desk.Select(4);w.UpdateLayout();
            var log=Children<TextBox>(w).Single(t=>t.IsReadOnly);
            fake.Input.Enqueue(String.Concat(Enumerable.Range(0,85).Select(i=>"ALIVE "+i+"\r\n")));
            Pump(()=>log.Text.Contains("ALIVE 84"));
            w.UpdateLayout();
            Check(log.ExtentHeight-log.ViewportHeight-log.VerticalOffset<=1,"log follows newest at bottom");
            log.ScrollToVerticalOffset(log.VerticalOffset/2);
            w.UpdateLayout();
            double reading=log.VerticalOffset;
            Check(reading>0 && reading<log.ExtentHeight-log.ViewportHeight,"scrolled back");
            fake.Input.Enqueue("ALIVE 85\r\n");
            Pump(()=>log.Text.Contains("ALIVE 85"));
            w.UpdateLayout();
            Check(Math.Abs(reading-log.VerticalOffset)<=1,"new log keeps reading position");
            desk.Run("模拟急停",async r=>{await r.Axis(5,5);await r.Axis(6,-50);},false);
            Pump(()=>fake.Writes.Any(s=>s.StartsWith("arm 5 target")));
            fake.Input.Enqueue("ARM id=5 state=moving rel=3\r\n");
            desk.Stop();
            fake.Input.Enqueue("ARM id=5 state=done rel=5\r\n");
            Pump(()=>fake.Writes.Contains("stop\r\n") && fake.Writes.Contains("pwm off\r\n"));
            Check(!fake.Writes.Any(s=>s.StartsWith("arm 6")),"cancel discards next axis");
            Pump(()=>log.Text.Contains("已取消 模拟急停"));
            Children<Button>(w).Single(b=>Convert.ToString(b.Content)=="清空显示")
                .RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
            Check(log.Text=="","clear affects visible log only");

            desk.Select(2);w.UpdateLayout();
            foreach(string key in new[]{"emm_accel[6]","trim_accel[2]","axis_tol[2]","trim_span[2]","reach_settle_ms"}) {
                var field=Children<TextBox>(w).Single(t=>Convert.ToString(t.Tag)==key);
                var source=(TextBox)field.GetBindingExpression(TextBox.TextProperty).DataItem;
                string old=source.Text;
                field.Text="19";
                Check(source.Text=="19","edit from turntable "+key);
                source.Text=old;
                Check(field.Text==old,"refresh from profile "+key);
            }
            var pickColors=Children<ComboBox>(w).Where(c=>c.Items.Count==6 && Convert.ToString(c.Items[0])=="红").ToArray();
            Check(pickColors.Select(c=>c.SelectedIndex).SequenceEqual(new[]{4,3,0}),"black green red default allowed colours");
            Check(!Children<CheckBox>(w).Any(c=>Convert.ToString(c.Content)=="比赛也跟踪"),"no tracking switch");
            var actions=Children<Button>(w).Select(b=>Convert.ToString(b.Content)).ToArray();
            foreach(string label in new[]{"抓一件入下一槽","连续抓满 3 → 2 → 1","读取记录","实物已清空，清记录","只测停稳与颜色","用当前物料标定窗口","起点 → 转盘区"})
                Check(actions.Contains(label),"fixed turntable action "+label);
            foreach(string label in new[]{"只跟踪不下爪","抓第一件 → 槽 1","按顺序抓取入槽","识别第一色","静盘标定中心与响应"})
                Check(!actions.Contains(label),"old tracking action "+label);
            profile["road_mode"].Value=1;
            fake.Input.Enqueue("PARAM state=info hash="+profile.Hash+" teach=1\r\n");
            Pump(()=>Children<TextBlock>(w).Any(t=>t.Text.Contains("主控已应答")));
            var capture=Children<Button>(w).Single(b=>Convert.ToString(b.Content)=="重置并保存三轴零点");
            int sentBefore=fake.Writes.Count;
            capture.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
            const string sample="ARM id=5 state=read pos=3 rpm=0 flags=771 micro=16 ppr=3200 rel=NA abs_md=144668\r\n";
            for(int i=1;i<=2;i++) {
                for(int id=5;id<=7;id++) {
                    int reads=i;
                    string request="arm "+id+" datum\r\n";
                    Pump(()=>fake.Writes.Skip(sentBefore).Count(s=>s==request)==reads);
                    fake.Input.Enqueue(sample.Replace("id=5","id="+id).Replace("144668",(144668+id-5).ToString()));
                }
            }
            int offset=sentBefore+6;
            Pump(()=>fake.Writes.Count>offset);
            Check(fake.Writes[offset++]=="cfg begin\r\n","capture reads all axes before writing");
            fake.Input.Enqueue("PARAM state=begin\r\n");
            foreach(var field in profile.Fields) {
                int index=offset++;
                Pump(()=>fake.Writes.Count>index);
                var command=fake.Writes[index].Trim().Split(' ');
                Check(command[0]=="cfg" && command[1]=="set" && command[2]==field.Key,"upload field order");
                field.Value=int.Parse(command[3]);
                fake.Input.Enqueue("PARAM state=set key="+field.Key+" value="+field.Value+"\r\n");
            }
            Pump(()=>fake.Writes.Count>offset);
            Check(fake.Writes[offset++]=="cfg bench "+profile.Hash+"\r\n","captured profile hash");
            fake.Input.Enqueue("PARAM state=bench hash="+profile.Hash+" teach=1\r\n");
            Pump(()=>fake.Writes.Count>offset);
            Check(fake.Writes[offset++]=="cfg save "+profile.Hash+" "+profile.MeasuredMask+" 3\r\n","one flash save");
            fake.Input.Enqueue("PARAM state=saved saved="+profile.Hash+"\r\n");
            Pump(()=>fake.Writes.Count>offset);
            Check(fake.Writes[offset++]=="cfg datum "+profile.Hash+"\r\n","explicit reset also establishes coordinates");
            fake.Input.Enqueue("DATUM state=ready refs=7\r\n");
            Pump(()=>Children<TextBlock>(w).Any(t=>t.Text.Contains("三轴零点已保存到主控 Flash")));
            Check(profile["datum_md[0]"].Value==144668 && profile["datum_md[1]"].Value==144669 &&
                profile["datum_md[2]"].Value==144670 && profile["boot_rpm"].Value==0,"save all three references without automatic motion");

            desk.Select(0);w.UpdateLayout();
            var confirm=Children<Button>(w).Single(b=>Convert.ToString(b.Content)=="确认已上电，可以开始运动");
            confirm.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
            Pump(()=>fake.Writes.Count>offset);
            Check(fake.Writes[offset++]=="cfg confirm "+profile.Hash+"\r\n","manual confirmation never invokes legacy homing");
            fake.Input.Enqueue("ERR PARAM reason=busy_or_value\r\n");
            Pump(()=>Children<TextBlock>(w).Any(t=>t.Text.Contains("固件不支持 cfg confirm")));
            Check(fake.Writes.Count==offset,"no fallback to verify, zero or motion on older firmware");
            confirm.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
            Pump(()=>fake.Writes.Count>offset);
            Check(fake.Writes[offset++]=="cfg confirm "+profile.Hash+"\r\n","retry confirmation");
            fake.Input.Enqueue("DATUM state=ready refs=3\r\n");
            Pump(()=>Children<TextBlock>(w).Any(t=>t.Text.Contains("三轴相对坐标未全部建立")));
            confirm.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
            Pump(()=>fake.Writes.Count>offset);
            Check(fake.Writes[offset++]=="cfg confirm "+profile.Hash+"\r\n","confirm after missing axis");
            fake.Input.Enqueue("DATUM state=ready refs=7\r\n");
            Pump(()=>Children<TextBlock>(w).Any(t=>t.Text.Contains("已确认上电，可以开始调试")));
            Check(fake.Writes.Count==offset,"manual confirmation does not save or move");

            bool moved=false;
            desk.Run("底盘复测",async r=>{ moved=await r.Travel("l",3,20)==3; },false);
            Pump(()=>fake.Writes.Skip(offset).Contains("keep\r\n") && fake.Writes.Skip(offset).Contains("nav\r\n"));
            Check(fake.Writes[offset]=="locmove l 3 20 kf 0\r\n","fine movement uses the travel lease");
            fake.Input.Enqueue("MOVE done goal=3 delta=3 loc=kf line=1\r\n");
            Pump(()=>fake.Writes.Skip(offset).Count(s=>s=="keep\r\n")>=2);
            Check(!moved,"wait for stop after MOVE done");
            fake.Input.Enqueue("STOP frames sent; verify wheel speed\r\n");
            Pump(()=>moved);

            desk.Select(1);w.UpdateLayout();
            var tray=Children<Slider>(w).Last();
            Check(tray.Minimum==200 && tray.Maximum==profile["servo[1].high"].Value,"tray slider follows saved profile");
            var axes=Children<Slider>(w).Skip(1).Take(3).ToArray();
            Check(axes.Length==3 && axes.All(s=>!s.IsEnabled),"axis sliders wait for reference");
            fake.Input.Enqueue(sample);
            Pump(()=>Children<TextBlock>(w).Any(t=>t.Text.Contains("未建立相对基准")));
            Check(axes.All(s=>!s.IsEnabled),"NA is readable but does not enable movement");
            fake.Input.Enqueue(sample.Replace("rel=NA","rel=123")+
                sample.Replace("id=5","id=6").Replace("rel=NA","rel=-456")+
                sample.Replace("id=5","id=7").Replace("rel=NA","rel=789"));
            Pump(()=>axes.All(s=>s.IsEnabled));
            Check(axes[0].Value==123 && axes[1].Value==-456 && axes[2].Value==789,"axis sliders reflect readback");
            Check(axes[0].Minimum==-432 && axes[0].Maximum==7368,"manual endpoints stay inside soft limits");
            fake.Input.Enqueue(sample.Replace("rel=NA","rel=0"));
            Pump(()=>Children<TextBlock>(w).Any(t=>t.Text.Contains("电机相对收车位 0°")));
            fake.Input.Enqueue(sample.Replace("rel=NA","rel=7401"));
            Pump(()=>!axes[0].IsEnabled);
            Check(Children<TextBlock>(w).Any(t=>t.Text.Contains("超出软限位")),"out-of-range axis remains disabled");
            Check(!fake.Writes.Skip(sentBefore).Any(s=>s.Contains(" target ")),"axis readback never launches motion");
            var speed=Children<Slider>(w).First();
            int startDrive=fake.Writes.Count;
            speed.RaiseEvent(new KeyEventArgs(Keyboard.PrimaryDevice,PresentationSource.FromVisual(w),0,Key.Space)
                {RoutedEvent=Keyboard.PreviewKeyDownEvent});
            Pump(()=>fake.Writes.Skip(startDrive).Contains("nav\r\n"));
            Check(fake.Writes.Skip(startDrive).Contains("locmanual f 20 kf 0\r\n") &&
                  fake.Writes.Skip(startDrive).Contains("keep\r\n"),"held key starts KF travel and renews lease");
            fake.Input.Enqueue("NAV lock loc=kf line=1 err=-1500 cross=9 trim=-1750\r\n");
            Pump(()=>Children<TextBlock>(w).Any(t=>t.Text.Contains("航向误差 -1.5°") &&
                t.Text.Contains("横偏 9 mm") && t.Text.Contains("横向修正 -1.75 RPM")));
            speed.RaiseEvent(new KeyEventArgs(Keyboard.PrimaryDevice,PresentationSource.FromVisual(w),0,Key.Space)
                {RoutedEvent=Keyboard.PreviewKeyUpEvent});
            Pump(()=>fake.Writes.Skip(startDrive).Contains("stop\r\n"));
            fake.Input.Enqueue("STOP frames sent; verify wheel speed\r\n");
            tray.Value=499;
            tray.Value=200;
            Pump(()=>fake.Writes.Skip(startDrive).Contains("cfg hold 3 200\r\n"));
            Console.WriteLine("PASS tray WPF: saved 200 us floor, independent slider and mock COM output");
            desk.Select(2);w.UpdateLayout();
            int teachFrom=fake.Writes.Count;
            Children<Button>(w).Single(b=>Convert.ToString(b.Content)=="记录当前观察位")
                .RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
            foreach(int id in new[]{5,7}) {
                Pump(()=>fake.Writes.Skip(teachFrom).Contains("arm "+id+" read\r\n"));
                int rel=id==5?2430:id==6?-100:1600;
                fake.Input.Enqueue("ARM id="+id+" state=read rpm=0 rel="+rel+"\r\n");
            }
            Pump(()=>Children<TextBlock>(w).Any(t=>t.Text.Contains("已记录观察位 2430 / 0 / 1600")));
            var quick=Children<TextBox>(w).Where(t=>t.GetBindingExpression(TextBox.TextProperty)!=null).ToArray();
            Check(quick.Any(t=>t.Text=="2430") && quick.Any(t=>t.Text=="1600") &&
                  !fake.Writes.Skip(teachFrom).Any(s=>s.Contains(" target ")),"teach view reads axes without movement");
            w.Close();
            using(var file=File.OpenRead(desk.LogArchive))
            using(var zip=new ZipArchive(file,ZipArchiveMode.Read)) {
                var trace=EntryText(zip,"session.log");
                Check(trace.Contains("TX  cfg info") && trace.Contains("RX  ALIVE 84") &&
                      trace.Contains("已取消 模拟急停") && trace.Contains("TX  stop") &&
                      trace.Contains("TX  cfg bench "+profile.Hash) && trace.Contains("SESSION  关闭"),
                      "archive includes prior display, real TX/RX, stop and action");
                Check(trace.Split(new[]{"RX  ALIVE 84"},StringSplitOptions.None).Length==2,"no duplicate RX");
                var packs=zip.Entries.Where(e=>e.Name.EndsWith(".gx2")).ToArray();
                Check(packs.Any(e=>EntryText(zip,e.Name).Contains("# hash="+profile.Hash)) &&
                    packs.Any(e=>EntryText(zip,e.Name).Contains("pose[0].rotate=2430")),"upload and teach snapshots");
            }
            Console.WriteLine("PASS log archive: raw serial, cancel, independent viewer, capture and teach snapshots");

            var p=new RaceProfile();
            p.Load(Directory.GetFiles(Path.Combine(root,"Calibration","process2-20261227"),"*.gx2").Single());
            Check(p["pose[5].rotate"].Value==4903 && p["reach_y100"].Value==-4685,"calibration pack");
            p["road_mode"].Value=1;
            int previousMax=p["axis[0].max"].Value;
            p["axis[0].max"].Value=64000;
            Check(RoadRun.AxisWaitMs(p,5,5)>=128000,"long stroke at low speed");
            p["axis[0].max"].Value=previousMax;
            Check(p.EditDisplay(p["boot_md"],"90.125") && p["boot_md"].Value==90125,"single-turn units");
            p["boot_md"].Value=0;
            var requests=new List<string>();
            var options=new Dictionary<string,double>{{"motor_per_arm",1},{"arm_zero_deg",0},
                {"raw_fixed_x",320},{"raw_fixed_y",275},{"raw_fixed_min",45},{"raw_fixed_max",85},{"raw_fixed_ms",100},
                {"view_reach",1364},{"align_rpm",20},{"pick_tol",60},{"line_per_arm_deg",1},{"line_per_turn_deg",-1},
                {"dx_per_forward",1},{"dy_per_forward",0},{"dx_per_left",0},{"dy_per_left",1},
                {"target_x",320},{"target_y",240},{"pixel_tol",2},{"yaw_tol_deg",1},{"arm_tol_deg",0.5}};
            foreach(string dir in new[]{"f","b","l","r"})
                Check(RoadRun.DriveCommand(dir,20)=="locmanual "+dir+" 20 kf 0","manual translation "+dir);
            foreach(string dir in new[]{"cw","ccw"})
                Check(RoadRun.DriveCommand(dir,20)=="manual "+dir+" 20 live","manual rotation "+dir);
            int views=0,colors=0;
            var raceTray=new TestTray();
            var shifts=new Queue<string>();
            var run=new RoadRun(p,options,(cmd,prefix)=>{
                requests.Add(cmd);
                string[] a=cmd.Split(' ');
                string reply=prefix;
                if(cmd=="arm 5 read")reply+=" rpm=0 flags=771 rel=1600 abs_md=180000";
                if(cmd=="arm 7 read")reply+=" rpm=0 flags=771 rel=0";
                if(cmd.Contains(" target "))reply+=" rel="+a[3];
                if(cmd.StartsWith("locmove "))reply+=" delta="+a[2]+" loc=kf line=1";
                if(cmd.StartsWith("turn "))reply+=" delta="+(a[1]=="cw"?-1:1)*1000*int.Parse(a[2]);
                if(cmd.StartsWith("cfg bench"))reply+=" hash="+p.Hash+" teach=1";
                return Task.FromResult(new Frame(reply));
            },path=>{
                if(path.StartsWith("/tray"))return raceTray.Request(path);
                if(path.StartsWith("/fixed?")) {
                    int color=new[]{6,1,5,5,6,1}[colors++];
                    Check(path.Contains("&tol=60&"),"race uses same wide fixed window");
                    return Task.FromResult("STOPPED "+color+" 283 281 76 99");
                }
                Check(path.StartsWith("/align?angle=180&"),"physical arm angle");
                if(shifts.Count>0)return Task.FromResult(shifts.Dequeue());
                views++;return Task.FromResult(views==1?"TURN -3":views==2?"SHIFT 12 -6":"ALIGNED");
            },s=>{},(x,y,yaw)=>{},CancellationToken.None,(n,t)=>Task.FromResult(0));
            run.Upload(false).GetAwaiter().GetResult();
            Check(requests.Count==p.Fields.Count+2,"complete parameter upload");
            var lines=new List<string>{"START 2125 1200 0"};
            for(int layer=1;layer<=2;++layer) {
                lines.AddRange(new[]{"MOVE 1200 1200 0","MOVE 1200 2100 0","PICK 1 1","PICK 2 5","PICK 3 6",
                    "MOVE 1200 1200 0","MOVE 1200 1200 180","MOVE 1200 350 180","ALIGN",
                    "PLACE 1 1 0","PLACE 2 2 0","PLACE 3 3 0","TAKE 1 1","TAKE 2 2","TAKE 3 3",
                    "MOVE 1200 1200 180","MOVE 1200 1200 90","MOVE 350 1200 90","ALIGN"});
                for(int n=1;n<=3;++n)lines.Add("PLACE "+n+" "+n+" "+layer);
                if(layer==1)lines.Add("MOVE 350 1200 0");
            }
            run.Execute(lines.ToArray()).GetAwaiter().GetResult();
            Check(views==6 && colors==6 && requests.Count(s=>s=="cfg hold 2 1980")==24,"two rounds");
            Check(requests.Where(s=>s.StartsWith("cfg hold 3 ")).SequenceEqual(
                  new[]{3,2,1, 2,1,3, 2,1,3, 2,1,3, 3,2,1, 1,3,2, 1,3,2, 1,3,2}
                  .Select(i=>"cfg hold 3 "+p["tray_us["+(i-1)+"]"].Value)) &&
                  raceTray.Slots=="000","resolve both QR orders through the recorded slots for process, return and result");
            Check(requests.Contains("turn cw 3 20") && requests.Contains("locmove f 12 20 kf 0"),"vision sequence");
            Check(requests.Count(s=>s.StartsWith("locmove "))>8 &&
                  requests.Where(s=>s.StartsWith("locmove ")).All(s=>s.EndsWith(" kf 0")) &&
                  !requests.Any(s=>s.StartsWith("move ")),"all route translations use KF");
            Check(!requests.Any(s=>s.StartsWith("cfg hold 1 ") || s.StartsWith("race ") ||
                s.StartsWith("drop ") || s.StartsWith("fp ")),"no radar or legacy transfer");
            foreach(var shift in new[]{"1 0 f 1","-2 0 b 2","0 5 l 5","0 -9 r 9"}) {
                var parts=shift.Split(' ');
                shifts.Enqueue("SHIFT "+parts[0]+" "+parts[1]);
                shifts.Enqueue("ALIGNED");
                requests.Clear();
                run.Align().GetAwaiter().GetResult();
                Check(shifts.Count==0 && requests.Count(s=>s=="arm 5 read")==2 &&
                      requests.Single(s=>s.StartsWith("locmove "))=="locmove "+parts[2]+" "+parts[3]+" 20 kf 0",
                      "short correction must reobserve "+shift);
            }
            CheckTurntable(p);
            Console.WriteLine("PASS Kalman WPF: manual, travel lease, 4 short visual corrections and rechecks");
            Console.WriteLine("PASS road WPF: five pages, COM cancellation, calibration, two batches, 24 transfers, 4 alignments");
        }
        private sealed class TestTray
        {
            public string Slots="000";
            public Task<string> Request(string path)
            {
                if(path!="/tray") {
                    var q=path.Split('?')[1].Split('&').Select(s=>s.Split('=')).ToDictionary(a=>a[0],a=>a[1]);
                    Check(q["before"]==Slots,"tray change based on confirmed record");
                    int i=int.Parse(q["slot"])-1;
                    if(q["op"]=="clear")Slots="000";
                    else {
                        bool place=q["op"]=="place";
                        Check(Slots[i]==(place?q["color"][0]:'0'),"occupied slot or wrong colour");
                        if(q["op"]=="load")Check(i==Slots.LastIndexOf('0'),"load 3 then 2 then 1");
                        Slots=Slots.Remove(i,1).Insert(i,place?"0":q["color"]);
                    }
                }
                return Task.FromResult("TRAY "+Slots);
            }
        }
        private static void CheckTurntable(RaceProfile p)
        {
            var v=new Dictionary<string,double>{{"raw_fixed_x",320},{"raw_fixed_y",275},{"raw_fixed_min",45},
                {"raw_fixed_max",85},{"raw_fixed_ms",60},{"pick_tol",60}};
            p["pose[0].rotate"].Value=4993;p["pose[0].lift"].Value=-3443;p["pose[0].reach"].Value=4064;
            p["tray_us[0]"].Value=1800;p["tray_us[1]"].Value=1180;p["tray_us[2]"].Value=480;
            for(int i=1;i<=3;i++)p["pose["+i+"].reach"].Value=3600;
            var tray=new TestTray();
            bool wrongHeight=false;
            int[] pos={4993,0,4064};
            var commands=new List<string>();
            var replies=new Queue<string>();
            var cancel=new CancellationTokenSource();
            TaskCompletionSource<int> trayWait=null;
            int retries=0;
            var run=new RoadRun(p,v,(cmd,prefix)=>{
                commands.Add(cmd);
                string[] a=cmd.Split(' ');
                if(a[0]=="arm") {
                    int i=int.Parse(a[1])-5;
                    if(a[2]=="target")pos[i]=int.Parse(a[3]);
                    if(wrongHeight && i==1 && pos[1]==0)pos[1]=-200;
                    prefix+=" rpm=0 flags=771 rel="+pos[i];
                }
                if(a[0]=="locmove")prefix+=" loc=kf line=1 delta="+a[2];
                return Task.FromResult(new Frame(prefix));
            },path=>{
                if(path.StartsWith("/tray"))return tray.Request(path);
                Check(path.StartsWith("/fixed?") && path.Contains("&tol=60&") && path.EndsWith("&still_ms=60") &&
                      !path.Contains("color=") && pos.SequenceEqual(new[]{4993,0,4064}),
                      "wait at fixed pose with no colour priority");
                string result=replies.Dequeue();
                commands.Add("camera "+result);
                if(result=="CANCEL")cancel.Cancel();
                return Task.FromResult(result);
            },s=>{},(x,y,a)=>{},cancel.Token,(ms,t)=>{
                if(ms==35)retries++;
                if(trayWait!=null && commands.Last().StartsWith("cfg hold 3 "))return trayWait.Task;
                return Task.FromResult(0);
            });
            string[] direct={"START 2250 2250 0","MOVE 2125 2250 0","MOVE 2125 2100 0","MOVE 1200 2100 0"};
            RoadRun.CheckRawRoute(direct,1,1200,2100);
            run.Execute(direct).GetAwaiter().GetResult();
            string suffix=" "+p["travel_rpm"].Value+" kf 0";
            Check(commands.Count==6 && commands[0].StartsWith("arm 6 target ") &&
                  commands[1].StartsWith("arm 7 target ") && commands[2].StartsWith("arm 5 target ") &&
                  commands.Skip(3).SequenceEqual(new[]{"locmove b 125"+suffix,"locmove r 150"+suffix,"locmove b 925"+suffix}),
                  "fold then drive directly from zone 1 without QR or pickup");
            commands.Clear();
            var profile=new RaceProfile();
            profile["dock[1].y"].Value=2150;
            profile["margin_mm"].Value=14;
            foreach(bool raw in new[]{true,false}) {
                string path=RoadDesk.PlanPath(profile,1,new[]{9,2},"156+123+516+231",raw);
                Check(path.StartsWith((raw?"/to-raw":"/plan")+"?zone=1&blocked=2,9&body_mm=280&margin_mm=14&yaw_limit=3&") &&
                      Uri.UnescapeDataString(path).Contains("1200,2150") && path.Contains("&code=")!=raw &&
                      path.Contains("&approach=1")==raw,
                      "both planners use current geometry and docks");
            }
            string[] adjusted=direct.Concat(new[]{"MOVE 1200 2150 0"}).ToArray();
            RoadRun.CheckRawRoute(adjusted,1,1200,2150);
            run.Execute(adjusted).GetAwaiter().GetResult();
            Check(commands.Last()=="locmove l 50"+suffix,"final lateral correction to Y=2150");
            commands.Clear();
            Check(profile.EditDisplay(profile["dock[1].y"],"2200") && RoadDesk.ApproachInfo(profile).Contains("重叠 25"),
                  "debug overhang warning");
            string[] close=direct.Concat(new[]{"MOVE 1200 2200 0"}).ToArray();
            RoadRun.CheckRawRoute(close,1,1200,2200);
            run.Execute(close).GetAwaiter().GetResult();
            Check(commands.Last()=="locmove l 100"+suffix,"debug permits Y=2200 without clamping");
            commands.Clear();
            foreach(string[] bad in new[]{direct.Concat(new[]{"PICK 1 5"}).ToArray(),direct.Take(3).ToArray(),
                    new[]{direct[0],"MOVE 1200 2100 0"},new[]{"START 2250 150 0",direct[1],direct[2],direct[3]}}) {
                try { RoadRun.CheckRawRoute(bad,1,1200,2100); throw new Exception("invalid raw trip"); }
                catch(InvalidDataException) {Check(commands.Count==0,"validate before sending motors");}
            }
            Console.WriteLine("PASS turntable travel: fold, KF segments, debug approach and invalid route guard");
            pos[0]=4993;pos[1]=0;pos[2]=4064;
            pos[0]-=3;pos[2]+=6;
            run.RawView().GetAwaiter().GetResult();
            Check(!commands.Any(s=>s.StartsWith("arm 5 target ") || s.StartsWith("arm 7 target ")),
                  "settled pulse residuals do not cause a full retraction");
            commands.Clear();
            pos[0]=4991;pos[2]=4046;
            run.RawView().GetAwaiter().GetResult();
            Check(!commands.Any(s=>s.StartsWith("arm 5 target ")) &&
                  commands.Count(s=>s.StartsWith("arm 7 target 4064 "))==1,"only correct the missing reach");
            commands.Clear();
            pos[0]=4993;pos[2]=4064;
            replies.Enqueue("MISS");replies.Enqueue("MOVING");replies.Enqueue("STOPPED 5 282 281 76 100");
            Check(run.WaitForMaterial(null).GetAwaiter().GetResult().Color==5 &&
                  retries==0 && commands.All(s=>s.StartsWith("camera ")),"fresh frames need no added retry delay");
            commands.Clear();
            int[] slots={5,4,1};
            replies.Enqueue("MISS");replies.Enqueue("MOVING");replies.Enqueue("AMBIGUOUS");
            foreach(int color in new[]{2,1,1,5,4})replies.Enqueue("STOPPED "+color+" 319 279 65 98");
            run.PickByColor(slots).GetAwaiter().GetResult();
            Check(!commands.TakeWhile(s=>!s.StartsWith("camera ")).Any(s=>s.StartsWith("arm 5 target ") ||
                s.StartsWith("arm 7 target ")),"already observing does not cycle the arm");
            Check(commands.Where(s=>s.StartsWith("cfg hold 3 ")).SequenceEqual(new[]{
                "cfg hold 3 480","cfg hold 3 1180","cfg hold 3 1800"}) && tray.Slots=="451","red black green -> slots 3 2 1");
            Check(!commands.Any(s=>s.StartsWith("arm 7 target 0 ")),"no folded reach during station transfers");
            Check(!commands.Any(s=>s.StartsWith("locmove ") || s.StartsWith("turn ")),"no chassis motion");
            int[] arrivals={1,5,4};int count=0;
            for(int i=0;i<commands.Count;i++)if(commands[i].StartsWith("arm 6 target -3443 ")) {
                Check(commands[i-1]=="camera STOPPED "+arrivals[count]+" 319 279 65 98" &&
                      commands[i+1]=="cfg hold 2 1980" && commands[i+2].StartsWith("arm 6 target 0 ") &&
                      commands[i+3].StartsWith("cfg hold 3 ") && commands[i+4].StartsWith("arm 5 target ") &&
                      commands[i+5].StartsWith("arm 7 target 3600 "),"close, raise once, swing directly, adjust reach");
                count++;
            }
            Check(count==3 && replies.Count==0 && slots.SequenceEqual(new[]{5,4,1}),"three unique placements");
            Check(commands.Count(s=>s=="cfg hold 2 "+p["open_us"].Value)==4 &&
                  commands.Count(s=>s.StartsWith("arm 6 target 0 "))==7,
                  "one initial open, three releases and no duplicate lift before returning to observe");
            commands.Clear();
            try {run.PickByColor(slots,true).GetAwaiter().GetResult();throw new Exception("full");}
            catch(InvalidDataException){Check(commands.Count==0,"full tray rejects before movement");}
            run.ClearTray().GetAwaiter().GetResult();
            replies.Enqueue("STOPPED 4 320 275 65 98");
            trayWait=new TaskCompletionSource<int>();
            var pickup=run.PickByColor(slots,true);
            Check(!pickup.IsCompleted && commands.Last().StartsWith("arm 5 target ") && tray.Slots=="000",
                  "swing after lift while the tray indexes, do not mark loaded yet");
            trayWait.SetResult(0);
            pickup.GetAwaiter().GetResult();
            trayWait=null;
            Check(commands.Single(s=>s.StartsWith("cfg hold 3 "))=="cfg hold 3 480" && tray.Slots=="004","single green -> slot 3");
            replies.Enqueue("STOPPED 5 320 275 65 98");
            run.PickByColor(slots,true).GetAwaiter().GetResult();
            Check(tray.Slots=="054","next single continues from the Pi record");
            run.ClearTray().GetAwaiter().GetResult();
            commands.Clear();
            replies.Enqueue("STOPPED 4 320 275 65 98");
            run.Execute(new[]{"START 1200 2100 0","PICK 2 4"}).GetAwaiter().GetResult();
            Check(commands.Contains("cfg hold 3 480") && tray.Slots=="004" && replies.Count==0,"QR index 2 is not physical slot 2");
            run.ClearTray().GetAwaiter().GetResult();
            commands.Clear();
            wrongHeight=true;
            try {run.Transfer(1,4,true).GetAwaiter().GetResult();throw new Exception("invalid lift");}
            catch(IOException){Check(commands.All(s=>s.StartsWith("arm 6 target ")) && tray.Slots=="000",
                "a failed lift prevents tray indexing, swing and extension");}
            wrongHeight=false;
            foreach(string invalid in new[]{"TRAY 44","TRAY 044","TRAY 078","TRAY 42a","OK 000"}) {
                try {RoadRun.TrayDigits(invalid);throw new Exception("invalid tray state");}
                catch(InvalidDataException){}
            }
            commands.Clear();
            try {run.PickByColor(new[]{5,5,1}).GetAwaiter().GetResult();throw new Exception("duplicate");}
            catch(InvalidDataException) {Check(commands.Count==0,"reject duplicates before motion");}
            foreach(string bad in new[]{"GUIDE 5 320 275 65 98","STOPPED 5 450 275 65 98","STOPPED 0 320 275 65 98"}) {
                replies.Enqueue(bad);
                try {run.PickByColor(slots).GetAwaiter().GetResult();throw new Exception("invalid stopped frame");}
                catch(InvalidDataException) {Check(!commands.Any(s=>s.StartsWith("arm 6 target -3443 ")),"invalid frame cannot descend");}
            }
            replies.Enqueue("CANCEL");
            try {run.PickByColor(slots).GetAwaiter().GetResult();throw new Exception("cancellation ignored");}
            catch(OperationCanceledException) {Check(!commands.Any(s=>s.StartsWith("arm 6 target -3443 ")),"cancel before descent");}
            Console.WriteLine("PASS turntable: fixed observation, arrival order, servo after lift, duplicate and cancellation");
        }
    }
}
