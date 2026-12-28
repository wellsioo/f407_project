using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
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
        public static void Run(string folder)
        {
            string root=Path.GetFullPath(Path.Combine(folder,"..",".."));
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
            Children<ComboBox>(w).First().Text="COM42";
            var opening=desk.Open();Pump(()=>opening.IsCompleted && fake.Writes.Count>0);
            Check(fake.Writes.First()=="cfg info\r\n","no unsolicited motion");
            desk.Run("模拟急停",async r=>{await r.Axis(5,5);await r.Axis(6,-50);},false);
            Pump(()=>fake.Writes.Any(s=>s.StartsWith("arm 5 target")));
            fake.Input.Enqueue("ARM id=5 state=moving rel=3\r\n");
            desk.Stop();
            fake.Input.Enqueue("ARM id=5 state=done rel=5\r\n");
            Pump(()=>fake.Writes.Contains("stop\r\n") && fake.Writes.Contains("pwm off\r\n"));
            Check(!fake.Writes.Any(s=>s.StartsWith("arm 6")),"cancel discards next axis");
            w.Close();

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
                {"view_reach",1364},{"align_rpm",20},{"pick_tol",10},{"line_per_arm_deg",1},{"line_per_turn_deg",-1},
                {"dx_per_forward",1},{"dy_per_forward",0},{"dx_per_left",0},{"dy_per_left",1},
                {"target_x",320},{"target_y",240},{"pixel_tol",2},{"yaw_tol_deg",1},{"arm_tol_deg",0.5}};
            int views=0,colors=0;
            var run=new RoadRun(p,options,(cmd,prefix)=>{
                requests.Add(cmd);
                string[] a=cmd.Split(' ');
                string reply=prefix;
                if(cmd=="arm 5 read")reply+=" rel=1600 abs_md=180000";
                if(cmd.Contains(" target "))reply+=" rel="+a[3];
                if(cmd.StartsWith("move "))reply+=" delta="+a[2];
                if(cmd.StartsWith("turn "))reply+=" delta="+(a[1]=="cw"?-1:1)*1000*int.Parse(a[2]);
                if(cmd.StartsWith("cfg bench"))reply+=" hash="+p.Hash+" teach=1";
                return Task.FromResult(new Frame(reply));
            },path=>{
                if(path.StartsWith("/pick?")) {
                    ++colors;return Task.FromResult("READY "+path.Split('=')[1][0]);
                }
                Check(path.StartsWith("/align?angle=180&"),"physical arm angle");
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
            Check(requests.Contains("turn cw 3 20") && requests.Contains("move f 12 20 lock"),"vision sequence");
            Check(!requests.Any(s=>s.StartsWith("cfg hold 1 ") || s.StartsWith("race ") ||
                s.StartsWith("drop ") || s.StartsWith("fp ")),"no radar or legacy transfer");
            Console.WriteLine("PASS road WPF: five pages, COM cancellation, calibration, two batches, 24 transfers, 4 alignments");
        }
    }
}
