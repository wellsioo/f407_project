using System;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Markup;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace Gongxun.Host
{
    internal static class FieldMapTests
    {
        private static void Assert(bool ok,string why)
        {
            if(!ok) throw new Exception("Field map: "+why);
        }

        private static void Render(RacePage page,string name,int width)
        {
            var item=page.View.Children.OfType<Border>().First(b=>b.Child is Grid);
            item.Measure(new Size(width,double.PositiveInfinity));
            item.Arrange(new Rect(0,0,width,item.DesiredSize.Height));
            item.UpdateLayout();
            var image=new RenderTargetBitmap(width,(int)Math.Ceiling(item.ActualHeight),96,96,PixelFormats.Pbgra32);
            image.Render(item);
            var png=new PngBitmapEncoder();
            png.Frames.Add(BitmapFrame.Create(image));
            using(var file=File.Create(Path.Combine(AppDomain.CurrentDomain.BaseDirectory,name+".png"))) png.Save(file);
        }

        public static void Run()
        {
            var p=new FieldPose { X=2250,Y=2250,Zone=1,HasHeading=true };
            Assert(p.Hazard=="" && p.EdgeGap==0,"home is legal on the boundary");
            Assert(p.Sensor==new Point(2310,2230),"IMU offset");
            p.YawMd=90000;
            Assert(Math.Abs(p.Sensor.X-2270)<.01 && Math.Abs(p.Sensor.Y-2310)<.01,"rotated offset");
            p.YawMd=1000;
            Assert(p.Hazard.Contains("越界"),"corner outside");
            p.X=1200; p.Y=1200; p.YawMd=45000;
            Assert(!p.Touches(new Rect(1370,1370,10,10)),"avoid rotated bounding box false positive");
            p.YawMd=0;
            Assert(p.Touches(new Point(1375,1200)) && !p.Touches(new Point(1376,1200)),"post tangency");
            Assert(!p.Touches(new Point(1370,1360)),"post near corner");
            p.X=400; p.Y=750;
            Assert(p.Hazard.Contains("禁区"),"rectangle tangency");
            p.X=2250; p.Y=150;
            Assert(p.Hazard.Contains("启停"),"wrong zone");
            p.Zone=2;
            Assert(p.Hazard=="","zone 2 start");
            const string head="FIELD mode=auto state=running run=18 zone=1 imu=1 ";
            Assert(FieldPose.Parse(new Frame(head+"t=1 x=2 y=3 yaw_md=4 n=2 p=4B04B0"))==null,"truncated map");
            var profile=new RaceProfile();
            string file=Environment.GetEnvironmentVariable("GX_TEST_PROFILE");
            if(!String.IsNullOrEmpty(file)) {
                profile.Load(file);
                Console.WriteLine("Validated GX2 hash "+profile.Hash);
            }
            long now=0;
            var page=new RacePage(line=>{throw new Exception("display sent a command");},()=>true,profile,s=>{},()=>now);
            var track=page.Field;
            page.Receive(new Frame("RACE mode=auto state=running x=2250 y=2250 ex=2125 ey=1700 posts=1"),now);
            Assert(track.Pose.Legacy && track.Pose.Y==1700 && !track.Pose.HasHeading,"legacy moving estimate");
            for(int i=0;i<9;i++) {
                now+=200;
                page.Receive(new Frame(head+"t="+now+" x=2125 y="+(2250-i*125)+" yaw_md=-1500 n=1 p=4B04B0"),now);
            }
            Assert(track.Pose.Posts[0]==new Point(1200,1200) && track.Trail.Count==9,"live track");
            const string race="RACE mode=auto state=running stage=go_qr batch=1 item=0 action=drive color=0 "+
                "pick=0 put=0 ms=6200 code=- error=- x=2125 y=2250 posts=1 ixy=off ";
            page.Receive(new Frame(race+"ex=2125 ey=1250"),now);
            bool capture=Environment.GetEnvironmentVariable("GX_MAP_PREVIEW")=="1";
            if(capture) {
                using(Stream layout=Assembly.GetExecutingAssembly().GetManifestResourceStream("Shell.xaml")) {
                    var shell=(Window)XamlReader.Load(layout);
                    page.View.Resources=shell.Resources;
                    page.View.SetValue(TextBlock.FontFamilyProperty,new FontFamily("Microsoft YaHei UI"));
                }
                Render(page,"field_live",850);
            }
            now+=200;
            var collision=new Frame(head+"t="+now+" x=1375 y=1200 yaw_md=0 n=1 p=4B04B0");
            page.Receive(new Frame(race.Replace("go_qr","go_store").Replace("y=2250","y=1200")+"ex=1375 ey=1200"),now);
            page.Receive(collision,now);
            Assert(track.Pose.Hazard.Contains("障碍柱"),"post collision");
            if(capture) Render(page,"field_alarm",700);
            now+=800;
            page.Receive(collision,now);
            page.Tick(now);
            Assert(track.Stale(now),"duplicate status is not fresh");
            page.Receive(new Frame("RACE mode=chassis state=armed zone=2"),now);
            Assert(track.Pose==null && track.Zone==2 && track.Trail.Count==0,"rearm clears map");
            page.Reset();
            Console.WriteLine("PASS field map geometry, serial updates, stale, reset and zone switch");
        }
    }
}
