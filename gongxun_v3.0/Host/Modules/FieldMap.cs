using System;
using System.Globalization;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;

namespace Gongxun.Host
{
    internal sealed class FieldDrawing : FrameworkElement
    {
        private readonly FieldTrack track;
        private readonly RaceProfile profile;
        private static readonly Brush Floor=UI.Color("#0D1824"), GridLine=UI.Color("#203043"),
            Block=UI.Color("#25364A"), Hatch=UI.Color("#30445B"), Stop=UI.Color("#FF535F"),
            Trail=UI.Color("#51BAAA"), Purple=UI.Color("#B49EFA"), Ink=UI.Color("#081929");
        private static readonly Typeface Font=new Typeface("Microsoft YaHei UI");
        public bool Stale;

        public FieldDrawing(FieldTrack track,RaceProfile profile)
        {
            this.track=track;
            this.profile=profile;
            Width=Height=336;
            ClipToBounds=true;
            ToolTip="左下角为原点，向右 +X，向上 +Y。箭头指向车头，车体边缘紫点标明机械臂所在的左侧，白点为 IMU。";
        }

        private const double K=0.12;
        private static Point At(double x,double y) { return new Point(32+x*K,306-y*K); }
        private static Rect Box(Rect r) { return new Rect(At(r.Left,r.Top),At(r.Right,r.Bottom)); }
        private void Label(DrawingContext dc,string text,Point centre,Brush ink,double size=11)
        {
            var label=new FormattedText(text,CultureInfo.CurrentCulture,FlowDirection.LeftToRight,Font,size,ink,VisualTreeHelper.GetDpi(this).PixelsPerDip);
            dc.DrawText(label,new Point(centre.X-label.Width/2,centre.Y-label.Height/2));
        }

        protected override void OnRender(DrawingContext dc)
        {
            var pose=track.Pose;
            bool warning=pose!=null && pose.Hazard!="";
            var frame=new Rect(32,18,288,288);
            dc.DrawRectangle(Floor,null,frame);
            var grid=new Pen(GridLine,0.8);
            for(int i=0;i<=2400;i+=300) {
                Point x=At(i,0), y=At(0,i);
                dc.DrawLine(grid,x,At(i,2400));
                dc.DrawLine(grid,y,At(2400,i));
                if(i%600==0) {
                    Label(dc,i.ToString(),new Point(x.X,319),UI.Muted,10);
                    Label(dc,i.ToString(),new Point(14,y.Y),UI.Muted,10);
                }
            }
            Label(dc,"Y ↑",new Point(15,5),UI.Accent,10);
            Label(dc,"X →",new Point(319,332),UI.Accent,10);
            for (int i=0;i<FieldPose.Fixed.Length;i++) {
                var r=FieldPose.Fixed[i];
                Rect b=Box(r);
                bool hit=pose!=null && pose.Touches(r);
                dc.DrawRectangle(hit ? UI.Color("#762F40") : i<4 ? Block : UI.Color("#40436A"),
                                 new Pen(hit ? Stop : i<4 ? Hatch : Purple,1),b);
                if (i<4) {
                    dc.PushClip(new RectangleGeometry(b));
                    for (int t=-54;t<54;t+=9)
                        dc.DrawLine(new Pen(hit ? Stop : Hatch,1),new Point(b.X+t,b.Bottom),new Point(b.X+t+54,b.Top));
                    dc.Pop();
                    Label(dc,"禁区",new Point(b.X+b.Width/2,b.Y+b.Height/2),hit ? UI.Light : UI.Muted);
                }
            }
            for (int z=1;z<=2;z++) {
                Rect r=FieldPose.Home(z);
                bool active=z==track.Zone, hit=!active && pose!=null && pose.Touches(r);
                Rect b=Box(r);
                dc.DrawRectangle(hit ? UI.Color("#762F40") : active ? UI.Color("#174664") : Block,
                                 new Pen(hit ? Stop : active ? UI.Accent : UI.Muted,1),b);
                Label(dc,z+"区",new Point(b.X+18,b.Y+18),active ? UI.Accent : UI.Muted);
            }
            string[] stations={"扫码","原料","粗加工","暂存"};
            for (int i=0;i<4;i++) {
                Point d=At(profile["dock["+i+"].x"].Value,profile["dock["+i+"].y"].Value);
                dc.DrawEllipse(Purple,null,d,3,3);
                Label(dc,stations[i],new Point(d.X,d.Y+(d.Y<40 ? 13 : -13)),Purple);
            }
            dc.DrawRectangle(null,new Pen(warning ? Stop : UI.Color("#56718B"),warning ? 2 : 1),frame);
            if(pose==null) return;
            var path=new Pen(Stale ? UI.Muted : Trail,1.7);
            dc.PushClip(new RectangleGeometry(frame));
            for (int i=1;i<track.Trail.Count;i++) {
                var a=track.Trail[i-1]; var b=track.Trail[i];
                dc.DrawLine(path,At(a.X,a.Y),At(b.X,b.Y));
            }
            dc.Pop();
            foreach(var post in pose.Posts) {
                var d=At(post.X,post.Y);
                bool hit=pose.Touches(post);
                dc.DrawEllipse(null,new Pen(hit ? Stop : UI.Gold,1),d,6,6);
                dc.DrawEllipse(hit ? Stop : UI.Gold,null,d,K*FieldPose.PostRadius,K*FieldPose.PostRadius);
            }
            Point centre=At(pose.X,pose.Y);
            // A fully out-of-view vehicle gets a marker on the nearest edge.
            if(centre.X<-10 || centre.Y<-10 || centre.X>350 || centre.Y>350) {
                centre=new Point(Math.Max(32,Math.Min(320,centre.X)),Math.Max(18,Math.Min(306,centre.Y)));
                dc.DrawEllipse(Stop,null,centre,9,9);
                Label(dc,"!",centre,Ink,14);
                return;
            }
            Brush car=warning ? Stop : Stale ? UI.Muted : pose.HasHeading || pose.Mode=="dry" ? UI.Mint : UI.Gold;
            dc.PushTransform(new TranslateTransform(centre.X,centre.Y));
            dc.PushTransform(new RotateTransform(-pose.Degrees));
            dc.DrawRectangle(car,new Pen(Ink,1.5),new Rect(-18,-16.8,36,33.6));
            var arrow=new Pen(Ink,2.6);
            dc.DrawLine(arrow,new Point(-10,0),new Point(10,0));
            dc.DrawLine(arrow,new Point(4,-6),new Point(11,0));
            dc.DrawLine(arrow,new Point(4,6),new Point(11,0));
            // 车头为本地 +X，车左在 WPF 图形坐标里朝上。
            dc.DrawEllipse(Purple,new Pen(Ink,1),new Point(0,-15),4,4);
            dc.Pop();
            dc.Pop();
            Point imu=pose.Sensor;
            dc.DrawEllipse(Brushes.White,new Pen(Ink,1),At(imu.X,imu.Y),2.55,2.55);
        }
    }

    internal sealed partial class RacePage
    {
        internal readonly FieldTrack Field=new FieldTrack();
        private FieldDrawing drawing;
        private readonly TextBlock mapTitle=UI.Text("场地地图",16);
        private readonly TextBlock mapState=UI.Text("",13);
        private readonly TextBlock coordinates=UI.Text("",18,UI.Light);
        private readonly TextBlock mapDetails=UI.Text("",12,UI.Muted);
        private readonly Border mapAlert=new Border { CornerRadius=new CornerRadius(5), Padding=new Thickness(10,6,10,6) };

        private void BuildField(StackPanel info)
        {
            var grid=new Grid();
            grid.ColumnDefinitions.Add(new ColumnDefinition { Width=GridLength.Auto });
            grid.ColumnDefinitions.Add(new ColumnDefinition());
            drawing=new FieldDrawing(Field,profile);
            var scale=new Viewbox { Child=drawing,Width=278,Height=278,VerticalAlignment=VerticalAlignment.Top };
            var data=new StackPanel { Margin=new Thickness(16,5,0,5),VerticalAlignment=VerticalAlignment.Center };
            var titleRow=new DockPanel();
            var zoom=UI.Button("放大地图",delegate {});
            zoom.MinHeight=26;
            zoom.Padding=new Thickness(9,2,9,2);
            zoom.Margin=new Thickness(0);
            DockPanel.SetDock(zoom,Dock.Right);
            zoom.Click+=delegate {
                bool big=scale.Width==278;
                scale.Width=scale.Height=big ? Math.Max(316,Math.Min(540,grid.ActualWidth-255)) : 278;
                zoom.Content=big ? "还原" : "放大地图";
            };
            titleRow.Children.Add(zoom);
            titleRow.Children.Add(mapTitle);
            mapTitle.FontWeight=FontWeights.SemiBold;
            mapAlert.Margin=new Thickness(0,8,0,8);
            mapAlert.Child=mapState;
            coordinates.FontFamily=UI.Mono;
            mapDetails.Margin=new Thickness(0,4,0,9);
            coordinates.TextWrapping=mapState.TextWrapping=mapDetails.TextWrapping=TextWrapping.Wrap;
            data.Children.Add(titleRow);
            data.Children.Add(mapAlert);
            data.Children.Add(coordinates);
            data.Children.Add(mapDetails);
            var legend=new WrapPanel();
            foreach (var tag in new[]{UI.Text("→ 车头    ",12,UI.Mint),UI.Text("● 车左机械臂    ",12,UI.Color("#B49EFA")),UI.Text("● IMU    ",12),
                     UI.Text("● 工位    ",12,UI.Color("#B49EFA")),UI.Text("◉ 障碍柱    ",12,UI.Gold),
                     UI.Text("▨ 禁区",12,UI.Muted)}) legend.Children.Add(tag);
            data.Children.Add(legend);
            data.Children.Add(new Border {Height=1,Background=UI.Border,Margin=new Thickness(0,10,0,10)});
            data.Children.Add(info);
            Grid.SetColumn(data,1);
            grid.Children.Add(scale);
            grid.Children.Add(data);
            var box=UI.Box(grid);
            box.Margin=new Thickness(0,2,0,10);
            View.Children.Insert(View.Children.IndexOf(legResult)+1,box);
            RefreshField(clock());
        }

        private void RefreshField(long now)
        {
            if (drawing==null) return;
            var p=Field.Pose;
            bool stale=Field.Stale(now);
            drawing.Stale=stale;
            drawing.InvalidateVisual();
            mapTitle.Text="场地地图   ·   "+Field.Zone+" 区";
            string alarm=p==null ? "" : p.Hazard;
            bool missing=p!=null && p.Mode!="dry" && !p.HasHeading;
            bool caution=p==null || missing || stale || p.Mode=="dry" || p.Mode=="chassis";
            mapAlert.Background=alarm!="" ? UI.Color("#762536") : caution ? UI.Subtle : UI.Current;
            mapState.Foreground=alarm!="" ? UI.Color("#FFB8B8") : caution ? UI.Gold : UI.Mint;
            string state=p==null ? "等待场地坐标" : p.State=="fault" ? "中止前位置" :
                p.State=="idle" ? "本轮柱位预览 · 未发车" : p.State=="done" ? "终点记录" : stale ? "数据已过期" : p.Mode=="dry" ? "演练路径点" : "实车估计";
            mapState.Text=state+(alarm!="" ? "  ·  "+alarm : p==null ? "" :
                stale ? "  ·  保留最后一次估计" : missing ? "  ·  航向未知，按 0° 示意" :
                "  ·  未触碰已知障碍");
            coordinates.Text=p==null ? "X —    Y —    航向 —" :
                String.Format("X {0}   Y {1} mm   {2}",p.X,p.Y,p.HasHeading ? p.Degrees.ToString("0.0")+"°" : "—");
            string note=p==null ? "2400 × 2400 mm    车身 300 × 280 mm\n白点为车心前方 60 mm、右侧 20 mm 处的 IMU" :
                String.Format("{0} {1:0.#} mm    {2}\n{3}",p.EdgeGap < -1e-7 ? "越界" : "距场边",Math.Abs(p.EdgeGap),
                    p.Legacy ? "无柱心坐标" : "障碍柱 "+p.Posts.Count+" 根",
                    p.Mode=="dry" ? "模拟位置，按车头朝 +X 显示" : missing ? "缺少 IMU 航向，碰撞判断仅供参考" :
                    p.Mode=="chassis" && p.Posts.Count==0 ? "空场模式仅检查固定区域，不会自动停车" : "按回传地图估算，不会自动停车");
            if (profile["body_mm"].Value<300)
                note+="\n规划参数 "+profile["body_mm"].Value+" mm 小于实测车长，地图按 300 mm 检查";
            mapDetails.Text=note;
        }
    }
}
