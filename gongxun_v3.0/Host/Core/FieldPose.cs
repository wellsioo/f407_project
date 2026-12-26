using System;
using System.Collections.Generic;
using System.Globalization;
using System.Windows;

namespace Gongxun.Host
{
    // Millimetres, bottom-left origin. The profile's body_mm is the planner's
    // single square parameter. The display uses the measured rectangle.
    internal sealed class FieldPose
    {
        public const double HalfLength=150, HalfWidth=140, PostRadius=25, Side=2400;
        public int X, Y, Zone, YawMd;
        public uint Run, Stamp;
        public string Mode, State;
        public bool HasHeading, Legacy;
        public readonly List<Point> Posts = new List<Point>();
        public double Degrees { get { return YawMd/1000.0; } }
        private double C { get { return Math.Cos(Degrees*Math.PI/180); } }
        private double S { get { return Math.Sin(Degrees*Math.PI/180); } }
        public Point Sensor { get { return new Point(X+60*C+20*S,Y+60*S-20*C); } }
        public double EdgeGap {
            get {
                double w=HalfLength*Math.Abs(C)+HalfWidth*Math.Abs(S);
                double h=HalfLength*Math.Abs(S)+HalfWidth*Math.Abs(C);
                return Math.Min(Math.Min(X,Side-X)-w,Math.Min(Y,Side-Y)-h);
            }
        }

        // Separating axes of the robot and the axis-aligned field obstacle.
        public bool Touches(Rect r)
        {
            double w=r.Width/2, h=r.Height/2, x=r.X+w-X, y=r.Y+h-Y;
            double c=C, s=S, a=Math.Abs(c), b=Math.Abs(s);
            return Math.Abs(x)<=w+HalfLength*a+HalfWidth*b+1e-7 &&
                   Math.Abs(y)<=h+HalfLength*b+HalfWidth*a+1e-7 &&
                   Math.Abs(c*x+s*y)<=HalfLength+w*a+h*b+1e-7 &&
                   Math.Abs(-s*x+c*y)<=HalfWidth+w*b+h*a+1e-7;
        }

        public bool Touches(Point post)
        {
            double x=post.X-X, y=post.Y-Y;
            double dx=Math.Max(0,Math.Abs(C*x+S*y)-HalfLength);
            double dy=Math.Max(0,Math.Abs(-S*x+C*y)-HalfWidth);
            return dx*dx+dy*dy<=PostRadius*PostRadius+1e-7;
        }

        // Keep synchronized with the unpadded geometry in Mission/route.c.
        internal static readonly Rect[] Fixed = {
            new Rect(550,1400,450,450),new Rect(1400,1400,450,450),
            new Rect(550,550,450,450),new Rect(1400,550,450,450),
            new Rect(0,910,150,580),new Rect(910,0,580,150),new Rect(950,2315,500,85)
        };
        internal static Rect Home(int zone) { return new Rect(2100,zone==1 ? 2100 : 0,300,300); }

        public string Hazard {
            get {
                var alarms=new List<string>();
                if (EdgeGap < -1e-7) alarms.Add("车身越界");
                for (int i=0;i<Fixed.Length;i++) if (Touches(Fixed[i]))
                    alarms.Add(i<4 ? "触碰禁区" : i==4 ? "触碰暂存区" : i==5 ? "触碰粗加工区" : "进入转盘范围");
                if (Touches(Home(3-Zone))) alarms.Add("进入另一启停区");
                if (Posts.Exists(Touches)) alarms.Add("触碰障碍柱");
                return String.Join(" · ",alarms);
            }
        }

        public static FieldPose Parse(Frame f)
        {
            var p = new FieldPose { Mode=f.Get("mode"), State=f.Get("state") };
            int count;
            string list=f.Get("p");
            if (f.Type!="FIELD" || (p.Mode!="auto" && p.Mode!="chassis" && p.Mode!="dry") ||
                (!(p.Mode=="chassis" && p.State=="idle" && f.Get("imu")=="0") && p.State!="running" && p.State!="done" && p.State!="fault") ||
                !uint.TryParse(f.Get("run"),out p.Run) || !uint.TryParse(f.Get("t"),out p.Stamp) ||
                !int.TryParse(f.Get("zone"),out p.Zone) || (p.Zone!=1 && p.Zone!=2) ||
                !int.TryParse(f.Get("x"),out p.X) || !int.TryParse(f.Get("y"),out p.Y) ||
                !int.TryParse(f.Get("yaw_md"),out p.YawMd) || Math.Abs((long)p.YawMd)>180000 ||
                (f.Get("imu")!="1" && f.Get("imu")!="0") ||
                !int.TryParse(f.Get("n"),out count) || count<0 || count>24 ||
                (count==0 ? list!="-" : list.Length!=6*count)) return null;
            p.HasHeading=f.Get("imu")=="1";
            for (int i=0;i<count;i++) {
                int v;
                if (!int.TryParse(list.Substring(6*i,6),NumberStyles.AllowHexSpecifier,
                                  CultureInfo.InvariantCulture,out v)) return null;
                if ((v>>12)>2400 || (v&4095)>2400) return null;
                p.Posts.Add(new Point(v>>12,v&4095));
            }
            return p;
        }
    }

    internal sealed class FieldTrack
    {
        public FieldPose Pose { get; private set; }
        public readonly List<Point> Trail = new List<Point>();
        public long Received { get; private set; }
        public int Zone=1;
        public bool Stale(long now) { return Pose!=null && Pose.State=="running" && now-Received>=750; }

        public void Clear()
        {
            Pose=null;
            Trail.Clear();
        }

        public bool Receive(Frame f,long now)
        {
            FieldPose next;
            if (f.Type=="FIELD") {
                next=FieldPose.Parse(f);
                if (next==null) return false;
                if (Pose!=null && !Pose.Legacy && next.Run==Pose.Run && next.Mode==Pose.Mode &&
                    unchecked((int)(next.Stamp-Pose.Stamp))<=0) return false;
            } else if (f.Type=="RACE" && f.Get("state")!="—") {
                string mode=f.Get("mode"),state=f.Get("state");
                int z;
                if (int.TryParse(f.Get("zone"),out z) && (z==1 || z==2)) Zone=z;
                if (state=="armed" || state=="idle" || (mode!="auto" && mode!="chassis" && mode!="dry")) {
                    Clear();
                    return true;
                }
                // Legacy frames do not carry measured yaw or post coordinates.
                // Never draw the last completed waypoint as a live measurement.
                if (Pose!=null && !Pose.Legacy && Pose.Mode==mode) return false;
                next=new FieldPose { Mode=mode, State=state, Zone=Zone, Legacy=true };
                if (!int.TryParse(f.Get(mode=="dry" ? "x" : "ex"),out next.X) ||
                    !int.TryParse(f.Get(mode=="dry" ? "y" : "ey"),out next.Y)) {
                    Clear();
                    return true;
                }
            } else return false;

            if (Pose==null || Pose.Run!=next.Run || Pose.Mode!=next.Mode || Pose.Legacy!=next.Legacy ||
                (Pose.State!="running" && next.State=="running")) Trail.Clear();
            if (Pose!=null && now-Received>=750) Trail.Clear();
            Pose=next;
            Received=now;
            Zone=next.Zone;
            Point point=new Point(next.X,next.Y);
            if (Trail.Count==0 || (point-Trail[Trail.Count-1]).LengthSquared>=16) Trail.Add(point);
            if (Trail.Count>600) Trail.RemoveAt(0);
            return true;
        }
    }
}
