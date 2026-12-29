using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Threading.Tasks;

namespace Gongxun.Host
{
    internal sealed partial class RoadRun
    {
        internal bool TrackRace;
        // Validate the entire trip before folding or moving. A scan or race
        // response must never trigger a pickup from the travel-only button.
        internal static void CheckRawRoute(string[] lines,int zone,int x,int y)
        {
            int px=2250,py=zone==1?2250:150;
            if((zone!=1 && zone!=2) || lines.Length<2 || lines[0]!="START "+px+" "+py+" 0")
                throw new InvalidDataException("转盘路线起点与所选区域不符");
            foreach(string line in lines.Skip(1)) {
                var f=new Frame(line);
                int nx,ny;
                if(f.Type!="MOVE" || f.Words.Length!=4 || f.Word(3)!="0" ||
                   !int.TryParse(f.Word(1),out nx) || !int.TryParse(f.Word(2),out ny) ||
                   nx<0 || ny<0 || nx>2400 || ny>2400 || (nx==px)==(ny==py))
                    throw new InvalidDataException("转盘直达只接受保持 0° 航向的正交平移");
                px=nx;py=ny;
            }
            if(px!=x || py!=y)throw new InvalidDataException("路线终点与转盘停车坐标不符");
        }
        internal static readonly string[] Colors={"红","黄","蓝","绿","黑","浅蓝"};
        internal sealed class Material
        {
            public int X,Y,Radius,Score;
            public bool Still,Guide;
        }

        private int Raw(string key) { return Round(v["raw_"+key]); }

        internal async Task<int> ReadPosition(int axis)
        {
            Frame f=await command("arm "+axis+" read","ARM id="+axis+" state=read");
            int rel;
            if(f.Get("rpm")!="0" || !int.TryParse(f.Get("rel"),out rel))
                throw new InvalidDataException(axis+" 轴未停稳或缺少相对基准");
            CheckAxis(axis,rel);
            return rel;
        }

        internal async Task<int> RawView()
        {
            int height=Raw("lift");
            CheckAxis(6,height);
            CheckAxis(5,P("pose[0].rotate"));
            CheckAxis(7,P("pose[0].reach"));
            await Above(0);
            await Servo(0,P("open_us"));
            int actual=await MoveAxis(6,height);
            if(Math.Abs(actual-height)>2)throw new IOException("6 轴未到观察高度，请核对回读");
            return await ReadPosition(7);
        }

        internal async Task<Material> ObserveMaterial(int color,bool survey=false)
        {
            if(color<1 || color>6)throw new InvalidDataException("请选择目标颜色");
            int low=survey?12:Raw("rmin"),high=survey?200:Raw("rmax");
            string text=await pi("/track?color="+color+"&confidence="+P("confidence")+
                "&rmin="+low+"&rmax="+high+"&guide=1");
            token.ThrowIfCancellationRequested();
            string name=Colors[color-1]+"色";
            if(text=="MISS" || text=="AMBIGUOUS") {
                note(name+(text=="MISS"?" · 未发现，等待新帧":" · 多个候选，等待唯一目标"));
                return null;
            }
            string[] a=text.Split(' ');
            if(a.Length!=6 || (a[0]!="STILL" && a[0]!="MOVING" && a[0]!="GUIDE") || a[1]!=color.ToString(Inv))
                throw new InvalidDataException("未收到指定颜色的跟踪结果，请核对树莓派服务");
            var hit=new Material {Still=a[0]=="STILL",Guide=a[0]=="GUIDE",X=int.Parse(a[2]),Y=int.Parse(a[3]),
                                  Radius=int.Parse(a[4]),Score=int.Parse(a[5])};
            bool sizeOk=hit.Guide ? hit.Radius>=Math.Max(6,low/2.0) && hit.Radius<=1.6*high
                                  : hit.Radius>=low && hit.Radius<=high;
            if(hit.Score<P("confidence") || hit.Score>100 || !sizeOk
               || hit.X<0 || hit.Y<0 || hit.X>=640 || hit.Y>=480)
                throw new InvalidDataException("物料回报超出标定范围");
            if(hit.Guide) {
                note(name+" · 可见色块 ("+hit.X+", "+hit.Y+") · 仅引导靠近，待完整成像");
                return hit;
            }
            note(name+" · 中心 ("+hit.X+", "+hit.Y+") · 半径 "+hit.Radius+" px · "+hit.Score+
                 "% · "+(hit.Still?"停稳":"移动中")+
                 (survey && (hit.Radius<Raw("rmin") || hit.Radius>Raw("rmax"))?" · 半径超出取料设置，请调整范围":""));
            return hit;
        }

        private async Task<Material> Stationary(int color)
        {
            var hit=await ObserveMaterial(color);
            if(hit==null || !hit.Still)throw new IOException("标定时请停住转盘，确保一个目标色物料完整可见且半径在范围内");
            return hit;
        }

        private static double Determinant(double fx,double fy,double rx,double ry)
        {
            double det=fx*ry-fy*rx;
            double scale=Math.Sqrt((fx*fx+fy*fy)*(rx*rx+ry*ry));
            if(!(Math.Abs(det)>0.1*scale) || double.IsInfinity(det))
                throw new InvalidDataException("请用静止物料标定底盘前进与 7 轴伸出的像素响应，两方向须可区分");
            return det;
        }

        // The operator first centers a stationary material under the open claw.
        // Use measured displacements, never the command alone, to fit the two columns.
        internal async Task<double[]> CalibrateRaw(int color)
        {
            CheckRawSpeed();
            if(Math.Abs(await ReadPosition(6)-Raw("lift"))>2 || Math.Abs(await ReadPosition(5)-P("pose[0].rotate"))>2)
                throw new IOException("请先到记录的 5、6 轴观察位，或重新记录当前观察位");
            int reach=await ReadPosition(7);
            if(Math.Abs(reach-P("pose[0].reach"))>2)throw new IOException("请先回到记录的 7 轴观察位");
            int step=Raw("step");
            if(step==0)throw new InvalidDataException("7 轴标定步长不能为零");
            CheckAxis(7,checked(reach+step));
            var start=await Stationary(color);
            int end=await MoveAxis(7,reach+step);
            Material extended=await ObserveMaterial(color);
            int back=await MoveAxis(7,reach);
            if(extended==null || !extended.Still || Math.Abs(back-reach)>2 || end==reach)
                throw new IOException("伸缩标定未完成，请检查视野和 7 轴回读");
            var center=await Stationary(color);
            double distance=await Travel("f",10,Raw("rpm"));
            if(distance<=0)throw new IOException("未测到前进位移");
            Material forward=await ObserveMaterial(color);
            double residual=distance+await Relative(-distance,"f","b",Raw("rpm"));
            note("标定往返底盘估计残差 "+residual+" mm");
            if(forward==null || !forward.Still)
                throw new IOException("前进后物料不在稳定视野内，未更新标定");
            var returned=await Stationary(color);
            if(new[]{center,returned}.Any(m=>Math.Max(Math.Abs(m.X-start.X),Math.Abs(m.Y-start.Y))>v["pick_tol"]))
                throw new IOException("往返后物料未回到起始窗口，请检查转盘和车身位置");
            double fx=(forward.X-center.X)/distance,fy=(forward.Y-center.Y)/distance;
            double rx=(extended.X-start.X)/(double)(end-reach),ry=(extended.Y-start.Y)/(double)(end-reach);
            Determinant(fx,fy,rx,ry);
            return new[]{(double)start.X,start.Y,fx,fy,rx,ry};
        }

        private void CheckRawSpeed()
        {
            if(Raw("rpm")<5 || Raw("rpm")>P("travel_rpm") || v["pick_tol"]<=0 ||
               Raw("rmin")<=0 || Raw("rmax")<Raw("rmin"))
                throw new InvalidDataException("请核对跟踪转速、取料窗口和半径范围");
        }

        internal void CheckTrack()
        {
            CheckRawSpeed();
            CheckAxis(5,P("pose[0].rotate")); CheckAxis(7,P("pose[0].reach"));
            CheckAxis(6,Raw("lift")); CheckAxis(6,P("pose[0].lift"));
            if(Raw("x")<0 || Raw("y")<0 || Raw("x")>=640 || Raw("y")>=480)
                throw new InvalidDataException("请先标定 640×480 画面内的取料中心");
            Determinant(v["raw_fx"],v["raw_fy"],v["raw_rx"],v["raw_ry"]);
        }

        // One serial owner: reobserve after every completed correction, never
        // reuse a pre-motion image for the second axis or for descent.
        internal async Task<double> Follow(int color)
        {
            CheckTrack();
            int reach=await RawView();
            double fx=v["raw_fx"],fy=v["raw_fy"],rx=v["raw_rx"],ry=v["raw_ry"];
            double det=Determinant(fx,fy,rx,ry),offset=0;
            var timer=Stopwatch.StartNew();
            while(timer.ElapsedMilliseconds<P("seek_ms")) {
                token.ThrowIfCancellationRequested();
                var hit=await ObserveMaterial(color);
                if(timer.ElapsedMilliseconds>=P("seek_ms"))break;
                if(hit==null) { await pause(60,token); continue; }
                double x=Raw("x")-hit.X,y=Raw("y")-hit.Y;
                if(Math.Max(Math.Abs(x),Math.Abs(y))<=v["pick_tol"]) {
                    if(hit.Still) {
                        note(Colors[color-1]+"色停稳对准 · 底盘累计 "+offset+" mm · 7 轴 "+reach);
                        return offset;
                    }
                    continue;
                }
                double mm=(x*ry-y*rx)/det,pulses=(fx*y-fy*x)/det;
                // A visible fragment indicates direction, not the grasp centre.
                // Reacquire after a fractional correction on the dominant axis.
                double gain=hit.Guide?0.25:hit.Still?1:0.65;
                int f=Round(mm*gain),r=Round(pulses*gain);
                if(f==0 && r==0)throw new InvalidDataException("跟踪修正量过小，请核对像素响应");
                if(r!=0 && (f==0 || Math.Abs(pulses)*Math.Sqrt(rx*rx+ry*ry)>Math.Abs(mm)*Math.Sqrt(fx*fx+fy*fy))) {
                    int goal=checked(reach+r);
                    if(goal<P("axis[2].min") || goal>P("axis[2].max")) {
                        note("物料超出 7 轴行程，等待进入可抓区域");
                        await pause(80,token);
                        continue;
                    }
                    note("跟踪 · 7 轴 "+reach+" → "+goal+" 脉冲");
                    reach=await MoveAxis(7,goal);
                } else {
                    note("跟踪 · 底盘"+(f>0?"前进 ":"后退 ")+Math.Abs(f)+" mm");
                    offset+=await Relative(f,"f","b",Raw("rpm"));
                }
            }
            throw new IOException("等待目标停稳超时，未下爪。底盘累计 "+offset+" mm，先复核停车位置");
        }

        internal async Task<double> PickTracked(int color,int slot)
        {
            CheckTrack();
            if(slot<1 || slot>3 || color<1 || color>6)throw new InvalidDataException("颜色或槽号无效");
            note("准备抓取 "+Colors[color-1]+"色 → 槽 "+slot);
            await Axis(6,P("safe_lift"));
            await Servo(1,P("tray_us["+(slot-1)+"]"));
            double offset=await Follow(color);
            token.ThrowIfCancellationRequested();
            await Grip(0,true);
            await Above(slot);
            await Grip(slot,false);
            await Fold();
            double residual=offset+await Relative(-offset,"f","b",Raw("rpm"));
            note("槽 "+slot+" 入槽指令结束 · 底盘回位估计残差 "+residual+" mm，请核实物料");
            return residual;
        }

        internal async Task PickSequence(int[] order)
        {
            if(order.Length<1 || order.Length>3 || order.Any(n=>n<1 || n>6) ||
               order.Distinct().Count()!=order.Length)throw new InvalidDataException("请按顺序选择不同颜色");
            for(int i=0;i<order.Length;i++)await PickTracked(order[i],i+1);
        }
    }
}
