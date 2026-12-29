using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Threading.Tasks;

namespace Gongxun.Host
{
    internal sealed partial class RoadRun
    {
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
            public int Color,X,Y,Radius,Score;
        }

        internal async Task<int> ReadPosition(int axis)
        {
            Frame f=await command("arm "+axis+" read","ARM id="+axis+" state=read");
            int rel;
            if(f.Get("rpm")!="0" || !int.TryParse(f.Get("rel"),out rel))
                throw new InvalidDataException(axis+" 轴未停稳或缺少相对基准");
            CheckAxis(axis,rel);
            return rel;
        }

        // Same 146 encoder counts as Arm_Observe. Only reuse stopped feedback,
        // never the last commanded target or a receipt ACK.
        private bool AtTarget(int axis,int actual,int target)
        {
            return Math.Abs((long)actual-target)*65536L<=146L*P("axis["+(axis-5)+"].ppr");
        }

        private async Task<bool> AtObservation(int axis,int target)
        {
            int actual=await ReadPosition(axis);
            if(actual==target)return true;
            return AtTarget(axis,actual,target) && AtTarget(axis,await ReadPosition(axis),target);
        }

        internal Task RawView() { return PrepareRawView(null); }

        private async Task PrepareRawView(int? liftedAfterRelease)
        {
            CheckAxis(6,0);
            CheckAxis(5,P("pose[0].rotate"));
            CheckAxis(7,P("pose[0].reach"));
            // When already at the fixed station, do not retract and re-extend
            // just to start waiting. Keep the folded transit from the tray.
            if(liftedAfterRelease.HasValue && AtTarget(6,liftedAfterRelease.Value,P("safe_lift"))) {
                await Axis(7,P("folded_reach"));
                await ApproachFromRetracted(0);
            } else if(!await AtObservation(5,P("pose[0].rotate")) ||
                      !await AtObservation(7,P("pose[0].reach")))
                await Above(0);
            int actual=await MoveAxis(6,0);
            if(Math.Abs(actual)>2)throw new IOException("6 轴未回上电零位，实测 "+actual);
            // Within this same batch, release already opened the gripper and
            // waited for it before lifting. Always open for a new invocation.
            if(!liftedAfterRelease.HasValue)await Servo(0,P("open_us"));
        }

        private int Fixed(string key) { return Round(v["raw_fixed_"+key]); }

        private string FixedQuery(bool measure)
        {
            int x=measure?320:Fixed("x"),y=measure?240:Fixed("y");
            int low=measure?20:Fixed("min"),high=measure?140:Fixed("max");
            int tol=measure?100:Round(v["pick_tol"]),ms=Fixed("ms");
            if(x<0 || x>=640 || y<0 || y>=480 || low<1 || high<low || high>240 ||
                tol<1 || tol>640 || ms<0 || ms>1000)
                throw new InvalidDataException("请核对固定抓取中心、窗口、半径和停稳时间");
            return "/fixed?x="+x+"&y="+y+"&tol="+tol+"&rmin="+low+"&rmax="+high+
                   "&confidence="+P("confidence")+"&still_ms="+ms;
        }

        internal void CheckFixed()
        {
            FixedQuery(false);
            CheckAxis(5,P("pose[0].rotate")); CheckAxis(7,P("pose[0].reach"));
            CheckAxis(6,0); CheckAxis(6,P("pose[0].lift"));
        }

        private string lastObservation;
        internal async Task<Material> ObserveFixed(bool measure=false)
        {
            string reply=await pi(FixedQuery(measure));
            token.ThrowIfCancellationRequested();
            if(reply=="MISS" || reply=="MOVING" || reply=="AMBIGUOUS") {
                if(lastObservation!=reply)
                    note(reply=="MOVING"?"物料仍在移动":reply=="MISS"?"取料窗口内未识别到完整物料":"取料窗口内有多个候选");
                lastObservation=reply;
                return null;
            }
            lastObservation=null;
            string[] a=reply.Split(' ');
            if(a.Length!=6 || a[0]!="STOPPED")throw new InvalidDataException("未收到固定取料回报，请核对树莓派服务");
            var m=new Material {Color=int.Parse(a[1]),X=int.Parse(a[2]),Y=int.Parse(a[3]),
                                Radius=int.Parse(a[4]),Score=int.Parse(a[5])};
            if(m.Color<1 || m.Color>6 || m.Score<P("confidence") || m.Score>100 ||
               m.X<0 || m.X>=640 || m.Y<0 || m.Y>=480 ||
               m.Radius<(measure?20:Fixed("min")) || m.Radius>(measure?140:Fixed("max")) ||
               Math.Max(Math.Abs(m.X-(measure?320:Fixed("x"))),Math.Abs(m.Y-(measure?240:Fixed("y"))))
                   >(measure?100:Round(v["pick_tol"])))
                throw new InvalidDataException("固定取料回报超出观察窗口");
            return m;
        }

        // The stopped frame is the last unobstructed view. Keep it through
        // descent, then select the tray only once the load is raised.
        internal async Task<Material> WaitForMaterial(int[] pending)
        {
            var timer=Stopwatch.StartNew();
            int ignored=0;
            while(timer.ElapsedMilliseconds<P("seek_ms")) {
                token.ThrowIfCancellationRequested();
                var hit=await ObserveFixed();
                if(timer.ElapsedMilliseconds>=P("seek_ms"))break;
                if(hit!=null) {
                    if(pending==null || pending.Contains(hit.Color))return hit;
                    if(ignored!=hit.Color)note(Colors[hit.Color-1]+"色不在待放槽位内，等待下一件");
                    ignored=hit.Color;
                    await pause(35,token);
                }
                // /fixed already waits for a fresh frame on every request.
            }
            if(pending==null)throw new IOException("检测超时，取料窗口内未见唯一停稳物料");
            throw new IOException("固定取料等待超时，未下爪。待放颜色 "+string.Join("、",
                pending.Where(c=>c!=0).Select(c=>Colors[c-1])));
        }

        // Array index = physical tray slot. Zero means unused or completed.
        internal async Task PickByColor(int[] slots,bool single=false)
        {
            if(slots.Length!=3 || slots.Any(c=>c<0 || c>6))throw new InvalidDataException("槽号或颜色无效");
            int[] pending=(int[])slots.Clone();
            int count=pending.Count(c=>c!=0);
            if(count==0 || pending.Where(c=>c!=0).Distinct().Count()!=count)
                throw new InvalidDataException("每个待放颜色只能对应一个车槽");
            CheckFixed();
            int? liftedAfterRelease=null;
            for(int i=0;i<(single?1:count);i++) {
                await PrepareRawView(liftedAfterRelease);
                note("固定观察 · 等待物料在夹爪下停稳");
                var hit=await WaitForMaterial(pending);
                token.ThrowIfCancellationRequested();
                var cycle=Stopwatch.StartNew();
                int raised=await Grip(0,true);
                int index=Array.IndexOf(pending,hit.Color),slot=index+1;
                if(!AtTarget(6,raised,P("safe_lift")))
                    raised=await MoveAxis(6,P("safe_lift"));
                if(!AtTarget(6,raised,P("safe_lift")))
                    throw new IOException("6 轴抬升回读偏离目标，实测 "+raised);
                long liftMs=cycle.ElapsedMilliseconds;
                note("已抬起 · "+Colors[hit.Color-1]+"色 → 槽 "+slot);
                // The tray can index while the raised arm retracts. Keep a single
                // serial writer and finish both before swinging over the tray.
                await Servo(1,P("tray_us["+index+"]"),()=>Axis(7,P("folded_reach")));
                note("判停后下降、夹紧、抬升 "+liftMs+" ms · 转槽与收回 "+(cycle.ElapsedMilliseconds-liftMs)+" ms");
                await ApproachFromRetracted(slot);
                liftedAfterRelease=await Grip(slot,false);
                pending[index]=0;
                note(Colors[hit.Color-1]+"色放入槽 "+slot+" 的指令已完成，请核实物料");
            }
        }
    }
}
