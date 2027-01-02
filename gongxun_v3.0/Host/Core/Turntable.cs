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
            return StoppedPosition(axis,await command("arm "+axis+" read","ARM id="+axis+" state=read"));
        }

        private int StoppedPosition(int axis,Frame f)
        {
            int rel;
            if(f.Get("rpm")!="0" || !int.TryParse(f.Get("rel"),out rel))
                throw new InvalidDataException(axis+" 轴未停稳或缺少相对基准");
            CheckAxis(axis,rel);
            return rel;
        }

        private bool AtTarget(int axis,int actual,int target)
        {
            return Math.Abs((long)actual-target)<=P("axis_tol["+(axis-5)+"]");
        }

        private async Task<bool> AtObservation(int axis,int target)
        {
            for(int i=0;i<2;i++) {
                Frame f=await command("arm "+axis+" read","ARM id="+axis+" state=read");
                int flags;
                if(!AtTarget(axis,StoppedPosition(axis,f),target) ||
                   !int.TryParse(f.Get("flags"),out flags) || (flags & 0x3F8F)!=0x0303)return false;
            }
            return true;
        }

        internal Task RawView() { return PrepareRawView(false); }

        private async Task PrepareRawView(bool afterRelease)
        {
            CheckAxis(6,P("safe_lift"));
            CheckAxis(5,P("pose[0].rotate"));
            CheckAxis(7,P("pose[0].reach"));
            int rotate=P("pose[0].rotate"),reach=P("pose[0].reach");
            bool turn=afterRelease || !await AtObservation(5,rotate);
            bool extend=afterRelease || !await AtObservation(7,reach);
            await Raise();
            if(FixedTray)await SelectTray(1);
            if(turn)await Axis(5,rotate);
            if(extend)await Axis(7,reach);
            // Within this same batch, release already opened the gripper and
            // waited for it before lifting. Always open for a new invocation.
            if(!afterRelease)await Servo(0,P("open_us"));
        }

        private int Fixed(string key) { return Round(v["raw_fixed_"+key]); }

        internal const int FixedFrameWidth=640,FixedFrameHeight=480;

        internal static bool ValidFixedWindow(double x,double y,double tol)
        {
            return x>=0 && x<FixedFrameWidth && y>=0 && y<FixedFrameHeight &&
                   tol>=1 && tol<=FixedFrameWidth;
        }

        private string FixedQuery(bool measure)
        {
            int x=measure?320:Fixed("x"),y=measure?240:Fixed("y");
            int low=measure?20:Fixed("min"),high=measure?140:Fixed("max");
            int tol=measure?100:Round(v["pick_tol"]),ms=Fixed("ms");
            if(!ValidFixedWindow(x,y,tol) || low<1 || high<low || high>FixedFrameHeight/2 || ms<0 || ms>1000)
                throw new InvalidDataException("请核对固定抓取中心、窗口、半径和停稳时间");
            return "/fixed?x="+x+"&y="+y+"&tol="+tol+"&rmin="+low+"&rmax="+high+
                   "&confidence="+P("confidence")+"&still_ms="+ms;
        }

        internal void CheckFixed()
        {
            FixedQuery(false);
            CheckAxis(5,P("pose[0].rotate")); CheckAxis(7,P("pose[0].reach"));
            CheckAxis(6,P("safe_lift")); CheckAxis(6,P("pose[0].lift"));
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
                m.X<0 || m.X>=FixedFrameWidth || m.Y<0 || m.Y>=FixedFrameHeight ||
               m.Radius<(measure?20:Fixed("min")) || m.Radius>(measure?140:Fixed("max")) ||
               Math.Max(Math.Abs(m.X-(measure?320:Fixed("x"))),Math.Abs(m.Y-(measure?240:Fixed("y"))))
                   >(measure?100:Round(v["pick_tol"])))
                throw new InvalidDataException("固定取料回报超出观察窗口");
            return m;
        }

        // The stopped frame is the last unobstructed view before descent.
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

        // The Pi owns the physical slots. A QR item number never selects the servo.
        private string tray;
        internal static string TrayDigits(string reply)
        {
            if(reply==null || reply.Length!=8 || !reply.StartsWith("TRAY ") ||
               reply.Skip(5).Any(c=>c<'0' || c>'6') ||
               reply.Skip(5).Where(c=>c!='0').GroupBy(c=>c).Any(g=>g.Count()!=1))
                throw new InvalidDataException("树莓派车槽记录无效，请核对服务版本");
            return reply.Substring(5);
        }
        internal async Task ReadTray()
        {
            tray=TrayDigits(await pi("/tray"));
        }
        internal async Task CheckEmptyTray()
        {
            await ReadTray();
            if(tray!="000")throw new InvalidDataException("车槽已有记录，请核对实物，清空后再开始新一轮");
        }
        internal async Task ClearTray()
        {
            await ReadTray();
            await ChangeTray("clear",0,0);
        }
        private async Task ChangeTray(string op,int slot,int color)
        {
            string expected=op=="clear"?"000":tray.Remove(slot-1,1).Insert(slot-1,op=="place"?"0":color.ToString());
            string result=TrayDigits(await pi("/tray?op="+op+"&before="+tray+"&slot="+slot+"&color="+color));
            if(result!=expected)throw new IOException("树莓派车槽更新不符，请读取记录并核对实物");
            tray=result;
        }
        internal async Task PickByColor(int[] slots,bool single=false,bool race=false)
        {
            if(slots.Length!=3 || slots.Any(c=>c<0 || c>6))throw new InvalidDataException("槽号或颜色无效");
            int[] pending=(int[])slots.Clone();
            int count=pending.Count(c=>c!=0);
            if(count==0 || pending.Where(c=>c!=0).Distinct().Count()!=count)
                throw new InvalidDataException("请指定不重复的待抓颜色");
            CheckFixed();
            trayParked=false;
            lifted=null;
            if(race)await CheckEmptyTray();
            else await ReadTray();
            if(tray.TrimStart('0').Contains("0"))
                throw new InvalidDataException("当前车槽不符合 3、2、1 入槽顺序，请核对实物和记录");
            foreach(char c in tray.Where(c=>c!='0')) {
                int index=Array.IndexOf(pending,c-'0');
                if(index<0)throw new InvalidDataException("已有车槽颜色与本轮不符，请核对记录");
                pending[index]=0;
                --count;
            }
            if(count==0)throw new InvalidDataException("本轮已装满，请先清空实物再清记录");
            for(int i=0;i<(single?1:count);i++) {
                int slot=tray.LastIndexOf('0')+1;
                await PrepareRawView(i!=0);
                note("固定观察 · 等待物料在夹爪下停稳");
                var hit=await WaitForMaterial(pending);
                token.ThrowIfCancellationRequested();
                var cycle=Stopwatch.StartNew();
                await GripAt(P("pose[0].lift"),true);
                int index=Array.IndexOf(pending,hit.Color);
                long liftMs=cycle.ElapsedMilliseconds;
                note("已抬起 · "+Colors[hit.Color-1]+"色 → 槽 "+slot);
                await Above(slot,slot-1);
                note("判停后下降、夹紧、抬升 "+liftMs+" ms · 到槽上方 "+(cycle.ElapsedMilliseconds-liftMs)+" ms");
                await GripAt(P("pose["+slot+"].lift"),false);
                await ChangeTray("load",slot,hit.Color);
                pending[index]=0;
                note(Colors[hit.Color-1]+"色放入槽 "+slot+" 的指令已完成，请核实物料");
            }
        }
    }
}
