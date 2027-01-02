using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace Gongxun.Host
{
    // Only one active owner can request motion. Each step consumes its own terminal reply.
    internal sealed partial class RoadRun
    {
        private readonly RaceProfile p;
        private readonly Func<int,CancellationToken,Task> pause;
        private readonly IDictionary<string,double> v;
        private readonly Func<string,string,Task<Frame>> command;
        private readonly Func<string,Task<string>> pi;
        private readonly Action<string> note;
        private readonly CancellationToken token;
        private readonly Action<double,double,double> position;
        private readonly static CultureInfo Inv=CultureInfo.InvariantCulture;
        public RoadRun(RaceProfile profile, IDictionary<string,double> options,
            Func<string,string,Task<Frame>> exchange, Func<string,Task<string>> request,
            Action<string> report, Action<double,double,double> pose, CancellationToken cancellation, Func<int,CancellationToken,Task> delay=null)
        {
            p=profile; v=options; command=exchange; pi=request; note=report;
            position=pose; token=cancellation; pause=delay??Task.Delay;
        }
        private int P(string key) { return p[key].Value; }
        // The initial position is not necessarily the previous command's endpoint.
        // Budget a full calibrated stroke, plus time for the final stationary samples.
        internal static int AxisWaitMs(RaceProfile profile,int id,int rpm)
        {
            string a="axis["+(id-5)+"].";
            long stroke=profile[a+"max"].Value-profile[a+"min"].Value;
            long rate=(long)profile[a+"ppr"].Value*rpm;
            if(rate<=0 || stroke<=0)throw new InvalidDataException("请核对轴行程、转速与每圈脉冲");
            long trim=profile["trim_span["+(id-5)+"]"].Value;
            long settle=id==7 ? profile["reach_settle_ms"].Value : 0;
            // Both the main travel and a single correction may need ramp and settling time.
            return checked((int)Math.Max(68000L,16000L+2*settle+((stroke+trim)*60000L+rate-1)/rate));
        }
        private static int Round(double d) { return checked((int)Math.Round(d,MidpointRounding.AwayFromZero)); }
        private static double Number(string s) { return double.Parse(s,Inv); }
        private static double Wrap(double d) { return d-360*Math.Floor((d+180)/360); }

        public async Task Upload(bool save)
        {
            await command("cfg begin","PARAM state=begin");
            foreach(var f in p.Fields) {
                token.ThrowIfCancellationRequested();
                await command("cfg set "+f.Key+" "+f.Value,"PARAM state=set key="+f.Key+" value="+f.Value);
            }
            Frame header=await command("cfg bench "+p.Hash,"PARAM state=bench");
            if(header.Get("hash")!=p.Hash.ToString() || header.Get("teach")!="1")
                throw new InvalidDataException("下位机参数哈希不一致");
            if(save) {
                header=await command("cfg save "+p.Hash+" "+p.MeasuredMask+" 3","PARAM state=saved");
                if(header.Get("saved")!=p.Hash.ToString()) throw new InvalidDataException("Flash 回读不一致");
            }
        }
        internal static string AxisProblem(RaceProfile profile,int id,int target)
        {
            string a="axis["+(id-5)+"].";
            int min=profile[a+"min"].Value,max=profile[a+"max"].Value;
            if(target<min || target>max)
                return id+" 轴目标 "+target+" 超出全局行程 "+min+" … "+max;
            return null;
        }
        private void CheckAxis(int id,int target)
        {
            string problem=AxisProblem(p,id,target);
            if(problem!=null)throw new InvalidDataException(problem);
        }
        public async Task Axis(int id,int target)
        {
            await MoveAxis(id,target);
        }
        private async Task<int> MoveAxis(int id,int target)
        {
            token.ThrowIfCancellationRequested();
            lifted=null;
            CheckAxis(id,target);
            string a="axis["+(id-5)+"].";
            Frame f=await command("arm "+id+" target "+target+" "+P(a+"rpm"),"ARM id="+id+" state=done");
            int actual=int.Parse(f.Get("rel"));
            if(actual!=target) note(id+" 轴目标 "+target+"，实测 "+actual+" 脉冲");
            return actual;
        }
        private async Task Servo(int i,int us)
        {
            string key="servo["+i+"].";
            int port=P(key+"port");
            if(port==0) throw new InvalidDataException("请标定舵机端口");
            await command("cfg hold "+port+" "+us,"PARAM state=hold port="+port+" us="+us);
            token.ThrowIfCancellationRequested();
            await pause(P(key+"wait_ms"),token);
            token.ThrowIfCancellationRequested();
        }
        // Reuse only this run's most recent lift terminal, not a stored command.
        private int? lifted;
        private async Task<int> Raise()
        {
            int target=P("safe_lift");
            int actual=lifted.HasValue && AtTarget(6,lifted.Value,target)?lifted.Value:await MoveAxis(6,target);
            if(!AtTarget(6,actual,target))throw new IOException("抬升未到位，实测 "+actual);
            return actual;
        }
        public async Task Fold()
        {
            await Raise();
            await Axis(7,P("folded_reach"));
            await Axis(5,P("folded_rotate"));
        }
        // Older profiles teach one shared arm pose and rotate the tray for each slot.
        private bool FixedTray { get { return v.ContainsKey("tray_pick_lift"); } }
        private bool trayParked;
        private async Task SelectTray(int index)
        {
            if(FixedTray) {
                if(trayParked)return;
                index=1;
            }
            note("料盘 "+(index+1)+" 号槽向外 · 等待 "+P("servo[1].wait_ms")+" ms");
            await Servo(1,P("tray_us["+index+"]"));
            trayParked=FixedTray;
        }
        private int TrayPickLift(int slot)
        {
            if(!FixedTray)return P("pose["+slot+"].lift");
            double height=v["tray_pick_lift"];
            if(height!=Math.Truncate(height) || height<int.MinValue || height>int.MaxValue)
                throw new InvalidDataException("请用整数填写出槽抓取高度");
            int target=(int)height;
            CheckAxis(6,target);
            if((P("safe_lift")-target)*P("lift_sign")<=0)
                throw new InvalidDataException("出槽抓取高度应低于回升目标");
            return target;
        }
        private async Task Above(int pose,int trayIndex=-1)
        {
            string key="pose["+pose+"].";
            int rotate=P(key+"rotate"),reach=P(key+"reach");
            CheckAxis(5,rotate);CheckAxis(7,reach);
            await Raise();
            if(trayIndex>=0)await SelectTray(trayIndex);
            await Axis(5,rotate);
            await Axis(7,reach);
        }
        private async Task GripAt(int lift,bool close)
        {
            await Axis(6,lift);
            await Servo(0,P(close?"closed_us":"open_us"));
            lifted=await Raise();
        }

        private static string ProcessPointProblem(RaceProfile profile,int pose)
        {
            string name=pose<=3?"车槽 "+pose:"加工 "+(pose-3)+" 号环";
            string prefix="pose["+pose+"].";
            int lift=profile[prefix+"lift"].Value;
            string problem=AxisProblem(profile,5,profile[prefix+"rotate"].Value)
                ??AxisProblem(profile,6,lift)
                ??AxisProblem(profile,7,profile[prefix+"reach"].Value);
            if(problem!=null)return name+" · "+problem;
            if((profile["safe_lift"].Value-lift)*profile["lift_sign"].Value<=0)
                return name+" · 请将取放点设在安全高度下方";
            return null;
        }

        internal static string ProcessPlacementProblem(RaceProfile profile)
        {
            if(profile.Invalid.Count>0)return profile.InvalidMessage();
            if(profile["servo[0].port"].Value==0 || profile["servo[1].port"].Value==0)
                return "请先标定夹爪和料盘舵机端口";
            int open=profile["open_us"].Value,closed=profile["closed_us"].Value;
            if(open==closed || Math.Min(open,closed)<profile["servo[0].low"].Value ||
                Math.Max(open,closed)>profile["servo[0].high"].Value)return "请核对夹爪开合脉宽";
            var pulses=Enumerable.Range(0,3).Select(i=>profile["tray_us["+i+"]"].Value).ToArray();
            if(pulses.Distinct().Count()!=3 || pulses.Min()<profile["servo[1].low"].Value ||
                pulses.Max()>profile["servo[1].high"].Value)return "请核对三个车槽的料盘脉宽和限位";
            string problem=AxisProblem(profile,6,profile["safe_lift"].Value);
            if(problem!=null)return "安全高度 · "+problem;
            for(int pose=1;pose<=6;pose++) {
                problem=ProcessPointProblem(profile,pose);
                if(problem!=null)return problem;
            }
            return null;
        }

        internal async Task PlaceProcessBatch(bool recordTray)
        {
            string problem=ProcessPlacementProblem(p);
            if(problem!=null)throw new InvalidDataException(problem);
            // Manual placement always follows physical slots. Only mirror known entries on the Pi.
            trayParked=false;
            lifted=null;
            if(recordTray)await ReadTray();
            for(int slot=1;slot<=3;slot++) {
                token.ThrowIfCancellationRequested();
                note("槽 "+slot+" → 加工 "+slot+" 号环");
                await Transfer(slot,3+slot,true);
                token.ThrowIfCancellationRequested();
                if(recordTray && tray[slot-1]!='0')
                    await ChangeTray("place",slot,tray[slot-1]-'0');
            }
            note("已按槽 1、2、3 执行放置，请核对三个环的实物落点");
        }
        // Pose 0 raw, 1..3 tray, 4..6 process, 7..9 result, 10..12 upper layer.
        public async Task Transfer(int slot,int station,bool fromTray)
        {
            if(slot<1 || slot>3 || station<0 || station>12 || (station>0 && station<4))
                throw new InvalidDataException("槽号或工位无效");
            if(station>=4 && station<=6) {
                string problem=ProcessPointProblem(p,slot)??ProcessPointProblem(p,station);
                if(problem!=null)throw new InvalidDataException(problem);
            }
            int source=fromTray?slot:station, dest=fromTray?station:slot;
            int pickup=fromTray?TrayPickLift(slot):P("pose["+source+"].lift");
            bool alreadyOpen=lifted.HasValue;
            await Above(source,slot-1);
            if(!alreadyOpen)await Servo(0,P("open_us"));
            await GripAt(pickup,true);
            await Above(dest);
            await GripAt(P("pose["+dest+"].lift"),false);
        }
        // All RoadDesk translations use wheel/IMU fusion, heading lock and line tracking.
        // The mount parameter is only used for pure inertial positioning.
        internal static string DriveCommand(string dir,int rpm,int? amount=null)
        {
            bool turn=dir=="cw" || dir=="ccw";
            if(!amount.HasValue)
                return turn ? "manual "+dir+" "+rpm+" live" : "locmanual "+dir+" "+rpm+" kf 0";
            return (turn?"turn ":"locmove ")+dir+" "+amount.Value+" "+rpm+(turn?"":" kf 0");
        }
        public async Task<double> Travel(string dir,int amount,int rpm)
        {
            if(amount==0) return 0;
            bool turn=dir=="cw" || dir=="ccw";
            Frame result=await command(DriveCommand(dir,rpm,amount),turn?"TURN done":"MOVE done");
            if(!turn && (result.Get("loc")!="kf" || result.Get("line")!="1"))
                throw new InvalidDataException("平移回包未确认卡尔曼定位和横向纠偏，请核对固件");
            double delta=Number(result.Get("delta"))/(turn?1000:1);
            if(Math.Abs(delta-amount)>0.01 && !turn) note("定距 "+amount+" mm，卡尔曼估计 "+delta+" mm");
            return delta;
        }
        private async Task<double> Relative(double amount,string plus,string minus,int rpm)
        {
            int n=Round(amount);
            if(n==0 && amount!=0) throw new InvalidDataException("修正量小于固件分辨率，请复核像素容差");
            double delta=await Travel(n<0?minus:plus,Math.Abs(n),rpm);
            return plus=="ccw"?delta:Math.Sign(n)*delta;
        }
        public void CheckAlignment()
        {
            if(v["motor_per_arm"]==0 || v["line_per_arm_deg"]==0 || v["line_per_turn_deg"]==0 ||
                v["dx_per_forward"]*v["dy_per_left"]==v["dy_per_forward"]*v["dx_per_left"])
                throw new InvalidDataException("请先标定传动比、线角响应和前进 / 左移像素响应");
            if(v["align_rpm"]<5 || v["align_rpm"]>P("travel_rpm"))
                throw new InvalidDataException("校正速度超出底盘速度范围");
            if(v["target_x"]<0 || v["target_y"]<0 || v["pixel_tol"]<=0 || v["yaw_tol_deg"]<=0 ||
               v["arm_tol_deg"]<=0 || v["pick_tol"]<0)
                throw new InvalidDataException("请复核环心像素和视觉容差");
        }
        public async Task ObservePose()
        {
            double ratio=v["motor_per_arm"];
            if(ratio==0)throw new InvalidDataException("请先标定带方向的传动比和收车臂角");
            double ppr=P("axis[0].ppr");
            int zero=P("folded_rotate");
            int obs=checked(zero+Round((180-v["arm_zero_deg"])*ratio*ppr/360));
            CheckAxis(5,obs);CheckAxis(7,Round(v["view_reach"]));
            await Raise();
            await Axis(5,obs);
            await Axis(7,Round(v["view_reach"]));
        }
        public async Task Align()
        {
            CheckAlignment();
            await ObservePose();
            double ratio=v["motor_per_arm"],ppr=P("axis[0].ppr");
            int zero=P("folded_rotate");
            int speed=Round(v["align_rpm"]);
            for(int i=0;i<=P("adjust_tries");++i) {
                await pause(200,token);
                Frame read=await command("arm 5 read","ARM id=5 state=read");
                double rel=(Number(read.Get("rel"))-zero)*360/ppr;
                double absolute=Number(read.Get("abs_md"))/1000;
                // Use multi-turn feedback for the revolution and the single-turn encoder for phase.
                double motor=rel+Wrap(P("encoder_sign")*(absolute-P("boot_md")/1000.0)-rel);
                double angle=v["arm_zero_deg"]+motor/ratio;
                string query=string.Join("&",v.Where(pair=>!pair.Key.StartsWith("raw_")).Select(pair=>pair.Key+"="+Uri.EscapeDataString(pair.Value.ToString("R",Inv))));
                string reply=await pi("/align?angle="+angle.ToString("R",Inv)+"&"+query);
                note("三环 · 实测臂角 "+angle.ToString("F2")+"° · "+reply);
                if(reply=="ALIGNED") return;
                if(i==P("adjust_tries")) break;
                string[] a=reply.Split(' ');
                if(a[0]=="TURN" && a.Length==2) await Relative(Number(a[1]),"ccw","cw",speed);
                else if(a[0]=="SHIFT" && a.Length==3) {
                    double f=Number(a[1]), l=Number(a[2]);
                    if(Math.Abs(f)>=Math.Abs(l)) await Relative(f,"f","b",speed);
                    else await Relative(l,"l","r",speed);
                } else throw new InvalidDataException(reply);
            }
            throw new InvalidDataException("仍有视觉残差，未确认对准，保留最后观测");
        }

        private Action<Frame> live;
        public void Navigation(Frame report)
        {
            if(live!=null)live(report);
        }
        // Keep QR item and ring paired. Sort only the processing block, never TAKE or result layers.
        private static void OrderProcessBlock(string[] lines,int start,int[] physicalSlots)
        {
            var block=lines.Skip(start).Take(3).Select(s=>new Frame(s)).ToArray();
            if(!block.All(b=>b.Type=="PLACE" && b.Words.Length==4 && b.Word(3)=="0") ||
               !block.Select(b=>b.Word(1)).OrderBy(s=>s).SequenceEqual(new[]{"1","2","3"}))return;
            var ordered=block.OrderBy(b=>physicalSlots[int.Parse(b.Word(1))-1])
                .Select(b=>string.Join(" ",b.Words)).ToArray();
            ordered.CopyTo(lines,start);
        }
        public async Task Execute(string[] lines)
        {
            lines=(string[])lines.Clone();
            var start=new Frame(lines[0]);
            if(start.Type!="START") throw new InvalidDataException("路线缺起始位");
            int x=int.Parse(start.Word(1)), y=int.Parse(start.Word(2)), yaw=int.Parse(start.Word(3));
            double ex=x, ey=y, heading=yaw;
            position(ex,ey,heading);
            bool extended=true;
            int[] logicalColors=new int[3],physicalSlots=new int[3];
            for(int i=1;i<lines.Length;i++) {
                if(FixedTray && lines[i].StartsWith("PLACE ") && !lines[i-1].StartsWith("PLACE "))
                    OrderProcessBlock(lines,i,physicalSlots);
                string line=lines[i];
                token.ThrowIfCancellationRequested();
                note(line);
                var f=new Frame(line);
                if(f.Type=="MOVE") {
                    if(extended) { await Fold(); extended=false; }
                    int nx=int.Parse(f.Word(1)),ny=int.Parse(f.Word(2)),na=int.Parse(f.Word(3));
                    if((nx!=x?1:0)+(ny!=y?1:0)+(na!=yaw?1:0)!=1 || na%90!=0)
                        throw new InvalidDataException("路径不是正交单步");
                    int rpm=P("travel_rpm");
                    if(na!=yaw) {
                        live=nav=>{
                            int value;
                            if(nav.Word(1)=="turn" && int.TryParse(nav.Get("delta"),out value))
                                position(ex,ey,heading+value/1000.0);
                        };
                        heading+=await Relative(Wrap(na-heading),"ccw","cw",rpm);
                    }
                    else {
                        double rad=yaw*Math.PI/180,c=Math.Cos(rad),s=Math.Sin(rad);
                        double dx=nx-x,dy=ny-y;
                        double forward=Math.Round(dx*c+dy*s),left=Math.Round(dy*c-dx*s);
                        live=nav=>{
                            int along,cross;
                            if(nav.Word(1)!="move" || !int.TryParse(nav.Get("delta"),out along) ||
                               !int.TryParse(nav.Get("cross"),out cross))return;
                            double fwd=forward!=0?Math.Sign(forward)*along:cross;
                            double lat=left!=0?Math.Sign(left)*along:cross;
                            position(ex+fwd*c-lat*s,ey+fwd*s+lat*c,heading);
                        };
                        double df=await Relative(forward,"f","b",rpm);
                        double dl=await Relative(left,"l","r",rpm);
                        double a=heading*Math.PI/180;
                        ex+=df*Math.Cos(a)-dl*Math.Sin(a);
                        ey+=df*Math.Sin(a)+dl*Math.Cos(a);
                    }
                    live=null; x=nx; y=ny; yaw=na;
                    position(ex,ey,heading);
                } else {
                    extended=true;
                    if(f.Type=="ALIGN") {
                        await Align();
                        // The visual dock defines a new local heading datum. Each lock/turn is relative to current IMU.
                        ex=x; ey=y; heading=yaw; position(ex,ey,heading);
                        continue;
                    }
                    if(f.Type=="PICK") {
                        // The plan refers to QR item indices. Resolve the actual tray
                        // once per batch from what the Pi recorded after placement.
                        var slots=new int[3];
                        while(true) {
                            int dest,requestedColor;
                            if(f.Words.Length!=3 || !int.TryParse(f.Word(1),out dest) || dest<1 || dest>3 ||
                               !int.TryParse(f.Word(2),out requestedColor) || requestedColor<1 || requestedColor>6 || slots[dest-1]!=0)
                                throw new InvalidDataException("二维码物料序号或颜色无效");
                            slots[dest-1]=requestedColor;
                            if(i+1==lines.Length || new Frame(lines[i+1]).Type!="PICK")break;
                            f=new Frame(lines[++i]);note(lines[i]);
                        }
                        logicalColors=slots;
                        await PickByColor(slots,false,true);
                        physicalSlots=slots.Select(c=>c==0?0:tray.IndexOf((char)('0'+c))+1).ToArray();
                        continue;
                    }
                    int item=int.Parse(f.Word(1))-1, n=int.Parse(f.Word(2));
                    if(item<0 || item>=3 || physicalSlots[item]==0)
                        throw new InvalidDataException("任务没有对应的入槽记录");
                    int slot=physicalSlots[item],color=logicalColors[item];
                    note("任务第 "+(item+1)+" 件 · "+Colors[color-1]+"色 · 实槽 "+slot);
                    if(tray[slot-1]!=(f.Type=="TAKE"?'0':(char)('0'+color)))
                        throw new InvalidDataException("实槽记录与任务不符，请核对车槽");
                    if(n>=1 && n<=3 && f.Type=="PLACE") {
                        int layer=int.Parse(f.Word(3));
                        if(layer<0 || layer>2) throw new InvalidDataException("放置层无效");
                        await Transfer(slot,3+3*layer+n,true);
                    } else if(n>=1 && n<=3 && f.Type=="TAKE") await Transfer(slot,3+n,false);
                    else throw new InvalidDataException(line);
                    await ChangeTray(f.Type=="TAKE"?"take":"place",slot,color);
                }
            }
            if(extended) await Fold();
        }
    }
}
