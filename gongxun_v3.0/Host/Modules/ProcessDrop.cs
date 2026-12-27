using System;
using System.Globalization;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed partial class ProcessDropPage : Module
    {
        private static readonly string[] AxisKeys = {"rotate","lift","reach"};
        private static readonly string[] OriginalSteps = {
            "空爪到环上方","看环纠偏","转槽取料","回到纠偏点","下降松爪","复核收臂"
        };
        private string[] StepNames=OriginalSteps;
        private readonly Func<bool> live;
        private readonly RaceProfile profile;
        private readonly ComboBox slot = UI.Select(104,"车槽 1","车槽 2","车槽 3");
        private readonly ComboBox ring = UI.Select(110,"加工环 1","加工环 2","加工环 3");
        private readonly ComboBox color = UI.Select(85,"红","黄","蓝","绿","黑","浅蓝");
        private readonly TextBox rpm = UI.Entry("10",48);
        private readonly TextBox[,] poses = new TextBox[2,3];
        private readonly Button[] stages = new Button[6];
        private readonly Button load, begin, stop, runAll;
        private readonly WrapPanel selectors = new WrapPanel();
        private readonly StackPanel inputs = new StackPanel();
        private readonly CheckBox ready = new CheckBox {Content="车已停稳，空夹爪，三轴已认零并收拢，雷达已收，源料正确且目标空闲或已核实码垛底色",Margin=new Thickness(4,5,10,5)};
        private readonly CheckBox allowRunAll = new CheckBox {
            Content="已确认各步无干涉，可连续执行", Margin=new Thickness(4,5,10,5)
        };
        private readonly TextBlock feedback = UI.Text("",14,UI.Mint);
        private readonly TextBlock traySafety = UI.Text("",13,UI.Muted);
        private readonly TextBlock vision = UI.Text("",13,UI.Light);
        private long deadline, nextBeat, nextStatus;
        private uint id, loadedHash;
        private int nextStep, requestedStep;
        private readonly string[] targets = {"—","—","—"};
        private readonly string[] actual = {"—","—","—"};
        private bool preparing, pending, runningAll;
        internal bool Sending { get; private set; }
        public override string Group { get { return "运动调试"; } }

        public ProcessDropPage(Func<string,bool> send, Func<bool> live, RaceProfile profile)
            : base(send,"抓放分步调试","\uE9D9",390,
                "分步联调。临时目标仅供本次使用，车槽下降极限取已下发参数。看环和复核使用 Q/R。")
        {
            this.live=live;
            this.profile=profile;
            slot.Tag="dropSlot";
            ring.Tag="dropRing";
            slot.SelectedIndex=color.SelectedIndex=0;
            ring.SelectedIndex=1;
            load=UI.Button("载入标定值",LoadPoses);
            foreach (var item in new UIElement[]{slot,ring,UI.Label("复核颜色"),color,
                UI.Label("轴限速 RPM"),NumberEditor.For(rpm,5,30,5),load})
                selectors.Children.Add(item);
            SetupModes();
            Add(selectors);
            for (int kind=0;kind<2;++kind) {
                var row=new WrapPanel {Margin=new Thickness(0,0,0,6)};
                row.Children.Add(poseTitle[kind]);
                for (int axis=0;axis<3;++axis) {
                    row.Children.Add(UI.Label(new[]{"5 回转","6 升降","7 伸缩"}[axis]));
                    var entry=UI.Entry("0",72);
                    entry.Tag="dropPose"+kind+axis;
                    poses[kind,axis]=entry;
                    row.Children.Add(entry);
                }
                row.Children.Add(UI.Label("脉冲"));
                inputs.Children.Add(row);
            }
            View.Children.Remove(Actions);
            View.Children.Add(Actions);
            View.Children.Add(inputs);
            begin=UI.Button("核对起始姿态",Begin,true);
            stop=UI.Button("停止 Esc",Stop);
            View.Children.Add(UI.Row(ready,begin,stop));
            runAll=UI.Button("连续执行剩余步骤",RunAll);
            View.Children.Add(UI.Row(allowRunAll,runAll));
            var steps=new WrapPanel {Margin=new Thickness(0,8,0,8)};
            for (int i=0;i<stages.Length;++i) {
                int step=i+1;
                stages[i]=UI.Button(step+" "+StepNames[i],()=>RunStep(step));
                steps.Children.Add(stages[i]);
            }
            View.Children.Add(steps);
            feedback.TextWrapping=vision.TextWrapping=traySafety.TextWrapping=TextWrapping.Wrap;
            View.Children.Add(traySafety);
            View.Children.Add(feedback);
            View.Children.Add(vision);
            SetupPcDrop(View);
            Footer();
            slot.SelectionChanged+=delegate { LoadPoses(); };
            ring.SelectionChanged+=delegate { if (ring.SelectedIndex>=0) LoadPoses(); };
            ready.Checked+=delegate { Update(); };
            ready.Unchecked+=delegate { Update(); };
            allowRunAll.Checked+=delegate { Update(); };
            allowRunAll.Unchecked+=delegate { Update(); };
            poses[0,1].TextChanged+=delegate { PaintTraySafety(); };
            RefreshMode();
            Update();
        }

        internal bool Active { get { return watching || preparing || id!=0; } }

        private void LoadPoses()
        {
            if (Active) return;
            loadedHash=profile.Hash;
            int[] indices={slot.SelectedIndex+1,TargetIndex};
            ready.IsChecked=false;
            for (int kind=0;kind<2;++kind)
            for (int axis=0;axis<3;++axis)
                poses[kind,axis].Text=profile["pose["+indices[kind]+"]."+AxisKeys[axis]].Value
                    .ToString(CultureInfo.InvariantCulture);
            RestoreCandidate();
        }

        private void Update()
        {
            selectors.IsEnabled=inputs.IsEnabled=ready.IsEnabled=methodBar.IsEnabled=!Active;
            begin.IsEnabled=!Active && live() && ready.IsChecked==true;
            stop.IsEnabled=Active && live();
            bool canStep=live() && id!=0 && !pending && nextStep>=1 && nextStep<=stages.Length;
            allowRunAll.IsEnabled=canStep && !runningAll && !PcMode;
            runAll.IsEnabled=allowRunAll.IsEnabled && allowRunAll.IsChecked==true;
            for (int i=0;i<stages.Length;++i)
                stages[i].IsEnabled=canStep && !runningAll && nextStep==i+1;
            observe.IsEnabled=live() && !Active && profile.BenchSynced && !PcMode;
            PaintTraySafety();
        }

        private void PaintTraySafety()
        {
            int limit, target;
            traySafety.Foreground=UI.Muted;
            if (!profile.BenchSynced) {
                traySafety.Text="请先下发示教范围或整表，确认车槽下降极限。";
                return;
            }
            if (!profile.TryTrayLiftLimit(out limit)) {
                traySafety.Text=RaceMessages.Text("tray_depth");
                traySafety.Foreground=UI.Red;
                return;
            }
            string label="车槽升降极限 "+limit+" 脉冲";
            if (int.TryParse(poses[0,1].Text,NumberStyles.Integer,CultureInfo.InvariantCulture,out target)) {
                long margin=((long)target-limit)*profile["lift_sign"].Value;
                label+="   ·   本次车槽目标 "+target+"   ·   "+(margin<0 ?
                    "超过下降极限 "+(-margin) : "距下降极限剩余 "+margin)+" 脉冲";
                if (margin<0) traySafety.Foreground=UI.Red;
            }
            traySafety.Text=label;
        }

        private bool Command(string command)
        {
            Sending=true;
            try { return Send("drop "+command); }
            finally { Sending=false; }
        }

        private void Show(string text, bool error=false)
        {
            Note.Text=text;
            Note.Foreground=error?UI.Red:UI.Muted;
        }

        private void Begin()
        {
            if (Active || !live() || ready.IsChecked!=true) return;
            if (method.SelectedIndex==2 && candidate.SelectedIndex!=0 && !SavedCandidateMatches()) {
                Show("本候选点未按本档案保存。先独立示教，在安全高度验证净空。",true); return;
            }
            if (!profile.BenchSynced) {
                Show("请先在参数与示教页下发示教范围或整表，再载入本次标定值。",true);
                return;
            }
            int speed;
            if (!int.TryParse(rpm.Text,out speed) || speed<5 || speed>30) {
                Show("轴限速可填 5–30 RPM。",true);
                return;
            }
            var parts=new string[6];
            for (int kind=0;kind<2;++kind)
            for (int axis=0;axis<3;++axis) {
                int value;
                if (!int.TryParse(poses[kind,axis].Text,NumberStyles.Integer,CultureInfo.InvariantCulture,out value) ||
                    value<profile["axis["+axis+"].min"].Value || value>profile["axis["+axis+"].max"].Value) {
                    Show((kind==0?"车槽":"加工环")+"的 "+(axis+5)+" 轴目标超出软限位。",true);
                    return;
                }
                parts[kind*3+axis]=value.ToString(CultureInfo.InvariantCulture);
            }
            int limit;
            if (!profile.TryTrayLiftLimit(out limit) ||
                (int.Parse(parts[1],CultureInfo.InvariantCulture)-limit)*profile["lift_sign"].Value<0) {
                Show("车槽目标越过下降极限。核对上方的极限、目标和余量后重试。",true);
                return;
            }
            var request=String.Format(CultureInfo.InvariantCulture,(PcMode?"pc2":Commands[method.SelectedIndex])+" {0} {1} {2} {3} {4} {5}",
                profile.Hash,slot.SelectedIndex+1,ring.SelectedIndex+1,color.SelectedIndex+1,speed,String.Join(" ",parts));
            if (PcMode) {
                if (slot.SelectedIndex!=1 || method.SelectedIndex!=0 || pcWorker!=null) {
                    Show("电脑视觉只支持固定车槽 2。请等取图结束。",true); return;
                }
                StartPc(request);
                return;
            }
            if (!Command(request)) return;
            preparing=pending=true;
            deadline=0;
            nextStep=0;
            feedback.Text=vision.Text="";
            for (int i=0;i<3;++i) targets[i]=actual[i]="—";
            Show("正在查询四轮和三轴的起始位置。");
            Update();
        }

        private void RunStep(int step)
        {
            if (id==0 || pending || nextStep!=step || !live()) return;
            if (Command("step "+id+" "+step)) {
                pending=true;
                requestedStep=step;
                Show((runningAll?"连续执行中 · ":"")+"已请求 "+StepNames[step-1]+"，等待主控确认。");
                Update();
            } else {
                CancelRunAll();
                Show("本步未发出，请检查上位机连接后重试。",true);
                Update();
            }
        }

        private void RunAll()
        {
            if (!runAll.IsEnabled) return;
            runningAll=true;
            Update();
            RunStep(nextStep);
        }

        private void CancelRunAll()
        {
            runningAll=false;
            allowRunAll.IsChecked=false;
        }

        public void Stop()
        {
            if (pcStart!=null || !Active) { ClosePc(); if (preparing) ResetSession(); return; }
            bool sent=live() && (watching?Send("stop"):Command("stop"));
            ResetSession();
            Show(sent ? "已请求停止。夹爪保持当前输出。" :
                "停止指令未发出。上位机已停止续期，请确认机构停稳。",!sent);
        }

        private void ResetSession()
        {
            ClosePc();
            watching=false;
            id=0;
            nextStep=requestedStep=0;
            pending=preparing=false;
            CancelRunAll();
            ready.IsChecked=false;
            Update();
        }

        public override void Reset()
        {
            base.Reset();
            ResetSession();
            feedback.Text=vision.Text="";
        }

        public override void Tick(long now)
        {
            base.Tick(now);
            if (pcWorker!=null && pcDeadline!=0 && DateTime.UtcNow.Ticks>pcDeadline) {
                Stop(); Show("电脑夹爪相机已退出或超时，请检查 USB Camera、Python、PyAV 和 OpenCV。",true);
                return;
            }
            if (pcStart!=null) { if (!live()) ResetSession(); return; }
            if (!Active && loadedHash!=profile.Hash) LoadPoses();
            Update();
            if (!Active) return;
            if (!live()) { ResetSession(); return; }
            if (watching) {
                if (deadline==0) deadline=now+17500;
                if (now>=deadline) {Stop();Show("只读观察未正常结束，检查通信。",true);}
                return;
            }
            if (preparing && deadline==0) deadline=now+1800;
            if (now>=deadline) {
                Stop();
                Show("主控没有返回抓放调试状态。请核对固件与连接后重新准备。",true);
                return;
            }
            if (id!=0 && now>=nextBeat) {
                nextBeat=now+100;
                Command("beat "+id);
            }
            if (id!=0 && now>=nextStatus) {
                nextStatus=now+400;
                Command("status");
            }
            if (runningAll && !pending && nextStep>=1 && nextStep<=stages.Length)
                RunStep(nextStep);
        }

        private static string Phase(string phase)
        {
            switch (phase) {
                case "wheels": return "查询四轮静止";
                case "read": return "读取三轴参考点";
                case "axis": return "等待轴到位";
                case "tray": return "等待料盘换槽";
                case "grip": return "夹紧";
                case "open": return "张爪";
                case "align": return "目标视觉纠偏";
                case "recheck": return "下探前重新确认物料颜色与稳定性";
                case "verify": return "落环视觉复核";
                default: return "";
            }
        }

        private static string DescribeFault(string reason)
        {
            switch (reason) {
                case "radar_extended": return "请在雷达页收回并保持，等待到位后目视确认";
                case "pc_slot": return "电脑视觉只允许固定车槽 2，检查夹爪、转盘端口与槽位";
                case "tray_active": return "转盘通道仍有输出，已拒绝启动固定槽模式";
                case "profile": return "标定表与主控不一致";
                case "wheel_not_stopped": return "四轮未确认停稳";
                case "pose_range": return "点位超出软限位或安全高度条件";
                case "not_folded": return "三轴实际位置和收车姿态不符";
                case "arm_changed": return "三轴位置偏离上一步的到位位置";
                case "arm_collision": return "当前姿态触发防撞。核对车槽下降极限和工作点的回转、伸缩，确认停稳后重新准备";
                case "need_zero": case "unreferenced": return "三轴尚未认零";
                case "vision_timeout": return "未收到合格的 Q/R 视觉结果，检查环号、偏差和串口";
                case "vision_limit": return "视觉修正超限，请核对矩阵、视野和停车点";
                case "lease": return "上位机续期中断";
                case "sequence": return "请等本步完成，按顺序操作";
                default: return RaceMessages.Text(reason);
            }
        }

        public override void Receive(Frame f,long now)
        {
            if (!Active) return;
            if (pcStart!=null) return;
            if (PcMode && f.Type=="Q" && f.Word(2)=="WATCH" && id!=0 && pending) {
                ForwardWatch(f); return;
            }
            if (watching) {ObserveResult(f,now);return;}
            if (f.Type=="ARM" && id!=0 && pending && f.Get("state")=="moving") {
                int axis;
                string position=f.Get("rel");
                if (int.TryParse(f.Get("id"),out axis) && axis>=5 && axis<=7 && position!="NA") {
                    actual[axis-5]=position;
                    PaintPositions();
                }
                return;
            }
            if (f.Type=="DROPVISION") {
                if (f.Get("id")!="—" && f.Get("id")!=id.ToString()) return;
                vision.Text=f.Get("place")+"  帧 "+f.Get("frame")+" · "+f.Get("age")+" ms · 目标位 "+f.Get("ring")+" 识别位 "+f.Get("got")+"   Δx "+f.Get("dx")+
                    " / Δy "+f.Get("dy")+" px   有效 "+f.Get("good")+"/"+f.Get("need")+
                    "   "+f.Get("check")+"   累计回转/伸缩修正 "+f.Get("rot")+" / "+f.Get("reach")+" 脉冲";
                return;
            }
            if (f.Type!="DROP") return;
            string state=f.Get("state");
            if (state=="refused") {
                CancelRunAll();
                Show(DescribeFault(f.Get("reason")),true);
                if (preparing) ResetSession();
                else { pending=false; requestedStep=0; Update(); }
                return;
            }
            uint received;
            if (!uint.TryParse(f.Get("id"),out received) || received==0 || (id!=0 && id!=received))
                return;
            if (preparing && (state!="working" || f.Get("step")!="0")) return;
            if (state=="working" && nextStep>0) {
                int runningStep;
                if (!int.TryParse(f.Get("step"),out runningStep) || runningStep!=nextStep) return;
            }
            id=received;
            preparing=false;
            deadline=now+1800;
            int mask;
            if (int.TryParse(f.Get("mask"),out mask)) {
                for (int i=0;i<3;++i) {
                    string axis=(i+5).ToString(CultureInfo.InvariantCulture);
                    targets[i]=f.Get("t"+axis);
                    actual[i]=(mask&(1<<i))!=0?f.Get("p"+axis):"—";
                }
                PaintPositions();
            }
            if (state=="ready") {
                int upcoming, completed;
                if (!int.TryParse(f.Get("next"),out upcoming) || upcoming<nextStep ||
                    upcoming<1 || upcoming>stages.Length ||
                    !int.TryParse(f.Get("step"),out completed) || completed!=upcoming-1 ||
                    (requestedStep!=0 && upcoming!=requestedStep+1)) return;
                nextStep=upcoming;
                requestedStep=0;
                pending=false;
                Show(runningAll ? "已停稳，将执行「"+StepNames[nextStep-1]+"」。" :
                    "已停稳，等待点击「"+StepNames[nextStep-1]+"」。");
            } else if (state=="working") {
                pending=true;
                Show((runningAll?"连续执行中 · ":"")+Phase(f.Get("phase")));
            } else {
                ResetSession();
                if (state=="done") Show(method.SelectedIndex==1 ?
                    "固定示教动作结束，未使用视觉。请核实实物落点。" : "视觉复核通过，三轴已回收。请核实实物后记录结果。");
                else if (state=="canceled") Show("已停止。夹爪保持当前输出。");
                else Show("已中止 · "+DescribeFault(f.Get("reason")),true);
            }
            Update();
        }

        private void PaintPositions()
        {
            feedback.Text="目标 / 实际回读（脉冲）    5轴 "+targets[0]+" / "+actual[0]+
                "    6轴 "+targets[1]+" / "+actual[1]+"    7轴 "+targets[2]+" / "+actual[2];
        }
    }
}
