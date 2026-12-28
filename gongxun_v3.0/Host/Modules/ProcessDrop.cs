using System;
using System.Globalization;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed partial class ProcessDropPage : Module
    {
        private const int MaxAxisRpm = 90;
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
        private readonly TextBox[] rpm = {UI.Entry("10",48),UI.Entry("10",48),UI.Entry("10",48)};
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
        internal StackPanel PreviewHost { get; private set; }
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
            foreach (var item in new UIElement[]{slot,ring,UI.Row(UI.Label("复核颜色"),color),load})
                selectors.Children.Add(item);
            View.Children.Remove(Actions);
            SetupModes();
            View.Children.Add(selectors);
            string[] speedLabels={"5 回转","6 升降","7 伸缩"};
            var speeds=new WrapPanel();
            speeds.Children.Add(UI.Label("轴限速 RPM"));
            for (int axis=0;axis<rpm.Length;++axis) {
                rpm[axis].Tag="dropRpm"+(axis+5);
                speeds.Children.Add(UI.Row(UI.Label(speedLabels[axis]),NumberEditor.For(rpm[axis],5,MaxAxisRpm,5)));
            }
            inputs.Children.Add(speeds);
            inputs.Children.Add(UI.Text("示教目标（脉冲）",13,UI.Muted));
            for (int kind=0;kind<2;++kind) {
                var row=new WrapPanel {Margin=new Thickness(0,0,0,6)};
                row.Children.Add(poseTitle[kind]);
                for (int axis=0;axis<3;++axis) {
                    var entry=UI.Entry("0",72);
                    entry.Tag="dropPose"+kind+axis;
                    poses[kind,axis]=entry;
                    row.Children.Add(UI.Row(UI.Label(new[]{"5 回转","6 升降","7 伸缩"}[axis]),entry));
                }
                inputs.Children.Add(row);
            }
            inputs.Children.Add(remember);
            feedback.TextWrapping=vision.TextWrapping=traySafety.TextWrapping=TextWrapping.Wrap;
            // Keep the live camera beside the step controls on wide screens.
            var work=new Grid();
            work.ColumnDefinitions.Add(new ColumnDefinition());
            var videoColumn=new ColumnDefinition {Width=GridLength.Auto};
            work.ColumnDefinitions.Add(videoColumn);
            work.RowDefinitions.Add(new RowDefinition {Height=GridLength.Auto});
            work.RowDefinitions.Add(new RowDefinition {Height=GridLength.Auto});
            var controls=new StackPanel();
            work.Children.Add(controls);
            View.Children.Add(work);
            controls.Children.Add(feedback);
            controls.Children.Add(traySafety);
            begin=UI.Button("核对起始姿态",Begin,true);
            stop=UI.Button("停止 Esc",Stop);
            ready.ContentTemplate=new DataTemplate { VisualTree=WrapCheckboxCaption() };
            controls.Children.Add(ready);
            var actions=new WrapPanel {Margin=new Thickness(0,3,0,4)};
            foreach (var item in new UIElement[]{begin,stop,observe}) actions.Children.Add(item);
            controls.Children.Add(actions);
            var stopHelp=UI.Text("抓放期间保持本页及窗口激活。切页或切换窗口会请求停止，异常时按 Esc。",12,UI.Muted);
            stopHelp.TextWrapping=TextWrapping.Wrap;
            controls.Children.Add(stopHelp);
            Footer();
            View.Children.Remove(Note);
            controls.Children.Add(Note);
            Note.Margin=new Thickness(0,4,0,4);
            var steps=new WrapPanel {Margin=new Thickness(0,4,0,4)};
            for (int i=0;i<stages.Length;++i) {
                int step=i+1;
                stages[i]=UI.Button(step+" "+StepNames[i],()=>RunStep(step));
                stages[i].Margin=new Thickness(0,0,8,4);
                steps.Children.Add(stages[i]);
            }
            controls.Children.Add(steps);
            runAll=UI.Button("连续执行剩余步骤",RunAll);
            var continuous=new WrapPanel {Margin=new Thickness(0,0,0,6)};
            continuous.Children.Add(allowRunAll);
            continuous.Children.Add(runAll);
            controls.Children.Add(continuous);
            controls.Children.Add(vision);
            SetupPcDrop(controls);
            PreviewHost=new StackPanel();
            var camera=new Expander {Header="相机画面 · 只看视频",Content=PreviewHost,IsExpanded=true,
                Foreground=UI.Accent,Margin=new Thickness(0,5,0,6)};
            work.Children.Add(camera);
            work.SizeChanged+=delegate {
                bool wide=work.ActualWidth>=895;
                Grid.SetColumn(camera,wide?1:0);
                Grid.SetRow(camera,wide?0:1);
                camera.Width=wide ? 276 : Double.NaN;
                camera.Margin=wide ? new Thickness(16,0,0,4) : new Thickness(0,6,0,4);
            };
            var settings=new StackPanel();
            settings.Children.Add(inputs);
            settings.Children.Add(UI.Text("临时目标仅用于本件。车槽下降极限取已下发参数。",13,UI.Muted));
            View.Children.Add(new Expander {Header="示教目标与轴限速",Content=settings,
                Margin=new Thickness(0,4,0,8)});
            View.Children.Add(Actions);
            foreach (var item in new Control[]{begin,stop,observe,allowRunAll,runAll})
                ToolTipService.SetShowOnDisabled(item,true);
            foreach (var stage in stages) ToolTipService.SetShowOnDisabled(stage,true);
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

        private static FrameworkElementFactory WrapCheckboxCaption()
        {
            var caption=new FrameworkElementFactory(typeof(TextBlock));
            caption.SetValue(TextBlock.TextWrappingProperty,TextWrapping.Wrap);
            caption.SetBinding(TextBlock.TextProperty,new System.Windows.Data.Binding());
            return caption;
        }

        internal string GuideText
        {
            get {
                if (!live()) return "请连接实车串口。连接后核对任务和起始姿态。";
                if (watching) return "只读观察中。查看连续合格窗口，按 Esc 可取消。";
                if (preparing || id!=0 && nextStep==0) return "正在核对四轮与三轴。等待主控回报。";
                if (pending) return "等待本步完成。观察现场并核对回读。";
                if (nextStep>=1 && nextStep<=stages.Length)
                    return (runningAll?"将连续执行第 ":"请核对现场，再点击第 ")+nextStep+" 步「"+StepNames[nextStep-1]+"」。";
                if (!profile.BenchSynced) return "先到参数与示教，临时应用示教参数或整表，再核对车槽和行程。";
                return ready.IsChecked==true ? "点击「核对起始姿态」，等主控检查通过。" :
                    "选定工序、槽位和颜色，核对行程后勾选起始安全项。";
            }
        }

        private void LoadPoses()
        {
            if (Active || applyingTask) return;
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
            begin.IsEnabled=!Active && live() && profile.BenchSynced && ready.IsChecked==true;
            stop.IsEnabled=Active && live();
            bool canStep=live() && id!=0 && !pending && nextStep>=1 && nextStep<=stages.Length;
            string guide=GuideText;
            allowRunAll.IsEnabled=canStep && !runningAll && !PcMode;
            runAll.IsEnabled=allowRunAll.IsEnabled && allowRunAll.IsChecked==true;
            for (int i=0;i<stages.Length;++i) {
                bool enabled=canStep && !runningAll && nextStep==i+1;
                if (stages[i].IsEnabled!=enabled) {
                    stages[i].IsEnabled=enabled;
                    if (enabled) stages[i].SetResourceReference(FrameworkElement.StyleProperty,"Primary");
                    else stages[i].ClearValue(FrameworkElement.StyleProperty);
                }
                stages[i].ToolTip=enabled ? "执行当前一步。" : guide;
            }
            observe.IsEnabled=live() && !Active && profile.BenchSynced && !PcMode;
            begin.ToolTip=begin.IsEnabled ? "查询四轮和三轴，检查通过后逐步执行。" : guide;
            observe.ToolTip=observe.IsEnabled ? "仅采集 Q/R 观测，不驱动底盘或机械臂。" :
                Active ? "请先结束当前作业。" : guide;
            stop.ToolTip=!live() ? "串口未连接，请确认机构停稳。" :
                Active ? "请求停止，夹爪保持当前输出。" : "当前没有抓放或观察作业。";
            allowRunAll.ToolTip=allowRunAll.IsEnabled ? "逐步验收、确认无干涉后使用。" : guide;
            runAll.ToolTip=allowRunAll.IsEnabled && !runAll.IsEnabled ? "请先确认各步无干涉。" :
                runAll.IsEnabled ? "依次执行当前一件的剩余步骤。" : guide;
            PaintTraySafety();
        }

        private void PaintTraySafety()
        {
            int limit, target;
            traySafety.Foreground=UI.Muted;
            if (!profile.BenchSynced) {
                traySafety.Text="请先临时应用示教参数或整表，确认车槽下降极限。";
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
                Show("请先在参数与示教页临时应用示教参数或整表，再载入本次标定值。",true);
                return;
            }
            var speed=new int[3];
            for (int axis=0;axis<speed.Length;++axis) {
                if (!int.TryParse(rpm[axis].Text,out speed[axis]) || speed[axis]<5 || speed[axis]>MaxAxisRpm) {
                    Show((axis+5)+" 轴限速可填 5–"+MaxAxisRpm+" RPM。",true);
                    return;
                }
            }
            string speedText=String.Format(CultureInfo.InvariantCulture,"{0} {1} {2}",speed[0],speed[1],speed[2]);
            if (speed[0]==speed[1] && speed[1]==speed[2])
                speedText=speed[0].ToString(CultureInfo.InvariantCulture);
            var parts=new string[6];
            for (int kind=0;kind<2;++kind)
            for (int axis=0;axis<3;++axis) {
                int value;
                if (!int.TryParse(poses[kind,axis].Text,NumberStyles.Integer,CultureInfo.InvariantCulture,out value) ||
                    value<profile["axis["+axis+"].min"].Value || value>profile["axis["+axis+"].max"].Value) {
                    Show(poseTitle[kind].Text+"的 "+(axis+5)+" 轴目标无效或超出软限位。",true);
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
                profile.Hash,slot.SelectedIndex+1,ring.SelectedIndex+1,color.SelectedIndex+1,speedText,String.Join(" ",parts));
            if (PcMode) {
                if (slot.SelectedIndex!=1 || method.SelectedIndex!=0 || pcWorker!=null) {
                    Show("电脑视觉只支持固定车槽 2。请等取图结束。",true); return;
                }
                ClearReadbacks();
                StartPc(request);
                return;
            }
            if (!Command(request)) return;
            preparing=pending=true;
            deadline=0;
            nextStep=0;
            ClearReadbacks();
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
            ClearReadbacks();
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
                case "settle": return "等待轴停稳，正在复读位置";
                case "recover": return "正在核对停稳并尝试低速补位";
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
                case "axis_moving": return "复读后机械臂仍未确认停稳，请核对实物和轴状态";
                case "position_recovery": return "定位中止后未满足低速补位条件，请核对轴状态";
                case "arm_collision": return "当前姿态触发防撞。核对车槽下降极限和工作点的回转、伸缩，确认停稳后重新准备";
                case "overshoot": return "机械臂越过目标，已请求停止。停稳后到机械臂调试页读取状态";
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
                if (state=="done") Show((method.SelectedIndex==1 ?
                    "固定示教动作结束。请核实实物落点。" : "视觉复核通过，三轴已回收。请核实实物后记录结果。")+
                    TrialCapture.DropSettleSummary(f));
                else if (state=="canceled") Show("已停止。夹爪保持当前输出。");
                else Show("已中止 · "+DescribeFault(f.Get("reason")),true);
            }
            Update();
        }

        private void PaintPositions()
        {
            feedback.Text="主控目标 / 实际回读（脉冲）    5轴 "+targets[0]+" / "+actual[0]+
                "    6轴 "+targets[1]+" / "+actual[1]+"    7轴 "+targets[2]+" / "+actual[2];
        }

        private void ClearReadbacks()
        {
            for (int i=0;i<targets.Length;++i) targets[i]=actual[i]="—";
            PaintPositions();
            vision.Text="";
        }
    }
}
