using System;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed partial class RacePage
    {
        // 顺序与 Mission/race.h 的 TestSite 对应，线上编号从 1 开始。
        private static readonly string[] Sites={"启停区 1","启停区 2","扫码区","原料区","粗加工区","暂存区"};
        private readonly ComboBox legFrom=UI.Select(108,Sites), legTo=UI.Select(108,Sites);
        private readonly ComboBox legMode=UI.Select(220,PositionModes.Names);
        private readonly ComboBox controller=UI.Select(122,"坐标闭环","原定距");
        private readonly TextBox turnRpm=UI.Entry("30",50);
        private readonly ComboBox legMount=UI.Select(112,"方向待核对","朝车头","朝车左","朝车尾","朝车右");
        private readonly ComboBox legAdvance=UI.Select(128,"到站停车","再走一站");
        private readonly TextBox legRpm=UI.Entry("60",55);
        private readonly StackPanel segmentTools=new StackPanel();
        private readonly TextBlock legHint=UI.Text("",12,UI.Muted);
        private readonly TextBlock legResult=UI.Text("",13,UI.Mint);
        private string expectedLeg;
        private bool expectSurvey;
        private uint reviewTicket, reviewRun;
        private int reviewPosts;
        internal bool BusyOnField { get { return running || hostArmed || remoteRunning; } }
        internal event Action StageSettingsChanged;
        internal string Strategy { get { return controller.SelectedItem+" · "+legMode.SelectedItem+" · "+legRpm.Text+" RPM"; } }
        private bool MapCurrent()
        {
            return live() && hostArmed && expectSurvey && reviewTicket!=0 && clock()-lastChassis<750 &&
                clock()-Field.Received<750 && Field.Pose!=null && Field.Pose.Mode=="chassis" &&
                Field.Pose.Run==reviewRun && Field.Pose.State=="idle" && reviewPosts>0 && Field.Pose.Posts.Count==reviewPosts &&
                Field.Pose.Zone==profile["zone"].Value;
        }
        private readonly WrapPanel radarRow=new WrapPanel(), route=new WrapPanel();
        private readonly TextBlock radarTip=UI.Text("",13,UI.Gold);
        private Button extendRadar, surveyRoute, stowRadar, retractRadar, prepareLeg;

        internal bool RadarHold(bool extend)
        {
            if (!live() || running || expectSurvey || !profile.BenchSynced || profile["servo[2].port"].Value!=1) {
                Warn("请先连接实车、停止任务，并下发包含 PB4 雷达的示教范围。");
                return false;
            }
            int width=profile[extend?"scan_out_us":"scan_in_us"].Value;
            if (!Send("cfg hold 1 "+width)) return false;
            radarTip.Text="已请求"+(extend?"伸出":"收回")+" "+width+" µs，请目视核对到位。";
            return true;
        }

        private void StowSurvey()
        {
            uint current=reviewTicket;
            if (!MapCurrent()) return;
            if (MessageBox.Show("已逐一核对地图柱位和实物、起点及车头，无漏检、误报，收回路径无干涉？确认只收回雷达。",
                "核实障碍地图",MessageBoxButton.OKCancel,MessageBoxImage.Warning,MessageBoxResult.Cancel)!=MessageBoxResult.OK) return;
            if (current==reviewTicket && MapCurrent() &&
                RemoteCommand("race stow "+current)) reviewTicket=0;
        }

        private void RadarControls(bool available)
        {
            if (surveyRoute==null) return;
            extendRadar.IsEnabled=retractRadar.IsEnabled=surveyRoute.IsEnabled=available && live() && MayChoose;
            prepareLeg.IsEnabled=available && live() && MayChoose;
            stowRadar.IsEnabled=MapCurrent();
            string blocked=!live()?"先连接实车主控。":"请等待参数传输或当前任务结束。";
            foreach (var button in new[]{extendRadar,retractRadar,surveyRoute,prepareLeg}) UI.DisabledReason(button,blocked);
            UI.DisabledReason(stowRadar,reviewTicket==0 ? "需先完成扫柱，等主控请求核图。" : "等待本轮相同启停区、柱数和编号的有效地图。");
        }

        private int LegZone {
            get {
                if (legFrom.SelectedIndex<2) return legFrom.SelectedIndex+1;
                if (legTo.SelectedIndex<2) return legTo.SelectedIndex+1;
                return profile["zone"].Value;
            }
        }

        private string Station(int i)
        {
            string xy=i<2 ? "2250, "+(i==0?"2250":"150") :
                profile["dock["+(i-2)+"].x"].Value+", "+profile["dock["+(i-2)+"].y"].Value;
            string facing = i==4 ? "← −X" : i==5 ? "↑ +Y" : "→ +X";
            return Sites[i]+" ("+xy+") 车头"+facing;
        }

        internal string SegmentLabel()
        {
            int to=legTo.SelectedIndex;
            int next=to<2 ? 2 : to==5 ? LegZone-1 : to+1;
            string route=Station(legFrom.SelectedIndex)+" → "+Station(to);
            if (legAdvance.SelectedIndex==1) route+=" → "+Station(next);
            return route+" 停车    "+MotionLabel();
        }

        internal string MotionLabel()
        {
            return controller.SelectedItem+" · "+legMode.SelectedItem+" · 行驶 "+legRpm.Text+
                " / 转向 "+turnRpm.Text+" RPM";
        }

        private string Kind { get { return controller.SelectedIndex==0 ? "pose" : "line"; } }

        private void BuildSegmentTools()
        {
            legTo.SelectedIndex=2;
            legMode.SelectedIndex=PositionModes.Kalman;
            legFrom.Tag="segmentFrom"; legTo.Tag="segmentTo"; legMode.Tag="segmentMode";
            legMount.Tag="segmentMount"; legRpm.Tag="segmentRpm"; legAdvance.Tag="segmentAdvance";
            controller.Tag="chassisControl"; turnRpm.Tag="turnRpm";
            controller.ToolTip="分段和整圈共用。坐标闭环持续修正 X、Y 和车头角度，原定距用于对照。";
            turnRpm.ToolTip="原地转向的电机限速，5–200 RPM。临近目标角度自动减速。";
            prepareLeg=UI.Button("分段准备",PrepareSegment);
            route.Margin=new Thickness(0,0,0,5);
            foreach (var item in new UIElement[]{UI.Text("空场分段   ",14,UI.Mint),legFrom,UI.Label("→"),legTo,
                         legAdvance,prepareLeg})
                route.Children.Add(item);
            var control=new WrapPanel();
            foreach (var item in new UIElement[]{controller,legMode,
                      UI.Label("IMU +X"),legMount,UI.Label("行驶 RPM"),NumberEditor.For(legRpm,5,200,5),
                      UI.Row(UI.Label("转向 RPM"),NumberEditor.For(turnRpm,5,200,5))})
                control.Children.Add(item);
            legHint.TextWrapping=legResult.TextWrapping=TextWrapping.Wrap;
            legMount.ToolTip="按模块 +X 箭头选择方向。纯 IMU 控制必选，其他模式可选以显示独立 IMU 坐标。";
            legHint.Margin=new Thickness(0,4,0,6);
            control.Margin=new Thickness(0,0,0,4);
            segmentTools.Children.Add(control);
            segmentTools.Children.Add(route);
            segmentTools.Children.Add(legHint);
            View.Children.Add(segmentTools);
            extendRadar=UI.Button("① 伸出保持",()=>RadarHold(true));
            surveyRoute=UI.Button("② 扫柱并预检全程",()=>PrepareChassis(false,true));
            stowRadar=UI.Button("③ 核图后收回",StowSurvey);
            retractRadar=UI.Button("单独收回",()=>RadarHold(false));
            foreach(var widget in new UIElement[]{UI.Text("带柱全程   ",14,UI.Mint),extendRadar,surveyRoute,stowRadar,retractRadar,radarTip})
                radarRow.Children.Add(widget);
            radarTip.TextWrapping=TextWrapping.Wrap;
            radarTip.Text="先收臂、核实伸出净空。收回后再点上位机启动";
            View.Children.Add(radarRow);
            View.Children.Add(legResult);
            foreach (var box in new[]{legFrom,legTo,legAdvance,legMode,legMount,controller})
                box.SelectionChanged+=delegate { RefreshLeg(); if (StageSettingsChanged!=null) StageSettingsChanged(); };
            legRpm.TextChanged+=delegate { RefreshLeg(); if (StageSettingsChanged!=null) StageSettingsChanged(); };
            turnRpm.TextChanged+=delegate { RefreshLeg(); };
            RefreshLeg();
        }

        private void RefreshLeg()
        {
            legHint.Text=(job==Job.Segment ? SegmentLabel() : "启停区 "+profile["zone"].Value+" · 全程") +(legMode.SelectedIndex==PositionModes.Inertial ?
                "    长直线分段，停稳后重新积分" :
                legMount.SelectedIndex>0 ? "    IMU 加速度积分仅供观察" : "");
        }

        private string LegKey(int rpm)
        {
            return (legFrom.SelectedIndex+1)+"-"+(legTo.SelectedIndex+1)+"-"+rpm+"-"+
                   PositionModes.WireModes[legMode.SelectedIndex]+"-"+legMount.SelectedIndex+"-"+legAdvance.SelectedIndex;
        }

        private bool MatchLeg(Frame f)
        {
            int rpm, turn;
            if (!int.TryParse(legRpm.Text,out rpm) || !int.TryParse(turnRpm.Text,out turn) ||
                f.Get("setup")!=Kind+"-"+rpm+"-"+turn+"-"+PositionModes.WireModes[legMode.SelectedIndex]+"-"+legMount.SelectedIndex)
                return false;
            if (expectSurvey!=(f.Get("survey")!="—")) return false;
            if (expectedLeg==null)
                return f.Get("leg")=="—" && f.Get("zone")==profile["zone"].Value.ToString();
            return expectedLeg==LegKey(rpm) &&
                   f.Get("leg")==expectedLeg && f.Get("zone")==LegZone.ToString();
        }

        private void PrepareSegment() { PrepareChassis(true); }

        private void PrepareChassis(bool segment,bool survey=false)
        {
            int rpm,turn;
            if (!live() || !MayChoose || job!=(survey?Job.Survey:segment?Job.Segment:Job.Empty)) return;
            if (!profile.BenchSynced) { Warn("请在参数与示教先临时应用示教参数或整表。"); return; }
            if (segment && (legFrom.SelectedIndex==legTo.SelectedIndex || (legFrom.SelectedIndex<2 && legTo.SelectedIndex<2))) {
                Warn("请选择不同工位。规划器将另一启停区视为禁区。"); return;
            }
            if (!int.TryParse(legRpm.Text,out rpm) || rpm<5 || rpm>200) { Warn("行驶限速为 5–200 RPM。"); return; }
            if (!int.TryParse(turnRpm.Text,out turn) || turn<5 || turn>200) { Warn("转向限速为 5–200 RPM。"); return; }
            if (legMode.SelectedIndex==PositionModes.Inertial && legMount.SelectedIndex<1) {
                Warn("请按 JY901S 的 +X 箭头选择安装方向。"); return;
            }
            RefreshLeg();
            expectedLeg=segment ? LegKey(rpm) : null;
            string cmd=segment ? "race segment "+profile.Hash+" "+expectedLeg.Replace('-',' ') :
                "race chassis "+profile.Hash+" pc "+rpm+" "+PositionModes.WireModes[legMode.SelectedIndex]+" "+legMount.SelectedIndex;
            if (survey) cmd=cmd.Replace("race chassis ","race survey ");
            if (!RemoteCommand(cmd+" "+Kind+" "+turn)) {
                expectedLeg=null;
                return;
            }
            expectSurvey=survey;
            reviewTicket=0;
            radarTip.Text=survey?"等待本轮 Q/R 地图，请保持车身静止":"";
            legResult.Text="";
            Note.Text="已请求"+(survey?"带柱扫图":segment?"分段":"空场整圈")+"准备，请核对起点和控制方式。";
        }

        private void ShowLegResult(Frame f)
        {
            string d=f.Get("dir"), mode=f.Get("loc");
            string direction=d=="b"?"后退":d=="f"?"前进":d=="l"?"左移":"右移";
            int err;
            if (!int.TryParse(f.Get("err"),out err)) return;
            bool exceeded=Math.Abs((long)err)>profile["arrival_mm"].Value;
            legResult.Foreground=exceeded ? UI.Red : UI.Mint;
            legResult.Text="最近一段  "+direction+"   "+PositionModes.Label(mode)+
                "   目标 "+f.Get("goal")+" mm   估计 "+f.Get("delta")+" mm   "+
                (err<0 ? "超出 " : "剩余 ")+Math.Abs((long)err)+" mm   上限 "+profile["arrival_mm"].Value+
                " mm   横偏 "+f.Get("cross")+" mm   轮算 "+f.Get("wheel")+" mm";
        }
    }
}
