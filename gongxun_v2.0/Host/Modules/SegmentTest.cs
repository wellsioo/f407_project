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
        private readonly ComboBox legMode=UI.Select(130,"编码器定位","纯 IMU 定位","融合定位");
        private readonly ComboBox legMount=UI.Select(112,"方向待核对","朝车头","朝车左","朝车尾","朝车右");
        private readonly ComboBox legAdvance=UI.Select(128,"到站停车","再走一站");
        private readonly TextBox legRpm=UI.Entry("60",55);
        private readonly StackPanel segmentTools=new StackPanel();
        private readonly TextBlock legHint=UI.Text("",12,UI.Muted);
        private readonly TextBlock legResult=UI.Text("",13,UI.Mint);
        private string expectedLeg;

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
            return route+" 停车    "+legMode.SelectedItem+"   "+legRpm.Text+" RPM";
        }

        private void BuildSegmentTools()
        {
            legTo.SelectedIndex=2;
            legFrom.Tag="segmentFrom"; legTo.Tag="segmentTo"; legMode.Tag="segmentMode";
            legMount.Tag="segmentMount"; legRpm.Tag="segmentRpm"; legAdvance.Tag="segmentAdvance";
            var route=new WrapPanel { Margin=new Thickness(0,0,0,5) };
            foreach (var item in new UIElement[]{UI.Text("空场分段   ",14,UI.Mint),legFrom,UI.Label("→"),legTo,
                         legAdvance,UI.Label("限速 RPM"),NumberEditor.For(legRpm,5,200,5)})
                route.Children.Add(item);
            var control=new WrapPanel();
            foreach (var item in new UIElement[]{UI.Label("分段定位"),legMode,UI.Label("IMU +X（分段与整场）"),legMount,
                      UI.Button("分段准备",PrepareSegment),UI.Label("准备后点上方“上位机发车” · 空场不限总时长，无避障")})
                control.Children.Add(item);
            legHint.TextWrapping=legResult.TextWrapping=TextWrapping.Wrap;
            legMount.ToolTip="按模块 +X 箭头选择方向。编码器定位时，独立 IMU 坐标仅用于观察。";
            legHint.Margin=new Thickness(0,4,0,6);
            segmentTools.Children.Add(route);
            segmentTools.Children.Add(control);
            segmentTools.Children.Add(legHint);
            View.Children.Add(segmentTools);
            View.Children.Add(legResult);
            foreach (var box in new[]{legFrom,legTo,legAdvance,legMode,legMount})
                box.SelectionChanged+=delegate { RefreshLeg(); };
            legRpm.TextChanged+=delegate { RefreshLeg(); };
            RefreshLeg();
        }

        private void RefreshLeg()
        {
            legHint.Text=SegmentLabel()+(legMount.SelectedIndex==0 ? "" :
                legMode.SelectedIndex==0 ? "    IMU 只记录坐标" : "    长直线分段，停稳后重新积分");
        }

        private string LegKey(int rpm)
        {
            return (legFrom.SelectedIndex+1)+"-"+(legTo.SelectedIndex+1)+"-"+rpm+"-"+
                   legMode.SelectedIndex+"-"+legMount.SelectedIndex+"-"+legAdvance.SelectedIndex;
        }

        private bool MatchLeg(Frame f)
        {
            if (expectedLeg==null)
                return f.Get("leg")=="—" && f.Get("zone")==profile["zone"].Value.ToString();
            int rpm;
            return int.TryParse(legRpm.Text,out rpm) && expectedLeg==LegKey(rpm) &&
                   f.Get("leg")==expectedLeg && f.Get("zone")==LegZone.ToString();
        }

        private void PrepareSegment()
        {
            int rpm;
            if (!live() || running || profile.Busy) return;
            if (!profile.BenchSynced) { Warn("请在参数与示教先下发示教范围或整表。"); return; }
            if (legFrom.SelectedIndex==legTo.SelectedIndex || (legFrom.SelectedIndex<2 && legTo.SelectedIndex<2)) {
                Warn("请选择不同工位。规划器将另一启停区视为禁区。"); return;
            }
            if (!int.TryParse(legRpm.Text,out rpm) || rpm<5 || rpm>200) { Warn("分段限速为 5–200 RPM。"); return; }
            if (legMode.SelectedIndex>0 && legMount.SelectedIndex<1) {
                Warn("请按 JY901S 的 +X 箭头选择安装方向。"); return;
            }
            RefreshLeg();
            expectedLeg=LegKey(rpm);
            if (!RemoteCommand("race segment "+profile.Hash+" "+expectedLeg.Replace('-',' '))) {
                expectedLeg=null;
                return;
            }
            legResult.Text="";
            Note.Text="已请求分段准备，请核对上方站点并等待主控就绪。";
        }

        private void ShowLegResult(Frame f)
        {
            string d=f.Get("dir"), mode=f.Get("loc");
            string direction=d=="b"?"后退":d=="f"?"前进":d=="l"?"左移":"右移";
            int err;
            if (!int.TryParse(f.Get("err"),out err)) return;
            bool exceeded=Math.Abs((long)err)>profile["arrival_mm"].Value;
            legResult.Foreground=exceeded ? UI.Red : UI.Mint;
            legResult.Text="最近一段  "+direction+"   "+(mode=="imu"?"纯 IMU":mode=="fuse"?"融合":"编码器")+
                "   目标 "+f.Get("goal")+" mm   估计 "+f.Get("delta")+" mm   "+
                (err<0 ? "超出 " : "剩余 ")+Math.Abs((long)err)+" mm   上限 "+profile["arrival_mm"].Value+
                " mm   横偏 "+f.Get("cross")+" mm   轮算 "+f.Get("wheel")+" mm";
        }
    }
}
