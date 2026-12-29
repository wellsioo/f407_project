using System;
using System.Globalization;
using System.Windows.Data;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;

namespace Gongxun.Host
{
    internal sealed partial class RoadDesk
    {
        private readonly ComboBox[] rawOrder={UI.Select(91,RoadRun.Colors),UI.Select(91,RoadRun.Colors),UI.Select(91,RoadRun.Colors)};
        private readonly CheckBox trackRace=new CheckBox {Content="比赛也跟踪",VerticalAlignment=VerticalAlignment.Center};
        private readonly Image rawPreview=new Image {Stretch=Stretch.Uniform,MaxWidth=320,MaxHeight=230};
        private readonly TextBlock rawStart=UI.Label("");
        private readonly TextBlock rawGap=UI.Text("",13,UI.Gold);
        internal static string ApproachInfo(RaceProfile profile)
        {
            int y=profile["dock[1].y"].Value;
            double gap=2315-y-Math.Max(280,profile["body_mm"].Value)/2.0;
            return "靠台调试 · Y 越大越近 · 车身与图纸台边"+
                   (gap<0?"投影重叠 "+(-gap):"名义间隙 "+gap)+" mm（未计偏航与停车误差） · 末段按输入行驶，请核对下方净空";
        }
        private readonly TextBlock rawStatus=UI.Text("到站后车左侧对转盘 · 跟踪和抓取从当前停车位置开始",13,UI.Muted);
        private async Task ToRaw(RoadRun run)
        {
            NeedCamera();
            var route=await Plan("",true);
            Note(ApproachInfo(p));
            Note("转盘直达 · "+(route.Length-1)+" 段 · 收臂后出发");
            await run.Execute(route);
            planLabel.Text="转盘直达行程结束";
            Note("转盘直达行程结束 · 已停车，未抓取 · "+poseLabel.Text);
        }
        private readonly WrapPanel rawPoseRow=new WrapPanel();
        private void BindRawPose()
        {
            var labels=new[]{"停车 X","Y mm","观察 5 轴","伸缩 7 轴","抓取 6 轴","取料窗口 px"};
            int index=0;
            foreach(string key in new[]{"dock[1].x","dock[1].y","pose[0].rotate","pose[0].reach","pose[0].lift","pick_tol"}) {
                var source=key=="pick_tol"?extra[key]:inputs[key];
                var input=UI.Entry("",66);
                input.SetBinding(TextBox.TextProperty,new Binding("Text") {Source=source,Mode=BindingMode.TwoWay,
                    UpdateSourceTrigger=UpdateSourceTrigger.PropertyChanged});
                rawPoseRow.Children.Add(UI.Label(labels[index++]));
                rawPoseRow.Children.Add(input);
            }
            foreach(var box in new[]{inputs["pose[0].rotate"],inputs["pose[0].reach"],extra["raw_lift"]})
                box.TextChanged+=delegate { ClearRawFit();trackRace.IsChecked=false; };
        }
        private static readonly string[] rawMatrix={"raw_x","raw_y","raw_fx","raw_fy","raw_rx","raw_ry"};
        private static readonly string[,] rawFields={
            {"raw_lift","观察 6 轴 · 脉冲","0"},{"raw_rpm","跟踪底盘 RPM","20"},
            {"raw_rmin","最小半径 px","28"},{"raw_rmax","最大半径 px","45"},
            {"raw_step","标定 7 轴步长","300"},{"raw_x","取料中心 X","-1"},{"raw_y","取料中心 Y","-1"},
            {"raw_fx","前进 ΔX px/mm","0"},{"raw_fy","前进 ΔY px/mm","0"},
            {"raw_rx","7 轴 ΔX px/脉冲","0"},{"raw_ry","7 轴 ΔY px/脉冲","0"}
        };
        private int FirstColor { get {return rawOrder[0].SelectedIndex+1;} }
        private void NeedCamera()
        {
            if(!online)throw new IOException("请先连接树莓派");
        }
        private void RawValue(string key,double value)
        {
            extra[key].Text=value.ToString("G12",CultureInfo.InvariantCulture);
        }
        private void ClearRawFit()
        {
            foreach(var key in rawMatrix)RawValue(key,key=="raw_x" || key=="raw_y"?-1:0);
        }
        private async Task TeachView(RoadRun r)
        {
            int rotate=await r.ReadPosition(5),lift=await r.ReadPosition(6),reach=await r.ReadPosition(7);
            inputs["pose[0].rotate"].Text=rotate.ToString();
            inputs["pose[0].reach"].Text=reach.ToString();
            RawValue("raw_lift",lift);
            Note("已记录观察位 "+rotate+" / "+lift+" / "+reach+"，请重新标定取料中心和响应。抓取高度保持不变");
        }
        private async Task TeachPick(RoadRun r)
        {
            int lift=await r.ReadPosition(6);
            inputs["pose[0].lift"].Text=lift.ToString();
            Note("已记录 6 轴抓取高度 "+lift+" 脉冲，观察高度保持不变");
        }
        private async Task MeasureRawSize(RoadRun r)
        {
            NeedCamera();
            var hit=await r.ObserveMaterial(FirstColor,true);
            if(hit==null || !hit.Still) {
                Note("请停盘，让第一色物料在夹爪下完整可见。半径设置未改动");
                return;
            }
            int low=hit.Radius*3/4,high=Math.Min(240,(hit.Radius*5+3)/4);
            RawValue("raw_rmin",low);RawValue("raw_rmax",high);
            Note("完整物料半径 "+hit.Radius+" px · 已填 "+low+"–"+high+" px，核对后保存本机");
        }
        private async Task FitRaw(RoadRun r)
        {
            NeedCamera();
            int color=FirstColor;
            var result=await r.CalibrateRaw(color);
            for(int i=0;i<rawMatrix.Length;i++)RawValue(rawMatrix[i],result[i]);
            Note("已填入取料中心和两轴响应，核对后点保存本机");
        }
        private FrameworkElement TurntablePanel()
        {
            int[] order={5,4,1};
            var row=new WrapPanel();
            for(int i=0;i<3;i++) {
                row.Children.Add(UI.Label("槽 "+(i+1)));
                rawOrder[i].SelectedIndex=order[i]-1;
                row.Children.Add(rawOrder[i]);
            }
            row.Children.Add(UI.Button("只跟踪不下爪",()=>Run("跟踪",async r=>{
                NeedCamera();await r.Follow(FirstColor);
                Note("已对准，保留当前跟踪位置。下次测试前复核停车点");
            })));
            row.Children.Add(UI.Button("抓第一件 → 槽 1",()=>Run("单件入槽",async r=>{
                NeedCamera();await r.PickSequence(new[]{FirstColor});
            })));
            row.Children.Add(UI.Button("按顺序抓取入槽",()=>Run("三件入槽",async r=>{
                NeedCamera();await r.PickSequence(rawOrder.Select(b=>b.SelectedIndex+1).ToArray());
            }),true));
            row.Children.Add(trackRace);
            var panel=new StackPanel();
            panel.Children.Add(Row(UI.Text("转盘抓取",16,UI.Mint),UI.Label("   从左到右依次入槽 · 识别和单件测试用第一个颜色")));
            panel.Children.Add(Row(UI.Button("起点 → 转盘区",()=>Run("转盘直达",ToRaw),true),
                rawStart,UI.Label("从起点出发 · 自动收臂 · 到站停车，不扫码、不抓取")));
            panel.Children.Add(row);
            panel.Children.Add(Row(UI.Button("到转盘观察位",()=>Run("转盘观察",async r=>{await r.RawView();})),
                UI.Button("识别第一色",()=>Run("看物料",async r=>{
                    NeedCamera();if(await r.ObserveMaterial(FirstColor)==null)await r.ObserveMaterial(FirstColor,true);
                },false)),UI.Button("测完整物料半径",()=>Run("测半径",MeasureRawSize,false)),
                UI.Button("记录当前观察位",()=>Run("记录观察位",TeachView,false)),
                UI.Button("记录当前抓取高度",()=>Run("记录抓高",TeachPick,false)),
                UI.Button("静盘标定中心与响应",()=>Run("取料标定",FitRaw)),
                UI.Button("保存本机",()=>SaveFile(false))));
            rawPoseRow.Margin=new Thickness(0,0,0,6);
            panel.Children.Add(rawPoseRow);
            rawGap.TextWrapping=TextWrapping.Wrap;
            panel.Children.Add(rawGap);
            rawStatus.TextWrapping=TextWrapping.Wrap;
            panel.Children.Add(rawStatus);
            var body=new DockPanel {Margin=new Thickness(0,8,0,0)};
            var cameraView=new Grid();
            cameraView.Children.Add(UI.Text("夹爪相机 · 等待画面",13,UI.Muted));
            cameraView.Children.Add(rawPreview);
            var picture=new Border {Width=296,Height=222,Background=UI.Panel,Child=cameraView,Margin=new Thickness(0,0,14,0)};
            DockPanel.SetDock(picture,Dock.Left);
            body.Children.Add(picture);
            var fields=new WrapPanel();
            for(int i=0;i<rawFields.GetLength(0);i++) {
                string key=rawFields[i,0];
                var box=UI.Entry(saved.ContainsKey(key)?saved[key]:rawFields[i,2],80);
                extra.Add(key,box);
                box.TextChanged+=delegate {InvalidatePlan();};
                var label=UI.Label(rawFields[i,1]);label.Width=128;
                var field=UI.Row(label,box);field.Margin=new Thickness(0,0,2,6);
                fields.Children.Add(field);
            }
            var right=new StackPanel();
            right.Children.Add(fields);
            var hint=UI.Label("边缘色块只引导靠近，完整停稳才下爪。首次先停盘，把第一色对准夹爪，测完整物料半径，再标定中心与响应。标定会往返伸缩并前进 10 mm 再返回。");
            hint.TextWrapping=TextWrapping.Wrap;right.Children.Add(hint);
            body.Children.Add(right);panel.Children.Add(body);
            return UI.Box(panel);
        }
    }
}
