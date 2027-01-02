using System;
using System.Globalization;
using System.Windows.Data;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Shapes;

namespace Gongxun.Host
{
    internal sealed partial class RoadDesk
    {
        private readonly ComboBox[] rawOrder={UI.Select(91,RoadRun.Colors),UI.Select(91,RoadRun.Colors),UI.Select(91,RoadRun.Colors)};
        private readonly Image rawPreview=new Image {Stretch=Stretch.Uniform};
        private readonly Canvas rawGuide=new Canvas {ClipToBounds=true,IsHitTestVisible=false,Visibility=Visibility.Collapsed};
        private readonly Rectangle rawWindow=new Rectangle {Name="RawPickWindow",Stroke=UI.Gold,StrokeThickness=4,
            Fill=new SolidColorBrush(Color.FromArgb(24,255,194,87))};
        private readonly Ellipse rawCenter=new Ellipse {Width=12,Height=12,Fill=UI.Gold,Stroke=Brushes.Black,StrokeThickness=2};
        private readonly TextBlock rawStart=UI.Label("");
        private readonly TextBlock rawGap=UI.Text("",13,UI.Gold);
        internal static string ApproachInfo(RaceProfile profile)
        {
            int y=profile["dock[1].y"].Value;
            double gap=2315-y-Math.Max(280,profile["body_mm"].Value)/2.0;
            return "靠台调试 · Y 越大越近 · 车身与图纸台边"+
                   (gap<0?"投影重叠 "+(-gap):"名义间隙 "+gap)+" mm（未计偏航与停车误差） · 末段按输入行驶，请核对下方净空";
        }
        private readonly TextBlock rawStatus=UI.Text("固定观察 · 6 轴保持全局回升高度，5、7 轴在等待时保持不动",13,UI.Muted);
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
        private readonly StackPanel armTuning=new StackPanel();
        private readonly WrapPanel emmRow=new WrapPanel();
        private readonly WrapPanel rawPoseRow=new WrapPanel();
        private readonly TextBlock carryRange=UI.Label("");
        private readonly TextBlock trayMode=UI.Label("");
        private void ShowTrayMode()
        {
            var box=extra["tray_pick_lift"];
            box.IsReadOnly=box.Text=="";
            trayMode.Text=box.IsReadOnly?"旧档 · 逐槽转动料盘":"固定 2 号槽向外 · 5、7 轴选槽";
        }
        private void UpdateCarryRange()
        {
            var box=inputs["safe_lift"];
            double target;
            bool valid=double.TryParse(box.Text,NumberStyles.Float,CultureInfo.InvariantCulture,out target) &&
                target==Math.Truncate(target) && target>=p["axis[1].min"].Value && target<=p["axis[1].max"].Value;
            box.Foreground=valid?UI.Light:UI.Red;
            carryRange.Foreground=valid?UI.Muted:UI.Red;
            carryRange.Text="行程 "+p["axis[1].min"].Value+" … "+p["axis[1].max"].Value+
                "  ·  到位容差 ±"+p["axis_tol[1]"].Value+" 脉冲";
        }
        private void BindRawPose()
        {
            var labels=new[]{"停车 X","Y mm","观察 5 轴","伸缩 7 轴","抓取 6 轴","取料窗口 ±px",
                "升降全局 RPM","伸缩全局 RPM"};
            int index=0;
            foreach(string key in new[]{"dock[1].x","dock[1].y","pose[0].rotate","pose[0].reach","pose[0].lift","pick_tol",
                "axis[1].rpm","axis[2].rpm"}) {
                var source=key=="pick_tol"?extra[key]:inputs[key];
                var input=UI.Entry("",66);
                input.Tag=key;
                input.SetBinding(TextBox.TextProperty,new Binding("Text") {Source=source,Mode=BindingMode.TwoWay,
                    UpdateSourceTrigger=UpdateSourceTrigger.PropertyChanged});
                rawPoseRow.Children.Add(UI.Label(labels[index++]));
                rawPoseRow.Children.Add(input);
            }
            foreach(string key in new[]{"raw_fixed_x","raw_fixed_y","pick_tol"})
                extra[key].TextChanged+=delegate {UpdateRawWindow();};
            AddMotorSetting(rawPoseRow,"6 轴全局回升 / 收车", "safe_lift");
            rawPoseRow.Children.Add(carryRange);
            inputs["safe_lift"].TextChanged+=delegate {UpdateCarryRange();};
            inputs["axis[1].min"].TextChanged+=delegate {UpdateCarryRange();};
            inputs["axis[1].max"].TextChanged+=delegate {UpdateCarryRange();};
            inputs["axis_tol[1]"].TextChanged+=delegate {UpdateCarryRange();};
            UpdateCarryRange();
            UpdateRawWindow();
        }
        // Independent keys prevent old tracking offsets and radius defaults
        // in desk.ini or a GX2 import from changing the fixed observation.
        private static readonly string[,] rawFields={
            {"raw_fixed_x","抓取中心 X · px","320"},{"raw_fixed_y","抓取中心 Y · px","275"},
            {"raw_fixed_min","最小半径 px","45"},{"raw_fixed_max","最大半径 px","85"},
            {"raw_fixed_ms","连续停稳 ms","60"},
            {"tray_pick_lift","6 轴出槽抓取",""}
        };
        private string RawFieldDefault(int row)
        {
            return rawFields[row,2];
        }
        private void NeedCamera()
        {
            if(!online)throw new IOException("请先连接树莓派");
        }
        private void RawValue(string key,double value)
        {
            extra[key].Text=value.ToString("G12",CultureInfo.InvariantCulture);
        }

        internal void ShowRawFrame(BitmapSource frame)
        {
            rawPreview.Source=frame;
            rawGuide.Visibility=frame!=null && frame.PixelWidth==RoadRun.FixedFrameWidth &&
                frame.PixelHeight==RoadRun.FixedFrameHeight?Visibility.Visible:Visibility.Collapsed;
        }

        private double RawPixel(string key)
        {
            double value;
            return double.TryParse(extra[key].Text,NumberStyles.Float,CultureInfo.InvariantCulture,out value)?
                Math.Round(value,MidpointRounding.AwayFromZero):double.NaN;
        }

        private void UpdateRawWindow()
        {
            double x=RawPixel("raw_fixed_x"),y=RawPixel("raw_fixed_y"),tol=RawPixel("pick_tol");
            bool valid=RoadRun.ValidFixedWindow(x,y,tol);
            rawWindow.Visibility=rawCenter.Visibility=valid?Visibility.Visible:Visibility.Collapsed;
            if(!valid)return;
            var box=Rect.Intersect(new Rect(x-tol,y-tol,2*tol,2*tol),
                new Rect(0,0,RoadRun.FixedFrameWidth,RoadRun.FixedFrameHeight));
            Canvas.SetLeft(rawWindow,box.X);Canvas.SetTop(rawWindow,box.Y);
            rawWindow.Width=box.Width;rawWindow.Height=box.Height;
            Canvas.SetLeft(rawCenter,x-rawCenter.Width/2);Canvas.SetTop(rawCenter,y-rawCenter.Height/2);
        }
        private async Task TeachView(RoadRun r)
        {
            int rotate=await r.ReadPosition(5),reach=await r.ReadPosition(7);
            inputs["pose[0].rotate"].Text=rotate.ToString();
            inputs["pose[0].reach"].Text=reach.ToString();
            Note("已记录观察位 "+rotate+" / "+p["safe_lift"].Value+" / "+reach+"，抓取高度保持不变");
        }
        private async Task TeachPick(RoadRun r)
        {
            int lift=await r.ReadPosition(6);
            inputs["pose[0].lift"].Text=lift.ToString();
            Note("已记录 6 轴抓取高度 "+lift+" 脉冲，观察高度保持不变");
        }
        private readonly TextBlock trayStatus=UI.Text("树莓派车槽 · 尚未读取",14,UI.Mint);
        private void ShowTray(string slots)
        {
            trayStatus.Text="树莓派记录   "+string.Join("     ",new[]{3,2,1}.Select(i=>{
                int id=slots[i-1]-'0';
                return "槽 "+i+" · "+(id==0?"空":id+" 号"+RoadRun.Colors[id-1]);
            }));
        }
        private int[] PickColors() { return rawOrder.Select(b=>b.SelectedIndex+1).ToArray(); }
        private async Task InspectFixed(RoadRun r,bool measure)
        {
            NeedCamera();
            var hit=measure?await r.ObserveFixed(true):await r.WaitForMaterial(null);
            if(hit==null) {
                Note("未检测到唯一停稳物料，请核对夹爪下的物料和抓取窗口。参数未改动");
                return;
            }
            string summary=RoadRun.Colors[hit.Color-1]+"色停稳 · ("+hit.X+", "+hit.Y+") · 半径 "+hit.Radius+" px";
            if(measure) {
                RawValue("raw_fixed_x",hit.X); RawValue("raw_fixed_y",hit.Y);
                RawValue("raw_fixed_min",hit.Radius*3/4); RawValue("raw_fixed_max",(hit.Radius*5+3)/4);
                Note(summary+" · 已填固定窗口，核对后点保存本机");
            } else {
                Note(summary+(PickColors().Contains(hit.Color)?" · 在待抓颜色中":" · 非本轮颜色"));
            }
        }
        private FrameworkElement TurntablePanel()
        {
            int[] order={5,4,1};
            var row=new WrapPanel();
            row.Children.Add(UI.Label("待抓颜色"));
            for(int i=0;i<3;i++) {
                rawOrder[i].SelectedIndex=order[i]-1;
                row.Children.Add(rawOrder[i]);
            }
            row.Children.Add(UI.Button("只测停稳与颜色",()=>Run("检测停稳",r=>InspectFixed(r,false),false)));
            row.Children.Add(UI.Button("抓一件入下一槽",()=>Run("单件入槽",async r=>{
                NeedCamera();await r.PickByColor(PickColors(),true);
            })));
            row.Children.Add(UI.Button("连续抓满 3 → 2 → 1",()=>Run("连续入槽",async r=>{
                NeedCamera();await r.PickByColor(PickColors());
            }),true));
            var panel=new StackPanel();
            panel.Children.Add(Row(UI.Text("转盘抓取",16,UI.Mint),UI.Label("   先到先抓 · 依次放槽 3、2、1 · 观察时保持回升高度")));
            panel.Children.Add(Row(UI.Button("起点 → 转盘区",()=>Run("转盘直达",ToRaw),true),
                rawStart,UI.Label("从起点出发 · 自动收臂 · 到站停车，不扫码、不抓取")));
            panel.Children.Add(row);
            panel.Children.Add(Row(UI.Button("读取记录",()=>Run("读取车槽",r=>r.ReadTray(),false)),
                UI.Button("实物已清空，清记录",()=>Run("清空车槽记录",r=>r.ClearTray(),false)),trayStatus));
            panel.Children.Add(Row(UI.Button("到转盘观察位",()=>Run("转盘观察",r=>r.RawView())),
                UI.Button("用当前物料标定窗口",()=>Run("标定窗口",r=>InspectFixed(r,true),false)),
                UI.Button("记录当前观察位",()=>Run("记录观察位",TeachView,false)),
                UI.Button("记录当前抓取高度",()=>Run("记录抓高",TeachPick,false)),
                UI.Button("保存本机",()=>SaveFile(false))));
            rawPoseRow.Margin=new Thickness(0,0,0,6);
            panel.Children.Add(rawPoseRow);
            emmRow.Children.Add(UI.Text("Emm 加速度",15,UI.Mint));
            panel.Children.Add(emmRow);
            panel.Children.Add(armTuning);
            panel.Children.Add(UI.Label("主行程 1–255 档，越大加减速越快，0 取消曲线。补位范围填 0 关闭补位。修改后点「下发当前参数」。"));
            rawGap.TextWrapping=TextWrapping.Wrap;
            panel.Children.Add(rawGap);
            rawStatus.TextWrapping=TextWrapping.Wrap;
            panel.Children.Add(rawStatus);
            var body=new DockPanel {Margin=new Thickness(0,8,0,0)};
            var cameraView=new Grid();
            cameraView.Children.Add(UI.Text("夹爪相机 · 等待画面",13,UI.Muted));
            var frameView=new Grid {Width=RoadRun.FixedFrameWidth,Height=RoadRun.FixedFrameHeight};
            frameView.Children.Add(rawPreview);
            rawGuide.Children.Add(rawWindow);rawGuide.Children.Add(rawCenter);
            frameView.Children.Add(rawGuide);
            cameraView.Children.Add(new Viewbox {Child=frameView});
            var picture=new Border {Width=296,Height=222,Background=UI.Panel,Child=cameraView,Margin=new Thickness(0,0,14,0)};
            DockPanel.SetDock(picture,Dock.Left);
            body.Children.Add(picture);
            var fields=new WrapPanel();
            for(int i=0;i<rawFields.GetLength(0);i++) {
                string key=rawFields[i,0];
                var box=UI.Entry(saved.ContainsKey(key)?saved[key]:RawFieldDefault(i),80);
                box.Tag=key;
                extra.Add(key,box);
                box.TextChanged+=delegate {InvalidatePlan();};
                if(key=="tray_pick_lift") {
                    ShowTrayMode();
                    box.ToolTip="实槽取料共用的 6 轴相对脉冲。旧式料盘档案沿用各槽升降值。";
                    rawPoseRow.Children.Add(UI.Row(UI.Label(rawFields[i,1]),box,trayMode));
                    continue;
                }
                var label=UI.Label(rawFields[i,1]);label.Width=128;
                var field=UI.Row(label,box);field.Margin=new Thickness(0,0,2,6);
                fields.Children.Add(field);
            }
            var right=new StackPanel();
            right.Children.Add(fields);
            right.Children.Add(UI.Text("黄框内为物料中心的允许范围，圆点为标定中心。",13,UI.Gold));
            var hint=UI.Label("调试选三种颜色，比赛读取二维码。夹紧抬升后直达车槽，放完由树莓派记色。单件可接着抓，抓满前先核对实物。调试完成停在槽上方，行车前请收臂。");
            hint.TextWrapping=TextWrapping.Wrap;right.Children.Add(hint);
            body.Children.Add(right);panel.Children.Add(body);
            return UI.Box(panel);
        }
    }
}
