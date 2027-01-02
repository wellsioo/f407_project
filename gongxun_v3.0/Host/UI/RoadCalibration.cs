using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed partial class RoadDesk
    {
        private readonly Dictionary<string,TextBox> inputs=new Dictionary<string,TextBox>();
        private readonly Dictionary<string,TextBox> extra=new Dictionary<string,TextBox>();
        private readonly Dictionary<string,string> saved=new Dictionary<string,string>();
        private readonly TextBlock datumAngles=UI.Label("");
        private readonly TextBlock placementStatus=UI.Text("",13);
        private Button placeBatch;

        private void UpdatePlacementStatus()
        {
            string problem=RoadRun.ProcessPlacementProblem(p);
            placeBatch.IsEnabled=problem==null;
            placementStatus.Foreground=problem==null?UI.Muted:UI.Red;
            placementStatus.Text=problem??"请先对准粗加工工位。空槽也会执行取放动作。";
        }

        private FrameworkElement ProcessPanel(WrapPanel fields)
        {
            placeBatch=UI.Button("一键放置  1 → 2 → 3",()=>Run("粗加工一键放置",r=>r.PlaceProcessBatch(online)),true);
            placementStatus.TextWrapping=TextWrapping.Wrap;
            var panel=new StackPanel();
            panel.Children.Add(Row(placeBatch,UI.Label("槽 1 → 环 1　槽 2 → 环 2　槽 3 → 环 3")));
            panel.Children.Add(placementStatus);
            panel.Children.Add(fields);
            return panel;
        }
        private static readonly string[,] options={
            {"arm_zero_deg","收车时臂角 °","0"},{"motor_per_arm","电机转 / 臂转（含方向）","0"},
            {"view_reach","看环伸出脉冲","1364"},{"align_rpm","校正速度 RPM","20"},
            {"target_x","2 号目标 X · px","0"},{"target_y","2 号目标 Y · px","0"},
            {"target_line_deg","基准线角 °","0"},{"line_per_arm_deg","线角 / 臂角","0"},
            {"line_per_turn_deg","线角 / 左转角","0"},{"dx_per_forward","前进 ΔX · px/mm","0"},
            {"dy_per_forward","前进 ΔY · px/mm","0"},{"dx_per_left","左移 ΔX · px/mm","0"},
            {"dy_per_left","左移 ΔY · px/mm","0"},{"yaw_tol_deg","航向容差 °","1"},
            {"pixel_tol","中心容差 px","2"},{"arm_tol_deg","臂角容差 °","0.5"},{"pick_tol","固定取料位置容差 ±px","40"}
        };
        private void ReadSettings()
        {
            if(testing)return;
            string file=Path.Combine(local,"desk.ini");
            if(!File.Exists(file))return;
            foreach(string line in File.ReadAllLines(file)) {
                int index=line.IndexOf('=');
                if(index>0 && !line.StartsWith("tray_pick_lift="))saved[line.Substring(0,index)]=line.Substring(index+1);
            }
            if(saved.ContainsKey("port"))ports.Text=saved["port"];
            if(saved.ContainsKey("host"))address.Text=saved["host"];
        }
        private void SaveSettings()
        {
            if(testing)return;
            var lines=new List<string>{"port="+ports.Text,"host="+address.Text};
            lines.AddRange(extra.Where(pair=>pair.Key!="tray_pick_lift").Select(pair=>pair.Key+"="+pair.Value.Text));
            File.WriteAllLines(Path.Combine(local,"desk.ini"),lines);
        }
        private Dictionary<string,double> Values()
        {
            var data=new Dictionary<string,double>();
            foreach(var pair in extra) {
                if(pair.Key=="tray_pick_lift" && pair.Value.IsReadOnly)continue;
                double n;
                if(!double.TryParse(pair.Value.Text,NumberStyles.Float,CultureInfo.InvariantCulture,out n) ||
                    double.IsInfinity(n) || double.IsNaN(n))throw new InvalidDataException("标定输入无效 · "+pair.Key);
                data.Add(pair.Key,n);
            }
            if(p.Invalid.Count>0)throw new InvalidDataException(p.InvalidMessage());
            return data;
        }
        private void AddMotorSetting(WrapPanel row,string label,string key)
        {
            var source=inputs[key];
            var box=UI.Entry("",60);
            box.Tag=key;
            box.ToolTip=source.ToolTip;
            box.SetBinding(TextBox.TextProperty,new System.Windows.Data.Binding("Text") {
                Source=source,Mode=System.Windows.Data.BindingMode.TwoWay,
                UpdateSourceTrigger=System.Windows.Data.UpdateSourceTrigger.PropertyChanged});
            box.SetBinding(TextBox.ForegroundProperty,new System.Windows.Data.Binding("Foreground") {Source=source});
            row.Children.Add(Row(UI.Label(label),box));
        }
        private void BindEmmAcceleration()
        {
            string[] names={"1 左前","2 右前","3 左后","4 右后","5 回转","6 升降","7 伸缩"};
            for(int i=0;i<4;i++) AddMotorSetting(emmRow,names[i],"emm_accel["+i+"]");
            for(int i=0;i<3;i++) {
                var row=new WrapPanel {Margin=new Thickness(0,4,0,0)};
                AddMotorSetting(row,names[i+4]+" · 主行程档","emm_accel["+(i+4)+"]");
                AddMotorSetting(row,"补位档","trim_accel["+i+"]");
                AddMotorSetting(row,"补位范围 · 脉冲","trim_span["+i+"]");
                AddMotorSetting(row,"到位容差 ±脉冲","axis_tol["+i+"]");
                if(i==2)AddMotorSetting(row,"追加等待 ms","reach_settle_ms");
                armTuning.Children.Add(row);
            }
        }
        private void SaveFile(bool export)
        {
            try {
                Values();
                string file=localProfile;
                if(export) {
                    var dlg=new Microsoft.Win32.SaveFileDialog {Filter="工创档案|*.gx2",FileName="路段标定-"+DateTime.Now.ToString("yyyyMMdd-HHmm")+".gx2"};
                    if(dlg.ShowDialog()!=true)return;
                    file=dlg.FileName;
                }
                p.Save(file);
                File.AppendAllLines(file,extra.Select(pair=>"# road."+pair.Key+"="+pair.Value.Text));
                Snapshot(export?"导出":"保存本机");SaveSettings();Note("已保存 "+file);
            } catch(Exception e){Note(e.Message);}
        }
        internal static Dictionary<string,string> VisionSettings(string file)
        {
            var settings=File.ReadLines(file).Where(s=>s.StartsWith("# road.")).ToArray();
            bool legacy=!settings.Any(s=>s.StartsWith("# road.raw_fixed_"));
            var values=new Dictionary<string,string>();
            foreach(string line in settings) {
                if(legacy && line=="# road.pick_tol=10")continue; // obsolete tracking default
                string[] kv=line.Substring(7).Split('=');
                if(kv.Length==2 && kv[0]!="port" && kv[0]!="host")values[kv[0]]=kv[1];
            }
            return values;
        }
        private void Import()
        {
            var dlg=new Microsoft.Win32.OpenFileDialog {Filter="工创档案|*.gx2"};
            if(dlg.ShowDialog()!=true)return;
            try {
                p.Load(dlg.FileName);p["road_mode"].Value=1;
                foreach(var pair in inputs)pair.Value.Text=RaceProfile.Display(p[pair.Key],p[pair.Key].Value);
                zone.SelectedIndex=p["zone"].Value-1;
                ShowDatumAngles();
                for(int i=0;i<rawFields.GetLength(0);i++)extra[rawFields[i,0]].Text=RawFieldDefault(i);
                foreach(var pair in VisionSettings(dlg.FileName))
                    if(extra.ContainsKey(pair.Key))extra[pair.Key].Text=pair.Value;
                ShowTrayMode();
                Snapshot("导入");tuning.RefreshLimits();InvalidatePlan();Note("已导入 "+dlg.FileName);
            } catch(Exception e){Note(e.Message);}
        }
        private static UIElement Field(string name,string unit,TextBox edit)
        {
            var label=UI.Text(name,13);
            label.Width=193;label.ToolTip=name;
            var row=UI.Row(label,edit,UI.Label(unit));
            row.Width=370;row.Margin=new Thickness(0,3,0,3);return row;
        }
        private void ShowDatumAngles()
        {
            var angles=Enumerable.Range(0,3).Select(i=>p["datum_md["+i+"]"].Value).ToArray();
            datumAngles.Text=angles.Any(a=>a<0)?"三轴零位未采集":
                String.Join("  ·  ",angles.Select((angle,i)=>(i+5)+" 轴 "+
                    (angle/1000.0).ToString("0.###",CultureInfo.InvariantCulture)+"°"));
        }
        private int ReadDatumAngle(Frame sample,int axis)
        {
            int angle,flags,relative;
            string id=(axis+5)+" 轴";
            if(sample.Get("rpm")!="0" || !int.TryParse(sample.Get("flags"),out flags) ||
               (flags & 0x3F8F)!=0x0303 || sample.Get("ppr")!=p["axis["+axis+"].ppr"].Value.ToString(CultureInfo.InvariantCulture) ||
               !int.TryParse(sample.Get("abs_md"),out angle) || angle<0 || angle>=360000)
                throw new InvalidDataException(id+" 未停稳、配置不符或未读到有效单圈角");
            if(int.TryParse(sample.Get("rel"),out relative) && Math.Abs((long)relative)>2)
                throw new InvalidDataException(id+" 请先对齐编码器零点标记，回升目标不能作为新零点");
            return angle;
        }
        private async Task ResetArmDatum(RoadRun run)
        {
            if(applied!=p.Hash) {
                await run.Upload(false);
                Synced();
            }
            var angles=new int[3];
            for(int pass=0;pass<2;pass++) {
                if(pass==1)await Task.Delay(160,owner.Token);
                for(int axis=0;axis<3;axis++) {
                    int id=axis+5;
                    int angle=ReadDatumAngle(await Exchange("arm "+id+" datum","ARM id="+id+" state=read"),axis);
                    int drift=Math.Abs(angle-angles[axis]);
                    if(pass==1 && (long)Math.Min(drift,360000-drift)*p["axis["+axis+"].ppr"].Value>720000)
                        throw new InvalidDataException(id+" 轴两次读数不一致，请停稳后再采集");
                    angles[axis]=angle;
                }
            }
            for(int i=0;i<3;i++)p["datum_md["+i+"]"].Value=angles[i];
            p["boot_md"].Value=angles[0];
            foreach(string key in new[]{"folded_rotate","folded_reach"})
                inputs[key].Text=RaceProfile.Display(p[key],0);
            applied=null;
            ShowDatumAngles();
            await run.Upload(true);
            Synced();
            SaveFile(false);
            var reply=await Exchange("cfg datum "+p.Hash,"DATUM state=ready");
            if(reply.Get("refs")!="7")throw new InvalidDataException("已保存零点，当前坐标未建立");
            Note("三轴零点已保存到主控 Flash，当前坐标已建立。");
        }
        private FrameworkElement Calibration()
        {
            var d=new DockPanel();
            Top(d,Row(UI.Button("导入",Import),UI.Button("导出",()=>SaveFile(true)),UI.Button("保存本机",()=>SaveFile(false)),
                UI.Button("下发当前参数",()=>Run("下发",async r=>{await r.Upload(false); Synced();SaveFile(false);},false),true),
                UI.Button("写入主控 · 下次上电生效",()=>Run("写入主控",async r=>{await r.Upload(true);Synced();SaveFile(false);},false))));
            var panel=new StackPanel();
            panel.Children.Add(Row(UI.Button("重置并保存三轴零点",()=>Run("重置三轴零点",ResetArmDatum,false)),
                UI.Label("仅在重新标定零点时使用。上电回零前须确认三个电机方向。")));
            panel.Children.Add(datumAngles);
            ShowDatumAngles();
            var tests=new StackPanel();
            var direction=UI.Select(95,"前进","后退","左移","右移","左转","右转");
            var distance=UI.Entry("300",76);
            var slot=UI.Select(85,"槽 1","槽 2","槽 3");
            var ring=UI.Select(85,"环 1","环 2","环 3");
            var layer=UI.Select(100,"粗加工","结果下层","结果上层");
            tests.Children.Add(Row(direction,distance,UI.Label("mm / °"),
                UI.Button("定距 / 定角",()=>Run("底盘复测",async r=>{
                    int n=int.Parse(distance.Text);
                    if(n<=0)throw new InvalidDataException("请输入正距离或角度");
                    double delta=await r.Travel(new[]{"f","b","l","r","ccw","cw"}[direction.SelectedIndex],n,p["travel_rpm"].Value);
                    Note(direction.SelectedIndex<4?"卡尔曼估计位移 "+delta+" mm":"IMU 转角 "+delta+"°");
                })),UI.Button("转到 180° 观察位",()=>Run("观察位",r=>r.ObservePose())),
                UI.Button("测三环中心和线角",()=>Run("看环",async r=>Note(await Request("/measure")),false)),
                UI.Button("180° 视觉校正",()=>Run("视觉校正",r=>r.Align()))));
            tests.Children.Add(Row(slot,ring,layer,
                UI.Button("手动抓放（不判色）",()=>Run("抓取",r=>r.Transfer(slot.SelectedIndex+1,0,false))),
                UI.Button("槽 → 环",()=>Run("放置",r=>r.Transfer(slot.SelectedIndex+1,4+ring.SelectedIndex+3*layer.SelectedIndex,true))),
                UI.Button("加工回取",()=>Run("回取",r=>r.Transfer(slot.SelectedIndex+1,4+ring.SelectedIndex,false))),
                UI.Button("收臂",()=>Run("收臂",r=>r.Fold()))));
            tests.Children.Add(Row(UI.Button("用当前画面标定 2 号目标和线角",()=>Run("读基准",async r=>{
                string[] m=(await Request("/measure")).Split(' ');
                if(m.Length!=4 || m[0]!="RINGS")throw new InvalidDataException("无法读取三环");
                extra["target_x"].Text=m[1];extra["target_y"].Text=m[2];extra["target_line_deg"].Text=m[3];
                Note("已填入基准 · "+string.Join("  ",m.Skip(1))+" · 保存本机后保留");
            },false)),UI.Label("仅在人工确认车身与观察位正确时采基准")));
            panel.Children.Add(UI.Box(tests));
            panel.Children.Add(TurntablePanel());
            panel.Children.Add(UI.Text("视觉与绝对角    /    车身向前、向左、逆时针为正，图像向右、向下、顺时针为正",15,UI.Mint));
            var vision=new WrapPanel();
            for(int i=0;i<options.GetLength(0);i++) {
                string key=options[i,0];
                var input=UI.Entry(saved.ContainsKey(key)?saved[key]:options[i,2],105);
                extra.Add(key,input);vision.Children.Add(Field(options[i,1],"",input));
                input.TextChanged+=delegate {InvalidatePlan();};
            }
            panel.Children.Add(vision);
            panel.Children.Add(UI.Label("传动比、像素响应和扭矩系数需实测。扭矩阈值 0 关闭估算保护。"));
            foreach(string group in p.Groups) {
                if(group.Contains("雷达") || group=="容错与联调") continue;
                var fields=new WrapPanel();
                foreach(var f in p.Fields.Where(q=>q.Group==group)) {
                    if(f.Key=="road_mode" || f.Key=="tray_depth" || f.Key.StartsWith("finish_rpm") ||
                        f.Key=="boot_md" || f.Key=="encoder_sign" || f.Key.StartsWith("datum_md[") ||
                        f.Key=="scan_ms" || f.Key=="park_each" || f.Key=="guard_ms")continue;
                    var input=UI.Entry(RaceProfile.Display(f,f.Value),87);
                    inputs[f.Key]=input;
                    input.ToolTip=f.Key+"  ·  "+RaceProfile.Display(f,f.Min)+" … "+RaceProfile.Display(f,f.Max)+" "+RaceProfile.Unit(f);
                    if(f.Key.StartsWith("emm_accel["))
                        input.ToolTip="Emm 加速度档位 1–255，数值越大加减速越快。0 不使用加减速曲线。改后点下发当前参数。";
                    if(f.Key=="boot_signs")
                        input.ToolTip="方向实测后填写。反向轴加对应值：5 轴 1，6 轴 2，7 轴 4。同向轴加 0。-1 表示未核对。";
                    input.TextChanged+=delegate {
                        bool ok=p.EditDisplay(f,input.Text);
                        input.Foreground=ok?UI.Light:UI.Red;
                        if(f.Key=="zone" && ok)zone.SelectedIndex=f.Value-1;
                        if(!ok)Note(f.Label+" · "+input.ToolTip);
                        applied=null;status.Text="参数待下发";InvalidatePlan();
                    };
                    string label=f.Label.Replace("自动速度","速度上限");
                    if(f.Group=="转盘与车槽" && label.StartsWith("车槽"))label=label.Replace("6 升降","6 入槽放置");
                    fields.Children.Add(Field(label,RaceProfile.Unit(f),input));
                }
                panel.Children.Add(new Expander {Header=group=="三轴软限位"?"电机全局限位、上电与扭矩":group,
                    Content=group=="粗加工工位"?ProcessPanel(fields):fields,
                    FontSize=15,Margin=new Thickness(0,9,0,5),IsExpanded=group=="三轴软限位"});
            }
            foreach(var input in inputs.Values)input.TextChanged+=delegate {UpdatePlacementStatus();};
            UpdatePlacementStatus();
            BindRawPose();
            BindEmmAcceleration();
            d.Children.Add(Scroll(panel));return d;
        }
    }
}
