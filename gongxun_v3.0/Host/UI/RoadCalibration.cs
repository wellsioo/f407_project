using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed partial class RoadDesk
    {
        private readonly Dictionary<string,TextBox> inputs=new Dictionary<string,TextBox>();
        private readonly Dictionary<string,TextBox> extra=new Dictionary<string,TextBox>();
        private readonly Dictionary<string,string> saved=new Dictionary<string,string>();
        private static readonly string[,] options={
            {"arm_zero_deg","收车时臂角 °","0"},{"motor_per_arm","电机转 / 臂转（含方向）","0"},
            {"view_reach","看环伸出脉冲","1364"},{"align_rpm","校正速度 RPM","20"},
            {"target_x","2 号目标 X · px","0"},{"target_y","2 号目标 Y · px","0"},
            {"target_line_deg","基准线角 °","0"},{"line_per_arm_deg","线角 / 臂角","0"},
            {"line_per_turn_deg","线角 / 左转角","0"},{"dx_per_forward","前进 ΔX · px/mm","0"},
            {"dy_per_forward","前进 ΔY · px/mm","0"},{"dx_per_left","左移 ΔX · px/mm","0"},
            {"dy_per_left","左移 ΔY · px/mm","0"},{"yaw_tol_deg","航向容差 °","1"},
            {"pixel_tol","中心容差 px","2"},{"arm_tol_deg","臂角容差 °","0.5"},{"pick_tol","取料窗口 px","10"}
        };
        private void ReadSettings()
        {
            if(testing)return;
            string file=Path.Combine(local,"desk.ini");
            if(!File.Exists(file))return;
            foreach(string line in File.ReadAllLines(file)) {
                int index=line.IndexOf('=');
                if(index>0)saved[line.Substring(0,index)]=line.Substring(index+1);
            }
            if(saved.ContainsKey("port"))ports.Text=saved["port"];
            if(saved.ContainsKey("host"))address.Text=saved["host"];
        }
        private void SaveSettings()
        {
            if(testing)return;
            var lines=new List<string>{"port="+ports.Text,"host="+address.Text};
            lines.AddRange(extra.Select(pair=>pair.Key+"="+pair.Value.Text));
            File.WriteAllLines(Path.Combine(local,"desk.ini"),lines);
        }
        private Dictionary<string,double> Values()
        {
            var data=new Dictionary<string,double>();
            foreach(var pair in extra) {
                double n;
                if(!double.TryParse(pair.Value.Text,NumberStyles.Float,CultureInfo.InvariantCulture,out n) ||
                    double.IsInfinity(n) || double.IsNaN(n))throw new InvalidDataException("标定输入无效 · "+pair.Key);
                data.Add(pair.Key,n);
            }
            if(p.Invalid.Count>0)throw new InvalidDataException(p.InvalidMessage());
            return data;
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
                SaveSettings();Note("已保存 "+file);
            } catch(Exception e){Note(e.Message);}
        }
        private void Import()
        {
            var dlg=new Microsoft.Win32.OpenFileDialog {Filter="工创档案|*.gx2"};
            if(dlg.ShowDialog()!=true)return;
            try {
                p.Load(dlg.FileName);p["road_mode"].Value=1;
                foreach(var pair in inputs)pair.Value.Text=RaceProfile.Display(p[pair.Key],p[pair.Key].Value);
                zone.SelectedIndex=p["zone"].Value-1;
                foreach(string line in File.ReadLines(dlg.FileName).Where(s=>s.StartsWith("# road."))) {
                    string[] kv=line.Substring(7).Split('=');
                    if(kv.Length==2 && extra.ContainsKey(kv[0]))extra[kv[0]].Text=kv[1];
                }
                tuning.RefreshLimits();InvalidatePlan();Note("已导入 "+dlg.FileName);
            } catch(Exception e){Note(e.Message);}
        }
        private static UIElement Field(string name,string unit,TextBox edit)
        {
            var label=UI.Text(name,13);
            label.Width=193;label.ToolTip=name;
            var row=UI.Row(label,edit,UI.Label(unit));
            row.Width=370;row.Margin=new Thickness(0,3,0,3);return row;
        }
        private FrameworkElement Calibration()
        {
            var d=new DockPanel();
            Top(d,Row(UI.Button("导入",Import),UI.Button("导出",()=>SaveFile(true)),UI.Button("保存本机",()=>SaveFile(false)),
                UI.Button("下发当前参数",()=>Run("下发",async r=>{await r.Upload(false); Synced();SaveFile(false);},false),true),
                UI.Button("写入主控 · 下次上电生效",()=>Run("写入主控",async r=>{await r.Upload(true);Synced();SaveFile(false);},false))));
            var panel=new StackPanel();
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
                    Note("实测增量 "+delta+(direction.SelectedIndex<4?" mm":"°"));
                })),UI.Button("转到 180° 观察位",()=>Run("观察位",r=>r.ObservePose())),
                UI.Button("测三环中心和线角",()=>Run("看环",async r=>Note(await Request("/measure")),false)),
                UI.Button("180° 视觉校正",()=>Run("视觉校正",r=>r.Align()))));
            tests.Children.Add(Row(slot,ring,layer,
                UI.Button("固定抓入槽",()=>Run("抓取",r=>r.Transfer(slot.SelectedIndex+1,0,false,0))),
                UI.Button("槽 → 环",()=>Run("放置",r=>r.Transfer(slot.SelectedIndex+1,4+ring.SelectedIndex+3*layer.SelectedIndex,true,0))),
                UI.Button("加工回取",()=>Run("回取",r=>r.Transfer(slot.SelectedIndex+1,4+ring.SelectedIndex,false,0))),
                UI.Button("收臂",()=>Run("收臂",r=>r.Fold()))));
            tests.Children.Add(Row(UI.Button("用当前画面标定 2 号目标和线角",()=>Run("读基准",async r=>{
                string[] m=(await Request("/measure")).Split(' ');
                if(m.Length!=4 || m[0]!="RINGS")throw new InvalidDataException("无法读取三环");
                extra["target_x"].Text=m[1];extra["target_y"].Text=m[2];extra["target_line_deg"].Text=m[3];
                Note("已填入基准 · "+string.Join("  ",m.Skip(1))+" · 保存本机后保留");
            },false)),UI.Label("仅在人工确认车身与观察位正确时采基准")));
            panel.Children.Add(UI.Box(tests));
            panel.Children.Add(UI.Text("视觉与绝对角    /    车身向前、向左、逆时针为正，图像向右、向下、顺时针为正",15,UI.Mint));
            var vision=new WrapPanel();
            for(int i=0;i<options.GetLength(0);i++) {
                string key=options[i,0];
                var input=UI.Entry(saved.ContainsKey(key)?saved[key]:options[i,2],105);
                extra.Add(key,input);vision.Children.Add(Field(options[i,1],"",input));
                input.TextChanged+=delegate {InvalidatePlan();};
            }
            panel.Children.Add(vision);
            panel.Children.Add(UI.Label("传动比、像素响应和扭矩系数需实测。上电转速 0 禁止自动旋转，扭矩阈值 0 关闭估算保护。"));
            foreach(string group in p.Groups) {
                if(group.Contains("雷达") || group=="容错与联调") continue;
                var fields=new WrapPanel();
                foreach(var f in p.Fields.Where(q=>q.Group==group)) {
                    if(f.Key=="road_mode" || f.Key=="tray_depth" || f.Key.StartsWith("finish_rpm") ||
                        f.Key=="scan_ms" || f.Key=="park_each" || f.Key=="guard_ms")continue;
                    var input=UI.Entry(RaceProfile.Display(f,f.Value),87);
                    inputs[f.Key]=input;
                    input.ToolTip=f.Key+"  ·  "+RaceProfile.Display(f,f.Min)+" … "+RaceProfile.Display(f,f.Max)+" "+RaceProfile.Unit(f);
                    input.TextChanged+=delegate {
                        bool ok=p.EditDisplay(f,input.Text);
                        input.Foreground=ok?UI.Light:UI.Red;
                        if(f.Key=="zone" && ok)zone.SelectedIndex=f.Value-1;
                        if(!ok)Note(f.Label+" · "+input.ToolTip);
                        applied=null;status.Text="参数待下发";InvalidatePlan();
                    };
                    fields.Children.Add(Field(f.Label.Replace("自动速度","速度上限"),RaceProfile.Unit(f),input));
                }
                panel.Children.Add(new Expander {Header=group=="三轴软限位"?"电机全局限位、上电与扭矩":group,
                    Content=fields,FontSize=15,Margin=new Thickness(0,9,0,5),IsExpanded=group=="三轴软限位"});
            }
            d.Children.Add(Scroll(panel));return d;
        }
    }
}
