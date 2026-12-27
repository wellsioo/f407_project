using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed class SurveyPage : Module
    {
        public override string Group { get { return "整车比赛"; } }
        private readonly Func<bool> live;
        private readonly Func<long> clock;
        private readonly RaceProfile profile;
        private readonly ComboBox kind = UI.Select(145,"四轮 + IMU","机械臂三轴","三个舵机");
        private readonly ComboBox place = UI.Select(142,"启停区 1","启停区 2","扫码区","原料区","粗加工区","暂存区",
            "收车姿态","料盘槽 1","料盘槽 2","料盘槽 3","夹爪张开","夹爪夹紧","雷达伸出","雷达收回","距离标定");
        private readonly TextBox tag=UI.Entry("",155), x=UI.Entry("",65), y=UI.Entry("",65),
            yaw=UI.Entry("",65), note=UI.Entry("",240);
        private readonly Button capture;
        private readonly TextBlock last=UI.Text("",13);
        private readonly string folder=Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"现场记录");
        private readonly Dictionary<string,string> values=new Dictionary<string,string>();
        private string[] commands;
        private int step;
        private long deadline;
        private string session=Guid.NewGuid().ToString("N");
        private string file;
        private Action returnToControl;

        private static readonly string[] Fields = (
            "wheel1 wheel2 wheel3 wheel4 imu_yaw_mdeg arm5_raw arm6_raw arm7_raw arm5_rel arm6_rel arm7_rel " +
            "claw_us radar_us tray_us pwm_mask").Split(' ');

        public SurveyPage(Func<string,bool> send, Func<bool> live, Func<long> clock, RaceProfile profile)
            : base(send,"现场采点","\uE916",379,
                "先用底盘、机械臂或舵机页调到位，停稳后回这里取数。采点只读取，不会移动或修改档案。")
        {
            this.live=live; this.clock=clock; this.profile=profile;
            capture=UI.Button("采点并保存",Start,true);
            Add(UI.Label("采集"),kind,UI.Label("工位"),place,tag,capture);
            tag.ToolTip="可填自定义标签，留空使用所选工位";
            View.Children.Add(UI.Row(UI.Label("实测 X mm"),x,UI.Label("Y mm"),y,UI.Label("顺时针 °"),yaw));
            View.Children.Add(UI.Row(UI.Label("备注或实测距离"),note,UI.Button("打开记录目录",OpenFolder),
                UI.Button("返回控制页",() => { if (returnToControl!=null) returnToControl(); })));
            last.TextWrapping=System.Windows.TextWrapping.Wrap;
            View.Children.Add(last);
            Footer();
        }

        private void OpenFolder()
        {
            try { Directory.CreateDirectory(folder); Process.Start("explorer.exe", "\"" + folder + "\""); }
            catch (Exception e) { Note.Text=e.Message; }
        }

        internal void FromControl(int selection,Action goBack)
        {
            kind.SelectedIndex=selection;
            returnToControl=goBack;
        }

        private static bool OptionalNumber(string text)
        {
            decimal n;
            return String.IsNullOrWhiteSpace(text) || decimal.TryParse(text,NumberStyles.Float,CultureInfo.InvariantCulture,out n);
        }

        private void Start()
        {
            if (!live() || commands!=null || profile.Busy) { Note.Text="请连接实车并等待当前操作完成。"; return; }
            if (!OptionalNumber(x.Text) || !OptionalNumber(y.Text) || !OptionalNumber(yaw.Text))
            { Note.Text="X、Y、航向可留空，填写时请使用数字。"; return; }
            values.Clear();
            values["date"]=DateTime.Now.ToString("o");
            values["mode"]=kind.Text;
            values["tag"]=SafeText(String.IsNullOrWhiteSpace(tag.Text) ? place.Text : tag.Text.Trim());
            values["note"]=SafeText(note.Text);
            values["x"]=x.Text.Trim(); values["y"]=y.Text.Trim(); values["yaw"]=yaw.Text.Trim();
            values["cfg"]=profile.Synced ? profile.Hash.ToString() : "";
            values["signs"]=String.Concat(Enumerable.Range(0,4).Select(i =>
                profile["motor_sign["+i+"]"].Value > 0 ? "+" : "-"));
            values["diameter"]=profile["diameter_um"].Value.ToString();
            values["ratio"]=profile["ratio_milli"].Value.ToString();
            values["strafe"]=profile["strafe_pct"].Value.ToString();
            if (kind.SelectedIndex==0)
                commands=Enumerable.Range(1,4).SelectMany(i=>new[] {"zdt "+i+" speed","zdt "+i+" pos"})
                    .Concat(new[] {"imu"}).ToArray();
            else if (kind.SelectedIndex==1) commands=new[] {"arm 5 read","arm 6 read","arm 7 read"};
            else commands=new[] {"pwm status"};
            step=0;
            Request();
        }

        private void Request()
        {
            if (!Send(commands[step])) { Cancel("读数未发出，未保存。"); return; }
            deadline=clock()+1600;
            capture.IsEnabled=false;
            Note.Text="正在读取 "+(step+1)+"/"+commands.Length+"，请保持整车静止。";
        }

        internal void Cancel(string message)
        {
            if (commands==null) return;
            commands=null;
            capture.IsEnabled=true;
            Note.Text=message;
        }

        public override void Reset()
        {
            base.Reset();
            Cancel("连接或主控已重置，未保存未完成的采点。");
            session=Guid.NewGuid().ToString("N");
        }

        public override void Tick(long now)
        {
            base.Tick(now);
            if (commands!=null && now>=deadline) Cancel("读数超时，未保存。请核对主控和电机在线状态。车型旧固件需先升级。");
        }

        public override void Receive(Frame f,long now)
        {
            if (commands==null) return;
            if (f.Type=="ERR") { Cancel("主控拒绝或读取失败，未保存。请看串口日志。"); return; }
            string[] cmd=commands[step].Split(' ');
            long n;
            if (cmd[0]=="zdt") {
                if (f.Type!="ZDT" || f.Get("id")!=cmd[1] || f.Get("cmd")!=(cmd[2]=="speed" ? "35" : "36")) return;
                if (!Int64.TryParse(f.Get("norm")=="—" ? f.Get("raw") : f.Get("norm"),out n)) { Cancel("轮子读数无效，未保存。"); return; }
                if (cmd[2]=="speed" && n!=0) { Cancel("轮子仍在转动，未保存。"); return; }
                if (cmd[2]=="pos") values["wheel"+cmd[1]]=n.ToString();
            } else if (cmd[0]=="arm") {
                if (f.Type!="ARM" || f.Get("state")!="read" || f.Get("id")!=cmd[1]) return;
                if (f.Get("rpm")!="0" || !Int64.TryParse(f.Get("pos"),out n)) {
                    Cancel("机械轴尚未停稳或位置无效，未保存。"); return;
                }
                values["arm"+cmd[1]+"_raw"]=n.ToString();
                if (Int64.TryParse(f.Get("rel"),out n)) values["arm"+cmd[1]+"_rel"]=n.ToString();
            } else if (cmd[0]=="imu") {
                if (f.Type!="IMU") return;
                if (f.Get("angle_fresh")=="1" && Int64.TryParse(f.Get("yaw_md"),out n)) values["imu_yaw_mdeg"]=n.ToString();
            } else {
                if (f.Type!="PWMSTAT") return;
                foreach (string role in new[] {"claw","radar","tray"}) {
                    if (Int64.TryParse(f.Get(role),out n) && n>0) values[role+"_us"]=n.ToString();
                }
                if (Int64.TryParse(f.Get("mask"),out n)) values["pwm_mask"]=n.ToString();
            }
            if (++step<commands.Length) Request();
            else Save();
        }

        private static string SafeText(string s)
        {
            if (s.Length>0 && "=+-@".IndexOf(s[0])>=0) return "'"+s;
            return s;
        }

        private static string Csv(string s) { return "\""+s.Replace("\"","\"\"")+"\""; }

        private void Save()
        {
            try {
                Directory.CreateDirectory(folder);
                if (file==null) file=Path.Combine(folder,"采点-"+DateTime.Now.ToString("yyyyMMdd-HHmmss-fff")+".csv");
                string[] columns=("date mode tag x y yaw note cfg signs diameter ratio strafe").Split(' ').Concat(Fields).ToArray();
                using (var writer=new StreamWriter(file,true,new UTF8Encoding(true))) {
                    if (writer.BaseStream.Length==0) writer.WriteLine("session,"+String.Join(",",columns));
                    writer.WriteLine(Csv(session)+","+String.Join(",",columns.Select(key=>Csv(values.ContainsKey(key)?values[key]:""))));
                }
                last.Text=values["tag"]+" 已追加到 "+Path.GetFileName(file);
                Cancel("已保存。盘面与夹爪要以实物为准。脉宽是主控最后下发值，空白表示未取得。");
            } catch (Exception e) { Cancel("保存失败："+e.Message); }
        }
    }
}
