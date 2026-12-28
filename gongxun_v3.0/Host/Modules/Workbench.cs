using System;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Data;

namespace Gongxun.Host
{
    // 只读汇总与页面路由。禁止从工作台直接取得运动许可。
    internal sealed class Workbench : Module
    {
        private readonly RaceProfile profile;
        private readonly TextBlock signals=UI.Text("",12,UI.Muted);
        private readonly TextBlock warning=UI.Text("",12,UI.Gold);
        private readonly TextBlock summary=UI.Text("",13,UI.Accent);
        private readonly ComboBox batch=UI.Select(98,"第 1 批","第 2 批");
        private readonly ComboBox item=UI.Select(98,"第 1 件","第 2 件","第 3 件");
        private readonly TextBox task=UI.Entry("",170);
        internal readonly TextBlock Recent=UI.Text("",13,UI.Accent);
        private string board, fault;
        private long last=-1, imu=-1, fp=-1, refresh;
        private int Trial(int stage) { return 12*batch.SelectedIndex+3*stage+item.SelectedIndex+1; }

        internal Workbench(RaceProfile profile,TextBox source,Action<Module> open,
                           Action<int> select,Module chassis,Module arm,Module servo,
                           Module race,Module calibration,Module pi,Module fpPage,Action<string> field)
            :base(null,"整车工作台","\uE80F",500,"工作台只切换页面。实际动作需在任务页确认，Esc 请求停止。")
        {
            this.profile=profile;
            task.SetBinding(TextBox.TextProperty,new Binding("Text") {
                Source=source, Mode=BindingMode.TwoWay, UpdateSourceTrigger=UpdateSourceTrigger.PropertyChanged });
            task.SetBinding(UIElement.IsEnabledProperty,new Binding("IsEnabled"){Source=source});
            task.TextChanged+=delegate { Preview(); };
            task.MaxLength=15;
            Add(UI.Label("单件任务码"),task,batch,item,summary);
            batch.SelectionChanged+=delegate { Preview(); };
            item.SelectionChanged+=delegate { Preview(); };
            signals.TextWrapping=warning.TextWrapping=summary.TextWrapping=TextWrapping.Wrap;
            View.Children.Add(signals);
            View.Children.Add(warning);
            Section("01    底盘运动","先查轮向与航向，再看地图和到站误差",
                UI.Button("雷达标定",()=>field("radar")),UI.Button("带柱巡航",()=>field("survey"),true),
                UI.Button("空场分段",()=>select(0)),UI.Button("空场全程",()=>field("empty")),
                UI.Button("手动与定距",()=>open(chassis)),UI.Button("现场标定",()=>open(calibration)));
            Section("02    原料抓取","按批次和件次带入取料任务，单件测试时底盘保持静止",
                UI.Button("分步抓取",()=>field("pick"),true), UI.Button("取料单件",()=>select(Trial(0))),
                UI.Button("三轴示教",()=>open(arm)),UI.Button("夹爪与料盘",()=>open(servo)));
            Section("03    物料放置","六步放料单独选槽与环。其余单件按任务码分配",
                UI.Button("粗加工六步",()=>field("drop"),true),UI.Button("相机标定",()=>field("camera")),
                UI.Button("加工放置",()=>select(Trial(1))),UI.Button("加工取回",()=>select(Trial(2))),
                UI.Button("暂存或码垛",()=>select(Trial(3))));
            Section("04    整场比赛","先校验通信与参数，离线演练不连接实车",
                UI.Button("整场与演练",()=>open(race),true),
                UI.Button("Q/R 自检",()=>open(pi)),UI.Button("树莓派 FP",()=>open(fpPage)));
            Section("05    参数与诊断","电脑草稿、主控临时参数与断电存档分开管理",
                UI.Button("参数与示教",()=>open(calibration)), UI.Button("连接与视频",()=>field("link")),
                UI.Button("串口诊断",()=>field("ports")), UI.Button("全部工具",()=>field("tools")));
            Recent.TextWrapping=TextWrapping.Wrap;
            Recent.Margin=new Thickness(0,8,0,2);
            View.Children.Add(Recent);
            Footer();
            Note.Margin=new Thickness(0,4,0,0);
            Reset();
        }

        private void Section(string title,string hint,params Button[] actions)
        {
            var panel=new StackPanel();
            var line=new WrapPanel();
            var heading=UI.Text(title,15,UI.Mint);
            heading.FontWeight=FontWeights.SemiBold;
            heading.Margin=new Thickness(0,0,15,0);
            line.Children.Add(heading);
            foreach(var button in actions) line.Children.Add(button);
            panel.Children.Add(line);
            var note=UI.Text(hint,12,UI.Muted);
            note.Margin=new Thickness(0,4,0,0);
            note.TextWrapping=TextWrapping.Wrap;
            panel.Children.Add(note);
            var box=UI.Box(panel);
            box.Margin=new Thickness(0,5,0,0);
            box.Padding=new Thickness(14,6,14,6);
            View.Children.Add(box);
        }

        private void Preview()
        {
            var text=task.Text.Trim();
            summary.Text=RaceReplay.Valid(text) ? RacePage.TrialHint(text,Trial(0)) :
                "请核对四段任务码";
        }

        public override void Reset()
        {
            base.Reset();
            last=imu=fp=-1;
            board="未读取"; fault=null;
            Refresh(0);
        }

        public override void Receive(Frame f,long now)
        {
            last=now;
            if (f.Type=="GONGXUN") board=f.Word(1);
            if (f.Type=="NAV") imu=f.Get("ok")=="1" ? now : -1;
            if (f.Type=="FP") fp=now;
            if (f.Type=="ERR") fault=String.Join(" ",f.Words);
            if (f.Type=="RACE" && f.Get("state")=="fault") fault=f.Get("err_code")+"  "+f.Get("error");
        }

        private static string Age(long t,long now)
        {
            return t<0?"未读取":Math.Max(0,now-t)/1000+" 秒前";
        }

        internal void Refresh(long now)
        {
            refresh=now+500;
            Preview();
            string state=profile.Busy?"传输中":profile.Synced?"整表已同步":profile.BenchSynced?"仅示教":"待同步";
            signals.Text="主控 "+board+"    回包 "+Age(last,now)+"    有效航向 "+Age(imu,now)+
                "    FP 状态 "+Age(fp,now)+"    参数 "+state;
            warning.Foreground=fault==null?UI.Muted:UI.Gold;
            warning.Text=fault==null?"设备数据按最近回包展示，未读取不代表故障。":"本次连接最近异常    "+fault;
        }

        public override void Tick(long now) { if (now>=refresh) Refresh(now); }
    }
}
