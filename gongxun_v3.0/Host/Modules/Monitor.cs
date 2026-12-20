using System;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;

namespace Gongxun.Host
{
    internal sealed class MonitorPage : Module
    {
        public override string Group { get { return "工作台"; } }
        private long heart=-1;
        public MonitorPage(Func<string,bool> send) : base(send,"串口监视","\uE9D9",181,"")
        {
            Add(Cmd("连通测试","ping"),Cmd("读取状态","status"),Cmd("开启心跳","alive on"),
                Cmd("关闭心跳","alive off"),Cmd("命令列表","help"));
            Cards("系统主频  /  MHz","运行时间  /  h:m:s","最近心跳","按键  /  CN4 · CN5");
        }
        public override void Reset() { base.Reset(); heart=-1; }
        public override void Tick(long now)
        {
            base.Tick(now);
            if (heart>=0) Values[2]=(now-heart<1000?"< 1 s":((now-heart)/1000)+" s");
        }
        public override void Receive(Frame f,long now)
        {
            if (f.Type=="ALIVE")
            {
                uint ms;
                if (!uint.TryParse(f.Word(1),out ms)) return;
                heart=now;
                Values[1]=Frame.RunTime(f.Word(1)); Values[2]="< 1 s";
            }
            if (f.Type!="GONGXUN" || f.Word(2)!="BENCH") return;
            Sample(now);
            Values[0]=f.Scaled("sys",1000000,"  "+f.Get("clock"));
            Values[1]=Frame.RunTime(f.Get("tick_ms"));
            uint keys;
            Values[3]=uint.TryParse(f.Get("keys"),out keys)?((keys&1)+"  /  "+((keys>>1)&1)):"—";
        }
    }

    internal sealed class PortPage : Module
    {
        public override string Group { get { return "工作台"; } }
        private readonly TextBlock[,] stats=new TextBlock[6,6];
        public PortPage(Func<string,bool> send) : base(send,"接口诊断","\uE968",335,"")
        {
            Add(Cmd("读取六路串口","ports"));
            Polling("ports",1000);
            var table=new UniformGrid { Columns=7, Rows=7 };
            string[] fields={"接口","波特率","接收 B","发送 B","串口错误","丢字节","拒绝发送"};
            string[] ports={"1  调试","2  台架/屏","3  步进","4  树莓派","5  串口屏","6  姿态"};
            foreach(var field in fields) table.Children.Add(UI.Text(field,12,UI.Muted));
            for(int p=0;p<6;p++)
            {
                table.Children.Add(UI.Text(ports[p]));
                for (int c=0;c<6;c++)
                {
                    var cell=UI.Text("—",15);
                    cell.FontFamily=UI.Mono;
                    cell.Margin=new Thickness(0,5,0,5);
                    table.Children.Add(cell);
                    stats[p,c]=cell;
                }
            }
            View.Children.Add(UI.Box(table));
        }
        public override void Reset()
        {
            base.Reset();
            foreach (var cell in stats) { cell.Text="—"; cell.Foreground=UI.Muted; }
        }
        public override void Receive(Frame f,long now)
        {
            if (f.Type.Length!=5 || !f.Type.StartsWith("UART")) return;
            int p=f.Type[4]-'1';
            if(p<0 || p>=6) return;
            Sample(now);
            string[] fields={"baud","rx","tx","err","lost","busy"};
            for (int c=0;c<fields.Length;c++)
            {
                string text=f.Get(fields[c]);
                var cell=stats[p,c];
                bool off=f.Get("baud")=="0";
                cell.Text=off && c==0 ? "关闭":text;
                cell.Foreground=off?UI.Muted:c>=3 && text!="0"?UI.Red:c==0?UI.Mint:UI.Light;
            }
        }
    }
}
