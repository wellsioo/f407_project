using System;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed class StepperPage : Module
    {
        private static readonly string[] labels={"版本","电压","编码器","速度","位置","状态","回零标志"};
        private static readonly string[] commands={"ver","mv","enc","speed","pos","flags","homeflags"};
        private static readonly string[] codes={"1F","24","31","35","36","3A","3B"};
        public StepperPage(Func<string,bool> send) : base(send,"步进电机","\uE713",228,
            "USART3   ·   只读查询。初次只接一台。当前七轴使用 Emm 模式，位置和速度显示驱动器原始值。")
        {
            var id=UI.Entry("1",54);
            Add(UI.Label("地址"),id);
            for (int i=0;i<labels.Length;i++)
            {
                int n=i;
                Add(UI.Button(labels[n],delegate {
                    byte address;
                    if(byte.TryParse(id.Text,out address) && address>0) Send("zdt "+address+" "+commands[n]);
                    else Note.Text="地址须为 1 至 255 的整数。";
                }));
            }
            Cards("回包地址","功能码","原始值","最近结果");
            Footer();
        }
        public override void Receive(Frame f,long now)
        {
            if (f.Type=="ERR" && f.Word(1)=="ZDT")
            {
                Sample(now); Values.Reset(); Values[0]=f.Get("id"); Values[3]=f.Word(f.Words.Length-1);
                Note.Text="查询失败。检查驱动器地址、波特率、TTL 接口、尾字节和共线情况。";
            }
            if (f.Type!="ZDT") return;
            Sample(now);
            int n=Array.IndexOf(codes,f.Get("cmd"));
            Values[0]=f.Get("id"); Values[1]="0x"+f.Get("cmd"); Values[2]=f.Get("raw"); Values[3]="OK";
            Note.Text="查询成功    /    "+(n>=0?labels[n]:"未知功能码")+"    ·    "+(n==1?
                f.Scaled("raw",1000," V"):n==3||n==4?"Emm 位置每转 65536 计数，速度倍率关闭时为 RPM":"显示十进制原始回包值");
        }
    }

    internal sealed class TaskPage : Module
    {
        public override string Group { get { return "比赛任务"; } }
        public TaskPage(Func<string,bool> send) : base(send,"任务与扫码","\uED14",230,
            "双摄接树莓派。U12 若接串口屏，请勿开启台架接收。校验会推算第二批同色位置，不启动搬运。")
        {
            var code=UI.Entry("156+123+516+231",170);
            var baud=UI.Select(100,"9600","115200","19200","38400","57600","4800");
            Add(UI.Label("任务码"),code,UI.Button("提交校验",()=>Send("code "+code.Text.Trim())),
                UI.Label("   U12 台架"),baud,UI.Button("开启接收",()=>Send("qr "+baud.Text)));
            Cards("第一批颜色","第一批加工 / 暂存","第二批颜色","第二批加工 → 暂存");
            Footer();
        }
        public override void Receive(Frame f,long now)
        {
            if (f.Type=="ERR" && f.Word(1)=="task")
            {
                Sample(now); Values.Reset(); Note.Text="任务码无效。检查四组三位数字、颜色集合和工位顺序。"; return;
            }
            if (f.Type=="QR") Note.Text="U12 接收已开启    ·    "+f.Get("baud")+" bps";
            if (f.Type!="TASK") return;
            string[] parts=f.Word(1).Split('+');
            if (parts.Length!=4 || f.Get("storage2")=="—") return;
            Sample(now); Values[0]=parts[0]; Values[1]=parts[1]; Values[2]=parts[2];
            Values[3]=parts[3]+" → "+f.Get("storage2");
            Note.Text="主控校验通过    ·    颜色编号    1 红    2 黄    3 蓝    4 绿    5 黑    6 浅蓝";
        }
    }

    internal sealed class ServoPage : Module
    {
        public ServoPage(Func<string,bool> send) : base(send,"舵机测试","\uE9E9",192,
            "先在参数与示教中填写并下发端口及脉宽上下限。U17 的信号与地线顺序相反。停止 PWM 不等于断电。")
        {
            var socket=UI.Select(154,"1   CN2   / PB4","2   CN13 / PB5","3   CN3   / PB6","4   U17   / PB7");
            var width=UI.Entry("1500",78);
            Add(UI.Label("插座"),socket,UI.Label("脉宽 μs"),width,UI.Button("单路测试 1 s",delegate {
                uint us;
                if (uint.TryParse(width.Text,out us) && us>0 && us<20000)
                    Send("cfg pulse "+(socket.SelectedIndex+1)+" "+us);
                else Note.Text="请输入有效脉宽，实际上下限由固件配置决定。";
            }),Cmd("停止 PWM","pwm off"));
            Footer();
        }
        public override void Receive(Frame f,long now)
        {
            if(f.Type=="PARAM" && f.Get("state")=="pulse")
            { Sample(now); Note.Text="已开始 1 秒测试    插座 "+f.Get("port")+"    "+f.Get("us")+" µs"; }
            if(f.Type=="ERR" && (f.Word(1)=="PWM" || f.Word(1)=="PARAM"))
            { Sample(now); Note.Text="主控拒绝了本次输出。可能原因包括通道未启用、忙或脉宽超限。"; }
            if (f.Type=="PWM")
            { Sample(now); Note.Text=f.Word(1)=="off"?"主控已关闭 PWM 输出。":"主控已接受单路测试指令。"; }
        }
    }
}
