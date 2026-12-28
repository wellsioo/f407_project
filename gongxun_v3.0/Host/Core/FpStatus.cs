using System;
using System.Globalization;

namespace Gongxun.Host
{
    // 来自 DAP 的状态快照。permit 是树莓派来帧中的使能位，不能据此判定电机已获授权。
    internal sealed class FpStatus
    {
        internal string State, Error;
        internal uint Rx, Tx, Type, Sequence, Permit, Age, X, Y, Yaw, Valid, Busy, Step, Arm, Pick, Put, A, B, C;
        internal long ReceivedAt;
        internal bool DriveCheck;
        internal uint DriveCheckRpm, Ticket, Hash;
        internal bool HostReady;
        internal uint UartBytes, UartErrors, UartDrops;
        internal bool HasUartCounters;
        private static readonly string[] states = { "listen","wait","prep","run","fold","done","fault","idle" };

        private static bool Read(Frame f, string key, uint max, out uint value)
        {
            return uint.TryParse(f.Get(key), NumberStyles.None, CultureInfo.InvariantCulture, out value) && value <= max;
        }

        internal static FpStatus Parse(Frame f, long now)
        {
            if (f.Type != "FP") return null;
            var p = new FpStatus { State=f.Get("state"), Error=f.Get("error"), ReceivedAt=now,
                DriveCheck=f.Get("drivecheck")=="1" };
            if (Array.IndexOf(states, p.State) < 0 || p.Error == "—" ||
                !Read(f,"rx",uint.MaxValue,out p.Rx) || !Read(f,"tx",uint.MaxValue,out p.Tx) ||
                !Read(f,"type",5,out p.Type) || !Read(f,"seq",65535,out p.Sequence) ||
                !Read(f,"permit",255,out p.Permit) || !Read(f,"age",65535,out p.Age) ||
                !Read(f,"x",2400,out p.X) || !Read(f,"y",2400,out p.Y) ||
                !Read(f,"yaw",35999,out p.Yaw) || !Read(f,"valid",1,out p.Valid) ||
                !Read(f,"busy",1,out p.Busy) || !Read(f,"step",36,out p.Step) ||
                !Read(f,"arm",3,out p.Arm) || !Read(f,"pick",12,out p.Pick) ||
                !Read(f,"put",12,out p.Put) || !Read(f,"a",65535,out p.A) ||
                !Read(f,"b",65535,out p.B) || !Read(f,"c",65535,out p.C)) return null;
            if (!Read(f,"test_rpm",FpGuard.MaxChassisRpm,out p.DriveCheckRpm)) p.DriveCheckRpm=0;
            p.HasUartCounters=Read(f,"uart_rx",uint.MaxValue,out p.UartBytes) &&
                Read(f,"uart_err",uint.MaxValue,out p.UartErrors) && Read(f,"uart_drop",uint.MaxValue,out p.UartDrops);
            p.HostReady = f.Get("ready")=="1" && Read(f,"hash",uint.MaxValue,out p.Hash) &&
                Read(f,"ticket",uint.MaxValue,out p.Ticket) && p.Ticket!=0;
            return p;
        }

        internal string ReceiveHint
        {
            get {
                if (!HasUartCounters) return "未收到有效帧。可在接口诊断看 UART5 的 RX 和错误数。";
                if (UartBytes==0 && UartErrors==0 && UartDrops==0)
                    return "UART5 未收到字节。检查树莓派已启用 FP 输出、GPIO14 TX 到 PD2 RX 及共地。";
                if (UartErrors!=0 || UartDrops!=0)
                    return "UART5 接收有错误或丢失。核对 115200、8N1、接线与供电。";
                return "UART5 有字节，尚无有效 FP 帧。检查树莓派进程、串口控制台占用及帧格式。";
            }
        }

        internal bool Active
        {
            get { return State=="wait" || State=="prep" || State=="run" || State=="fold" || State=="listen"; }
        }

        internal bool Fresh(long now) { return now >= ReceivedAt && now-ReceivedAt < 1000; }
        internal bool HasPacket { get { return Rx>0 && Age<65535 && (Type==2 || Type==3 || Type==4); } }
        internal bool PiFresh(long now) { return HasPacket && Fresh(now) && Age + (now-ReceivedAt) < 300; }

        // 停车帧并不代表已经返程。这里只检查机械动作与停稳条件，终点仍须现场核对。
        internal bool CanFinish(long now)
        {
            return State=="run" && Error=="-" && PiFresh(now) && Age<240 && Type==3 && Permit==0 &&
                Busy==0 && Valid==1 && Step==36 && Arm==2 && Pick==12 && Put==12;
        }

        internal string LastPacket
        {
            get {
                if (!HasPacket) return "尚未收到树莓派数据";
                string title = "FP"+Type+"   #"+Sequence+"    ";
                if (Permit > 1) return title+"使能位异常 ("+Permit+")";
                if (Type == 2) return title + (Permit==1 ? "建议航点  "+A+", "+B+" mm" : "建议无效");
                if (Permit == 0) return title + "停帧，未许可动作";
                if (Type == 3) return title+"目标  "+A+", "+B+" mm    顺时针 "+(C/100m).ToString("0.##")+"°";
                string[] verbs = { "未知", "取原料", "放加工环", "取加工件", "放下层", "码垛", "收臂" };
                uint op = C & 255;
                return title+"请求 "+A+"    第 "+(C>>8)+" 批    "+(op<verbs.Length ? verbs[op] : "未知")+
                    (op==6 ? "" : "    槽 "+(B&255)+"    环 "+(B>>8));
            }
        }

        internal string Phase
        {
            get {
                switch (State) {
                    case "listen": return "只读监听";
                    case "wait": return "等待上位机启动";
                    case "prep": return "准备中";
                    case "run": return DriveCheck ? "仅底盘" : "执行模式";
                    case "fold": return "雷达收回中";
                    case "done": return "已结束";
                    case "fault": return Error=="canceled" ? "已取消" : "故障";
                    default: return "空闲";
                }
            }
        }

        internal static string Explain(string reason)
        {
            switch (reason) {
                case "busy": return "主控正忙，先结束其他操作。";
                case "unmeasured": return "请确认全部实测项并保存到主控。";
                case "config": return "核对主控参数、舵机接线和 U14 屏口。";
                case "not_finished": return "第 36 步或停车条件尚未完成。";
                case "args": return "请核对起点坐标和航向。";
                case "fp_uart": return "树莓派串口收数异常，请检查 U10 接线和波特率。";
                case "fp_tx": return "主控反馈发送失败，检查 U10。";
                case "fp_peer_active": return "准备期间树莓派已经请求运动，请先切回 FP3 停帧。";
                case "fp_flags": return "树莓派发来的使能位异常。";
                case "fp_arm": return "请检查三轴、舵机和机械动作参数。";
                case "fp_test_arm": return "底盘测试收到机械臂指令，已中止。检查树莓派是否启动了正确模式。";
                case "fp_test_rpm": return "避障测试限速必须在 5–200 电机 RPM 之间。";
                case "fp_lost": return "未持续收到树莓派的执行帧，检查 U10。";
                case "fp_step": return "机械动作顺序或槽号、环号不匹配。";
                case "fp_changed": return "同一步的动作参数发生变化。";
                case "fp_overlap": return "底盘与机械臂动作发生重叠。";
                case "fp_arm_revoked": return "执行机械臂动作时树莓派撤销了许可。";
                case "fp_arm_timeout": return "机械臂动作超时。";
                case "fp_target": return "航点或航向超出范围。";
                case "canceled": return "已请求中止，请核实全车停稳。";
                default: return RaceMessages.Text(reason);
            }
        }
    }

    internal static class FpGuard
    {
        internal const int MaxChassisRpm = 200;
        internal const int MinDriveCheckRpm = 5;
        // 限位是备份规划器允许的最小净空。实际 clearance_mm 可能更大。
        private static bool Position(string s, out int n)
        {
            return int.TryParse(s, NumberStyles.None, CultureInfo.InvariantCulture, out n) && n >= 252 && n <= 2148;
        }

        internal static string ReadyLine(string x, string y, string degrees, uint hash)
        {
            return StartLine("ready",x,y,degrees,hash);
        }

        internal static string DriveCheckLine(string x, string y, string degrees, uint hash, int rpm)
        {
            if (rpm < MinDriveCheckRpm || rpm > MaxChassisRpm) return null;
            string line=StartLine("drivecheck",x,y,degrees,hash);
            return line==null ? null : line+" "+rpm.ToString(CultureInfo.InvariantCulture);
        }

        private static string StartLine(string mode, string x, string y, string degrees, uint hash)
        {
            int px, py;
            decimal yaw;
            if (!Position(x.Trim(),out px) || !Position(y.Trim(),out py) ||
                !decimal.TryParse(degrees.Trim(), NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture,out yaw) ||
                yaw < 0 || yaw >= 360 || decimal.Truncate(yaw*100) != yaw*100) return null;
            return String.Format(CultureInfo.InvariantCulture, "fp {0} {1} {2} {3} {4}", mode, px, py, (int)(yaw*100), hash);
        }

        internal static string ReadyProblem(RaceProfile profile, BoardProfile board)
        {
            if (profile.Busy) return "参数同步中，请稍候。";
            if (!profile.Synced || !board.Matches(profile.Hash) || board.Recovered)
                return "请在“参数与示教”读回主控，或核对后将实测档案保存到主控。";
            if ((profile.MeasuredMask & 8191) != 8191 || (board.Mask & 8191) != 8191)
                return "实车准备需完成 13 组实测并保存到主控。";
            if (profile["screen_port"].Value != 4 || profile["pi_baud"].Value != 115200)
                return "请核对 U14 屏口和 U10 的 115200 波特率。";
            for (int i=0; i<3; ++i) {
                var port=profile["servo["+i+"].port"];
                if (port.Value!=port.Initial) return "请核对三组舵机插座，1 雷达、2 夹爪、3 料盘。";
            }
            return profile.StartupProblem(2);
        }
    }
}
