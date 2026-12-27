using System;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    // 只接收一次有编号的取消回包，再要求同一连接发起并完成收臂。
    internal sealed class DockStep
    {
        private enum Stage { Empty, Canceling, NeedFold, Checking, Moving, Ready }
        private Stage state;
        private uint session, hash;
        private long since, deadline;
        public string Direction { get; private set; }
        public int Amount { get; private set; }
        public bool Ready { get { return state==Stage.Ready; } }

        public static bool Valid(string dir, int amount)
        {
            if (dir=="cw" || dir=="ccw") return amount>=5 && amount<=8;
            if (dir=="f" || dir=="b") return amount>=10 && amount<=30;
            return (dir=="l" || dir=="r") && amount>=10 && amount<=20;
        }

        public void Clear() { state=Stage.Empty; }
        public void Offer(uint id,string dir,int amount,uint revision,long now)
        {
            Clear();
            if (id==0 || !Valid(dir,amount)) return;
            session=id; Direction=dir; Amount=amount; hash=revision;
            state=Stage.Canceling; since=now; deadline=now+1800;
        }

        public void Check(uint revision,long now)
        {
            if (revision!=hash || now>=deadline) Clear();
        }

        public void Sent(Frame f,long now)
        {
            if (state==Stage.Empty) return;
            if (now>=deadline) { Clear();return; }
            if (f.Type=="keep" || f.Type=="nav" || f.Type=="ping" || f.Type=="status") return;
            if (state==Stage.NeedFold && f.Type=="fold" && f.Word(1)==hash.ToString()) {
                state=Stage.Checking; since=now; return;
            }
            Clear();
        }

        public void Receive(Frame f,long now)
        {
            if (state==Stage.Empty || now<since) return;
            if (now>=deadline || f.Type=="ERR" || f.Type=="STOP") { Clear();return; }
            if (f.Type=="DROP" && state==Stage.Canceling && f.Get("id")==session.ToString() &&
                f.Get("state")=="canceled" && f.Get("step")=="2") {
                state=Stage.NeedFold; deadline=now+60000; return;
            }
            if (f.Type!="FOLD") return;
            string status=f.Get("state");
            if (state==Stage.Checking && status=="checking") return;
            if ((state==Stage.Checking || state==Stage.Moving) && status=="moving") {
                state=Stage.Moving; return;
            }
            if (state==Stage.Moving && status=="done" && f.Get("id")=="0") {
                state=Stage.Ready; deadline=Math.Min(deadline,now+15000); return;
            }
            Clear();
        }
    }

    internal sealed partial class ChassisPage
    {
        internal readonly DockStep Dock = new DockStep();
        private readonly WrapPanel dockControls=new WrapPanel();
        private readonly CheckBox dockClear=new CheckBox {Content="空爪已收，雷达已收，已核对底盘运动净空"};
        private Func<long> dockClock;

        internal void BindDock(ProcessDropPage drop, Func<long> clock)
        {
            dockClock=clock;
            Actions.Children.Add(dockControls);
            drop.OfferBase=(id,direction,amount)=> {
                Dock.Offer(id,direction,amount,profile.Hash,clock());
                dockControls.Children.Clear();
                dockClear.IsChecked=false;
            };
        }

        internal void PaintDock()
        {
            Dock.Check(profile.Hash,dockClock());
            if (!Dock.Ready) {
                if (held==null && dockControls.Children.Count!=0) dockControls.Children.Clear();
                return;
            }
            if (dockControls.Children.Count>0) return;
            monitor.IsChecked=true;
            string dir=Dock.Direction;
            bool turn=dir=="cw" || dir=="ccw";
            string label=dir=="cw"?"右转":dir=="ccw"?"左转":dir=="f"?"前进":dir=="b"?"后退":dir=="l"?"左移":"右移";
            dockControls.Children.Add(dockClear);
            dockControls.Children.Add(Direction("按住联合纠偏 · "+label+Dock.Amount+
                (turn?"°":" mm")+" · 5 RPM",dir,turn,!turn,true));
        }

        private bool PrepareDock(string dir, bool turn)
        {
            Dock.Check(profile.Hash,dockClock());
            if (!Dock.Ready || Dock.Direction!=dir || dockClear.IsChecked!=true ||
                !profile.BenchSynced || !navReady || lastNav<0 || dockClock()-lastNav>500) {
                Note.Text="请核对收臂、净空、已同步参数和 IMU。建议失效需重拍。";
                return false;
            }
            if (turn) { turnDegrees.Text=Dock.Amount.ToString(); turnLimit.Text="5"; }
            else {
                lockHeading.IsChecked=true;
                moveDistance.Text=Dock.Amount.ToString(); moveLimit.Text="5";
            }
            Dock.Clear();
            return true;
        }
    }
}
