using System;

namespace Gongxun.Host
{
    internal sealed partial class RaceSync
    {
        internal readonly VisionFit Vision;
        private bool watching;
        private readonly int[] beforeLook = new int[3];

        internal void CaptureVision(int point)
        {
            if (profile.Busy) return;
            string issue = Vision.Begin(point);
            if (issue != null) { report(issue, true); return; }
            ReadAxis(CaptureKind.BeforeLook, 0);
        }

        private void WatchEmptyRing()
        {
            Array.Copy(readings, beforeLook, 3);
            operation = Operation.Observe;
            watching = false;
            report("只读观察加工 1 空环，15 秒内保持相机和机构静止。", false);
            // 单件 4 的放料目标是加工 1 空环。sight 只会发 WATCH，不会执行抓放。
            Request("sight 4 dst 156+123+516+231 " + profile.Hash);
        }

        private void ObserveReply(Frame f)
        {
            if (f.Type == "RACE" && f.Get("mode") == "look") {
                string state = f.Get("state");
                if (state == "running") watching = true;
                else if (state == "fault") End("观察中止  " + RaceMessages.Text(f.Get("error")), true);
                else if (state == "done" && watching) {
                    operation = Operation.Capture;
                    capture = CaptureKind.AfterLook;
                    index = 0;
                    Request("arm 5 read");
                }
            } else if (watching && f.Type == "SIGHT") {
                Vision.Observe(f);
                report("只读观察加工 1 空环   ·   最近有效帧 " + Vision.Samples +
                       "    偏差 (" + f.Get("dx") + ", " + f.Get("dy") + ") px", false);
            }
        }

        private void FinishLook()
        {
            for (int i = 0; i < 3; ++i)
                if (Math.Abs(readings[i] - beforeLook[i]) > 2) {
                    End("观察期间机械臂有移动，请停稳后重试。", true);
                    return;
                }
            string issue = Vision.Finish(readings);
            End(issue ?? Vision.State, issue != null);
        }
    }
}
