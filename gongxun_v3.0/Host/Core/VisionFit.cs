using System;
using System.Collections.Generic;
using System.Linq;

namespace Gongxun.Host
{
    // 同一静止空环和同一高度。用两个独立偏移的实际编码器差反求像素到脉冲的变换。
    internal sealed class VisionFit
    {
        private sealed class Point
        {
            internal int X, Y, Rotate, Lift, Reach;
        }

        private readonly Point[] points = new Point[3];
        private readonly List<int> xs = new List<int>(), ys = new List<int>();
        private readonly RaceProfile profile;
        private uint revision;
        private uint? last;
        private int requested;

        internal VisionFit(RaceProfile profile) { this.profile = profile; }
        internal int Samples { get { return xs.Count; } }
        internal bool Ready { get { return points.All(p => p != null) && profile.Hash == revision; } }
        internal string State
        {
            get {
                string[] labels = { "对中", "A", "B" };
                return String.Join("     ", points.Select((p,i) => labels[i] + (p == null ? " 待采样" :
                    " (" + p.X + ", " + p.Y + ") px")));
            }
        }

        internal void Reset()
        {
            Array.Clear(points, 0, points.Length);
            xs.Clear();
            ys.Clear();
            last = null;
        }

        internal string Begin(int point)
        {
            if (!profile.BenchSynced) return "请先临时应用示教参数或整表，或读回已应用的参数。";
            if (point < 0 || point >= 3) return "采样点无效。";
            if (point == 0) { Reset(); revision = profile.Hash; }
            if (revision != profile.Hash || (point != 0 && points[0] == null)) return "请先在同一份参数下重新采集对中点。";
            points[point] = null;
            requested = point;
            last = null;
            xs.Clear();
            ys.Clear();
            return null;
        }

        internal void Observe(Frame f)
        {
            int x, y, age, confidence;
            uint number;
            if (f.Type != "SIGHT") return;
            if (f.Get("action") != "aim" || f.Get("place") != "process1" ||
                f.Get("slot") != "1" || f.Get("want") != "0" || f.Get("got") != "0" ||
                f.Get("stable") != "1" || (f.Get("reason") != "ok" && f.Get("reason") != "offset") ||
                !int.TryParse(f.Get("age"), out age) || age < 0 || age > profile["age_ms"].Value ||
                !int.TryParse(f.Get("confidence"), out confidence) || confidence < profile["confidence"].Value ||
                !int.TryParse(f.Get("dx"), out x) || !int.TryParse(f.Get("dy"), out y) ||
                Math.Abs((long)x) > 4096 || Math.Abs((long)y) > 4096 || !uint.TryParse(f.Get("frame"), out number)) {
                xs.Clear();
                ys.Clear();
                return;
            }
            if (last.HasValue && (number == last.Value || unchecked(number - last.Value) >= 0x80000000U)) return;
            last = number;
            xs.Add(x);
            ys.Add(y);
            if (xs.Count > Math.Max(9, profile["stable_frames"].Value)) { xs.RemoveAt(0); ys.RemoveAt(0); }
        }

        internal string Finish(int[] position)
        {
            if (revision != profile.Hash || Samples < Math.Max(5, profile["stable_frames"].Value))
                return "加工 1 空环的连续有效帧不足。检查画面、编号与树莓派回包。";
            int eps = profile["pixel_tol"].Value;
            if (xs.Max()-xs.Min() > 2*eps || ys.Max()-ys.Min() > 2*eps)
                return "目标波动过大。请固定底盘、相机和标靶。";
            var p = new Point { Rotate=position[0], Lift=position[1], Reach=position[2],
                X=xs.OrderBy(v=>v).ElementAt(Samples/2), Y=ys.OrderBy(v=>v).ElementAt(Samples/2) };
            if (requested == 0 && (Math.Abs(p.X) > eps || Math.Abs(p.Y) > eps))
                return "对中点偏差过大，请检查夹爪中心与相机目标点。";
            if (requested != 0 && Math.Abs(p.Lift-points[0].Lift) > 2)
                return "采样高度不同。保持 6 号轴不动并重新采样。";
            points[requested] = p;
            return null;
        }

        internal string Apply()
        {
            if (!Ready || !profile.BenchSynced) return "请用同一份参数完成三点采样。";
            Point o = points[0], a = points[1], b = points[2];
            double ax=a.X-o.X, ay=a.Y-o.Y, bx=b.X-o.X, by=b.Y-o.Y;
            double det = ax*by - ay*bx;
            double la = Math.Sqrt(ax*ax+ay*ay), lb = Math.Sqrt(bx*bx+by*by);
            if (la < 8 || lb < 8 || Math.Abs(det) < 0.25*la*lb)
                return "偏移太小或方向接近平行。A 仅调回转，B 仅调伸缩。";
            double ar=o.Rotate-a.Rotate, br=o.Rotate-b.Rotate, ae=o.Reach-a.Reach, be=o.Reach-b.Reach;
            double[] values = { ar*by-br*ay, ax*br-bx*ar, ae*by-be*ay, ax*be-bx*ae };
            var fields = new[] { "rotate_x100", "rotate_y100", "reach_x100", "reach_y100" };
            double[] n = values.Select(v => Math.Round(100.0*v/det, MidpointRounding.AwayFromZero)).ToArray();
            if (n.Where((v,i) => v < profile[fields[i]].Min || v > profile[fields[i]].Max).Any() ||
                n[0]*n[3] == n[1]*n[2]) return "系数越界或两轴无法区分，请核对采样位置及单位。";
            for (int i=0; i<4; ++i)
                profile.Edit(profile[fields[i]], ((int)n[i]).ToString());
            return null;
        }
    }
}
