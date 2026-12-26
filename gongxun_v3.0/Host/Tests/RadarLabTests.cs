using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal static class RadarLabTests
    {
        private static void Check(bool ok, string name)
        {
            if (!ok) throw new Exception("RadarLab: " + name);
        }

        private static void Reject<T>(Action operation, string name) where T : Exception
        {
            try { operation(); }
            catch (T) { return; }
            Check(false, name);
        }

        internal static void Run()
        {
            DateTimeOffset now = DateTimeOffset.UtcNow;
            var scan = RadarScan.Parse("RAW 1 3\r\n400 100\r\n 1200 300\n 500 1800\n", 1, now, true);
            Check(scan.Points.Length == 3 && scan.Fresh(now) && !scan.Fresh(now.AddMinutes(21)), "live time window");
            Check(!scan.Fresh(now.AddSeconds(-1)), "future timestamp");
            Check(!RadarScan.Parse(scan.Raw(), 1, now, false).Fresh(now), "offline scan cannot be fresh");
            Check(RadarScan.Parse("RAW 2 0", 2, now, true).Points.Length == 0, "clear scan");
            Reject<FormatException>(() => RadarScan.Parse("10 20", 1, now, true), "raw header required for HTTP");
            Reject<FormatException>(() => RadarScan.Parse("RAW 2 0", 1, now, true), "wrong zone");
            Reject<FormatException>(() => RadarScan.Parse("RAW 1 3\n400 100", 1, now, true), "truncation");
            Reject<FormatException>(() => RadarScan.Parse("RAW 1 1\n400 65536", 1, now, true), "out of protocol range");
            Reject<FormatException>(() => RadarScan.Parse("RAW 1 25", 1, now, true), "count cap");
            Reject<FormatException>(() => RadarScan.Parse("，", 1, now, true), "malformed punctuation");

            for (int mode = 0; mode < 8; mode++) {
                var target = new RadarTransform((mode & 1) != 0, (mode & 2) != 0, (mode & 4) != 0, 26, -14);
                var pairs = new SortedDictionary<int,RadarPoint>();
                for (int i = 0; i < scan.Points.Length; i++) pairs[i] = target.Apply(scan.Points[i]);
                var fit = RadarFit.Estimate(scan.Points, pairs);
                Check(fit.Transform.Query(1) == target.Query(1) && fit.Rms == 0 && fit.Reject(30) == null,
                    "preserve swap and reflection order in mode " + mode);
            }
            var measured = new SortedDictionary<int,RadarPoint> {
                {0,new RadarPoint(100,1990)}, {1,new RadarPoint(300,1160)}, {2,new RadarPoint(1810,1885)} };
            var noisy = RadarFit.Estimate(scan.Points, measured);
            Check(noisy.Transform.Swap && noisy.Transform.FlipY && !noisy.Transform.FlipX &&
                noisy.Reject(20) == null && noisy.Reject(5) != null, "noisy fit reports residual");
            var line = new[] {new RadarPoint(10,10),new RadarPoint(40,40),new RadarPoint(80,80)};
            Reject<ArgumentException>(() => RadarFit.Estimate(line, measured), "reject collinear sources");
            var duplicate = new SortedDictionary<int,RadarPoint>(measured) {{3,measured[2]}};
            var extended = scan.Points.Concat(new[] {new RadarPoint(1500,-100)}).ToArray();
            Reject<ArgumentException>(() => RadarFit.Estimate(extended, duplicate), "reject duplicate targets");
            Check(RadarFit.Estimate(extended, measured).Outside == 1 &&
                  RadarFit.Estimate(extended, measured).Reject(20) != null, "unpaired point still must stay in map");
            var close = new[] {new RadarPoint(100,100),new RadarPoint(101,100),new RadarPoint(100,101)};
            var closePairs = close.Select((p,i)=>new {p,i}).ToDictionary(v=>v.i,v=>v.p);
            Check(RadarFit.Estimate(close, closePairs).Reject(30) != null, "orientation ambiguity");

            var refs = new[] {new RadarPoint(100,100),new RadarPoint(111,100)};
            var found = new[] {new RadarPoint(104,100),new RadarPoint(91,100),new RadarPoint(600,600)};
            var comparison = RadarComparison.Compare(refs, found, 10);
            Check(comparison.Matched.SequenceEqual(new[] {1,0}) &&
                comparison.Extra.SequenceEqual(new[] {2}) && comparison.Overlap, "one-to-one comparison avoids greedy miss");
            comparison = RadarComparison.Compare(refs, new RadarPoint[0], 10);
            Check(comparison.Matched.All(i => i == -1) && comparison.Extra.Length == 0, "zero detected points");
            comparison = RadarComparison.Compare(new[] {new RadarPoint(0, 5)}, new[] {new RadarPoint(-1, 5)}, 10);
            Check(comparison.Matched[0] == -1 && comparison.Extra[0] == 0, "out-of-field detection is excluded");

            var record = new RadarRecord(1) {Calibration = scan,
                Verification = RadarScan.Parse("RAW 1 0", 1, now, true), Truth = refs, Tolerance = 20};
            foreach (var pair in measured) record.Pairs.Add(pair.Key, pair.Value);
            string saved = record.Export();
            RadarRecord copy = RadarRecord.Import(saved, 1);
            Check(saved == copy.Export() && !copy.Calibration.Fresh(now) &&
                copy.Calibration.Collected == now && copy.Verification.Points.Length == 0, "record round trip stays offline");
            Reject<FormatException>(() => RadarRecord.Import(saved, 2), "cross-zone import");
            Reject<FormatException>(() => RadarRecord.Import(saved.Replace("RAW 1 3", "RAW 2 3"), 1), "cross-zone internal scan");
            Reject<FormatException>(() => RadarRecord.Import(saved.Replace("3 1810 1885", "2 1810 1885"), 1),
                "malformed pair index");

            // The control can be constructed without a serial link, field service or loaded hardware state.
            var page = new RadarLab();
            var firstRow = (WrapPanel)page.Children[0];
            Check((string)((Button)firstRow.Children[1]).Content == "采集标定点", "start with calibration");
            var applyRow = (WrapPanel)page.Children[5];
            Check(!((Button)applyRow.Children[0]).IsEnabled, "empty calibration cannot write");
            var selectedZone = (ComboBox)firstRow.Children[0];
            selectedZone.SelectedIndex = 1;
            Check(!((Button)applyRow.Children[0]).IsEnabled, "switching zones grants no write");
            Console.WriteLine("PASS radar fit, zone binding, record/scan validation, field comparison and WPF starts read-only");
        }
    }
}
