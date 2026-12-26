using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;

namespace Gongxun.Host
{
    internal struct RadarPoint : IEquatable<RadarPoint>
    {
        internal readonly int X, Y;
        internal RadarPoint(int x, int y) { X = x; Y = y; }
        internal bool InField { get { return X >= 0 && X <= 2400 && Y >= 0 && Y <= 2400; } }

        public bool Equals(RadarPoint other) { return X == other.X && Y == other.Y; }
        public override bool Equals(object other) { return other is RadarPoint && Equals((RadarPoint)other); }
        public override int GetHashCode() { return unchecked(X * 397 ^ Y); }
        public override string ToString() { return Formattable("{0} {1}", X, Y); }

        internal static string Formattable(string format, params object[] args)
        {
            return String.Format(CultureInfo.InvariantCulture, format, args);
        }

        internal double DistanceSquared(RadarPoint other)
        {
            double x = X - other.X, y = Y - other.Y;
            return x*x + y*y;
        }

        internal static RadarPoint Parse(string x, string y, bool field)
        {
            int a, b;
            if (!int.TryParse(x, NumberStyles.Integer, CultureInfo.InvariantCulture, out a) ||
                !int.TryParse(y, NumberStyles.Integer, CultureInfo.InvariantCulture, out b) ||
                a < short.MinValue || a > short.MaxValue || b < short.MinValue || b > short.MaxValue)
                throw new FormatException("坐标必须为毫米整数，且符合雷达坐标范围。");
            var p = new RadarPoint(a, b);
            if (field && !p.InField) throw new FormatException("实测坐标必须在 0 至 2400 mm 内。");
            return p;
        }
    }

    internal sealed class RadarTransform
    {
        internal readonly bool Swap, FlipX, FlipY;
        internal readonly int BiasX, BiasY;
        internal RadarTransform(bool swap, bool flipX, bool flipY, int biasX, int biasY)
        {
            Swap = swap; FlipX = flipX; FlipY = flipY;
            BiasX = biasX; BiasY = biasY;
        }

        internal RadarPoint Apply(RadarPoint original)
        {
            int x = Swap ? original.Y : original.X, y = Swap ? original.X : original.Y;
            return new RadarPoint((FlipX ? 2400 - x : x) + BiasX, (FlipY ? 2400 - y : y) + BiasY);
        }

        internal string Query(int zone)
        {
            return RadarPoint.Formattable("zone={0}&swap={1}&fx={2}&fy={3}&bx={4}&by={5}",
                zone, Swap ? 1 : 0, FlipX ? 1 : 0, FlipY ? 1 : 0, BiasX, BiasY);
        }

        internal string Reply(int zone)
        {
            return RadarPoint.Formattable("CALIBRATED {0} swap={1} fx={2} fy={3} bx={4} by={5}",
                zone, Swap ? 1 : 0, FlipX ? 1 : 0, FlipY ? 1 : 0, BiasX, BiasY);
        }
    }

    internal sealed class RadarFit
    {
        internal const int MaxPoints = 24;
        internal readonly RadarTransform Transform;
        internal readonly double[] Errors;
        internal readonly double Rms, SecondRms;
        internal readonly int Outside;

        private RadarFit(RadarTransform transform, double[] errors, double rms, double secondRms, int outside)
        {
            Transform = transform; Errors = errors; Rms = rms; SecondRms = secondRms; Outside = outside;
        }

        internal string Reject(int tolerance)
        {
            if (Math.Abs(Transform.BiasX) > 2400 || Math.Abs(Transform.BiasY) > 2400)
                return "平移量超出派端支持的范围。核对原始坐标和场地原点。";
            if (Errors.Max() > tolerance) return "配对残差超过误差限。核对柱心、雷达朝向和对应关系。";
            if (SecondRms - Rms <= tolerance) return "两种朝向过于接近。请使用分布更开的柱心重测。";
            if (Outside > 0) return "换算后有柱超出场地，派端会拒绝该地图。";
            return null;
        }

        internal static RadarFit Estimate(RadarPoint[] raw, IDictionary<int, RadarPoint> pairs)
        {
            if (pairs.Count < 3) throw new ArgumentException("至少配对三个不共线的柱心。");
            if (pairs.Any(p => p.Key < 0 || p.Key >= raw.Length || !p.Value.InField))
                throw new ArgumentException("存在无效的配对。");
            var ordered = pairs.OrderBy(p => p.Key).ToArray();
            RadarPoint[] source = ordered.Select(p => raw[p.Key]).ToArray();
            RadarPoint[] target = ordered.Select(p => p.Value).ToArray();
            if (source.Distinct().Count() != source.Length || target.Distinct().Count() != target.Length)
                throw new ArgumentException("每个雷达点和实测柱心只能配对一次。");
            if (!HasTriangle(source) || !HasTriangle(target))
                throw new ArgumentException("柱心共线。请选择分布在不同方向的柱心。");

            var candidates = new List<RadarFit>();
            for (int mode = 0; mode < 8; mode++) {
                bool swap = (mode & 1) != 0, fx = (mode & 2) != 0, fy = (mode & 4) != 0;
                var orientation = new RadarTransform(swap, fx, fy, 0, 0);
                RadarPoint[] mapped = source.Select(orientation.Apply).ToArray();
                int dx = MeanBias(target.Select((p, i) => p.X - mapped[i].X));
                int dy = MeanBias(target.Select((p, i) => p.Y - mapped[i].Y));
                var transform = new RadarTransform(swap, fx, fy, dx, dy);
                double[] errors = source.Select((p, i) => Math.Sqrt(transform.Apply(p).DistanceSquared(target[i]))).ToArray();
                candidates.Add(new RadarFit(transform, errors, Math.Sqrt(errors.Average(e => e*e)), 0,
                    raw.Count(p => !transform.Apply(p).InField)));
            }
            var sorted = candidates.OrderBy(f => f.Rms).ToArray();
            RadarFit best = sorted[0];
            return new RadarFit(best.Transform, best.Errors, best.Rms, sorted[1].Rms, best.Outside);
        }

        private static int MeanBias(IEnumerable<int> differences)
        {
            return (int)Math.Round(differences.Average(), MidpointRounding.AwayFromZero);
        }

        private static bool HasTriangle(RadarPoint[] points)
        {
            for (int i = 1; i < points.Length - 1; i++)
                for (int j = i + 1; j < points.Length; j++) {
                    long ax = points[i].X - points[0].X, ay = points[i].Y - points[0].Y;
                    long bx = points[j].X - points[0].X, by = points[j].Y - points[0].Y;
                    if (ax*by != bx*ay) return true;
                }
            return false;
        }
    }

    internal sealed class RadarComparison
    {
        internal readonly int[] Matched;
        internal readonly int[] Extra;
        internal readonly double[] Distances;
        internal readonly bool Overlap;

        private RadarComparison(int[] matched, int[] extra, double[] distances, bool overlap)
        {
            Matched = matched; Extra = extra; Distances = distances; Overlap = overlap;
        }

        internal static RadarComparison Compare(RadarPoint[] truth, RadarPoint[] detected, int tolerance)
        {
            // Unmatched columns have a higher cost than all possible in-gate distances combined.
            // This maximizes the number of distinct matches, then minimizes their total squared error.
            double limit = (double)tolerance*tolerance;
            double unmatched = (truth.Length + 1)*limit + 1;
            double[,] costs = new double[truth.Length, detected.Length + truth.Length];
            for (int i = 0; i < truth.Length; i++)
                for (int j = 0; j < costs.GetLength(1); j++) {
                    if (j >= detected.Length) { costs[i, j] = unmatched; continue; }
                    double distance = truth[i].DistanceSquared(detected[j]);
                    costs[i, j] = detected[j].InField && distance <= limit ? distance : 2*unmatched;
                }
            var columns = MinimumAssignment(costs);
            var matched = columns.Select(j => j < detected.Length ? j : -1).ToArray();
            var distances = matched.Select((j, i) => j < 0 ? Double.NaN : Math.Sqrt(costs[i, j])).ToArray();
            var extra = Enumerable.Range(0, detected.Length).Except(matched).ToArray();
            bool overlap = Enumerable.Range(0, truth.Length).Any(i =>
                Enumerable.Range(0, detected.Length).Count(j => costs[i, j] <= limit) > 1) ||
                Enumerable.Range(0, detected.Length).Any(j =>
                Enumerable.Range(0, truth.Length).Count(i => costs[i, j] <= limit) > 1);
            return new RadarComparison(matched, extra, distances, overlap);
        }

        // Rectangular Hungarian assignment. Every row has an independent unmatched column.
        private static int[] MinimumAssignment(double[,] costs)
        {
            int rows = costs.GetLength(0), cols = costs.GetLength(1);
            var rowPotential = new double[rows + 1];
            var colPotential = new double[cols + 1];
            var owner = new int[cols + 1];
            var previous = new int[cols + 1];
            for (int row = 1; row <= rows; row++) {
                owner[0] = row;
                int column = 0;
                var used = new bool[cols + 1];
                var reduced = Enumerable.Repeat(Double.PositiveInfinity, cols + 1).ToArray();
                do {
                    used[column] = true;
                    int next = 0, currentRow = owner[column];
                    double delta = Double.PositiveInfinity;
                    for (int j = 1; j <= cols; j++) {
                        if (used[j]) continue;
                        double cost = costs[currentRow - 1, j - 1] - rowPotential[currentRow] - colPotential[j];
                        if (cost < reduced[j]) { reduced[j] = cost; previous[j] = column; }
                        if (reduced[j] < delta) { delta = reduced[j]; next = j; }
                    }
                    for (int j = 0; j <= cols; j++) {
                        if (used[j]) { rowPotential[owner[j]] += delta; colPotential[j] -= delta; }
                        else reduced[j] -= delta;
                    }
                    column = next;
                } while (owner[column] != 0);
                do {
                    int prev = previous[column];
                    owner[column] = owner[prev];
                    column = prev;
                } while (column != 0);
            }
            var result = new int[rows];
            for (int j = 1; j <= cols; j++)
                if (owner[j] != 0) result[owner[j] - 1] = j - 1;
            return result;
        }
    }

    internal sealed class RadarScan
    {
        internal readonly int Zone;
        internal readonly RadarPoint[] Points;
        internal readonly DateTimeOffset? Collected;
        internal readonly bool Live;
        internal RadarScan(int zone, RadarPoint[] points, DateTimeOffset? collected, bool live)
        {
            Zone = zone; Points = points; Collected = collected; Live = live;
        }

        internal bool Fresh(DateTimeOffset now)
        {
            return Live && Collected.HasValue && Collected.Value <= now &&
                now - Collected.Value <= TimeSpan.FromMinutes(20);
        }

        internal string Raw()
        {
            string header = RadarPoint.Formattable("RAW {0} {1}", Zone, Points.Length);
            return String.Join("\n", new[] { header }.Concat(Points.Select(p => p.ToString())));
        }

        internal static RadarScan Parse(string input, int zone, DateTimeOffset? collected, bool live)
        {
            string[] lines = Lines(input);
            string[] head = lines.Length == 0 ? new string[0] : Words(lines[0]);
            if (head.Length > 0 && head[0] == "RAW") {
                int resultZone, count;
                if (head.Length != 3 || !SmallInt(head[1], 1, 2, out resultZone) ||
                    !SmallInt(head[2], 0, RadarFit.MaxPoints, out count) || lines.Length - 1 != count)
                    throw new FormatException("RAW 回包头、点数或数据不完整。");
                if (resultZone != zone) throw new FormatException("扫描回包启停区与选区不同。");
                lines = lines.Skip(1).ToArray();
            } else if (live || lines.Length == 0) {
                throw new FormatException("缺少 RAW 回包头。手填至少一个 X Y 点，零点结果用 RAW 区号 0。");
            }
            return new RadarScan(zone, PointsFromLines(lines, false), collected, live);
        }

        internal static RadarPoint[] PointsFromLines(string[] lines, bool inField)
        {
            if (lines.Length > RadarFit.MaxPoints) throw new FormatException("每笔最多 24 个坐标。");
            return lines.Select(line => {
                string[] parts = Words(line);
                if (parts.Length != 2) throw new FormatException("每行需要 X Y 两个坐标。");
                return RadarPoint.Parse(parts[0], parts[1], inField);
            }).ToArray();
        }

        internal static string[] Lines(string input)
        {
            return input.Split(new[] {'\r','\n'}, StringSplitOptions.RemoveEmptyEntries)
                .Select(line => line.Trim()).Where(line => line.Length > 0).ToArray();
        }

        internal static string[] Words(string line)
        {
            return line.Split(new[] {' ','\t',',','，'}, StringSplitOptions.RemoveEmptyEntries);
        }

        internal static bool SmallInt(string text, int low, int high, out int value)
        {
            return int.TryParse(text, NumberStyles.None, CultureInfo.InvariantCulture, out value) &&
                value >= low && value <= high;
        }
    }

    internal sealed class RadarRecord
    {
        internal readonly int Zone;
        internal RadarScan Calibration, Verification;
        internal readonly SortedDictionary<int, RadarPoint> Pairs = new SortedDictionary<int, RadarPoint>();
        internal RadarPoint[] Truth = new RadarPoint[0];
        internal int Tolerance = 30;
        internal string SavedTransform;

        internal RadarRecord(int zone) { Zone = zone; }

        internal string Export()
        {
            var data = new StringBuilder();
            data.AppendLine(RadarPoint.Formattable("GXRADAR 1 {0} {1}", Zone, Tolerance));
            WriteScan(data, "CAL", Calibration);
            WriteScan(data, "VERIFY", Verification);
            data.AppendLine(RadarPoint.Formattable("PAIRS {0}", Pairs.Count));
            foreach (var pair in Pairs)
                data.AppendLine(RadarPoint.Formattable("{0} {1}", pair.Key + 1, pair.Value));
            data.AppendLine(RadarPoint.Formattable("TRUTH {0}", Truth.Length));
            foreach (RadarPoint point in Truth) data.AppendLine(point.ToString());
            return data.ToString();
        }

        private static void WriteScan(StringBuilder data, string name, RadarScan scan)
        {
            string time = scan == null || !scan.Collected.HasValue ? "-" :
                scan.Collected.Value.ToString("o", CultureInfo.InvariantCulture);
            data.AppendLine(name + " " + time);
            data.AppendLine(scan == null ? "NONE" : scan.Raw());
        }

        internal static RadarRecord Import(string input, int zone)
        {
            var lines = new Queue<string>(RadarScan.Lines(input));
            string[] header = Header(lines, "GXRADAR", 4);
            int recordedZone, tolerance;
            if (header[1] != "1" || !RadarScan.SmallInt(header[2], 1, 2, out recordedZone) ||
                !RadarScan.SmallInt(header[3], 1, 2400, out tolerance))
                throw new FormatException("记录头无效。");
            if (recordedZone != zone) throw new FormatException("请先切换至档案对应的启停区。");
            var record = new RadarRecord(zone) {Tolerance = tolerance};
            record.Calibration = ReadScan(lines, "CAL", zone);
            record.Verification = ReadScan(lines, "VERIFY", zone);
            int pairs = Count(Header(lines, "PAIRS", 2)[1]);
            for (int i = 0; i < pairs; i++) {
                string[] row = RadarScan.Words(Take(lines));
                int key;
                if (row.Length != 3 || record.Calibration == null ||
                    !RadarScan.SmallInt(row[0], 1, record.Calibration.Points.Length, out key) ||
                    record.Pairs.ContainsKey(key - 1)) throw new FormatException("档案中的配对序号无效。");
                record.Pairs.Add(key - 1, RadarPoint.Parse(row[1], row[2], true));
            }
            int truth = Count(Header(lines, "TRUTH", 2)[1]);
            record.Truth = RadarScan.PointsFromLines(Enumerable.Range(0, truth).Select(i => Take(lines)).ToArray(), true);
            if (lines.Count != 0) throw new FormatException("档案有多余数据。");
            return record;
        }

        private static RadarScan ReadScan(Queue<string> lines, string name, int zone)
        {
            string time = Header(lines, name, 2)[1];
            DateTimeOffset parsed;
            DateTimeOffset? collected = null;
            if (time != "-") {
                if (!DateTimeOffset.TryParseExact(time, "o", CultureInfo.InvariantCulture,
                    DateTimeStyles.None, out parsed)) throw new FormatException("档案的采集时间无效。");
                collected = parsed;
            }
            if (lines.Count > 0 && lines.Peek() == "NONE") {
                lines.Dequeue();
                if (collected.HasValue) throw new FormatException("档案缺少扫描数据。");
                return null;
            }
            string[] raw = Header(lines, "RAW", 3);
            int count = Count(raw[2]);
            var scan = new[] { String.Join(" ", raw) }.Concat(Enumerable.Range(0, count).Select(i => Take(lines)));
            return RadarScan.Parse(String.Join("\n", scan), zone, collected, false);
        }

        private static int Count(string data)
        {
            int count;
            if (!RadarScan.SmallInt(data, 0, RadarFit.MaxPoints, out count)) throw new FormatException("档案点数无效。");
            return count;
        }

        private static string[] Header(Queue<string> lines, string name, int length)
        {
            string[] words = RadarScan.Words(Take(lines));
            if (words.Length != length || words[0] != name) throw new FormatException("档案缺少 " + name + " 数据。");
            return words;
        }

        private static string Take(Queue<string> lines)
        {
            if (lines.Count == 0) throw new FormatException("档案数据不完整。");
            return lines.Dequeue();
        }
    }
}
