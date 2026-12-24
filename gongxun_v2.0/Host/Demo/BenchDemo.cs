using System;
using System.Diagnostics;
using System.Globalization;

namespace Gongxun.Host
{
    // UI-thread-only model of App/bench.c and App/debug_devices.c. Sensor data and
    // per-device traffic are synthetic. Never opens a port or starts a worker.
    internal sealed class BenchDemo
    {
        private const int ImuSampleMs = 10;
        private const string Invalid = "ERR command/argument/state, try help";
        private readonly Action<string> receive;
        private readonly Stopwatch clock = new Stopwatch();
        // Index by the actual UART number (1 through 6).
        private readonly int[] baud = new int[7];
        private readonly long[] rx = new long[7], tx = new long[7];
        private bool alive;
        private long lastAlive, qrDue, imuStart, imuRxBase, lastMotor;

        public BenchDemo(Action<string> receive)
        {
            if (receive == null) throw new ArgumentNullException("receive");
            this.receive = receive;
        }

        public void Start()
        {
            Array.Clear(baud, 0, baud.Length);
            Array.Clear(rx, 0, rx.Length);
            Array.Clear(tx, 0, tx.Length);
            baud[1] = 115200;
            alive = true;
            lastAlive = qrDue = imuStart = imuRxBase = 0;
            lastMotor = -20;
            clock.Restart();
            Output("BOOT GONGXUN v2.0 USART1 115200 8N1. Type help.");
            Status(0);
        }

        private void Output(string format, params object[] args)
        {
            string text = string.Format(CultureInfo.InvariantCulture, format, args);
            tx[1] += text.Length + 2;
            receive(text);
        }

        private void Status(long now)
        {
            Output("GONGXUN v2.0 BENCH tick_ms={0} clock=PLL sys=168000000 hclk=168000000 " +
                   "pclk1=42000000 pclk2=84000000 reset_csr=0C000000 keys=0", (uint)now);
        }

        public void Tick()
        {
            if (!clock.IsRunning) return;
            long now = clock.ElapsedMilliseconds;
            AdvanceSensors(now);
            if (qrDue > 0 && now >= qrDue)
            {
                qrDue = 0;
                rx[2] += 17;
                TaskCode("156+123+516+231");
            }
            if (alive && now - lastAlive >= 1000)
            {
                lastAlive = now;
                Output("ALIVE {0}", (uint)now);
            }
        }

        private static bool Number(string s, int min, int max, out int n)
        {
            return int.TryParse(s, NumberStyles.None, CultureInfo.InvariantCulture, out n)
                   && n >= min && n <= max;
        }

        public void Send(string line)
        {
            if (!clock.IsRunning || line == null) return;
            long now = clock.ElapsedMilliseconds;
            AdvanceSensors(now);
            rx[1] += line.Length + 2;
            if (line.Length > 79 || Array.Exists(line.ToCharArray(), c => c < 32 || c > 126))
            {
                Output("ERR port=1 invalid/long/expired line");
                return;
            }
            string[] v = line.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            int n = v.Length, value, pulse;
            if (n == 0) return;
            if (n == 1 && v[0] == "ping") Output("PONG");
            else if (n == 1 && v[0] == "fault") Output("FAULT state=none");
            else if (n == 2 && v[0] == "fault" && v[1] == "clear") Output("FAULT state=cleared");
            else if (n == 1 && v[0] == "status") Status(now);
            else if (n == 1 && v[0] == "help")
            {
                Output("ping | status | ports | alive on/off | code <task> | qr <baud>");
                Output("imu [on [baud]/test]");
                Output("zdt <id> ver/mv/enc/speed/pos/flags/homeflags | pwm off | pwm <1..4> <us>");
            }
            else if (n == 1 && v[0] == "ports")
            {
                for (int i = 1; i <= 6; i++)
                    Output("UART{0} baud={1} rx={2} tx={3} err=0 lost=0 busy=0", i, baud[i], rx[i], tx[i]);
            }
            else if (n == 2 && v[0] == "alive" && (v[1] == "on" || v[1] == "off"))
            {
                alive = v[1] == "on";
                Output("OK");
            }
            else if (n == 2 && v[0] == "code") TaskCode(v[1]);
            else if (n == 2 && v[0] == "qr" && Number(v[1], 1200, 115200, out value))
            {
                baud[2] = value;
                qrDue = now + 600; // One synthetic scanner line after opening U12.
                Output("QR U12 ASCII RX baud={0}", value);
            }
            else if (n == 3 && v[0] == "arm" && v[2] == "read" && Number(v[1], 5, 7, out value))
            {
                Output("ARM id={0} state=read pos={1} rpm=0 flags=771 micro=16 ppr=3200 response=1 options=6 pulse_mode=2 rel=NA a=NA b=NA",
                    value, 8192 * (value-4));
            }
            else if (v[0] == "imu") Imu(v, now);
            else if (n == 3 && v[0] == "zdt" && Number(v[1], 1, 255, out value)) Motor(value, v[2], now);
            else if (n == 2 && v[0] == "pwm" && v[1] == "off") Output("PWM off");
            else if (n == 3 && v[0] == "pwm" && Number(v[1], 1, 4, out value) && Number(v[2], 0, 19999, out pulse))
                Output("ERR PWM disabled/busy/out of limits");
            else Output(Invalid);
        }

        private void TaskCode(string text)
        {
            string[] groups = text.Split('+');
            if (groups.Length != 4) { Output("ERR task code"); return; }
            for (int i = 0; i < 4; i++)
            {
                string g = groups[i];
                if (g.Length != 3) { Output("ERR task code"); return; }
                for (int j = 0; j < 3; j++)
                {
                    if (g[j] < '1' || g[j] > (i % 2 == 0 ? '6' : '3') || g.IndexOf(g[j]) != j)
                    { Output("ERR task code"); return; }
                }
            }
            string storage = "";
            foreach (char color in groups[2])
            {
                int first = groups[0].IndexOf(color);
                if (first < 0) { Output("ERR task code"); return; }
                storage += groups[1][first];
            }
            Output("TASK {0} storage2={1}", text, storage);
        }

        private void Motor(int id, string read, long now)
        {
            if (now - lastMotor < 20) { Output(Invalid); return; }
            string cmd;
            int raw, length;
            switch (read)
            {
                case "ver": cmd = "1F"; raw = 0x00C80314; length = 7; break;
                case "mv": cmd = "24"; raw = 12000 - 5 * id; length = 5; break;
                case "enc": cmd = "31"; raw = 4096 * id; length = 5; break;
                case "speed": cmd = "35"; raw = 0; length = 6; break;
                case "pos": cmd = "36"; raw = 0; length = 8; break;
                case "flags": cmd = "3A"; raw = 2; length = 4; break;
                case "homeflags": cmd = "3B"; raw = 3; length = 4; break;
                default: Output(Invalid); return;
            }
            lastMotor = now;
            baud[3] = 115200;
            tx[3] += 3;
            if (id > 7) { Output("ERR ZDT id={0} timeout", id); return; }
            rx[3] += length;
            Output("ZDT id={0} cmd={1} raw={2}", id, cmd, raw);
        }

        private void Imu(string[] v, long now)
        {
            if (v.Length > 1)
            {
                if (v.Length == 2 && v[1] == "test") { Output("PROBE demo"); return; }
                int rate = 115200;
                if (v[1] != "on" || v.Length > 3 ||
                    (v.Length == 3 && !Number(v[2], 1282, 921600, out rate)))
                { Output(Invalid); return; }
                baud[6] = rate;
                imuStart = now;
                imuRxBase = rx[6];
            }
            if (baud[6] == 0) { Output("IMU off"); return; }
            long samples = (rx[6] - imuRxBase) / 33;
            int fresh = samples > 0 ? 1 : 0;
            double t = samples * ImuSampleMs / 1000.0;
            Output("IMU baud={0} frames={1} angles={2} bad=0 angle_fresh={3} gyro_fresh={3} " +
                   "roll_md={4} pitch_md={5} yaw_md={6} gyro_z_mdps={7} epoch={3}",
                   baud[6], samples * 3, samples, fresh, (int)(1600 * Math.Sin(t)),
                   (int)(-850 * Math.Sin(t * 0.7)), (int)(45000 * Math.Sin(t * 0.4)),
                   fresh * (int)(18000 * Math.Cos(t * 0.4)));
            Output("IMUSTAT ready={0} yaw_ms={1} gyro_ms={1} gyros={2} phase_md={3}",
                   fresh, fresh==1 ? (now-imuStart)%ImuSampleMs : -1, samples, (int)(45000 * Math.Sin(t * 0.4)));
        }

        // Queries return snapshots. Just like the firmware, only ALIVE and
        // scanner input arrive unsolicited once startup is complete.
        private void AdvanceSensors(long now)
        {
            if (baud[6] != 0) rx[6] = imuRxBase + 33 * ((now - imuStart) / ImuSampleMs);
        }
    }
}
