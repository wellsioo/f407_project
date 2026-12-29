using System;
using System.Collections.Generic;
using System.IO.Ports;
using System.Text;
using System.Threading;

namespace Gongxun.Host
{
    // One instance per connection. Only the worker touches the open port.
    // Event handlers run on that thread and should enqueue their UI updates.
    internal sealed class SerialLink : IDisposable
    {
        public event Action<string> Received;
        public event Action<string> Sent;
        // Includes the final stop written during disposal, after UI notifications cease.
        internal event Action<string> Transmitted;
        public event Action<string> Failed;

        internal const int MaxQueued = 16;
        private const int MaxCommand = 79; // App/console.h reserves one byte for NUL
        private readonly object gate = new object();
        private readonly Queue<string> pending = new Queue<string>();
        private readonly Func<string, int, IPort> createPort;
        private Thread worker;
        private bool started;
        private string stopPending;
        private volatile bool stopping;

        public SerialLink() : this((name, baud) => new ComPort(name, baud)) { }

        internal SerialLink(Func<string, int, IPort> factory)
        {
            createPort = factory;
        }

        public static string[] GetPortNames()
        {
            string[] names = SerialPort.GetPortNames();
            Array.Sort(names, delegate(string a, string b)
            {
                int byLength = a.Length.CompareTo(b.Length);
                return byLength != 0 ? byLength : StringComparer.OrdinalIgnoreCase.Compare(a, b);
            });
            return names;
        }

        public void Open(string port, int baud)
        {
            if (String.IsNullOrWhiteSpace(port)) throw new ArgumentException("请选择串口。");
            if (baud <= 0) throw new ArgumentOutOfRangeException("baud");
            lock (gate)
            {
                if (stopping) throw new ObjectDisposedException("SerialLink");
                if (started) throw new InvalidOperationException("串口已在使用。");
                started = true;
            }

            IPort device = null;
            try
            {
                device = createPort(port, baud);
                device.Open();
                lock (gate)
                {
                    // Dispose may have been called while the driver was opening.
                    if (stopping) throw new ObjectDisposedException("SerialLink");
                    Thread thread = new Thread(() => Pump(device));
                    thread.IsBackground = true;
                    thread.Name = "Serial " + port;
                    thread.Start();
                    worker = thread;
                }
            }
            catch
            {
                stopping = true;
                if (device != null) CloseDevice(device);
                throw;
            }
        }

        public void Send(string line)
        {
            if (String.IsNullOrWhiteSpace(line) || line.Length > MaxCommand)
                throw new ArgumentException("命令长度须为 1–79 个字符。");
            foreach (char c in line)
                if (c < ' ' || c > '~')
                    throw new ArgumentException("请只发送单行可打印 ASCII，行尾会自动添加。");

            lock (gate)
            {
                if (stopping || worker == null) throw new InvalidOperationException("串口未连接。");
                if (line.Trim() == "stop" || line.Trim() == "fp stop")
                {
                    // Drop unsent motion and keep-alive requests. A stop must
                    // have a slot even when the normal queue is already full.
                    pending.Clear();
                    if (stopPending != "stop") stopPending = line.Trim();
                }
                else
                {
                    if (pending.Count >= MaxQueued)
                        throw new InvalidOperationException("发送队列已满，本条未发送。");
                    pending.Enqueue(line);
                }
                Monitor.Pulse(gate);
            }
        }

        private void Pump(IPort device)
        {
            string error = null;
            try
            {
                var decoder = new Lines();
                byte[] buffer = new byte[4096];
                while (true)
                {
                    string command = null;
                    lock (gate)
                    {
                        // On normal close, give a requested stop one attempt
                        // before disposing. Never replay it on another link.
                        if (stopPending != null) { command = stopPending; stopPending = null; }
                        else if (stopping) break;
                        else if (pending.Count != 0) command = pending.Dequeue();
                    }
                    if (command != null && (!stopping || command == "stop" || command == "fp stop"))
                    {
                        device.Write(command + "\r\n");
                        var trace = Transmitted;
                        if (trace != null) trace(command);
                        var notify = Sent;
                        if (!stopping && notify != null) notify(command);
                    }

                    if (stopping) continue;
                    int count = device.ReadAvailable(buffer);
                    for (int i = 0; i < count && !stopping; i++)
                    {
                        string line = decoder.Feed(buffer[i]);
                        if (line == null) continue;
                        var notify = Received;
                        if (notify != null) notify(line);
                    }
                    // Keep checking the driver even when no data arrives, so a
                    // removed adapter is noticed. Send and Dispose wake us early.
                    if (count == 0)
                    {
                        lock (gate)
                        {
                            if (!stopping && stopPending == null && pending.Count == 0) Monitor.Wait(gate, 10);
                        }
                    }
                }
            }
            catch (Exception ex)
            {
                error = ex.Message;
            }
            finally
            {
                bool report;
                lock (gate)
                {
                    report = !stopping && error != null;
                    stopping = true;
                    pending.Clear();
                }
                CloseDevice(device);
                var notify = Failed;
                if (report && notify != null)
                {
                    try { notify(error); }
                    catch (Exception ex) { System.Diagnostics.Debug.WriteLine(ex); }
                }
            }
        }

        private static void CloseDevice(IPort device)
        {
            // A removed USB adapter can also throw during Close. Preserve the
            // original failure and do not retry any queued commands.
            try { device.Dispose(); }
            catch (Exception ex) { System.Diagnostics.Debug.WriteLine(ex); }
        }

        public void Dispose()
        {
            Thread thread;
            lock (gate)
            {
                stopping = true;
                pending.Clear();
                thread = worker;
                Monitor.PulseAll(gate);
            }
            if (thread != null && thread != Thread.CurrentThread) thread.Join(1000);
        }

        // Ignore blank lines. A damaged or overlong line is discarded through
        // its terminator so a valid-looking suffix cannot update the dashboard.
        internal sealed class Lines
        {
            private readonly byte[] bytes = new byte[1024];
            private int length;
            private bool discard;

            internal string Feed(byte b)
            {
                if (b == '\r' || b == '\n')
                {
                    string line = discard || length == 0 ? null : Encoding.ASCII.GetString(bytes, 0, length);
                    length = 0;
                    discard = false;
                    return line;
                }
                if (b < 32 || b > 126 || length == bytes.Length) discard = true;
                if (!discard) bytes[length++] = b;
                return null;
            }
        }

        // Small seam for deterministic tests with no real COM port.
        internal interface IPort : IDisposable
        {
            void Open();
            int ReadAvailable(byte[] buffer);
            void Write(string data);
        }

        private sealed class ComPort : IPort
        {
            private readonly SerialPort port;

            public ComPort(string name, int baud)
            {
                port = new SerialPort(name, baud, Parity.None, 8, StopBits.One)
                {
                    Handshake = Handshake.None,
                    DtrEnable = false,
                    RtsEnable = false,
                    Encoding = Encoding.ASCII,
                    ReadTimeout = 200,
                    WriteTimeout = 500,
                    ReadBufferSize = 16384
                };
            }

            public void Open() { port.Open(); }
            public void Write(string data) { port.Write(data); }
            public void Dispose() { port.Dispose(); }
            public int ReadAvailable(byte[] buffer)
            {
                int count = Math.Min(buffer.Length, port.BytesToRead);
                return count == 0 ? 0 : port.Read(buffer, 0, count);
            }
        }
    }
}
