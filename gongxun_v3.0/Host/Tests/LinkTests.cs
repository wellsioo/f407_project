using System;
using System.Collections.Generic;
using System.Collections.Concurrent;
using System.IO;
using System.Text;
using System.Threading;

namespace Gongxun.Host
{
    internal static class LinkTests
    {
        private static void Check(bool ok, string text)
        {
            if (!ok) throw new Exception("SerialLink: " + text);
        }

        private static void Reject<T>(Action action) where T : Exception
        {
            try { action(); }
            catch (T) { return; }
            throw new Exception("Expected " + typeof(T).Name);
        }

        internal sealed class Fake : SerialLink.IPort
        {
            public bool Busy;
            public volatile bool Removed;
            public int Closes;
            public readonly ConcurrentQueue<string> Input = new ConcurrentQueue<string>();
            private readonly List<string> writes = new List<string>();
            // The WPF test thread enumerates while the serial worker is writing.
            public List<string> Writes { get { lock (writes) return new List<string>(writes); } }
            public void Open() { if (Busy) throw new UnauthorizedAccessException("busy"); }
            public int ReadAvailable(byte[] buffer)
            {
                if (Removed) throw new IOException("unplugged");
                string data;
                if (!Input.TryDequeue(out data)) return 0;
                return Encoding.ASCII.GetBytes(data, 0, data.Length, buffer, 0);
            }
            public void Write(string text) { lock (writes) writes.Add(text); }
            public void Dispose() { Closes++; }
        }

        public static void Run()
        {
            var busy = new Fake { Busy = true };
            using (var link = new SerialLink((port, baud) => busy))
            {
                Reject<InvalidOperationException>(() => link.Send("ping"));
                Reject<UnauthorizedAccessException>(() => link.Open("COM1", 115200));
            }
            Check(busy.Closes == 1, "failed open leaked a handle");

            var fake = new Fake();
            fake.Input.Enqueue("PO");
            fake.Input.Enqueue("NG\r");
            fake.Input.Enqueue("\nALIVE 1\nA\0B\r\n");
            fake.Input.Enqueue(new string('x', 1025) + "BAD\nOK\r");
            var received = new List<string>();
            var sent = new List<string>();
            var faults = new List<string>();
            using (var rx = new ManualResetEvent(false))
            using (var tx = new ManualResetEvent(false))
            using (var failed = new ManualResetEvent(false))
            using (var link = new SerialLink((port, baud) => fake))
            {
                link.Received += line => { received.Add(line); if (line == "OK") rx.Set(); };
                link.Sent += line => { sent.Add(line); if (sent.Count == 2) tx.Set(); };
                link.Failed += reason => { faults.Add(reason); failed.Set(); };
                link.Open("COM1", 115200);
                Check(rx.WaitOne(3000), "missing lines");
                Check(fake.Writes.Count == 0, "automatic send");
                Reject<ArgumentException>(() => link.Send("ping\r\nstatus"));
                Reject<ArgumentException>(() => link.Send("non-ASCII \u6d4b"));
                Reject<ArgumentException>(() => link.Send(new string('x', 80)));
                link.Send("ping");
                link.Send(new string('x', 79));
                Check(tx.WaitOne(3000), "missing sent notification");
                fake.Removed = true;
                Check(failed.WaitOne(3000), "unplug not detected");
                Reject<InvalidOperationException>(() => link.Send("ping"));
            }
            Check(String.Join(",", received) == "PONG,ALIVE 1,OK", "framing or recovery");
            Check(sent[0] == "ping" && sent[1].Length == 79, "TX order");
            Check(fake.Writes.Count == 2 && fake.Writes[0] == "ping\r\n" &&
                  fake.Writes[1] == sent[1] + "\r\n", "wire format");
            Check(faults.Count == 1 && faults[0] == "unplugged" && fake.Closes == 1, "fault cleanup");

            // Pause the worker after a successful write to fill the queue deterministically.
            fake = new Fake();
            using (var hold = new ManualResetEvent(false))
            using (var release = new ManualResetEvent(false))
            using (var link = new SerialLink((port, baud) => fake))
            {
                link.Sent += line => { hold.Set(); release.WaitOne(3000); link.Dispose(); };
                link.Open("COM1", 115200);
                link.Send("ping");
                try
                {
                    Check(hold.WaitOne(3000), "send did not run");
                    for (int i = 0; i < SerialLink.MaxQueued; ++i) link.Send("status");
                    Reject<InvalidOperationException>(() => link.Send("ports"));
                }
                finally { release.Set(); }
            }
            Check(fake.Writes.Count == 1 && fake.Closes == 1, "sent queued work after disconnect");

            // A full queue must not delay stop, even if the user closes the
            // connection immediately. Old motion and lease requests are dropped.
            foreach (var stop in new [] { "fp stop", "stop" }) {
                fake = new Fake();
                using (var hold = new ManualResetEvent(false))
                using (var release = new ManualResetEvent(false))
                using (var link = new SerialLink((port, baud) => fake))
                {
                    link.Sent += line => { hold.Set(); release.WaitOne(3000); link.Dispose(); };
                    link.Open("COM1", 115200);
                    link.Send("ping");
                    try
                    {
                        Check(hold.WaitOne(3000), "worker not paused");
                        link.Send("arm 5 jog +32 10");
                        for (int i = 1; i < SerialLink.MaxQueued; ++i) link.Send("keep");
                        link.Send("fp stop");
                        if (stop == "stop") { link.Send("stop"); link.Send("fp stop"); }
                    }
                    finally { release.Set(); }
                }
                Check(fake.Writes.Count == 2 && fake.Writes[1] == stop+"\r\n" && fake.Closes == 1,
                      "stop did not supersede queued motion and survive immediate close");
            }
        }
    }
}
