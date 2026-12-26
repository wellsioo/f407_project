using System;
using System.Collections.Generic;
using System.Linq;
using Test = Gongxun.Host.PiDiagnostics.Test;
using State = Gongxun.Host.PiDiagnostics.State;

namespace Gongxun.Host
{
    internal static class PiTests
    {
        private static void Require(bool ok, string what)
        {
            if (!ok) throw new Exception("Pi: " + what);
        }

        internal static void Run()
        {
            var tx = new List<string>();
            var pi = new PiDiagnostics(s => { tx.Add(s); return true; });
            var v2 = new Frame("GONGXUN v2.0 BENCH tick_ms=321");
            var v3 = new Frame("GONGXUN v3.0 BENCH tick_ms=322");
            var board = pi.Results[0];
            var link = pi.Results[1];
            var map = pi.Results[2];
            var qr = pi.Results[3];
            var ring = pi.Results[4];
            pi.Start(null, 2, true, 3, 0);
            pi.Receive(new Frame("GONGXUN v1.0 BENCH tick_ms=238"), 100);
            Require(!pi.Active && board.Detail.Contains("v1.0") && link.Status == State.Unknown &&
                    tx.Single() == "status", "v1 stops before probe");
            pi.Start(null, 2, true, 3, 200);
            pi.Receive(v2, 220);
            Require(board.Status == State.Passed && board.Detail == "GONGXUN v2.0 BENCH", "v2 board version");
            string token = new Frame(tx.Last()).Word(1);
            Require(tx.Last() == "pidiag " + token + " all_store 2 3", "command");
            string header = "PITEST id=" + token + " item=";
            Action<string> rx = s => pi.Receive(new Frame(header + s), 300);
            rx("link state=ok ms=4");
            Require(link.Status == State.Unknown, "must receive wait before result");
            rx("link state=wait baud=115200");
            pi.Receive(new Frame("PITEST id=0 item=link state=ok ms=8"), 300);
            Require(link.Status == State.Waiting, "stale ID");
            rx("link state=ok ms=4");
            rx("map state=wait");
            rx("map state=ok zone=2 count=0");
            rx("qr state=wait");
            rx("qr state=fail reason=pi_camera");
            rx("ring state=wait");
            const string ringValue = "ring state=ok place=store slot=3 frame=35 age=55 conf=90 dx=-3 dy=2 hits=3";
            rx(ringValue);
            rx("run state=done");
            Require(!pi.Active && link.Status == State.Passed && map.Status == State.Empty &&
                qr.Status == State.Failed && qr.Detail.Contains("相机") && ring.Status == State.Passed &&
                ring.Detail.Contains("暂存 3") && ring.Detail.Contains("(-3, 2)"), "independent outcomes");
            pi.Tick(60900);
            Require(ring.Status == State.Expired && link.Status == State.Expired, "age");

            foreach (Test sensor in new[] { Test.Map, Test.Qr, Test.Ring }) {
                pi.Start(sensor, 1, false, 1, 0);
                pi.Receive(v2, 20);
                string current = new Frame(tx.Last()).Word(1);
                Require(token != current && tx.Last().EndsWith(" 1 1"), "fresh single-test token");
                rx("run state=fail reason=busy");
                Require(pi.Active, "late prior response");
                header = "PITEST id=" + current + " item=";
                rx("link state=wait baud=115200");
                rx("link state=ok ms=5");
                rx(sensor.ToString().ToLowerInvariant() + " state=wait");
                rx(sensor == Test.Map ? "map state=ok zone=2 count=1" :
                    sensor == Test.Qr ? "qr state=ok code=111+123+111+123" : ringValue);
                rx("run state=done");
                Require(!pi.Active && pi.Results[(int)sensor].Status == State.Failed, "reject mismatched " + sensor);
            }

            pi.Start(Test.Link, 1, false, 1, 400);
            pi.Receive(v2, 405);
            header = "PITEST id=" + new Frame(tx.Last()).Word(1) + " item=";
            rx("link state=wait baud=115200");
            pi.Tick(5000);
            Require(!pi.Active && tx.Last() == "pidiag stop" && link.Status == State.Failed, "watchdog");
            pi.Start(Test.Link, 1, false, 1, 6000);
            pi.Cancel(6001, true);
            Require(tx.Last() == "status" && !pi.Active, "cancel before version");
            pi.Start(Test.Board, 1, false, 1, 6100);
            pi.Tick(9000);
            Require(!pi.Active && board.Status == State.Failed && board.Detail.Contains("status"), "no status");
            pi.Start(null, 1, false, 1, 0);
            pi.Receive(v2, 10);
            header = "PITEST id=" + new Frame(tx.Last()).Word(1) + " item=";
            rx("link state=wait baud=115200");
            rx("link state=fail reason=timeout");
            rx("run state=fail reason=timeout");
            Require(!pi.Active && link.Status == State.Failed && link.Detail.Contains("PONG") &&
                    map.Status == State.Unknown && qr.Status == State.Unknown && ring.Status == State.Unknown,
                    "link timeout must skip sensors");
            pi.Start(null, 1, false, 1, 0);
            pi.Receive(v2, 10);
            header = "PITEST id=" + new Frame(tx.Last()).Word(1) + " item=";
            rx("link state=wait baud=115200");
            rx("link state=ok ms=2");
            rx("map state=wait");
            rx("map state=ok zone=1 count=1");
            rx("qr state=wait");
            rx("qr state=fail reason=pi_lost");
            rx("run state=fail reason=pi_lost");
            Require(!pi.Active && link.Status == State.Failed && map.Status == State.Expired &&
                    qr.Status == State.Failed && ring.Status == State.Unknown, "dropped heartbeat");
            pi.Start(Test.Map, 1, false, 1, 0);
            pi.Receive(v2, 10);
            pi.Receive(new Frame("ERR command/argument/state, try help"), 20);
            Require(!pi.Active && pi.Message.Contains("更新"), "older v2 without self-test");
            pi.Start(Test.Qr, 1, false, 1, 0);
            pi.Receive(v2, 10);
            header = "PITEST id=" + new Frame(tx.Last()).Word(1) + " item=";
            rx("link state=wait baud=115200");
            pi.Cancel(400, true);
            rx("link state=ok ms=2");
            Require(!pi.Active && link.Status == State.Failed && tx.Last() == "pidiag stop", "cancel on demand");
            int beforeVersionCheck = tx.Count;
            pi.Start(Test.Board, 1, false, 1, 500);
            pi.Receive(v3, 520);
            Require(!pi.Active && board.Status == State.Passed && board.Detail == "GONGXUN v3.0 BENCH" &&
                    tx.Count == beforeVersionCheck + 1 && tx.Last() == "status", "v3 board-only version check");
            pi.Reset();
            Require(pi.Results.All(r => r.Status == State.Unknown && r.Detail == ""), "discard all on reset");
            Console.WriteLine("PASS Pi diagnostics: v1 guard, v2/v3 version checks, independent checks, empty map, stale ID, invalid results, timeout and reset");
        }
    }
}
