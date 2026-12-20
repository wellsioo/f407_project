from threading import Event
from time import monotonic
from types import SimpleNamespace
import unittest

from bridge import Bridge
from protocol import Reader, frame, parse, valid_code
from settings import load


def query(body):
    request = parse(frame("Q " + body))
    if not request:
        raise AssertionError(body)
    return request


class BridgeTest(unittest.TestCase):
    def setUp(self):
        self.maps = []
        self.show = []
        self.release = Event()

        def scan(config, zone):
            self.maps.append(zone)
            self.release.wait(1)
            return [(1250, 725)]

        self.cameras = SimpleNamespace(healthy=lambda: True, process=lambda req, after: "OBS 82 5 95 1 1 3 -2 1")
        self.screen = SimpleNamespace(show=self.show.append)
        self.service = Bridge(load(), self.cameras, self.screen, scan)
        self.addCleanup(self.service.close)
        self.addCleanup(self.release.set)
        self.assertEqual(self.accept("0 PING 235"), frame("R 0 PONG 235"))

    def accept(self, body):
        return self.service.accept(query(body), monotonic())

    def wait_result(self, answer):
        if answer is None:
            self.service.job.result(timeout=1)
            answer = self.service.poll(monotonic())
        return answer

    def test_frame_filter(self):
        self.assertTrue(valid_code("123+321+312+132"))
        self.assertFalse(valid_code("123+321+362+132"))
        for bad in ["Q 1 MAP 0", "Q 2 QR unsafe", "Q 1 PING 15", "Q 0 PING 4294967296",
                    "Q 3 WATCH aim raw 1 0 1", "Q 2 WATCH aim raw 4 1 1",
                    "Q 2 SHOW 156+123+516+231 13 1 finish", "R 1 MAP 1 0"]:
            self.assertIsNone(parse(frame(bad)))
        reader = Reader()
        raw = frame("Q 2 QR")
        self.assertEqual(list(reader.feed(b"x"*250 + b"\n" + raw[:-3])), [])
        data = raw[-3:] + raw.replace(b"QR", b"QQ") + frame("Q 3 MAP 2")
        self.assertEqual(list(reader.feed(data)), [query("2 QR"), query("3 MAP 2")])

    def test_heartbeat_while_busy_and_retries(self):
        self.assertIsNone(self.accept("4 MAP 1"))
        self.assertIsNone(self.accept("4 MAP 1"))
        self.assertEqual(self.accept("0 PING 535"), frame("R 0 PONG 535"))
        self.release.set()
        result = self.wait_result(None)
        self.assertEqual(result, frame("R 4 MAP 1 1 1250 725"))
        self.assertEqual(self.accept("4 MAP 1"), result)
        self.assertEqual(self.maps, [1])
        self.assertIsNone(self.accept("2 MAP 2"))
        self.assertIsNone(self.accept("4 MAP 2"))
        self.accept("0 PING 25")  # 复位，序号可重新使用
        self.assertEqual(self.wait_result(self.accept("4 MAP 2")), frame("R 4 MAP 2 1 1250 725"))
        self.assertEqual(self.maps, [1, 2])

    def test_show_and_watch(self):
        message = "3 SHOW 156+123+516+231 2 1 run"
        for _ in range(2):
            self.assertEqual(self.accept(message), frame("R 3 SHOWN"))
        self.assertEqual(len(self.show), 1)
        result = self.wait_result(self.accept("4 WATCH aim raw 1 1 1"))
        self.assertEqual(result, frame("R 4 OBS 82 5 95 1 1 3 -2 1"))
        self.assertEqual(self.accept("5 SHOW ---+---+---+--- 0 0 fault:E11"), frame("R 5 SHOWN"))
        self.assertEqual(self.accept("6 SHOW 156+123+516+231 2 1 fault:E18"), frame("R 6 SHOWN"))
        self.assertIsNone(parse(frame("Q 7 SHOW ---+---+---+--- 0 0 fault:bad")))
        self.assertEqual(len(self.show), 3)
        self.cameras.healthy = lambda: False
        self.assertIsNone(self.accept("0 PING 535"))
        self.assertIsNone(self.service.accept(query("8 MAP 1"), monotonic()+2))
