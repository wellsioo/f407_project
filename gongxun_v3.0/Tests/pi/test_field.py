"""现场 HTTP 与串口边界。只使用本地回环、假雷达和合成相机帧。"""
from concurrent.futures import wait
from http.client import HTTPConnection
from io import BytesIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Thread
from time import monotonic
from types import SimpleNamespace
import unittest
from zipfile import ZipFile

import numpy as np

from cameras import Picture
from field import FieldService
from field_config import FieldConfig
from field_http import FieldServer
from protocol import frame, parse
from radar import RadarError


class FakeCameras:
    def __init__(self, config):
        picture = Picture(17, monotonic(), np.zeros((480, 640, 3), dtype=np.uint8))
        self.front = self.hand = SimpleNamespace(latest=picture, closed=Event())
        self.calibrations = 0

    def recalibrate(self, config):
        self.calibrations += 1

    def process(self, request, after):
        return "OBS 17 5 98 0 2 4 -1 1"

    def close(self):
        self.front.closed.set()


class FieldTest(unittest.TestCase):
    def start(self, radar_only=True, fake_measure=None):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "field.ini"
        config = FieldConfig(self.path)
        self.scans = []

        def measure(settings, zone):
            self.scans.append(zone)
            if fake_measure:
                return fake_measure(settings, zone)
            return [(100, 200), (650, 1220), (400, 1800)]

        self.service = FieldService(config, radar_only=radar_only, uart=False, measure=measure,
                                    camera_factory=FakeCameras)
        self.addCleanup(self.service.close)
        self.server = FieldServer(("127.0.0.1", 0), self.service)
        thread = Thread(target=self.server.serve_forever, args=(0.02,), daemon=True)
        thread.start()
        self.addCleanup(self.stop_server, thread)

    def stop_server(self, thread):
        self.server.shutdown()
        self.server.server_close()
        thread.join(timeout=1)

    def http(self, method, path, content=None, headers=None):
        connection = HTTPConnection("127.0.0.1", self.server.server_port, timeout=2)
        try:
            connection.request(method, path, body=content, headers=headers or {})
            response = connection.getresponse()
            return response.status, response.read(), dict(response.getheaders())
        finally:
            connection.close()

    def query(self, text):
        return self.service.accept(parse(frame("Q " + text)), monotonic())

    def answer(self, text):
        answer = self.query(text)
        if answer is None:
            self.assertFalse(wait([self.service.bridge.job], timeout=1).not_done)
            answer = self.service.poll(monotonic())
        return answer

    @staticmethod
    def calibration(zone=1, params="swap=1&fx=1&fy=0&bx=-5&by=3"):
        return f"/calibrate?zone={zone}&{params}"

    def test_scan_and_save_independent_area(self):
        self.start()
        status, result, _ = self.http("POST", "/scan?zone=1")
        self.assertEqual((status, result), (200, b"RAW 1 3\n100 200\n650 1220\n400 1800\n"))
        status, result, _ = self.http("POST", self.calibration())
        self.assertEqual((status, result), (200, b"CALIBRATED 1 swap=1 fx=1 fy=0 bx=-5 by=3\n"))
        self.assertEqual(self.http("POST", self.calibration(params="swap=1&fx=1&fy=0&bx=2401&by=3"))[0], 400)
        self.assertEqual(self.http("POST", self.calibration(params="swap=1&fx=1&fy=0&bx=-2400&by=3"))[0], 400)
        saved = FieldConfig(self.path)
        self.assertTrue(saved.radar(1).getboolean("verified"))
        self.assertEqual(saved.radar(1).getint("bias_x"), -5)
        self.assertFalse(saved.radar(2).getboolean("verified"))
        self.assertEqual(self.query("0 PING 701"), frame("R 0 PONG 701"))
        self.assertEqual(self.answer("5 MAP 1"), frame("R 5 MAP 1 3 2195 103 1175 653 595 403"))
        self.assertEqual(self.answer("6 MAP 2"), frame("R 6 ERR radar"))
        self.assertEqual(self.answer("7 WATCH aim process 2 0 1"), frame("R 7 ERR camera"))
        self.assertEqual(self.scans, [1, 1])
        self.assertEqual(self.http("POST", "/scan?zone=2")[0], 409)
        status, report, _ = self.http("GET", "/status")
        self.assertEqual(status, 200)
        self.assertIn(b"radar_zone2=verified=0", report)
        self.assertIn(b"uart_recent=1", report)
        self.assertIn(b"result=ERR camera", report)

    def test_scan_concurrency_and_timeouts(self):
        entered, released = Event(), Event()

        def stuck(settings, zone):
            entered.set()
            if released.wait(1):
                raise RadarError("雷达事务超时")
            raise AssertionError("test did not release fake radar")

        self.start(fake_measure=stuck)
        result = []
        worker = Thread(target=lambda: result.append(self.http("POST", "/scan?zone=1")))
        worker.start()
        try:
            self.assertTrue(entered.wait(1))
            self.assertEqual(self.http("POST", "/scan?zone=2")[0], 409)
            self.assertEqual(self.http("POST", self.calibration())[0], 409)
            self.assertIn(b"operation=scan", self.http("GET", "/status")[1])
            self.assertIsNone(self.query("0 PING 77"))
        finally:
            released.set()
            worker.join(timeout=2)
        self.assertEqual(result[0][0], 504)
        self.assertEqual(self.scans, [1])
        self.assertIn(b"operation=-", self.http("GET", "/status")[1])

    def test_camera_preview_and_verified_request(self):
        self.start(radar_only=False)
        status, jpeg, headers = self.http("GET", "/hand.jpg")
        self.assertEqual((status, headers["X-Frame"], headers["X-Width"]), (200, "17", "640"))
        self.assertEqual(jpeg[:2], b"\xff\xd8")
        _, settings, version = self.http("GET", "/camera")
        self.assertIn(b"[planes]", settings)
        headers = {"Content-Type": "text/plain; charset=utf-8"}
        self.assertEqual(self.http("POST", "/camera", b"[link]\nport=/dev/test", headers)[0], 400)
        self.assertEqual(self.http("POST", "/camera", b"[video]\nwidth=2", headers)[0], 400)
        status, _, updated = self.http("POST", "/camera", b"[video]\nverified=yes",
                                      {**headers, "If-Match": version["ETag"]})
        self.assertEqual(status, 200)
        self.assertNotEqual(updated["ETag"], version["ETag"])
        self.assertEqual(self.http("POST", "/camera", b"[video]\nverified=no",
                                   {**headers, "If-Match": version["ETag"]})[0], 412)
        self.assertEqual(self.service.cameras.calibrations, 1)
        self.assertTrue(FieldConfig(self.path).current["video"].getboolean("verified"))
        self.assertEqual(self.query("0 PING 88"), frame("R 0 PONG 88"))
        self.assertEqual(self.answer("1 WATCH aim process 2 0 1"), frame("R 1 OBS 17 5 98 0 2 4 -1 1"))
        stamp = self.service.obs_at
        self.assertEqual(self.query("1 WATCH aim process 2 0 1"), frame("R 1 OBS 17 5 98 0 2 4 -1 1"))
        self.assertEqual(stamp, self.service.obs_at)
        self.assertEqual(self.http("POST", "/camera", b"[video]\nverified=no", headers)[0], 409)

    def test_http_input_bounds_and_local_origin(self):
        self.start(fake_measure=lambda settings, zone: [(32000, 42000)])
        self.assertEqual(self.http("GET", "/", headers={"Host": "outside.test"})[0], 403)
        self.assertEqual(self.http("POST", "/scan?zone=1", headers={"Origin": "https://else.test"})[0], 403)
        self.assertEqual(self.http("POST", "/scan?zone=1&zone=1")[0], 400)
        self.assertEqual(self.http("POST", "/scan?zone=1", b"x")[0], 413)
        self.assertEqual(self.http("GET", "/front.jpg")[0], 503)
        self.assertEqual(self.scans, [])
        self.assertEqual(self.http("POST", "/scan?zone=1")[0], 502)
        self.assertEqual(self.scans, [1])

    def test_take_recording_is_opt_in_and_downloadable(self):
        self.start(radar_only=False)
        self.assertIn(b"recording=off", self.http("GET", "/status")[1])
        self.assertEqual(self.http("GET", "/recording.zip")[0], 409)
        headers = {"Content-Type": "text/plain; charset=utf-8"}
        self.assertEqual(self.http("POST", "/camera", b"[video]\nverified=yes", headers)[0], 200)
        self.assertEqual(self.http("POST", "/recording/start")[0], 200)
        self.assertEqual(self.http("POST", "/recording/start")[0], 409)
        self.assertEqual(self.http("POST", "/camera", b"[video]\nverified=no", headers)[0], 409)
        self.query("0 PING 23")
        self.answer("1 WATCH aim raw 1 1 1")
        self.query("1 WATCH aim raw 1 1 1")
        recording = self.service.recording
        with recording.lock:
            recording.add_frame(18, monotonic(), b"fake jpg", {"X-Width": "640", "X-Height": "480"})
        self.assertEqual(self.http("POST", "/recording/stop")[0], 200)
        status, payload, archive_headers = self.http("GET", "/recording.zip")
        self.assertEqual((status, archive_headers["Content-Type"]), (200, "application/zip"))
        with ZipFile(BytesIO(payload)) as archive:
            summary = json.loads(archive.read("recording.json"))
            self.assertEqual(summary["reason"], "manual")
            observations = archive.read("obs.jsonl").splitlines()
            self.assertEqual(len(observations), 1)
            self.assertEqual(json.loads(observations[0])["request"], "WATCH aim raw 1 1 1")
            self.assertEqual(archive.read("hand/0000.jpg"), b"fake jpg")


if __name__ == "__main__":
    unittest.main()
