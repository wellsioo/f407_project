"""Run the real HTTP handler on loopback with no cameras, motors or serial ports."""
import threading
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import urlopen
from unittest.mock import Mock, patch

import numpy as np

from road_service import Handler, RoadService
from settings import load
from vision import Detection


class RoadHTTP(unittest.TestCase):
    def setUp(self):
        cameras = Mock(max_age=160)
        cameras.healthy.return_value = True
        self.road = RoadService(cameras, load(), Path("no-template"))
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.road = self.road
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)
        self.args = dict(zone=1, blocked="9", docks="2125,1200;1200,2100;1200,350;350,1200")

    def get(self, path, **args):
        url = "http://127.0.0.1:%d/%s?" % (self.server.server_port, path)
        with urlopen(url + urlencode(args), timeout=3) as result:
            return result.read().decode()

    def test_preparation_and_real_run_are_separate(self):
        self.assertEqual(self.get("status"), "ROAD 1 cameras=1")
        self.assertEqual(len(self.get("roads").splitlines()), 12)
        scan = self.get("plan", **self.args)
        self.assertTrue(scan.startswith("START 2250 2250 0"))
        self.assertNotIn("PICK", scan)
        route = self.get("plan", code="156+123+516+231", **self.args)
        self.assertTrue(route.startswith("START 2125 1200 0"))
        self.assertEqual([route.count(k) for k in ("PICK", "ALIGN", "PLACE", "TAKE")], [6, 4, 12, 6])
        for path in ("radar", "move", "stop"):
            with self.assertRaises(HTTPError):
                self.get(path)
        with self.assertRaises(HTTPError):
            self.get("plan", code="abc", **self.args)

    def test_fresh_qr_and_stable_color(self):
        def sample(i):
            return SimpleNamespace(number=i, captured=i, age=lambda: 0,
                                   image=np.zeros((480, 640, 3), dtype=np.uint8))
        self.road.cameras.qr.detectAndDecode.return_value = ("156+123+516+231", None, None)
        self.road.cameras.vision.find.return_value = Detection(1, 1, 2, 3, 35, 99)
        with patch.object(self.road, "frame", side_effect=[sample(i) for i in (0, 1, 1, 2, 3)]) as read:
            self.assertEqual(self.get("qr"), "156+123+516+231")
            self.assertEqual(self.get("pick", color=1, tol=10, confidence=80), "READY 1")
            self.assertEqual(read.call_count, 5)
