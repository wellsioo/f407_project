"""不连接摄像头。用规则尺寸的像素阵列检查判据与拒绝路径。"""
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

from cameras import Cameras, Picture
from protocol import Request
from screen import render
from settings import load, require_measured
from vision import Detection, Stability, Target, Vision


def blank():
    return np.full((480, 640, 3), 245, np.uint8)


def piece(radius, hue=2, value=240, offset=(0, 0)):
    image = blank()
    hsv = np.uint8([[[hue, 200, value]]])
    color = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0].tolist()
    cv2.circle(image, (320+offset[0], 240+offset[1]), radius, color, -1)
    return image


class VisionTest(unittest.TestCase):
    def setUp(self):
        self.config = load()
        self.vision = Vision(self.config)

    def test_color_position_and_size(self):
        samples = [(178, 240), (25, 240), (114, 240), (60, 220), (0, 18), (94, 245)]
        for number, (hue, value) in enumerate(samples, start=1):
            frame = piece(35, hue, value, (-28, 15))
            target = Target("aim", "raw", 1, number, 1)
            found = self.vision.find(frame, target)
            self.assertEqual((found.color, found.dx, found.dy), (number, -28, 15))
            self.assertGreaterEqual(found.confidence, 80)
            other = Target("aim", "raw", 1, 1 + number % 6, 1)
            self.assertIsNone(self.vision.find(frame, other))
        self.assertIsNone(self.vision.find(piece(35, offset=(120, 0)), target))
        with self.assertRaises(ValueError):
            self.vision.find(blank()[:300], target)

    def test_same_color_base_is_not_top(self):
        aim = Target("aim", "stack", 2, 1, 2)
        drop = Target("verify", "stack", 2, 1, 2)
        self.assertIsNotNone(self.vision.find(piece(23), aim))
        self.assertIsNone(self.vision.find(piece(23), drop))
        self.assertIsNotNone(self.vision.find(piece(35), drop))
        self.assertIsNone(self.vision.find(piece(35), aim))
        self.assertIsNone(self.vision.find(piece(28), drop))
        two = np.minimum(piece(35, offset=(-50, 0)), piece(35, offset=(50, 0)))
        self.assertIsNone(self.vision.find(two, drop))

    def test_numbered_rings(self):
        for i in (1, 2, 3):
            ring = blank()
            for radius in (37, 41, 46, 51, 57, 63):
                cv2.circle(ring, (320, 240), radius, (10, 10, 10), 2)
            cv2.putText(ring, str(i), (302, 259), cv2.FONT_HERSHEY_SIMPLEX, 1.8, (0, 0, 0), 3)
            right = Target("aim", "process", i, 0, 1)
            wrong = Target("aim", "process", 1+i%3, 0, 1)
            found = self.vision.find(ring, right)
            self.assertEqual(found.slot, i)
            self.assertLessEqual(max(abs(found.dx), abs(found.dy)), 3)
            self.assertIsNone(self.vision.find(ring, wrong))
            self.assertIsNone(self.vision.find(ring, Target("aim", "process", i, 5, 1)))
            self.config["planes"]["store_deg"] = "180"
            inverted = cv2.rotate(ring, cv2.ROTATE_180)
            self.assertIsNotNone(self.vision.find(inverted, Target("aim", "store", i, 0, 1)))

    def test_stability(self):
        history = Stability(self.config["video"])
        target = Target("aim", "raw", 1, 1, 1)
        previous = Detection(1, 1, 0, 0, 37, 90)
        moving = Detection(1, 1, 9, 1, 37, 91)
        for i in [10, 10, 10, 11]:
            self.assertFalse(history.update(target, i, previous))
        self.assertFalse(history.update(target, 12, moving))
        self.assertFalse(history.update(target, 13, moving))
        self.assertTrue(history.update(target, 14, moving))
        self.assertFalse(history.update(Target("verify", "tray", 1, 1, 1), 15, moving))
        self.assertFalse(history.update(target, 16, None))

    def test_cameras_with_real_decoder(self):
        service = Cameras.__new__(Cameras)
        service.qr = cv2.QRCodeDetector()
        service.vision = self.vision
        service.max_age = 500
        service.stability = Stability(self.config["video"])
        service.front = SimpleNamespace()
        service.hand = SimpleNamespace()
        start = monotonic()
        code = "156+123+516+231"
        source = cv2.QRCodeEncoder_create().encode(code)
        image = cv2.resize(source, (400, 400), interpolation=cv2.INTER_NEAREST)
        service.front.latest = Picture(1, monotonic(), image)
        req = Request(1, "QR", ())
        self.assertIsNone(service.process(req, monotonic()+2))
        self.assertEqual(service.process(req, start), "QR " + code)
        req = Request(2, "WATCH", ("aim", "raw", "1", "1", "1"))
        for i in range(3):
            service.hand.latest = Picture(2+i, monotonic(), piece(35))
            reply = service.process(req, start).split()
            self.assertEqual(reply[-1], "1" if i == 2 else "0")
        self.assertTrue(service.healthy())
        service.hand.latest = Picture(7, monotonic()-1, piece(35))
        self.assertFalse(service.healthy())
        self.assertEqual(service.process(req, start), "ERR camera")

    def test_display_and_configuration(self):
        with self.assertRaises(ValueError):
            require_measured(self.config)
        image = render(self.config["display"], "156+123+516+231", "12", "12", "finish")
        for region in np.array_split(image, 4):
            self.assertGreater(np.count_nonzero(region), 100)
        self.config["display"]["width"] = "320"
        with self.assertRaises(ValueError):
            render(self.config["display"], "156+123+516+231", "12", "12", "finish")
        with TemporaryDirectory() as folder:
            path = Path(folder, "bad.ini")
            self.config["planes"]["top"] = "320,240,25,36"
            with open(path, "w", encoding="utf-8") as output:
                self.config.write(output)
            with self.assertRaises(ValueError):
                load(path)
