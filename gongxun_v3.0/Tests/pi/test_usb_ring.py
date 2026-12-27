"""无需相机或串口，检查电脑采样与派端像素偏差的约定。"""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import cv2
import numpy as np

from settings import load
from usb_ring import capture, inspect_frames
from pc_drop import allowed, serve
from protocol import frame, parse
from vision import Target, Vision
from process_rings import ProcessVision, candidates, digit, fit_correction


def ring_frames():
    frames = []
    for i in range(4):
        frame = np.full((480, 640, 3), 245, np.uint8)
        for r in (37, 41, 46, 51, 57, 63):
            cv2.circle(frame, (336, 232), r, (10, 10, 10), 2)
        cv2.putText(frame, "2", (318, 251), cv2.FONT_HERSHEY_SIMPLEX, 1.8, (0, 0, 0), 3)
        frame[0, 0] = i
        frames.append(frame)
    return frames


@patch("usb_ring.local_vision", Vision)
class UsbRingTests(unittest.TestCase):
    def test_measured_correction_sign_and_rejection(self):
        points = [[345, 265], [325, 267], [349, 245]]
        positions = [[4903, 0, 1364], [5003, 0, 1364], [4903, 0, 1764]]
        coeff = fit_correction(points, positions)
        errors = np.subtract(points[1:], points[0])
        np.testing.assert_allclose(errors @ coeff.T / 100, [[-100, 0], [0, -400]], atol=0.2)
        with self.assertRaises(ValueError):
            fit_correction([points[0], points[1], points[1]], positions)
        positions[2][1] = 5
        with self.assertRaises(ValueError):
            fit_correction(points, positions)

    def test_local_reference_and_rotation(self):
        frame = ring_frames()[0]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        x, y, r = next(candidates(gray, 34, 67))
        templates = np.zeros((3, 32, 32), np.uint8)
        templates[1] = digit(gray, x, y, r, 0)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "rings.npz"
            np.savez(path, digits=templates, inner=r, angle=0, size=[640, 480], center=[336, 232])
            detector = ProcessVision(load(), path)
            moved = cv2.warpAffine(frame, cv2.getRotationMatrix2D((336, 232), 10, 1),
                                   (640, 480), borderValue=(245, 245, 245))
            hit = detector.find(moved, Target("aim", "process", 2, 0, 1))
            self.assertEqual((hit.dx, hit.dy), (0, 0))
            self.assertIsNone(detector.find(moved, Target("aim", "process", 1, 0, 1)))

    def test_green_needs_middle_ring_and_visible_neighbors(self):
        frame = ring_frames()[0]
        cv2.circle(frame, (338, 233), 36, (0, 180, 0), -1)
        target = Target("verify", "process", 2, 4, 1)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "rings.npz"
            np.savez(path, digits=np.zeros((3, 32, 32), np.uint8), inner=36, angle=0,
                     size=[640, 480], center=[336, 232], green2_radius=37)
            detector = ProcessVision(load(), path)
            self.assertIsNone(detector.find(frame, target))
            sides = [(1, 126, 232, 36, 91), (3, 546, 232, 36, 93)]
            with patch.object(detector, "identify", return_value=sides):
                hit = detector.find(frame, target)
                self.assertEqual((hit.dx, hit.dy, hit.confidence), (2, 1, 91))
                plain = np.full_like(frame, 245)
                cv2.circle(plain, (338, 233), 36, (0, 180, 0), -1)
                self.assertIsNone(detector.find(plain, target))

    def test_process_requests_only(self):
        def accepts(query):
            return allowed(parse(frame("Q 11 WATCH " + query)), 2, 4)
        self.assertTrue(accepts("aim process 2 0 1"))
        self.assertTrue(accepts("verify process 2 4 1"))
        for other in ("aim process 3 0 1", "verify process 2 1 1",
                      "aim store 2 0 1", "aim process 2 0 2", "slot tray 2 4 1"):
            self.assertFalse(accepts(other))

    def test_uncalibrated_camera_cannot_respond(self):
        config = load()
        config["video"]["verified"] = "no"
        with self.assertRaisesRegex(ValueError, "calibration"):
            serve(config, (), 2, 4, False)

    def test_offset_and_wrong_number(self):
        frames = ring_frames()
        report, _ = inspect_frames(frames, load(), 2, 80)
        self.assertEqual(report["stable_windows"], 2)
        x, y = report["offset_px"]
        self.assertLessEqual(max(abs(x-16), abs(y+8)), 3)
        self.assertIsNone(inspect_frames(frames, load(), 1, 80)[0]["offset_px"])

    def test_lost_and_frozen(self):
        frames = ring_frames()
        for last in (frames[-1].copy(), np.zeros_like(frames[-1])):
            report, _ = inspect_frames(frames + [last], load(), 2, 80)
            self.assertGreater(report["stable_windows"], 0)
            self.assertIsNone(report["offset_px"])
        self.assertIsNone(inspect_frames([frames[0]] * 6, load(), 2, 80)[0]["offset_px"])

    @patch("usb_ring.subprocess.run")
    def test_named_device_and_incomplete_capture(self, run):
        run.return_value.stdout = bytes(100)
        with self.assertRaises(ValueError):
            capture("USB Camera", 3, load()["video"])
        self.assertIn("video=USB Camera", run.call_args.args[0])
