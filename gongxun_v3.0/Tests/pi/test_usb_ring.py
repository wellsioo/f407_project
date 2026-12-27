"""无需相机或串口，检查电脑采样与派端像素偏差的约定。"""
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from settings import load
from usb_ring import capture, inspect_frames
from pc_drop import allowed, serve
from protocol import frame, parse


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


class UsbRingTests(unittest.TestCase):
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
