import json
import unittest
from math import cos, radians, sin
from unittest.mock import Mock, patch

import cv2
import numpy as np

from dock_align import correct, measure
from joint_align import PACK
from process_rings import ProcessVision
from settings import load


class DockAlignTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.zeros((480, 640, 3), dtype=np.uint8)
        config = load()
        self.detector = ProcessVision(config, PACK / "process-rings.npz")
        self.params = dict(
            target_x=320, target_y=240, target_line_deg=0,
            line_per_arm_deg=-1.5, line_per_turn_deg=0.75,
            dx_per_forward=2, dx_per_left=1,
            dy_per_forward=-1, dy_per_left=3,
        )

    def test_turn_compensates_arm_heading_before_xy(self):
        angle = radians(3)
        midpoint = (330, 250)
        centers = [(midpoint[0] + d * cos(angle), midpoint[1] + d * sin(angle), 36)
                   for d in (190, -190, 0)]
        self.detector.identify = Mock(return_value=[])
        with patch("dock_align.candidates", return_value=centers):
            # 180.4 degrees contributes -0.6 image degrees. The chassis
            # accounts for the remaining +3.6 image degrees.
            result = correct(self.detector, self.frame, 180.4, self.params)
        self.assertEqual(result, "TURN -4.8")

    def test_shift_solves_signed_coupled_position_response(self):
        # Response to +4 mm forward and -2 mm left is (+6, -10) pixels.
        with patch("dock_align.measure", return_value=(314, 250, 0)):
            self.assertEqual(correct(self.detector, self.frame, 180, self.params),
                             "SHIFT 4.0 -2.0")

    def test_alignment_and_angle_wrapping(self):
        params = dict(self.params, target_line_deg=-89.8)
        with patch("dock_align.measure", return_value=(319, 241, 89.8)):
            self.assertEqual(correct(self.detector, self.frame, -180, params), "ALIGNED")

    def test_refuses_position_from_an_unsettled_arm_pose(self):
        with patch("dock_align.measure", return_value=(319, 241, -3)):
            with self.assertRaisesRegex(ValueError, "dock_arm_not_at_180"):
                correct(self.detector, self.frame, 182, self.params)

    def test_rejects_invalid_calibrations(self):
        cases = (
            (dict(line_per_turn_deg=0), "angle_response"),
            (dict(line_per_arm_deg=None), "line_per_arm_deg"),
            (dict(target_x=640), "target_pixel"),
            (dict(dx_per_forward=1, dx_per_left=1, dy_per_forward=1, dy_per_left=1),
             "position_response"),
            (dict(dx_per_forward=float("nan")), "dx_per_forward"),
            (dict(pixel_tol=0), "tolerance"),
        )
        for changes, message in cases:
            with self.subTest(changes=changes):
                with patch("dock_align.measure", return_value=(310, 250, 0)):
                    with self.assertRaisesRegex(ValueError, message):
                        correct(self.detector, self.frame, 180, dict(self.params, **changes))

    def test_rejects_wrong_resolution_and_ambiguous_ring_geometry(self):
        with self.assertRaisesRegex(ValueError, "dock_image_size"):
            measure(self.detector, self.frame[:240])
        valid = [(100, 240, 36), (300, 240, 36), (500, 240, 36)]
        cases = (
            (valid[:2], "dock_rings"),
            (valid + [(315, 250, 37)], "dock_rings"),
            ([valid[0], (300, 280, 36), valid[2]], "dock_ring_geometry"),
            ([valid[0], (110, 240, 36), valid[2]], "dock_ring_geometry"),
        )
        for centers, message in cases:
            with self.subTest(centers=centers):
                with patch("dock_align.candidates", return_value=centers):
                    with self.assertRaisesRegex(ValueError, message):
                        measure(self.detector, self.frame)
        self.detector.identify = Mock(return_value=[(2, 100, 240, 36, 90)])
        with patch("dock_align.candidates", return_value=valid):
            with self.assertRaisesRegex(ValueError, "dock_ring_numbers"):
                measure(self.detector, self.frame)

    def test_process_archive_empty_middle_and_covered_middle(self):
        reference = json.loads((PACK / "chassis-reference.json").read_text(encoding="utf8"))
        x, y = reference["centers_1_2_3_px"][1]
        line = reference["angle_clockwise_deg"]
        for filename in ("retake01/frame_23.png", "original_00.png"):
            with self.subTest(filename=filename):
                frame = cv2.imdecode(np.fromfile(PACK / filename, np.uint8), cv2.IMREAD_COLOR)
                actual_x, actual_y, actual_line = measure(self.detector, frame)
                self.assertAlmostEqual(actual_x, x, delta=0.5)
                self.assertAlmostEqual(actual_y, y, delta=0.5)
                self.assertAlmostEqual(actual_line, line, delta=0.2)
        tray = cv2.imdecode(np.fromfile(PACK / "tray0/000.png", np.uint8), cv2.IMREAD_COLOR)
        with self.assertRaisesRegex(ValueError, "dock_rings"):
            measure(self.detector, tray)
