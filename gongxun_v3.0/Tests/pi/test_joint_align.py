"""Offline checks for the three-ring observation and correction planner."""
import unittest
from unittest.mock import Mock

import numpy as np

from joint_align import compare, plan, window


REFERENCE = np.array([[110, 240], [320, 240], [530, 240]], dtype=float)
AXES = [4903, 0, 1364]


class JointAlignTests(unittest.TestCase):
    def test_compare_translation_rotation_and_scale(self):
        angle = np.deg2rad(3)
        transform = np.array([[np.cos(angle), -np.sin(angle)],
                              [np.sin(angle), np.cos(angle)]])
        center = REFERENCE.mean(axis=0)
        moved = (REFERENCE - center) @ transform.T * 1.02 + center + [8, -5]
        np.testing.assert_allclose(compare(REFERENCE, moved), [8, -5, 3, 1.02, 0],
                                   atol=1e-9)

    def test_compare_rejects_unreliable_geometry(self):
        invalid = {
            "missing": REFERENCE[:2],
            "non-finite": REFERENCE + [[0, 0], [0, np.inf], [0, 0]],
            "duplicate": REFERENCE[[0, 0, 2]],
            "out of order": REFERENCE[[0, 2, 1]],
            "wrong scale": (REFERENCE - REFERENCE[1]) * 1.06 + REFERENCE[1],
            "large residual": REFERENCE + [[0, 0], [0, 7], [0, 0]],
        }
        for label, centers in invalid.items():
            with self.subTest(label=label), self.assertRaises(ValueError):
                compare(REFERENCE, centers)

    @staticmethod
    def make_frames(count):
        return [np.full((6, 8, 3), i, dtype=np.uint8) for i in range(count)]

    @staticmethod
    def hits(offset=0, score=90):
        # The detector's contour order is independent of the printed slot numbers.
        return [(i + 1, x + offset, y, 36, score)
                for i in (2, 0, 1) for x, y in [REFERENCE[i]]]

    def test_window_uses_last_three_frames_and_sorts_by_slot(self):
        frames = self.make_frames(4)
        detector = Mock()
        detector.identify.side_effect = [iter(self.hits(i)) for i in (0, 2, 1)]
        np.testing.assert_allclose(window(frames, detector), REFERENCE + [1, 0])
        self.assertEqual(detector.identify.call_count, 3)
        for i, call in enumerate(detector.identify.call_args_list, start=1):
            gray, small, large = call.args
            np.testing.assert_array_equal(gray, frames[i][..., 0])
            self.assertEqual((small, large), (34, 67))

    def test_window_rejects_incomplete_or_unstable_observations(self):
        frames = self.make_frames(3)
        hits = self.hits()
        cases = (
            ("short", frames[:2], [hits] * 2),
            ("duplicate", [frames[0], frames[1], frames[1].copy()], [hits] * 3),
            ("missing slot", frames, [hits, hits, hits[:2]]),
            ("ambiguous slot", frames, [hits, hits, hits + [hits[0]]]),
            ("low confidence", frames, [hits, hits, self.hits(score=79)]),
            ("moving", frames, [hits, hits, self.hits(offset=3)]),
        )
        for label, images, results in cases:
            detector = Mock()
            detector.identify.side_effect = [iter(result) for result in results]
            with self.subTest(label=label), self.assertRaises(ValueError):
                window(images, detector)

    @staticmethod
    def profile(response=None):
        return dict(reference_px=REFERENCE.tolist(), axes=AXES,
                    matrix_100=[[619, 100], [-607, -4685]], limit=300,
                    response=response)

    def test_plan_uses_arm_within_budget(self):
        self.assertEqual(plan(self.profile(), AXES, REFERENCE), ("ARM", 0, 0))
        self.assertEqual(plan(self.profile(), AXES, REFERENCE + [2, 0]),
                         ("ARM", 12, -12))

    def test_plan_requires_calibrated_base_outside_arm_budget(self):
        for dy, direction in ((15, "l"), (-15, "r")):
            with self.subTest(dy=dy):
                moved = REFERENCE + [0, dy]
                with self.assertRaises(ValueError):
                    plan(self.profile(), AXES, moved)
                self.assertEqual(plan(self.profile(np.eye(3).tolist()), AXES, moved),
                                 ("BASE", direction, 15))

    def test_plan_rejects_wrong_arm_pose_or_ring_order(self):
        profile = self.profile(np.eye(3).tolist())
        for axis in range(3):
            wrong = AXES.copy()
            wrong[axis] += 40
            with self.subTest(axis=axis), self.assertRaises(ValueError):
                plan(profile, wrong, REFERENCE)
        with self.assertRaises(ValueError):
            plan(profile, AXES, REFERENCE[[1, 0, 2]])
