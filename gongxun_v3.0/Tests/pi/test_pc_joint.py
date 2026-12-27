"""Verify the PC2 gate with the committed camera frames. No serial port or camera."""
from contextlib import redirect_stdout
from io import StringIO
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

import joint_align as joint
import pc_drop
from protocol import frame, parse
from settings import load


class JointSessionTests(unittest.TestCase):
    def setUp(self):
        self.config = load()
        self.config["video"]["verified"] = "yes"
        with patch("joint_align.local_file", return_value=joint.PACK/"unused"):
            self.detector, self.profile = joint.load_joint(self.config)

    def respond(self, folder, axes):
        images = [cv2.imdecode(np.fromfile(p, np.uint8), cv2.IMREAD_COLOR)
                  for p in sorted((joint.PACK/folder).glob("*.png"))[:4]]
        replies = [(1, parse(frame(f"Q {i} WATCH aim process 2 0 1")), axes)
                   for i in range(1, 5)]
        camera = [None]*29 + [SimpleNamespace(time=1+i/100, to_ndarray=lambda format, im=im: im)
                              for i, im in enumerate(images)]
        output = StringIO()
        with patch("pc_drop.load_joint", return_value=(self.detector, self.profile)), \
                patch("pc_drop.time", return_value=1.05), patch("pc_drop.Thread"), \
                patch("pc_drop.Queue") as queue, redirect_stdout(output):
            queue.return_value.get_nowait.side_effect = replies[:3]+[None]
            pc_drop.serve(self.config, camera, 2, 4, False, True)
        lines = output.getvalue().splitlines()
        self.assertEqual(lines[0], "READY")
        for i in (1, 2):
            self.assertIn(" 0 0 0 0 0 0*", lines[i])
        return lines[-1]

    def test_real_center_and_pose_rejection(self):
        self.assertRegex(self.respond("retake01", self.profile["axes"]),
                         r"^R 3 OBS 32 \d+ \d+ 0 2 0 0 1\*")
        self.assertEqual(self.respond("reachB1842", [4905, 0, 1842]), "FAIL pose")

    def test_base_never_forwards_a_correction_as_an_arm_observation(self):
        # Counterfactual shifts of the reference, not measured chassis motion.
        ref = np.array(self.profile["reference_px"])
        self.profile["reference_px"] = (ref-[0, 15]).tolist()
        self.assertEqual(self.respond("retake01", self.profile["axes"]), "FAIL base_unmeasured")
        self.profile["response"] = np.eye(3).tolist()
        self.assertEqual(self.respond("retake01", self.profile["axes"]), "BASE 3 l 15")

    def test_response_requires_both_directions_and_checks_residual(self):
        ref = np.array(self.profile["reference_px"])
        samples = []
        for axis, size in enumerate((15, 15, 6)):
            for sign in (-1, 1):
                move = np.eye(3)[axis]*size*sign
                angle = np.deg2rad(move[2])
                c, s = np.cos(angle), np.sin(angle)
                centers = (ref-ref.mean(0)) @ [[c, s], [-s, c]] + ref.mean(0) + move[:2]
                samples.append(dict(axes=self.profile["axes"], centers=centers, motion=move))
        with self.assertRaises(ValueError):
            joint.fit_base(self.profile, samples[:-1])
        self.profile["response"] = joint.fit_base(self.profile, samples)
        np.testing.assert_allclose(self.profile["response"], np.eye(3), atol=1e-8)
        self.assertEqual(joint.plan(self.profile, self.profile["axes"], samples[-1]["centers"])[:2],
                         ("BASE", "ccw"))
        samples[0]["centers"] += [12, 0]
        with self.assertRaises(ValueError):
            joint.fit_base(self.profile, samples)
