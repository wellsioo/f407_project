"""Run the real HTTP handler on loopback with no cameras, motors or serial ports."""
import threading
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import Request, urlopen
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

    def test_tray_reverse_order_recovery_and_processing(self):
        from tempfile import TemporaryDirectory
        from road_tray import Tray

        def write(op, before, slot=0, color=0):
            url = "http://127.0.0.1:%d/tray?" % self.server.server_port
            url += urlencode(dict(op=op, before=before, slot=slot, color=color))
            with urlopen(Request(url, data=b""), timeout=3) as result:
                return result.read().decode()

        with TemporaryDirectory() as d:
            path = Path(d)/"tray.txt"
            self.road.tray = Tray(path)
            self.assertEqual(self.get("tray"), "TRAY 000")
            with self.assertRaises(HTTPError):
                write("load","000",1,5)
            self.assertEqual(write("load","000",3,4),"TRAY 004")
            self.road.tray = Tray(path)
            for args in (("load","000",2,1),("load","004",1,5),("load","004",2,4),
                         ("place","004",3,1),("take","004",3,5),("load","004",2,7)):
                with self.assertRaises(HTTPError):
                    write(*args)
            self.assertEqual(write("load","004",2,1),"TRAY 014")
            self.assertEqual(write("load","014",1,5),"TRAY 514")
            self.assertEqual(write("place","514",2,1),"TRAY 504")
            self.assertEqual(write("take","504",2,1),"TRAY 514")
            with self.assertRaises(HTTPError):
                self.get("tray",op="clear",before="514")
            self.assertEqual(self.get("tray"),"TRAY 514")
            self.assertEqual(write("clear","514"),"TRAY 000")
            self.assertEqual(Tray(path).request(),"TRAY 000")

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

    def test_tracking_materials(self):
        import cv2
        from time import monotonic
        from vision import Vision
        self.road.cameras.vision = Vision(self.road.config)
        colors = {5:(0, 0, 0), 4:(0, 220, 0), 1:(0, 0, 220)}
        def sample(i, x=105, extra=False, age=0, number=None):
            image = np.full((480, 640, 3), 200, dtype=np.uint8)
            for color, cx in zip(colors, (x, 315, 518)):
                cv2.circle(image, (cx, 217), 35, colors[color], -1)
            if extra:
                cv2.circle(image, (195, 340), 35, colors[5], -1)
            return SimpleNamespace(number=i if number is None else number, captured=monotonic()+1+i*.09,
                                   age=lambda:age, image=image)
        def track(frames, color=5):
            with patch.object(self.road,"frame",side_effect=frames):
                return self.get("track",color=color,rmin=28,rmax=45,confidence=80)
        for color,x in zip(colors, (105,315,518)):
            self.assertTrue(track([sample(i) for i in range(3)],color).startswith(f"STILL {color} {x} 217 35 "))
        self.assertTrue(track([sample(0),sample(1,120)]).startswith("MOVING 5 120 217"))
        self.assertEqual(track([sample(0,extra=True)]),"AMBIGUOUS")
        self.assertEqual(track([sample(0)],3),"MISS")
        with self.assertRaises(HTTPError):
            track([sample(0,age=500)])
        with self.assertRaises(HTTPError):
            track([sample(0),sample(1,number=0)])

    def test_partial_colour_is_guidance_only(self):
        import cv2
        from time import monotonic
        from vision import Vision
        self.road.cameras.vision = Vision(self.road.config)
        image = np.full((480, 640, 3), 215, dtype=np.uint8)
        # Bright turntable, dark corner, three cropped cylinders.
        cv2.fillConvexPoly(image, np.int32([[575,479],[639,479],[639,438]]), (0,0,0))
        cv2.line(image, (95,135), (-20,70), (0,175,0), 112)
        cv2.line(image, (514,86), (630,-25), (15,15,15), 108)
        cv2.circle(image, (350,452), 56, (0,0,170), -1)

        def track(color, *frames, guide=1):
            burst = [SimpleNamespace(image=im, number=i, captured=monotonic()+1+i*.1, age=lambda:0)
                     for i, im in enumerate(frames)]
            with patch.object(self.road, "frame", side_effect=burst):
                return self.get("track",color=color,rmin=28,rmax=45,confidence=80,guide=guide)
        for color in (1,4,5):
            self.assertTrue(track(color, image, image).startswith(f"GUIDE {color} "))
            self.assertEqual(track(color, image, guide=0), "MISS")
        self.assertEqual(track(3, image), "MISS")
        full = np.full_like(image, 215)
        cv2.circle(full, (320,240), 35, (0,0,170), -1)
        self.assertTrue(track(1,full,full,full).startswith("STILL 1 320 240 35 "))
        self.assertEqual(track(1,image,full), "MISS")
        self.assertEqual(track(1,full,image), "MISS")
        self.assertEqual(track(1,image,cv2.flip(image,0)), "MISS")
        cv2.circle(full, (10,180), 35, (0,0,170), -1)
        self.assertEqual(track(1,full), "AMBIGUOUS")
        # On the way in the cylinder can fit on screen before it looks round.
        tilted = np.full_like(image, 215)
        cv2.line(tilted, (100,100), (163,132), (0,175,0), 70)
        self.assertTrue(track(4,tilted,tilted).startswith("GUIDE 4 "))
        hardware = np.full_like(image, 215)
        cv2.rectangle(hardware, (0,160), (70,220), (0,0,0), -1)
        cv2.rectangle(hardware, (24,160), (46,190), (215,215,215), -1)
        self.assertEqual(track(5,hardware), "MISS")

    def test_fixed_window_accepts_any_stopped_colour_only(self):
        import cv2
        from time import monotonic
        from vision import Vision
        self.road.cameras.vision = Vision(self.road.config)
        args = dict(x=320,y=275,tol=10,rmin=45,rmax=85,confidence=80,still_ms=100)
        palette = {1:(0,0,210),2:(0,230,230),3:(240,0,0),4:(0,180,0),5:(15,15,15),6:(215,205,0)}

        def sample(i, color=5, x=319, age=0, gap=.055, r=65, number=None, thickness=-1):
            im = np.full((480,640,3),210,np.uint8)
            if color:
                cv2.circle(im, (x,279), r, palette[color], thickness)
            # A different colour elsewhere on the table must not take priority.
            cv2.circle(im, (90,90),60,palette[1],-1)
            return SimpleNamespace(image=im,number=i if number is None else number,
                                   captured=monotonic()+1+gap*i,age=lambda:age)

        def fixed(*frames, **changes):
            with patch.object(self.road, "frame", side_effect=frames):
                return self.get("fixed",**dict(args,**changes))
        for c in palette:
            self.assertEqual(fixed(*[sample(i,c) for i in range(3)]), f"STOPPED {c} 319 279 65 100")
        # Three fresh frames at 30 Hz span about 67 ms. Even with a long
        # first interval, a moving third frame must veto pickup.
        self.assertEqual(fixed(*[sample(i,4,gap=1/30) for i in range(3)],still_ms=60),
                         "STOPPED 4 319 279 65 100")
        self.assertEqual(fixed(sample(0),sample(1,gap=.070),sample(2,x=325,gap=.070),
                               still_ms=60), "MOVING")
        self.assertEqual(fixed(sample(0),sample(1,gap=.020),sample(2,gap=.020),
                               sample(3,x=325,gap=.020),still_ms=60), "MOVING")
        self.assertEqual(fixed(sample(0),sample(1,x=325)), "MOVING")
        for color,x in ((4,288),(1,288),(5,282),(4,260),(1,380)):
            self.assertEqual(fixed(sample(0,color,x)), "MISS")
            self.assertTrue(fixed(*[sample(i,color,x,r=76) for i in range(3)],tol=60).startswith(f"STOPPED {color} "))
        self.assertEqual(fixed(sample(0,x=259),tol=60), "MISS")
        self.assertEqual(fixed(sample(0,x=282),sample(1,x=288),tol=60), "MOVING")
        self.assertEqual(fixed(sample(0),sample(1,color=4)), "MOVING")
        self.assertEqual(fixed(sample(0),sample(1,gap=.25)), "MOVING")
        self.assertEqual(fixed(sample(0),sample(1,color=0)), "MISS")
        for bad in (sample(0,x=350),sample(0,r=32),sample(0,thickness=8),sample(0,x=5)):
            self.assertEqual(fixed(bad), "MISS")
        pair=sample(0,x=245)
        cv2.circle(pair.image,(395,279),65,palette[4],-1)
        self.assertEqual(fixed(pair,tol=100), "AMBIGUOUS")
        for frames in ([sample(0,age=200)], [sample(0),sample(1,number=0)]):
            with self.assertRaises(HTTPError):
                fixed(*frames)
        for changes in (dict(x=-1),dict(rmax=35),dict(still_ms=-1)):
            with self.assertRaises(HTTPError):
                fixed(**changes)

    def test_home_to_turntable_no_camera_or_pick(self):
        self.assertEqual(self.get("to-raw",**self.args).splitlines(),[
            "START 2250 2250 0","MOVE 2125 2250 0","MOVE 2125 2100 0","MOVE 1200 2100 0"])
        self.assertTrue(self.get("to-raw",**dict(self.args,zone=2,blocked="12")).startswith("START 2250 150 0"))
        with self.assertRaises(HTTPError):
            self.get("to-raw",**dict(self.args,blocked="2,9"))
        with self.assertRaises(HTTPError):
            self.get("to-raw",code="156+123+516+231",**self.args)
        self.road.cameras.qr.detectAndDecode.assert_not_called()

    def test_turntable_profile_over_http(self):
        args = dict(self.args, blocked="", docks="2125,1200;1200,2150;1200,350;350,1200")
        cfg = dict(body_mm=280, margin_mm=15, yaw_limit=3)
        self.assertTrue(self.get("to-raw", **args, **cfg).endswith("MOVE 1200 2150 0"))
        route = self.get("plan", code="156+123+516+231", **args, **cfg)
        self.assertEqual(route.count("MOVE 1200 2150 0"), 2)
        for invalid in ({}, {"body_mm": 280}, dict(cfg, margin_mm=-1),
                        dict(cfg, yaw_limit=0), dict(cfg, body_mm=159)):
            with self.assertRaises(HTTPError) as err:
                self.get("to-raw", **args, **invalid)
            self.assertEqual(err.exception.code, 422)
        with self.assertRaises(HTTPError) as err:
            self.get("to-raw", **dict(args, docks=args["docks"].replace("2150", "2200")), **cfg)
        self.assertIn("Y≤2150", err.exception.read().decode())
        near = dict(args, docks=args["docks"].replace("2150", "2200"), approach=1)
        self.assertTrue(self.get("to-raw", **near, **cfg).endswith("MOVE 1200 2100 0\nMOVE 1200 2200 0"))
        with self.assertRaises(HTTPError):
            self.get("plan", code="156+123+516+231", **near, **cfg)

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
