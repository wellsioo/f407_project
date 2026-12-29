"""无雷达比赛服务。只提供观测、规划与预览，不写电机或串口。"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
from time import monotonic, sleep
from urllib.parse import parse_qs, urlsplit

import cv2

from cameras import Cameras
from dock_align import correct, measure
from process_rings import ProcessVision
from protocol import valid_code
from road_plan import home, plan, roads
from road_tray import Tray
from settings import DEFAULT, load
from vision import Detection, Stability, Target


class RoadService:
    def __init__(self, cameras, config, template, tray_path=None):
        self.tray = Tray(tray_path)
        self.cameras = cameras
        self.vision = ProcessVision(config, template) if template.is_file() else cameras.vision
        self.config = config
        self.lock = Lock()

    def frame(self, front, after=0):
        camera = self.cameras.front if front else self.cameras.hand
        deadline = monotonic() + 1
        while monotonic() < deadline:
            p = camera.latest
            if p and p.captured > after and p.age() <= self.cameras.max_age:
                return p
            sleep(.012)
        raise ValueError("相机没有新帧")

    def track(self, args):
        """One fresh observation burst, with both robot axes at rest.

        Never carry stillness evidence across a chassis/arm movement. Report
        moving targets for following, but only grant STILL for one unique
        material throughout the observation. Coordinates are full-frame pixels.
        """
        color, confidence = int(args["color"]), int(args["confidence"])
        low, high = int(args["rmin"]), int(args["rmax"])
        video = self.config["video"]
        width, height = video.getint("width"), video.getint("height")
        if color not in range(1, 7) or not 0 < confidence <= 100 or not 0 < low <= high <= min(width, height)//2:
            raise ValueError("核对取料颜色、置信度和物料半径")
        target = Target("aim", "raw", 1, color, 1)
        guide = args.get("guide") == "1"
        guide_hit = None
        after = monotonic()
        first = None
        previous = None
        count = 0
        while True:
            p = self.frame(False, after)
            if p.number == previous or p.captured <= after or p.image.shape[:2] != (height, width):
                raise ValueError("夹爪相机帧时间或尺寸无效")
            previous = p.number
            after = p.captured
            if guide:
                hits = list(self.cameras.vision.track_candidates(p.image, target, low, high, confidence))
            else:
                hits = [(False, Detection(c, slot, round(x), round(y), round(radius), score))
                        for c, slot, x, y, radius, score in
                        self.cameras.vision.materials(p.image, target, low, high)
                        if c == color and score >= confidence]
            if p.age() > self.cameras.max_age:
                raise ValueError("取料画面过期")
            if len(hits) != 1:
                return "MISS" if not hits else "AMBIGUOUS"
            partial, hit = hits[0]
            if partial:
                # Require a matching second frame even for a coarse step.
                if first is None:
                    first, guide_hit = p.captured, hit
                    continue
                if (guide_hit is None or max(abs(hit.dx-guide_hit.dx), abs(hit.dy-guide_hit.dy))
                        > max(hit.radius, guide_hit.radius)):
                    return "MISS"
                return f"GUIDE {color} {hit.dx} {hit.dy} {hit.radius} {hit.confidence}"
            values = (hit.dx, hit.dy, hit.radius)
            if first is None:
                first = p.captured
                minima = maxima = values
            elif guide_hit is not None:
                return "MISS"
            minima = tuple(map(min, minima, values))
            maxima = tuple(map(max, maxima, values))
            count += 1
            moving = any(b-a > video.getint("still_px") for a, b in zip(minima, maxima))
            # Wait at least 150 ms even on high-FPS cameras. A moving target
            # can be reported as soon as motion is visible.
            if moving or (count >= video.getint("still_frames") and after-first >= .15):
                state = "MOVING" if moving else "STILL"
                return f"{state} {color} {hit.dx} {hit.dy} {hit.radius} {hit.confidence}"
            if after-first > 1:
                raise ValueError("取料相机帧率不足")

    def fixed(self, args):
        """Latch one colour at standstill before the descending claw obscures it."""
        x, y, tol, low, high, confidence, still_ms = (
            int(args[key]) for key in ("x", "y", "tol", "rmin", "rmax", "confidence", "still_ms"))
        video = self.config["video"]
        width, height = video.getint("width"), video.getint("height")
        if not (0 <= x < width and 0 <= y < height and 0 < tol <= max(width,height)
                and 0 < low <= high <= min(width,height)//2 and 0 < confidence <= 100
                and 0 <= still_ms <= 1000):
            raise ValueError("核对固定抓取窗口、半径、置信度和停稳时间")
        after = monotonic()
        first = previous = None
        count = 0
        while True:
            p = self.frame(False, after)
            if p.number == previous or p.captured <= after or p.image.shape[:2] != (height, width):
                raise ValueError("夹爪相机帧时间或尺寸无效")
            if previous is not None and (p.captured-after)*1000 > self.cameras.max_age:
                return "MOVING"
            previous, after = p.number, p.captured
            hits = list(self.cameras.vision.fixed_materials(p.image, x, y, tol, low, high, confidence))
            if p.age() > self.cameras.max_age:
                raise ValueError("取料画面过期")
            if len(hits) != 1:
                return "AMBIGUOUS" if hits else "MISS"
            hit = hits[0]
            values = (hit.dx, hit.dy, hit.radius)
            if first is None:
                first, color = after, hit.color
                minima = maxima = values
            minima = tuple(map(min, minima, values))
            maxima = tuple(map(max, maxima, values))
            if color != hit.color or any(b-a > video.getint("still_px") for a,b in zip(minima,maxima)):
                return "MOVING"
            count += 1
            if count >= video.getint("still_frames") and (after-first)*1000 >= still_ms:
                return f"STOPPED {color} {hit.dx} {hit.dy} {hit.radius} {hit.confidence}"
            if after-first > 1.5:
                raise ValueError("夹爪相机帧率不足")

    def observe(self, path, args):
        if path == "/fixed":
            return self.fixed(args)
        if path == "/track":
            return self.track(args)
        after = monotonic()
        if path == "/qr":
            while monotonic() - after < 5:
                p = self.frame(True, after)
                code = self.cameras.qr.detectAndDecode(p.image)[0]
                if valid_code(code) and p.age() <= self.cameras.max_age:
                    return code
                after_frame = p.captured
                while self.cameras.front.latest is p and monotonic() - after_frame < .25:
                    sleep(.01)
            raise ValueError("没有识别到有效四段码")
        if path == "/pick":
            color = int(args["color"])
            if color not in range(1, 7):
                raise ValueError("颜色编号无效")
            target = Target("aim", "raw", 1, color, 1)
            stability = Stability(self.config["video"])
            last = after
            while monotonic() - after < 12:
                p = self.frame(False, last)
                last = p.captured
                hit = self.cameras.vision.find(p.image, target)
                if hit and (hit.color != color or hit.confidence < int(args["confidence"]) or
                            max(abs(hit.dx), abs(hit.dy)) > int(args["tol"]) or
                            p.age() > self.cameras.max_age):
                    hit = None
                if stability.update(target, p.number, hit):
                    return "READY " + str(color)
            raise ValueError("目标色未稳定到达标定抓取窗口")
        p = self.frame(False, after)
        if path == "/measure":
            return "RINGS %.2f %.2f %.3f" % measure(self.vision, p.image)
        return correct(self.vision, p.image, float(args["angle"]), args)

    def request(self, path, args):
        if path == "/tray" and not args:
            return self.tray.request()
        if path == "/status":
            return "ROAD 1 cameras=%d" % self.cameras.healthy()
        if path == "/roads":
            return "\n".join("%d %d %d %d" % r for r in roads())
        if path in ("/plan", "/to-raw"):
            zone = int(args["zone"])
            docks = [list(map(int, item.split(","))) for item in args["docks"].split(";")]
            closed = [int(n) for n in args.get("blocked", "").split(",") if n]
            code = args.get("code", "")
            keys = ("body_mm", "margin_mm", "yaw_limit")
            geometry = {k: int(args[k]) for k in keys if k in args}
            if geometry and len(geometry) != len(keys):
                raise ValueError("请同时提供车体尺寸、避障余量和航向偏差")
            steps = plan(zone, closed, code, docks, to_raw=path == "/to-raw",
                         approach=args.get("approach") == "1", **geometry)
            start = (*docks[0], 0) if code else home(zone)
            return "\n".join(["START %d %d %d" % start] + steps)
        if path in ("/hand.jpg", "/front.jpg"):
            p = self.frame(path == "/front.jpg")
            ok, data = cv2.imencode(".jpg", p.image, [cv2.IMWRITE_JPEG_QUALITY, 82])
            if not ok:
                raise ValueError("JPEG 编码失败")
            return data.tobytes()
        if path not in ("/qr", "/align", "/measure", "/pick", "/track", "/fixed"):
            raise ValueError("未知请求")
        if not self.lock.acquire(blocking=False):
            raise ValueError("观测中")
        try:
            return self.observe(path, args)
        finally:
            self.lock.release()


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        self.handle_request(False)

    def do_POST(self):
        self.handle_request(True)

    def handle_request(self, write):
        try:
            url = urlsplit(self.path)
            args = {k: v[0] for k, v in parse_qs(url.query, max_num_fields=40).items()}
            if write:
                if url.path != "/tray":
                    raise ValueError("只允许更新车槽记录")
                result = self.server.road.tray.request(args)
            else:
                result = self.server.road.request(url.path, args)
            status = 200
        except OSError as e:
            result, status = "保存车槽记录失败 "+str(e), 500
        except (KeyError, IndexError, TypeError, ValueError, cv2.error, RuntimeError) as e:
            result, status = str(e), 422
        jpeg = isinstance(result, bytes)
        data = result if jpeg else result.encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "image/jpeg" if jpeg else "text/plain; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--config", type=Path, default=DEFAULT)
    parser.add_argument("--template", type=Path, default=Path(__file__).resolve().parents[1] /
                        "Calibration/process2-20261227/process-rings.npz")
    args = parser.parse_args()
    config = load(args.config)
    with ThreadingHTTPServer((args.bind, args.port), Handler) as server:
        cameras = Cameras(config)
        try:
            server.road = RoadService(cameras, config, args.template,
                                      Path.home()/".local/state/gongxun-road/tray.txt")
            server.serve_forever()
        finally:
            cameras.close()


if __name__ == "__main__":
    main()
