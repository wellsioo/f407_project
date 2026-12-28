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
from settings import DEFAULT, load
from vision import Stability, Target


class RoadService:
    def __init__(self, cameras, config, template):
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

    def observe(self, path, args):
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
        if path == "/status":
            return "ROAD 1 cameras=%d" % self.cameras.healthy()
        if path == "/roads":
            return "\n".join("%d %d %d %d" % r for r in roads())
        if path == "/plan":
            zone = int(args["zone"])
            docks = [list(map(int, item.split(","))) for item in args["docks"].split(";")]
            closed = [int(n) for n in args.get("blocked", "").split(",") if n]
            code = args.get("code", "")
            start = (*docks[0], 0) if code else home(zone)
            return "\n".join(["START %d %d %d" % start] + plan(zone, closed, code, docks))
        if path in ("/hand.jpg", "/front.jpg"):
            p = self.frame(path == "/front.jpg")
            ok, data = cv2.imencode(".jpg", p.image, [cv2.IMWRITE_JPEG_QUALITY, 82])
            if not ok:
                raise ValueError("JPEG 编码失败")
            return data.tobytes()
        if path not in ("/qr", "/align", "/measure", "/pick"):
            raise ValueError("未知请求")
        if not self.lock.acquire(blocking=False):
            raise ValueError("观测中")
        try:
            return self.observe(path, args)
        finally:
            self.lock.release()


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        try:
            url = urlsplit(self.path)
            args = {k: v[0] for k, v in parse_qs(url.query, max_num_fields=40).items()}
            result = self.server.road.request(url.path, args)
            status = 200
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
            server.road = RoadService(cameras, config, args.template)
            server.serve_forever()
        finally:
            cameras.close()


if __name__ == "__main__":
    main()
