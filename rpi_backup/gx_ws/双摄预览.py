#!/usr/bin/env python3
"""临时双摄预览。单独启动，退出时释放相机，供比赛视觉重新使用。"""
import argparse
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2


PAGE = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<title>工创车双摄预览</title>
<style>
body{font:16px system-ui;margin:24px;color:#14252f;background:#eef3f5}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,420px),1fr));gap:16px}
section{padding:16px;background:white;border-radius:12px}
img{width:100%;display:block;aspect-ratio:4/3;object-fit:contain;background:#182731}
h1{margin:0 0 12px;font-size:24px} h2{margin:0 0 10px;font-size:18px}
p{min-height:1.2em}
</style>
<h1>工创车双摄预览</h1>
<main>
<section><h2>前摄 · 扫码</h2><img src="/front.mjpg" alt="前摄画面"><p id="front">正在等待相机</p></section>
<section><h2>夹爪上方相机 · 对准</h2><img src="/tool.mjpg" alt="夹爪相机画面"><p id="tool">正在等待相机</p></section>
</main>
<script>
async function update(){
 try{
   const response=await fetch('/health',{cache:'no-store'});
   const status=await response.json();
   for(const key of ['front','tool']){
     const s=status[key];
     document.getElementById(key).textContent=s.error ||
       ('服务端生成 '+s.fps+' fps · 最近一帧 '+s.age_ms+' ms 前');
   }
 } catch(_){
   for(const key of ['front','tool']) document.getElementById(key).textContent='预览服务已断开';
 }
 setTimeout(update,1000);
}
update();
</script></html>"""


class Camera:
    """单个生产者读取和压缩，每个浏览器只取最新一帧。"""

    def __init__(self, device, width, height, fps):
        self.device = device
        self.fps = fps
        self.size = (width, height)
        self.condition = threading.Condition()
        self.stop = False
        self.error = "等待相机首帧"
        self.jpeg = b""
        self.sequence = 0
        self.latest = 0.0
        self.stamps = []
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        try:
            if not cap.isOpened():
                with self.condition:
                    self.error = "打不开相机，检查权限、设备路径和视觉进程占用"
                    self.condition.notify_all()
                return
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
            cap.set(cv2.CAP_PROP_FPS, self.fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            next_frame = 0.0
            while not self.stop:
                ok, frame = cap.read()
                stamp = time.monotonic()
                if not ok:
                    with self.condition:
                        self.error = "相机断流，请核对线缆后重启预览"
                        self.condition.notify_all()
                    return
                if stamp < next_frame:
                    continue
                # 留少量定时抖动余量，避免 15 Hz 相机被 15 Hz 的软件门限隔帧。
                next_frame = stamp + 0.90 / self.fps
                if frame.shape[1::-1] != self.size:
                    frame = cv2.resize(frame, self.size, interpolation=cv2.INTER_AREA)
                ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 72])
                if not ok:
                    continue
                with self.condition:
                    self.jpeg = encoded.tobytes()
                    self.sequence += 1
                    self.latest = stamp
                    self.stamps.append(stamp)
                    self.stamps = [t for t in self.stamps if stamp - t < 3]
                    self.error = ""
                    self.condition.notify_all()
        finally:
            cap.release()

    def status(self):
        with self.condition:
            now = time.monotonic()
            recent = [t for t in self.stamps if now - t < 3]
            rate = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 else 0
            age = int((now - self.latest) * 1000) if self.latest else None
            error = self.error or ("超过两秒未收到画面" if age is None or age >= 2000 else "")
            return {"fps": round(rate, 1), "age_ms": age, "error": error}


class Preview(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def respond(self, mime, data):
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/":
            self.respond("text/html; charset=utf-8", PAGE.encode())
        elif self.path == "/health":
            report = {name: camera.status() for name, camera in self.server.cameras.items()}
            self.respond("application/json; charset=utf-8", json.dumps(report, ensure_ascii=False).encode())
        elif self.path in ("/front.mjpg", "/tool.mjpg"):
            self.stream(self.server.cameras[self.path[1:-5]])
        else:
            self.send_error(404)

    def stream(self, camera):
        self.connection.settimeout(3)
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        last = 0
        try:
            while not camera.stop:
                with camera.condition:
                    camera.condition.wait_for(lambda: camera.sequence != last or camera.stop, timeout=1)
                    if camera.sequence == last:
                        if camera.error and not camera.thread.is_alive():
                            break
                        continue
                    last, jpeg = camera.sequence, camera.jpeg
                part = ("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg)).encode()
                self.wfile.write(part + jpeg + b"\r\n")
        except OSError:
            pass

    def log_message(self, *_):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--front", required=True, help="前摄 /dev/videoX 或 /dev/v4l/by-id/ 路径")
    parser.add_argument("--tool", required=True, help="夹爪相机路径")
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--port", type=int, default=8790)
    args = parser.parse_args()
    if not 1 <= args.fps <= 30 or not 1024 <= args.port <= 65535:
        parser.error("fps 范围为 1–30，端口范围为 1024–65535")
    if os.path.realpath(args.front) == os.path.realpath(args.tool):
        parser.error("两路必须使用不同相机")
    with ThreadingHTTPServer(("127.0.0.1", args.port), Preview) as server:
        server.cameras = {name: Camera(getattr(args, name), 640, 480, args.fps) for name in ("front", "tool")}
        for camera in server.cameras.values():
            camera.thread.start()
        print("预览已启动 http://127.0.0.1:%d/ ，Ctrl+C 结束" % args.port, flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            for camera in server.cameras.values():
                with camera.condition:
                    camera.stop = True
                    camera.condition.notify_all()


if __name__ == "__main__":
    main()
