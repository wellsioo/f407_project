"""两路采集各用一个线程，只保留最新完整帧。USB 摄像头或系统暴露的 V4L2 设备。"""
from dataclasses import dataclass
from threading import Event, Thread
from time import monotonic

import cv2

from protocol import valid_code
from vision import Stability, Target, Vision


@dataclass(frozen=True)
class Picture:
    number: int
    captured: float
    image: object

    def age(self):
        return max(0, int(1000 * (monotonic() - self.captured)))


class Camera:
    def __init__(self, video, key):
        self.video = video
        self.device = video[key]
        self.latest = None
        self.closed = Event()
        self.thread = Thread(target=self.capture, name=key, daemon=True)
        self.thread.start()

    def capture(self):
        source = int(self.device) if self.device.isdecimal() else self.device
        width, height = self.video.getint("width"), self.video.getint("height")
        fps = self.video.getint("fps")
        number = 0
        while not self.closed.is_set():
            capture = cv2.VideoCapture(source)
            try:
                capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
                capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
                capture.set(cv2.CAP_PROP_FPS, fps)
                capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                failures = 0
                while not self.closed.is_set():
                    ok, frame = capture.read()
                    if not ok or frame is None or frame.shape[:2] != (height, width):
                        failures += 1
                        if failures >= 5:
                            print("相机连续读帧失败，尝试重连", self.device, flush=True)
                            break
                        self.closed.wait(0.02)
                        continue
                    failures = 0
                    number = (number + 1) & 0xFFFFFFFF
                    self.latest = Picture(number, monotonic(), frame)
            finally:
                self.latest = None
                capture.release()
            if not self.closed.is_set():
                self.closed.wait(0.2)

    def close(self):
        self.closed.set()
        self.thread.join(timeout=1)


class Cameras:
    def __init__(self, config):
        self.qr = cv2.QRCodeDetector()
        video = config["video"]
        self.recalibrate(config)
        self.front = Camera(video, "front")
        self.hand = Camera(video, "hand")

    def recalibrate(self, config):
        """单一调用线程更新识别参数，采集线程仍使用原来的设备参数。"""
        self.vision = Vision(config)
        self.max_age = config["video"].getint("max_age_ms")
        self.stability = Stability(config["video"])

    def healthy(self):
        for camera in (self.front, self.hand):
            picture = camera.latest
            if picture is None or picture.age() > self.max_age:
                return False
        return True

    def process(self, request, after):
        """只用请求发出后收到的帧，避免刚移动时读到上一个姿态的旧画面。"""
        camera = self.front if request.command == "QR" else self.hand
        sample = camera.latest
        if not sample or sample.age() > self.max_age:
            return "ERR camera"
        if sample.captured < after:
            return None
        if request.command == "QR":
            code, _, _ = self.qr.detectAndDecode(sample.image)
            if valid_code(code) and sample.age() <= self.max_age:
                return "QR " + code
            return None

        target = Target.parse(request.arguments)
        result = self.vision.find(sample.image, target)
        age = sample.age()
        if age > self.max_age:
            result = None
        stable = self.stability.update(target, sample.number, result)
        header = f"OBS {sample.number} {min(age, 60000)}"
        if result is None:
            return header + " 0 0 0 0 0 0"
        return (f"{header} {result.confidence} {result.color} {result.slot} "
                f"{result.dx} {result.dy} {int(stable)}")

    def close(self):
        self.front.close()
        self.hand.close()
