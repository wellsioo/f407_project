"""记录夹爪画面与 STM32 观测回包，用于复盘取料窗口。"""
from datetime import datetime, timezone
from io import BytesIO
import json
from threading import Event, Lock, Thread
from time import monotonic
from zipfile import ZIP_STORED, ZipFile


class Recording:
    DURATION = 120
    MAX_FRAMES = 240
    MAX_OBS = 1800
    MAX_JPEG_BYTES = 12 * 1024 * 1024

    def __init__(self, picture):
        self.picture = picture
        self.lock = Lock()
        self.changed = Event()
        self.closed = Event()
        self.token = 0
        self.state = "off"
        self.reason = "-"
        self.thread = Thread(target=self.collect, name="field-recording", daemon=True)
        self.thread.start()

    def start(self):
        with self.lock:
            if self.state == "active":
                return False
            self.token += 1
            self.state = "active"
            self.reason = "-"
            self.origin = monotonic()
            self.begin_utc = datetime.now(timezone.utc).isoformat()
            self.frames, self.observations = [], []
            self.bytes = 0
            self.last_frame = None
            self.changed.set()
            return True

    def finish(self, reason):
        """调用者持有 lock。"""
        if self.state == "active":
            self.end_ms = self.elapsed(monotonic())
            self.state, self.reason = "ready", reason

    def stop(self):
        with self.lock:
            self.finish("manual")
            return self.state == "ready"

    def elapsed(self, instant):
        return round((instant - self.origin) * 1000)

    def status(self):
        with self.lock:
            return dict(recording=self.state, recording_end=self.reason,
                        jpeg_count=len(self.frames) if self.state != "off" else 0,
                        obs_count=len(self.observations) if self.state != "off" else 0)

    def observe(self, now, ticket, request, payload):
        with self.lock:
            if self.state != "active":
                return
            self.observations.append(dict(ms=self.elapsed(now), ticket=ticket, request=request, payload=payload))
            if len(self.observations) == self.MAX_OBS:
                self.finish("obs_limit")

    def collect(self):
        while not self.closed.is_set():
            self.changed.wait()
            self.changed.clear()
            while not self.closed.is_set():
                with self.lock:
                    if self.state != "active":
                        break
                    if monotonic() - self.origin >= self.DURATION:
                        self.finish("time_limit")
                        break
                    token = self.token
                try:
                    payload, headers = self.picture("hand")
                    age = int(headers["X-Age-Ms"])
                    capture_time = monotonic() - age / 1000
                    frame = int(headers["X-Frame"])
                    with self.lock:
                        if self.state == "active" and self.token == token:
                            self.add_frame(frame, capture_time, payload, headers)
                except (OSError, RuntimeError):
                    # 没有相机画面时仍保留观测和错误回包。
                    pass
                self.closed.wait(0.5)

    def add_frame(self, frame, capture_time, payload, headers):
        if frame == self.last_frame or capture_time < self.origin:
            return
        if self.bytes + len(payload) > self.MAX_JPEG_BYTES:
            self.finish("jpeg_limit")
            return
        self.last_frame = frame
        filename = f"hand/{len(self.frames):04d}.jpg"
        meta = dict(file=filename, frame=frame, ms=self.elapsed(capture_time),
                    width=int(headers["X-Width"]), height=int(headers["X-Height"]))
        self.frames.append((meta, payload))
        self.bytes += len(payload)
        if len(self.frames) == self.MAX_FRAMES:
            self.finish("frame_limit")

    def archive(self):
        with self.lock:
            if self.state != "ready":
                return None
            frames = tuple(self.frames)
            observations = tuple(self.observations)
            metadata = dict(started_utc=self.begin_utc, duration_ms=self.end_ms, reason=self.reason)
        output = BytesIO()
        with ZipFile(output, "w", compression=ZIP_STORED) as bundle:
            bundle.writestr("recording.json", json.dumps(metadata, ensure_ascii=False))
            bundle.writestr("obs.jsonl", json_lines(observations))
            bundle.writestr("frames.jsonl", json_lines(meta for meta, _ in frames))
            for meta, payload in frames:
                bundle.writestr(meta["file"], payload)
        return output.getvalue()

    def close(self):
        self.closed.set()
        self.changed.set()
        self.thread.join()


def json_lines(records):
    return "".join(json.dumps(record, ensure_ascii=False) + "\n" for record in records)
