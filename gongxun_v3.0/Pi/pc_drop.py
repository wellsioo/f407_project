"""电脑夹爪相机。只通过标准输入输出服务一个粗加工会话，串口由上位机独占。"""
import argparse
import base64
import sys
from queue import Empty, Queue
from threading import Thread
from time import time

import cv2
import numpy as np

from protocol import parse
from settings import DEFAULT, load
from process_rings import local_vision
from vision import Stability, Target


def read_requests(inbox):
    for line in sys.stdin.buffer:
        request = parse(line)
        if request and request.command == "WATCH":
            inbox.put((time(), request))
    inbox.put(None)


def allowed(request, ring, color):
    return request.command == "WATCH" and request.arguments in (
        ("aim", "process", str(ring), "0", "1"),
        ("verify", "process", str(ring), str(color), "1"))


def serve(config, frames, ring, color, preview):
    video = config["video"]
    if not preview and not video.getboolean("verified"):
        raise ValueError("calibration")
    vision = local_vision(config)
    stable = Stability(video)
    inbox = Queue(maxsize=4)
    if not preview:
        Thread(target=read_requests, args=(inbox,), daemon=True).start()
    current = answer = previous = None
    max_age = video.getint("max_age_ms")
    target = Target("aim", "process", ring, 0, 1)
    last_capture = last_notice = last_sample = 0
    for number, frame in enumerate(frames, 1):
        if number < 30:
            continue
        if frame.time is None or frame.time <= last_capture:
            raise ValueError("timestamp")
        last_capture = frame.time
        image = frame.to_ndarray(format="bgr24")
        if image.shape[:2] != (video.getint("height"), video.getint("width")):
            raise ValueError("resolution")
        if not 0 <= time()-frame.time <= max_age/1000:
            raise ValueError("stale")
        if number == 30 and not preview:
            print("READY", flush=True)
            last_notice = frame.time
        if not preview:
            if frame.time - last_notice >= 0.2:
                print("LIVE", flush=True)
                last_notice = frame.time
            try:
                item = inbox.get_nowait()
            except Empty:
                item = ()
            if item is None:
                return
            if item:
                received, req = item
                if not allowed(req, ring, color):
                    raise ValueError("target")
                if req != current:
                    current, after, answer = req, received, None
                    target = Target.parse(req.arguments)
                elif answer:
                    print(answer, flush=True)
            if not current or answer or frame.time < after:
                continue
        if frame.time - last_sample > 0.35:
            stable = Stability(video)
        last_sample = frame.time
        found = None if np.array_equal(previous, image) else vision.find(image, target)
        previous = image
        good = stable.update(target, number, found)
        age = int(1000 * (time()-frame.time))
        if not 0 <= age <= max_age:
            raise ValueError("stale")
        if preview:
            if number < 30 + video.getint("still_frames"):
                continue
            summary = f"{found.dx} {found.dy} {found.confidence}" if good else "NA"
            _, jpg = cv2.imencode(".jpg", image)
            print("LOOK", summary, base64.b64encode(jpg).decode("ascii"), flush=True)
            return
        fields = (f"{found.confidence} {found.color} {found.slot} {found.dx} {found.dy} {int(good)}"
                  if found else "0 0 0 0 0 0")
        answer = current.answer(f"OBS {number} {age} {fields}").decode("ascii").strip()
        print(answer, flush=True)
    raise ValueError("camera")


def main():
    import av
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("--look", action="store_true")
    args.add_argument("--ring", required=True, type=int, choices=(1, 2, 3))
    args.add_argument("--color", type=int, required=True, choices=range(1, 7))
    args.add_argument("--config", default=DEFAULT)
    args.add_argument("--device", default="USB Camera")
    opts = args.parse_args()
    config = load(opts.config)
    video = config["video"]
    if not opts.look and not video.getboolean("verified"):
        print("FAIL calibration", flush=True)
        return 2
    options = {"video_size": video["width"]+"x"+video["height"],
               "use_wallclock_as_timestamps": "1"}
    with av.open("video="+opts.device, format="dshow", options=options) as camera:
        serve(config, camera.decode(video=0), opts.ring, opts.color, opts.look)
    return 0


if __name__ == "__main__":
    sys.exit(main())
