"""Windows 夹爪相机短时采样。复用派端识别器，只记录图像与像素偏差。"""
import argparse
import json
from pathlib import Path
from statistics import median
import subprocess
from tempfile import mkdtemp

import cv2
import numpy as np

from settings import DEFAULT, load
from process_rings import local_vision
from vision import Stability, Target


def capture(device, count, video):
    # 按 DirectShow 设备名选择，不枚举打开电脑内置相机。预热后取连续原帧。
    w, h = video.getint("width"), video.getint("height")
    if count * w * h * 3 > 96 * 1024**2:
        raise ValueError("采样超过 96 MiB，请减少帧数")
    cmd = ["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error",
           "-f", "dshow", "-video_size", f"{w}x{h}", "-i", "video=" + device,
           "-an", "-vf", "trim=start_frame=30,setpts=N", "-vsync", "0",
           "-frames:v", str(count), "-pix_fmt", "bgr24", "-f", "rawvideo", "pipe:1"]
    data = subprocess.run(cmd, stdout=subprocess.PIPE, check=True, timeout=25).stdout
    if len(data) != count * h * w * 3:
        raise ValueError("采样不完整，未生成观测")
    return np.frombuffer(data, np.uint8).reshape(count, h, w, 3)


def inspect_frames(frames, config, slot, confidence, detector=None):
    vision = detector if detector is not None else local_vision(config)
    target = Target("aim", "process", slot, 0, 1)
    window = Stability(config["video"])
    cx, cy = vision.planes["ring"][:2]
    rows = []
    previous = None
    for i, frame in enumerate(frames):
        duplicate = previous is not None and np.array_equal(frame, previous)
        previous = frame
        found = vision.find(frame, target)
        valid = not duplicate and found is not None and found.confidence >= confidence
        stable = window.update(target, i, found if valid else None)
        rows.append(dict(frame=i, duplicate=duplicate,
                         detected=vars(found) if found else None, stable=stable))
    report = dict(slot=slot, reference_px=[cx, cy], frames=len(rows),
                  candidates=sum(r["detected"] is not None for r in rows),
                  duplicates=sum(r["duplicate"] for r in rows),
                  stable_windows=sum(r["stable"] for r in rows),
                  min_confidence=confidence, offset_px=None)
    # 只能报告结尾仍有效的窗口，目标消失后不得复用之前的结果。
    if rows and rows[-1]["stable"]:
        report["offset_px"] = [median(getattr(item, k) for item in window.frames)
                               for k in ("dx", "dy")]
    return report, rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="USB Camera", help="DirectShow 视频设备名称")
    parser.add_argument("--config", type=Path, default=DEFAULT)
    parser.add_argument("--slot", type=int, choices=(1, 2, 3), required=True, help="加工环号")
    parser.add_argument("--count", type=int, default=20)
    parser.add_argument("--confidence", type=int, default=80)
    args = parser.parse_args()
    try:
        config = load(args.config)
        if not config["video"].getint("still_frames") <= args.count <= 90:
            parser.error("采样帧数需覆盖静止窗口且不超过 90")
        if not 30 <= args.confidence <= 100:
            parser.error("置信度应在 30 到 100 之间")
        frames = capture(args.device, args.count, config["video"])
        report, rows = inspect_frames(frames, config, args.slot, args.confidence)
        folder = Path(mkdtemp(prefix="gongxun-ring-"))
        for i, image in enumerate(frames):
            ok, data = cv2.imencode(".png", image)
            if not ok:
                raise ValueError("保存原图失败")
            (folder / f"{i:03}.png").write_bytes(data.tobytes())
        (folder / "results.json").write_text(json.dumps(
            dict(summary=report, device=args.device, samples=rows,
                 planes=dict(config["planes"]), video=dict(config["video"])),
            ensure_ascii=False, indent=2), encoding="utf-8")
        print(folder)
        print(json.dumps(report))
        print("仅采样，未控制机械臂。" if report["offset_px"] is not None
              else "未稳定识别指定空环，无可用偏移。")
    except (OSError, ValueError, subprocess.SubprocessError, cv2.error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
