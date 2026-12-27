"""加工环 2 的三环对照与分步纠偏。相机进程不持有串口。"""
from pathlib import Path
import argparse
import hashlib
import json

import cv2
import numpy as np

from process_rings import ProcessVision, local_file, fit_correction

PACK = Path(__file__).resolve().parents[1] / "Calibration" / "process2-20261227"


def array(value, shape):
    a = np.asarray(value, dtype=float)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError("geometry")
    return a


def compare(ref, now):
    """与上位机 RingAlignment 一致，返回质心平移、顺时针角、比例和均方根残差。"""
    a, b = (array(x, (3, 2)) for x in (ref, now))
    for p in (a, b):
        if np.any(np.diff(p[:, 0]) < 20):
            raise ValueError("geometry")
    ca, cb = a.mean(0), b.mean(0)
    u, v = a-ca, b-cb
    length = (u*u).sum()
    c = (u*v).sum()/length
    s = (u[:, 0]*v[:, 1] - u[:, 1]*v[:, 0]).sum()/length
    scale = np.hypot(c, s)
    rms = np.sqrt(np.sum((u @ [[c, s], [-s, c]]-v)**2)/3)
    if abs(scale-1) > 0.05 or rms > 2:
        raise ValueError("geometry")
    return np.array([*(cb-ca), np.degrees(np.arctan2(s, c)), scale, rms])


def window(frames, detector):
    if len(frames) < 3:
        raise ValueError("frames")
    points = []
    recent = frames[-3:]
    for i, frame in enumerate(recent):
        if any(np.array_equal(frame, other) for other in recent[:i]):
            raise ValueError("frames")
        hits = sorted(detector.identify(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), 34, 67))
        if [p[0] for p in hits] != [1, 2, 3] or any(not 80 <= p[4] <= 100 for p in hits):
            raise ValueError("rings")
        points.append(array([p[1:3] for p in hits], (3, 2)))
    if np.ptp(points, axis=0).max() > 2:
        raise ValueError("unstable")
    return np.median(points, axis=0)


def check_pose(profile, axes):
    if np.any(abs(array(axes, (3,))-array(profile["axes"], (3,))) > [8, 2, 8]):
        raise ValueError("pose")


def plan(profile, axes, centers):
    """只分配一次粗调或转交主控精调。绝不把转臂后的新画面再次用于估计车身。"""
    check_pose(profile, axes)
    ref = array(profile["reference_px"], (3, 2))
    delta = compare(ref, centers)[:3]
    matrix = array(profile["matrix_100"], (2, 2))
    # 对齐主控的整数像素、半脉冲向外舍入及累计上限。
    offset = np.rint(centers[1])-np.rint(ref[1])
    move = matrix @ offset / 100
    pulses = (np.sign(move)*np.floor(abs(move)+0.5)).astype(int)
    if abs(delta[2]) <= 1 and max(abs(pulses)) <= profile["limit"]:
        if max(abs(offset)) <= profile.get("pixel_tol", 1):
            return "ARM", 0, 0
        return "ARM", int(pulses[0]), int(pulses[1])
    if profile["response"] is None:
        raise ValueError("base_unmeasured")
    response = array(profile["response"], (3, 3))
    if np.linalg.cond(response) > 50:
        raise ValueError("response")
    correction = np.linalg.solve(response, -delta)
    # 先转向，每次仅一轴，既不抬高到运动最小步长，也不把超大偏差截断后执行。
    if np.any(abs(correction) > [30, 20, 8]):
        raise ValueError("range")
    k = 2 if abs(delta[2]) > 1 else int(np.argmax(abs(correction[:2])))
    magnitude = abs(correction[k])
    if magnitude < (5 if k == 2 else 10):
        raise ValueError("resolution")
    amount = int(np.floor(magnitude+0.5))
    direction = (("b", "f"), ("l", "r"), ("ccw", "cw"))[k][int(correction[k] > 0)]
    return "BASE", direction, amount


def fit_base(profile, samples):
    """各轴至少正反各一组，相对同一基准实测，不使用轮算或命令值代替。"""
    motions, observations = [], []
    for sample in samples:
        check_pose(profile, sample["axes"])
        m = array(sample["motion"], (3,))
        k = int(np.argmax(abs(m)))
        if np.count_nonzero(m) != 1 or not [10, 10, 5][k] <= abs(m[k]) <= [30, 20, 8][k]:
            raise ValueError("motion")
        motions.append(m)
        observations.append(compare(profile["reference_px"], sample["centers"])[:3])
    x = np.asarray(motions)
    if len(x) < 6 or not (np.all(x.min(0) < 0) and np.all(x.max(0) > 0)):
        raise ValueError("samples")
    response = np.linalg.lstsq(x, observations, rcond=None)[0].T
    if (np.linalg.cond(response) > 50 or
            np.any(abs(x @ response.T-observations) > [2, 2, 0.4]) or
            not 0.65 <= abs(response[2, 2]) <= 1.35 or
            np.any(abs(response[2, :2]) > 0.05) or
            np.any(np.linalg.norm(response[:2, :2], axis=0) < 0.5)):
        raise ValueError("response")
    return response.tolist()


def load_joint(config, pack=PACK, *, use_local=True):
    def read(name):
        return json.loads((pack/name).read_text(encoding="utf8"))
    record, ref = read("calibration.json"), read("chassis-reference.json")
    template = pack/"process-rings.npz"
    tag = hashlib.sha256(template.read_bytes()).hexdigest()
    if tag != record["template_sha256"]:
        raise ValueError("profile")
    detector = ProcessVision(config, template)
    points = [record["groups"][name] for name in record["fit_groups"]]
    matrix = fit_correction([g["rings"]["2"]["median_xy_inner_radius"][:2] for g in points],
                            [g["axes"] for g in points])
    if (matrix.tolist() != record["matrix_100"] or points[0]["axes"] != ref["axes_5_6_7"] or
            not np.allclose(ref["centers_1_2_3_px"][1], detector.reference) or
            detector.green2 is None):
        raise ValueError("profile")
    profile = dict(reference_px=ref["centers_1_2_3_px"], axes=ref["axes_5_6_7"],
                   matrix_100=matrix.tolist(), limit=record["adjust_limit"], pixel_tol=1,
                   response=None, template=tag)
    local = local_file().with_name("chassis-samples.json")
    if use_local and local.is_file():
        data = json.loads(local.read_text(encoding="utf8"))
        if data["template"] != tag:
            raise ValueError("profile")
        profile["response"] = fit_base(profile, data["samples"])
    return detector, profile


def collect_samples(config, pack, manifest):
    """从独立实测表和原图提取三环。只输出待核对的标定文件，不激活实车。"""
    detector, profile = load_joint(config, pack, use_local=False)
    samples = []
    for row in json.loads(manifest.read_text(encoding="utf8")):
        files = sorted((manifest.parent/row["folder"]).glob("*.png"))
        frames = [cv2.imdecode(np.fromfile(f, np.uint8), cv2.IMREAD_COLOR) for f in files[-3:]]
        if any(f is None or f.shape != (480, 640, 3) for f in frames):
            raise ValueError("resolution")
        centers = window(frames, detector)
        samples.append(dict(axes=row["axes"], motion=row["motion"], centers=centers.tolist()))
    response = fit_base(profile, samples)
    output = manifest.with_name("chassis-samples.json")
    with output.open("x", encoding="utf8") as f:
        json.dump(dict(template=profile["template"], samples=samples), f, indent=2)
    print(output, response)


def replay(config, pack=PACK):
    detector, profile = load_joint(config, pack, use_local=False)
    for line in (pack/"originals.sha256").read_text(encoding="utf8").splitlines():
        digest, name = line.split("  ", 1)
        if hashlib.sha256((pack/name).read_bytes()).hexdigest() != digest:
            raise ValueError(name)
    record = json.loads((pack/"calibration.json").read_text(encoding="utf8"))
    for name in ("retake01", "return4900", "rotateA5159", "reachB1277", "reachB1842"):
        group = record["groups"][name]
        frames = [cv2.imdecode(np.fromfile(p, np.uint8), cv2.IMREAD_COLOR)
                  for p in sorted((pack/name).glob("*.png"))]
        valid = []
        for i in range(3, len(frames)+1):
            try:
                valid.append(window(frames[i-3:i], detector))
            except ValueError:
                continue
        if not valid:
            raise ValueError(name)
        centers = np.median(valid, axis=0)
        delta = compare(profile["reference_px"], centers)
        try:
            result = plan(profile, group["axes"], centers)
        except ValueError as exc:
            result = ("BLOCK", str(exc))
        print(name, len(valid), "windows", delta.round(3).tolist(), result)
        if name == "retake01" and result != ("ARM", 0, 0):
            raise ValueError("reference")
        if name != "retake01" and result[0] != "BLOCK":
            raise ValueError("pose")


if __name__ == "__main__":
    from settings import load
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pack", type=Path, default=PACK)
    parser.add_argument("--fit-base", type=Path, help="实测表 JSON，输出到同目录，不覆盖已有文件")
    args = parser.parse_args()
    if args.fit_base:
        collect_samples(load(), args.pack, args.fit_base)
    else:
        replay(load(), args.pack)
