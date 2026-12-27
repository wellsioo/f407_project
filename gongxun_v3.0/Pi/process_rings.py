"""电脑端实拍加工环。用多圈共心约束确定几何中心，环号另用实拍模板判断。"""
from pathlib import Path
import os

import cv2
import numpy as np

from vision import Detection, Target, Vision, normalized_digit


def local_file():
    base = Path(os.environ.get("LOCALAPPDATA", Path.home() / ".local/share"))
    return base / "Gongxun/v3/process-rings.npz"


def candidates(gray, small, large):
    binary = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                   cv2.THRESH_BINARY_INV, 25, 24)
    circles = []
    for contour in cv2.findContours(binary, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[0]:
        if len(contour) < max(12, 4 * small):
            continue
        (x, y), (a, b), _ = cv2.fitEllipse(contour)
        radius = (a + b) / 4
        if not small <= radius <= large or a < 0.84*b:
            continue
        if not 0.95 <= 4*cv2.contourArea(contour)/(np.pi*a*b) <= 1.05:
            continue
        circles.append((x, y, radius))
    # 细线的内外边界容易被当成两圈，要求同时覆盖足够大的径向跨度。
    while circles:
        x, y, first_radius = circles.pop()
        nearby = [(cx, cy, r) for cx, cy, r in circles if (cx-x)**2+(cy-y)**2 <= 4]
        if len(nearby) < 3:
            continue
        cluster = np.asarray(nearby + [(x, y, first_radius)])
        radii = np.sort(cluster[:, 2])
        if radii[-1] < 1.33*radii[0] or np.count_nonzero(np.diff(radii) > 2) < 2:
            continue
        circles = [circle for circle in circles if circle not in nearby]
        cx, cy = np.median(cluster[:, :2], axis=0)
        # 最内圈直径比外径更稳定，夹指可能挡住外圈。
        yield float(cx), float(cy), float(radii[0])


def digit(gray, x, y, radius, angle):
    d = round(0.95*radius)
    x, y = round(x), round(y)
    if d < 8 or x < d or y < d or x+d > gray.shape[1] or y+d > gray.shape[0]:
        return None
    patch = gray[y-d:y+d, x-d:x+d]
    if angle:
        matrix = cv2.getRotationMatrix2D((d, d), angle, 1)
        patch = cv2.warpAffine(patch, matrix, (2*d, 2*d), borderValue=255)
    mask = cv2.threshold(patch, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)[1]
    return normalized_digit(mask)


class ProcessVision(Vision):
    def __init__(self, config, path):
        super().__init__(config)
        with np.load(path, allow_pickle=False) as data:
            self.digits = data["digits"]
            self.inner = float(data["inner"].item())
            size = tuple(data["size"])
            self.angle = int(data["angle"].item())
            self.reference = tuple(data["center"]) if "center" in data else None
            self.green2 = float(data["green2_radius"].item()) if "green2_radius" in data else None
        if (self.digits.shape != (3, 32, 32) or self.digits.dtype != np.uint8 or
                size != (self.video.getint("width"), self.video.getint("height")) or
                not 8 < self.inner < min(size)/2 or
                self.angle != self.parameters.getint("process_deg")):
            raise ValueError("加工环标定与当前图像或角度不符")
        if self.reference is not None:
            if len(self.reference) != 2 or not all(0 <= x < limit for x, limit in zip(self.reference, size)):
                raise ValueError("实测环心超出图像")
            self.planes["ring"] = tuple(round(float(x)) for x in self.reference) + self.planes["ring"][2:]
        if self.green2 is not None and (self.reference is None or not 0.8*self.inner < self.green2 < 1.3*self.inner):
            raise ValueError("加工 2 号环绿料半径与实测空环不符")

    def find(self, bgr, target):
        if self.green2 is None or target != Target("verify", "process", 2, 4, 1):
            return super().find(bgr, target)
        if bgr.shape[:2] != (self.video.getint("height"), self.video.getint("width")):
            raise ValueError("分辨率与标定不符")
        # 单件验证时 2 被遮挡，要求左右仍能读到 1、3，且中间存在独立的同心环。
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        rx, ry, small, large = self.planes["ring"]
        sides = sorted(self.identify(gray, small, large))
        if [p[0] for p in sides] != [1, 3] or sides[0][1] >= sides[1][1]:
            return None
        mx, my = np.mean([p[1:3] for p in sides], axis=0)
        centers = [(x, y) for x, y, _ in candidates(gray, small, large)
                   if np.hypot(x-mx, y-my) <= self.inner/2 and
                   np.hypot(x-rx, y-ry) <= self.video.getint("max_offset_px")]
        if len(centers) != 1:
            return None
        cx, cy = centers[0]
        radius = round(self.green2)
        hits = [Detection(color, slot, round(x-cx), round(y-cy), round(r),
                          min(score, sides[0][4], sides[1][4]))
                for color, slot, x, y, r, score in self.materials(bgr, target, radius-2, radius+2)
                if np.hypot(x-cx, y-cy) <= self.inner]
        return hits[0] if len(hits) == 1 else None

    def identify(self, gray, small, large):
        for x, y, r in candidates(gray, small, large):
            if abs(r/self.inner - 1) > 0.12:
                continue
            # 相机随底座一起转。各编号在相同角度范围内独立取最大分，再比较前两名。
            scores = [0.0]*3
            for delta in (0, -5, 5, -10, 10, -15, 15):
                glyph = digit(gray, x, y, r, self.angle+delta)
                if glyph is None:
                    continue
                for i, ref in enumerate(self.digits):
                    score = float(cv2.matchTemplate(glyph, ref, cv2.TM_CCORR_NORMED)[0, 0])
                    scores[i] = max(scores[i], score)
            best, second = sorted(scores, reverse=True)[:2]
            if (100*best >= max(80, self.parameters.getint("digit_score")) and
                    100*(best-second) >= self.parameters.getint("digit_margin")):
                yield scores.index(best)+1, x, y, r, round(100*best)

    def rings(self, roi, target, r_min, r_max):
        if target.place != "process" or target.action != "aim":
            yield from super().rings(roi, target, r_min, r_max)
            return
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        for slot, x, y, radius, score in self.identify(gray, r_min, r_max):
            if slot == target.slot:
                yield 0, slot, x, y, radius, score


def local_vision(config):
    path = local_file()
    return ProcessVision(config, path) if path.is_file() else Vision(config)


def fit_correction(pixels, positions):
    """对中点、回转点、伸缩点。返回让环心回到对中点的脉冲数 / 100 px。"""
    xy = np.asarray(pixels, dtype=float)
    axes = np.asarray(positions, dtype=float)
    if (xy.shape != (3, 2) or axes.shape != (3, 3) or
            not np.isfinite(xy).all() or not np.isfinite(axes).all()):
        raise ValueError("需要三个采样点的环心和三轴实测位置")
    if np.ptp(axes[:, 1]) > 2:
        raise ValueError("三点观察高度不一致")
    offsets = xy[1:] - xy[0]
    corrections = (axes[0] - axes[1:])[:, [0, 2]]
    lengths = np.linalg.norm(offsets, axis=1)
    if min(lengths) < 8 or abs(np.linalg.det(offsets)) < 0.25*np.prod(lengths):
        raise ValueError("画面偏移不足或两个方向太接近")
    if abs(np.linalg.det(corrections)) < 1:
        raise ValueError("轴位置变化无法区分两轴")
    raw = 100*np.linalg.solve(offsets, corrections).T
    matrix = np.sign(raw)*np.floor(np.abs(raw)+0.5)
    if np.max(np.abs(matrix)) > 20000 or abs(np.linalg.det(matrix)) < 0.5:
        raise ValueError("补偿系数超出范围或无法区分两轴")
    return matrix.astype(int)
