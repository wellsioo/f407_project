"""处理夹爪相机拍到的一个目标，输出实测像素偏差。这里不产生电机指令。"""
from collections import deque
from dataclasses import dataclass
from math import hypot, pi

import cv2
import numpy as np

from settings import COLORS, PLANES, vector


@dataclass(frozen=True)
class Target:
    action: str       # aim 可纠偏，slot 只核对车槽，verify 只验收
    place: str
    slot: int
    color: int        # 0 表示检查带数字的空环
    batch: int

    @staticmethod
    def parse(args):
        action, place, slot, color, batch = args
        return Target(action, place, int(slot), int(color), int(batch))

    def plane(self):
        if not self.color:
            return "ring"
        if self.place in ("raw", "tray"):
            return self.place
        if self.place == "stack" and self.action == "verify":
            return "top"
        return "base"


@dataclass(frozen=True)
class Detection:
    color: int
    slot: int
    dx: int
    dy: int
    radius: int
    confidence: int


def normalized_digit(mask):
    """去掉粘在裁剪边界的圆环线，只保留中间独立的数字笔画。"""
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    h, w = mask.shape
    choices = []
    for i in range(1, count):
        x, y, sw, sh, area = stats[i]
        if x <= 0 or y <= 0 or x + sw >= w or y + sh >= h or sh < h * 0.18 or area < 10:
            continue
        # 外圈落在裁剪框内时也会是独立轮廓。数字才有接近圆心的笔画。
        ys, xs = np.where(labels[y:y+sh, x:x+sw] == i)
        distance2 = np.min((xs+x-w/2)**2 + (ys+y-h/2)**2)
        if distance2 < (0.22 * min(w, h))**2:
            choices.append((area, i))
    if not choices:
        return None
    _, i = max(choices)
    x, y, sw, sh, _ = stats[i]
    # 保留长宽比，避免把细长的 1 拉成其他数字。
    glyph = np.uint8(labels[y:y + sh, x:x + sw] == i) * 255
    size = max(sw, sh) + 4
    tile = np.zeros((size, size), np.uint8)
    left, top = (size - sw)//2, (size - sh)//2
    tile[top:top + sh, left:left + sw] = glyph
    return cv2.resize(tile, (32, 32), interpolation=cv2.INTER_AREA)


def make_templates():
    templates = {}
    for number in (1, 2, 3):
        samples = []
        for font in (cv2.FONT_HERSHEY_SIMPLEX, cv2.FONT_HERSHEY_DUPLEX, cv2.FONT_HERSHEY_COMPLEX):
            for thickness in (2, 4):
                tile = np.zeros((80, 80), np.uint8)
                cv2.putText(tile, str(number), (18, 60), font, 2, 255, thickness)
                samples.append(normalized_digit(tile))
        templates[number] = samples
    return templates


class Vision:
    def __init__(self, config):
        self.video = config["video"]
        self.parameters = config["planes"]
        self.planes = {name: vector(self.parameters, name) for name in PLANES}
        self.ranges = [vector(config["colors"], name) for name in COLORS]
        self.templates = make_templates()

    def find(self, bgr, target):
        """只看标定中心附近，避免另一个环或同一车盘上的物料抢占目标。"""
        if bgr.shape[:2] != (self.video.getint("height"), self.video.getint("width")):
            raise ValueError("分辨率与标定不符")
        plane = target.plane()
        x, y, r_min, r_max = self.planes[plane]
        radius = self.video.getint("max_offset_px")
        extent = radius + r_max + 4
        left, top = max(0, x - extent), max(0, y - extent)
        roi = bgr[top:y + extent, left:x + extent]
        if plane == "ring":
            candidates = self.rings(roi, target, r_min, r_max)
        else:
            candidates = self.materials(roi, target, r_min, r_max)
        found = []
        for color, slot, cx, cy, r, score in candidates:
            dx, dy = round(cx) + left - x, round(cy) + top - y
            if hypot(dx, dy) <= radius:
                found.append(Detection(color, slot, dx, dy, round(r), score))
        # 多个同色候选或多个同号空环均视为不确定。
        return found[0] if len(found) == 1 else None

    def _material_mask(self, roi, target):
        return self._color_mask(cv2.cvtColor(roi, cv2.COLOR_BGR2HSV), target.color)

    def _color_mask(self, hsv, color):
        mask = np.zeros(hsv.shape[:2], np.uint8)
        limits = self.ranges[color - 1]
        for start in range(0, len(limits), 6):
            mask |= cv2.inRange(hsv, limits[start:start + 3], limits[start + 3:start + 6])
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    def fixed_materials(self, image, x, y, tol, low, high, confidence):
        """One fixed grab window. Return absolute pixels, never a displacement."""
        extent = high + tol + 3
        left, top = max(0, x-extent), max(0, y-extent)
        hsv = cv2.cvtColor(image[top:y+extent+1, left:x+extent+1], cv2.COLOR_BGR2HSV)
        for color in range(1, len(self.ranges)+1):
            mask = self._color_mask(hsv, color)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                bx, by, w, h = cv2.boundingRect(contour)
                if bx == 0 or by == 0 or bx+w == mask.shape[1] or by+h == mask.shape[0]:
                    continue
                _, radius = cv2.minEnclosingCircle(contour)
                if not low <= round(radius) <= high:
                    continue
                moments = cv2.moments(contour)
                area = moments["m00"]
                if area < pi*radius*radius*self.video.getint("min_fill")/100:
                    continue
                cx, cy = round(moments["m10"]/area), round(moments["m01"]/area)
                if max(abs(left+cx-x), abs(top+cy-y)) > tol:
                    continue
                # Check the interior, not the bounding box. A printed ring or
                # a dark rim around a white opening must not count as a load.
                core = np.zeros((h, w), np.uint8)
                cv2.circle(core, (cx-bx, cy-by), round(radius*.65), 255, -1)
                inside = cv2.bitwise_and(core, mask[by:by+h, bx:bx+w])
                score = round(100*cv2.countNonZero(inside)/cv2.countNonZero(core))
                if score >= confidence:
                    yield Detection(color, 0, left+cx, top+cy, round(radius), score)

    def materials(self, roi, target, r_min, r_max):
        mask = self._material_mask(roi, target)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            (x, y), r = cv2.minEnclosingCircle(contour)
            if not r_min <= round(r) <= r_max:
                continue
            # 用实心像素数，避免黑色印刷环的外轮廓被算成黑料。
            x0, y0, w, h = cv2.boundingRect(contour)
            if x0 == 0 or y0 == 0 or x0+w >= mask.shape[1] or y0+h >= mask.shape[0]:
                continue
            count = cv2.countNonZero(mask[y0:y0+h, x0:x0+w])
            fill = min(100, round(100 * count / (pi*r*r)))
            if fill >= self.video.getint("min_fill"):
                # 被物料挡住的编号无法直接读出，槽号依赖已校准的观察姿态。
                yield target.color, target.slot, x, y, r, fill

    def track_candidates(self, image, target, r_min, r_max, confidence):
        """Return (guide only, detection). A clipped cylinder has no measured centre."""
        mask = self._material_mask(image, target)
        height, width = mask.shape
        # Coarse acquisition uses the visible colour centroid, never the
        # enclosing circle of a cut-off cylinder as its grasp position.
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            x, y, w, h = cv2.boundingRect(contour)
            touches_x = x == 0 or x+w == width
            touches_y = y == 0 or y+h == height
            short, long = sorted(cv2.minAreaRect(contour)[1])
            if not touches_x and not touches_y:
                (cx, cy), r = cv2.minEnclosingCircle(contour)
                if round(r) < r_min or (round(r) > r_max and long < 1.25*short):
                    continue
                # A fully visible but oblique cylinder can still look long.
                # Keep guiding until it fills the expected circular footprint.
                pixels = cv2.countNonZero(mask[y:y+h, x:x+w])
                fill = min(100, round(100*min(pixels, cv2.contourArea(contour))/(pi*r*r)))
                if round(r) <= r_max and fill >= max(confidence, self.video.getint("min_fill")):
                    yield False, Detection(target.color, target.slot, round(cx), round(cy), round(r), fill)
                    continue
            radius = round(short/2)
            if not max(6, r_min/2) <= radius <= 1.6*r_max or long > 3*short:
                continue
            m = cv2.moments(contour)
            area = m["m00"]
            if area < 0.48*short*long:
                continue
            cx, cy = round(m["m10"]/area), round(m["m01"]/area)
            # The dark wedges outside the white disk touch two image edges.
            if touches_x and touches_y and hypot(min(cx, width-1-cx), min(cy, height-1-cy)) < 1.6*radius:
                continue
            hull = cv2.contourArea(cv2.convexHull(contour))
            score = min(100, round(100*area/hull))
            # Irregular dark chassis parts can have a plausible width but
            # leave large gaps in their convex hull, unlike the cylinders.
            if score < max(90, confidence) or cv2.countNonZero(mask[y:y+h, x:x+w]) < area*0.7:
                continue
            yield True, Detection(target.color, target.slot, cx, cy, radius, score)

    def read_digit(self, gray, degrees):
        h, w = gray.shape
        if degrees:
            matrix = cv2.getRotationMatrix2D((w/2, h/2), degrees, 1)
            gray = cv2.warpAffine(gray, matrix, (w, h), borderValue=255)
        _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
        glyph = normalized_digit(mask)
        if glyph is None:
            return None
        ranked = []
        for number, templates in self.templates.items():
            score = max(float(cv2.matchTemplate(glyph, ref, cv2.TM_CCORR_NORMED)[0, 0]) for ref in templates)
            ranked.append((round(100*score), number))
        ranked.sort(reverse=True)
        score, number = ranked[0]
        if (score < self.parameters.getint("digit_score") or
                score - ranked[1][0] < self.parameters.getint("digit_margin")):
            return None
        return number, score

    def rings(self, roi, target, r_min, r_max):
        if target.place not in ("process", "store") or target.action != "aim":
            return
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 1.2)
        circles = cv2.HoughCircles(blur, cv2.HOUGH_GRADIENT, 1, 2*r_min,
                                   param1=100, param2=self.parameters.getint("hough_threshold"),
                                   minRadius=r_min, maxRadius=r_max)
        if circles is None:
            return
        angle = self.parameters.getint(target.place + "_deg")
        for x, y, r in np.rint(circles[0]).astype(int):
            if x-r < 0 or y-r < 0 or x+r >= gray.shape[1] or y+r >= gray.shape[0]:
                continue
            inner = max(10, round(0.86*r))
            result = self.read_digit(gray[y-inner:y+inner, x-inner:x+inner], angle)
            if result and result[0] == target.slot:
                yield 0, result[0], x, y, r, result[1]


class Stability:
    """静止判定使用连续的不同视频帧，同一帧的多次请求不增加样本数。"""

    def __init__(self, video):
        self.frames = deque(maxlen=video.getint("still_frames"))
        self.tolerance = video.getint("still_px")
        self.target = self.frame_id = None

    def update(self, target, frame_id, result):
        if target != self.target or not result:
            self.frames.clear()
            self.target = target
            self.frame_id = None
        if not result:
            return False
        if self.frame_id != frame_id:
            self.frame_id = frame_id
            self.frames.append(result)
        if len(self.frames) < self.frames.maxlen:
            return False
        for axis in ("dx", "dy", "radius"):
            values = [getattr(item, axis) for item in self.frames]
            if max(values) - min(values) > self.tolerance:
                return False
        return True
