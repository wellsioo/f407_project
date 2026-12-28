"""Measure three docking rings and propose one body-frame correction."""

from math import atan2, degrees, isfinite

import cv2
import numpy as np

from process_rings import candidates


OBSERVATION_ARM_DEG = 180.0


def _difference(value, reference, period):
    return (value - reference + period / 2) % period - period / 2


def measure(vision, frame):
    """Return ring 2 x, y and the fitted line angle, clockwise on the image."""
    size = vision.video.getint("height"), vision.video.getint("width"), 3
    if not isinstance(frame, np.ndarray) or frame.shape != size or frame.dtype != np.uint8:
        raise ValueError("dock_image_size")
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    _, _, small, large = vision.planes["ring"]
    centers = np.asarray([(x, y) for x, y, _ in candidates(gray, small, large)])
    if centers.shape != (3, 2) or not np.isfinite(centers).all():
        raise ValueError("dock_rings")

    # The printed station puts 2 between 1 and 3. Use the longest baseline
    # so that the middle remains identifiable even when material hides the number.
    pairs = ((0, 1), (0, 2), (1, 2))
    left, right = max(pairs, key=lambda pair: np.linalg.norm(centers[pair[1]] - centers[pair[0]]))
    middle = 3 - left - right
    vector = centers[right] - centers[left]
    span = np.linalg.norm(vector)
    if span < 4 * small:
        raise ValueError("dock_ring_geometry")
    offset = centers[middle] - centers[left]
    fraction = (offset @ vector) / span ** 2
    residual = np.linalg.norm(offset - fraction * vector)
    if not 0.35 <= fraction <= 0.65 or residual > 0.02 * span:
        raise ValueError("dock_ring_geometry")

    # Supplement the geometry with any printed numbers the calibrated
    # detector still sees. With a full row of material there may be none.
    identify = getattr(vision, "identify", None)
    if identify is not None:
        seen = set()
        for slot, x, y, _, _ in identify(gray, small, large):
            distances = np.linalg.norm(centers - (x, y), axis=1)
            nearest = int(np.argmin(distances))
            if slot in seen or distances[nearest] > 2 or (slot == 2) != (nearest == middle):
                raise ValueError("dock_ring_numbers")
            seen.add(slot)

    _, _, axes = np.linalg.svd(centers - centers.mean(axis=0), full_matrices=False)
    angle = _difference(degrees(atan2(axes[0, 1], axes[0, 0])), 0, 180)
    x, y = centers[middle]
    return float(x), float(y), angle


def _finite(value, error):
    try:
        value = float(value)
    except (OverflowError, TypeError, ValueError):
        raise ValueError(error) from None
    if not isfinite(value):
        raise ValueError(error)
    return value


def _value(params, name, default=None):
    return _finite(params.get(name, default), "dock_calibration_" + name)


def _number(value):
    return str(round(_finite(value, "dock_response"), 3) or 0)


def correct(vision, frame, absolute_deg, params):
    """Propose TURN (CCW deg), SHIFT (forward, left mm), or ALIGNED.

    The caller supplies a fresh frame captured after the chassis and arm
    settle. Angles describe the physical rotating axis and chassis.
    The line responses are measured clockwise image degrees per positive
    arm or CCW chassis degree. The four position responses are measured
    image pixels per positive forward or left chassis mm at the 180° pose.
    """
    x, y, line = measure(vision, frame)
    target_line = _value(params, "target_line_deg")
    arm_response = _value(params, "line_per_arm_deg")
    turn_response = _value(params, "line_per_turn_deg")
    yaw_tol = _value(params, "yaw_tol_deg", 1)
    arm_tol = _value(params, "arm_tol_deg", 0.5)
    pixel_tol = _value(params, "pixel_tol", 2)
    if not (0 < yaw_tol and 0 < arm_tol and 0 < pixel_tol):
        raise ValueError("dock_calibration_tolerance")
    if arm_response == 0 or turn_response == 0:
        raise ValueError("dock_calibration_angle_response")
    absolute_deg = _finite(absolute_deg, "dock_arm_angle")
    arm_error = _difference(absolute_deg, OBSERVATION_ARM_DEG, 360)
    expected_line = _finite(target_line + arm_response * arm_error, "dock_response")
    turn = _finite(-_difference(line, expected_line, 180) / turn_response, "dock_response")
    if abs(turn) > yaw_tol:
        return "TURN " + _number(turn)
    if abs(arm_error) > arm_tol:
        raise ValueError("dock_arm_not_at_180")

    target_x = _value(params, "target_x")
    target_y = _value(params, "target_y")
    height, width = frame.shape[:2]
    if not (0 <= target_x < width and 0 <= target_y < height):
        raise ValueError("dock_calibration_target_pixel")
    delta = np.array([target_x - x, target_y - y])
    if np.max(np.abs(delta)) <= pixel_tol:
        return "ALIGNED"

    response = np.array([[_value(params, "dx_per_forward"), _value(params, "dx_per_left")],
                         [_value(params, "dy_per_forward"), _value(params, "dy_per_left")]])
    error = "dock_calibration_position_response"
    try:
        condition = np.linalg.cond(response)
        if not isfinite(condition) or condition > 50:
            raise ValueError(error)
        forward, left = np.linalg.solve(response, delta)
    except np.linalg.LinAlgError:
        raise ValueError(error) from None
    return "SHIFT " + _number(forward) + " " + _number(left)
