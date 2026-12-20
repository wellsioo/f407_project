#!/usr/bin/env python3
"""将视觉例程的图像识别结果封装为 ROS 2 消息，不占用主控串口。"""
import time

import cv2
import rclpy
from std_msgs.msg import String, UInt8MultiArray

from pi_vision.config import default_config
from pi_vision.pipeline import VisionPipeline
from pi_vision import protocol as wire


def detect(pipe, image, status, order):
    """仅在完整观察到三个环且已配置方向时分配物理环号。"""
    if status[0] == "idle":
        qr = pipe.detect_task_code(image)
        if qr:
            try:
                return wire.cmd_taskcode(str(qr))
            except ValueError:
                pass
    elif len(status) == 8 and int(status[5]):
        color, ring = map(int, status[6:])
        if not ring:
            matches = [m for m in pipe.detect_materials(image) if m.color_id == color]
            if len(matches) == 1:
                m = matches[0]
                return wire.cmd_found(color, int(m.center_x), int(m.center_y), 0, 0)
        elif sorted(order) == list("123"):
            rings = sorted(pipe.detect_rings(image), key=lambda r: r.center_x)
            if len(rings) == 3 and all(
                b.center_x-a.center_x > max(a.radius, b.radius, 1)
                for a, b in zip(rings, rings[1:])
            ):
                target = rings[order.index(str(ring))]
                return wire.cmd_ring_center(ring, int(target.center_x), int(target.center_y))
    return wire.cmd_not_found()


def main():
    rclpy.init()
    node = rclpy.create_node("mission_camera")
    path = node.declare_parameter("device", "").value
    if not path:
        raise ValueError("请用 device 指定相机设备路径")
    orders = {s: node.declare_parameter(s+"_order", "").value
              for s in ("process", "storage")}
    pipe = VisionPipeline(default_config())
    pub = node.create_publisher(UInt8MultiArray, "mission/vision", 1)
    cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        raise RuntimeError(path)
    status = []
    node.create_subscription(String, "mission/status",
                             lambda msg: status.__setitem__(slice(None), msg.data.split()), 1)
    previous, hits = None, 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if not status or status[0] in ("done", "fault"):
                continue
            start = time.monotonic()
            ok, image = cap.read()
            if not ok:
                raise RuntimeError("相机断流")
            packet = detect(pipe, image, status, orders.get(status[3], "") if len(status)>3 else "")
            if time.monotonic()-start > 0.3 and status[0] != "idle":
                packet = wire.cmd_not_found()
            if status[0] == "idle":
                hits = hits+1 if previous == packet else 1
                previous = packet
                if hits < 3:
                    continue
            pub.publish(UInt8MultiArray(data=list(packet)))
    finally:
        cap.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
