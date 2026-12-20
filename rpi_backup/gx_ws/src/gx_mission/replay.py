#!/usr/bin/env python3
"""仅在独立命名空间模拟相机与动作回执。"""
import time
import cv2
import rclpy
from std_msgs.msg import String, UInt8MultiArray
from vision import detect, VisionPipeline, default_config, wire
from pi_vision.synthetic import SyntheticScene


def main():
    rclpy.init()
    node = rclpy.create_node("mission_replay")
    if node.get_namespace() != "/gx_test":
        raise RuntimeError("仅允许在 /gx_test 下运行")
    camera = node.create_publisher(UInt8MultiArray, "mission/vision", 1)
    result = node.create_publisher(String, "mission/result", 1)
    code = "156+123+516+231"
    pipe = VisionPipeline(default_config())
    qr = cv2.QRCodeEncoder_create().encode(code)
    qr = cv2.resize(qr, None, fx=12, fy=12, interpolation=cv2.INTER_NEAREST)
    image = cv2.cvtColor(qr, cv2.COLOR_GRAY2BGR)
    task = detect(pipe, image, ["idle"], "")
    if task != wire.cmd_taskcode(code):
        raise RuntimeError("QR mismatch")
    scene = SyntheticScene()
    for color in range(1, 7):
        raw = scene.render_materials([color], [(320,240)])
        found = detect(pipe, raw, f"align 2 pick raw 1 1 {color} 0".split(), "")
        if found != wire.cmd_found(color,320,240,0,0):
            raise RuntimeError(f"material mismatch {color}")
    rings = scene.blank()
    for x in (120,320,520):
        for radius in (35,55,75):
            cv2.circle(rings, (x,240), radius, (0,0,0), 5, cv2.LINE_AA)
    step = "align 7 place process 1 1 1 1".split()
    for order, x in (("123",120), ("321",520)):
        if detect(pipe,rings,step,order) != wire.cmd_ring_center(1,x,240):
            raise RuntimeError(f"ring order mismatch {order}")
    if detect(pipe,rings,step,"") != wire.cmd_not_found():
        raise RuntimeError("unknown order accepted")
    print("PASS OpenCV QR, six colors, ring direction and missing calibration", flush=True)
    seen, stack = set(), {}
    done = False

    def on_status(msg):
        nonlocal done
        fields = msg.data.split()
        state, seq = fields[:2]
        if state == "idle":
            camera.publish(UInt8MultiArray(data=list(task)))
        elif state == "align":
            color, ring = map(int,fields[6:])
            frame = (wire.cmd_ring_center(ring,320,240) if ring else
                     wire.cmd_found(color,320,240,0,0))
            camera.publish(UInt8MultiArray(data=list(frame)))
        elif state == "wait_result":
            seen.add(int(seq))
            if fields[2] == "stack":
                stack[int(fields[5])] = fields[7]
            result.publish(String(data=seq+" ok"))
        elif state == "fault":
            raise RuntimeError("fault at step "+seq)
        elif state == "done":
            done = True

    node.create_subscription(String,"mission/status",on_status,1)
    deadline = time.monotonic()+20
    while not done and time.monotonic() < deadline:
        rclpy.spin_once(node,timeout_sec=0.2)
    if not done or seen != set(range(1,38)) or stack != {1:"2",2:"1",3:"3"}:
        raise RuntimeError((seen,stack))
    print("PASS ROS 2 replay, 37 steps, stack=213")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
