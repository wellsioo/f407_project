"""树莓派入口。默认只检查，不打开设备。实车服务需要显式 --run。"""
import argparse
from configparser import Error as ConfigError
from contextlib import ExitStack
import sys
from time import sleep

import cv2

from bridge import Bridge, serve
from cameras import Camera, Cameras
from protocol import Reader, valid_code
from radar import measure_raw, transform
from screen import render, Screen
from settings import DEFAULT, load, require_measured
from vision import Target, Vision


def run(config):
    import serial
    require_measured(config)
    with ExitStack() as stack:
        display = Screen(config["display"])
        stack.callback(display.close)
        cameras = Cameras(config)
        stack.callback(cameras.close)
        bridge = Bridge(config, cameras, display)
        stack.callback(bridge.close)
        link = config["link"]
        port = stack.enter_context(serial.Serial(link["port"], link.getint("baud"),
                                                 timeout=0.004, write_timeout=0.20))
        port.reset_input_buffer()
        print("等待 F407 请求，Esc 退出服务", flush=True)
        serve(port, bridge, Reader())


def preview(config, args):
    """相机独立联调。不开车板串口，画面中心和实际测量值都可核对。"""
    front = args.preview == "qr"
    vision = Vision(config)
    qr = cv2.QRCodeDetector()
    if not front:
        kind = "verify" if args.preview == "top" else "aim"
        place = "stack" if args.preview == "top" else args.preview
        if not args.color and place not in ("store", "process"):
            raise ValueError("只有空环测试可使用颜色 0")
        target = Target(kind, place, args.slot, args.color, 1)
        x, y, _, _ = vision.planes[target.plane()]
    camera = Camera(config["video"], "front" if front else "hand")
    try:
        last = None
        while camera.thread.is_alive():
            picture = camera.latest
            if picture is None or picture is last:
                sleep(0.003)
                continue
            last = picture
            image = picture.image.copy()
            text = "no match"
            if front:
                value = qr.detectAndDecode(image)[0]
                if valid_code(value):
                    text = value
            else:
                found = vision.find(image, target)
                cv2.drawMarker(image, (x, y), (220, 0, 220))
                if found:
                    text = f"dx={found.dx} dy={found.dy} radius={found.radius} score={found.confidence}"
                    cv2.circle(image, (x+found.dx, y+found.dy), found.radius, (0, 255, 0), 2)
            cv2.putText(image, text, (8, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 240, 220), 2)
            cv2.imshow("Pi camera - ESC to exit", image)
            if cv2.waitKey(1) == 27:
                return
        raise RuntimeError("相机没有采集到有效图像")
    finally:
        camera.close()
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=DEFAULT)
    command = parser.add_mutually_exclusive_group()
    command.add_argument("--check", action="store_true", help="仅检查参数")
    command.add_argument("--run", action="store_true", help="启用实车服务")
    command.add_argument("--radar", type=int, choices=(1, 2), help="独立采集指定启停区")
    command.add_argument("--screen", action="store_true", help="显示测试码，按 Esc 退出")
    command.add_argument("--preview", choices=("qr", "raw", "tray", "process", "store", "stack", "top"))
    parser.add_argument("--color", type=int, default=1, choices=range(7), help="0 表示数字空环")
    parser.add_argument("--slot", type=int, default=1, choices=range(1, 4))
    args = parser.parse_args()
    config = load(args.config)
    example = ("156+123+516+231", "12", "12", "trial")
    render(config["display"], *example)
    if args.run:
        run(config)
    elif args.preview:
        preview(config, args)
    elif args.radar:
        points = measure_raw(config["radar"], args.radar)
        print("雷达原始坐标 mm", points)
        if config["radar"].getboolean("verified"):
            print("场地坐标 mm", transform(points, config["radar"]))
    elif args.screen:
        screen = Screen(config["display"])
        try:
            screen.show(example)
            while True:
                screen.refresh()
                sleep(0.01)
        except RuntimeError:
            pass
        finally:
            screen.close()
    else:
        print("配置格式通过。没有打开串口、相机或车载屏。")
        for key in ("video", "radar", "display"):
            print(key, "已勾选实测" if config[key].getboolean("verified") else "待实测")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (KeyError, ValueError, ConfigError, RuntimeError, OSError, cv2.error) as error:
        sys.exit(str(error))
