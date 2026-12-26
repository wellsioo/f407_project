"""现场雷达、相机和 U10 Q/R 服务。预览与标定在回环接口提供。"""
import argparse
from configparser import Error as ConfigError
from contextlib import contextmanager
from http import HTTPStatus
import signal
from threading import Event, Lock, Thread
from time import monotonic
from uuid import uuid4

import cv2

from bridge import Bridge
from cameras import Cameras
from field_config import FieldConfig, user_path
from field_http import FieldError, FieldServer
from field_recording import Recording
from protocol import Reader
from radar import RadarError, measure_raw, transform


CAPTURE_KEYS = ("front", "hand", "width", "height", "fps")
LINK_LIFETIME = 1.2


class FieldService:
    def __init__(self, config, radar_only=False, uart=True, measure=None, camera_factory=Cameras):
        self.config = config
        self.radar_only = radar_only
        self.camera_factory = camera_factory
        self.measure = measure or (lambda settings, zone: measure_raw(settings, zone, confirm_stop=True))
        self.state = Lock()
        self.devices = Lock()
        self.jpeg_lock = Lock()
        self.closing = Event()
        self.operation = "-"
        self.uart = "opening" if uart else "off"
        self.last_rx = self.last_business = self.obs_at = -float("inf")
        self.rx = self.tx = 0
        self.last_request = "-"
        self.last_obs = "-"
        self.obs_ticket = None
        self.instance = uuid4().hex
        self.camera_revision = 0
        self.obs_request = "-"
        self.last_result = "-"
        self.last_error = self.uart_error = self.camera_error = self.radar_error = "-"
        self.cameras = None
        self.camera_ready = False
        self.jpeg_cache = {}
        self.samples = {}
        if not radar_only:
            self.replace_cameras(config.effective())
        self.bridge = Bridge(config.effective(), self, self, self.map_scan, heartbeat=lambda: True)
        self.recording = Recording(self.picture)

    def replace_cameras(self, config, previous=None):
        """抓帧参数变化时，等旧采集线程释放再打开设备。"""
        if self.radar_only:
            return
        with self.state:
            self.camera_ready = False
        camera = self.cameras
        try:
            if camera is not None:
                if previous is not None and all(
                        config["video"][key] == previous["video"][key] for key in CAPTURE_KEYS
                ) and not camera.front.closed.is_set() and not camera.hand.closed.is_set():
                    camera.recalibrate(config)
                else:
                    camera.close()
                    if camera.front.thread.is_alive() or camera.hand.thread.is_alive():
                        raise RuntimeError("旧相机采集尚未退出，请稍后重试保存")
                    camera = None
            if camera is None:
                camera = self.camera_factory(config)
        except (ValueError, OSError, RuntimeError, cv2.error) as exc:
            with self.state:
                self.camera_error = str(exc)
            return
        with self.state:
            self.camera_ready = True
            self.camera_error = "-"
            self.cameras = camera

    def show(self, arguments):
        # 此服务仅提供网页预览，独立串口屏由 F407 刷新。
        raise RuntimeError("现场服务没有车载显示画面")

    def process(self, request, after):
        # 与 HTTP 配置写入、手动扫描串行。维护期间不接受新的 Q/R 请求。
        if not self.devices.acquire(blocking=False):
            return "ERR camera"
        try:
            config = self.config.current
            if not self.camera_ready or not config["video"].getboolean("verified"):
                with self.state:
                    self.camera_error = "相机尚未就绪或未确认标定"
                return "ERR camera"
            return self.cameras.process(request, after)
        finally:
            self.devices.release()

    def valid_scan(self, settings, zone):
        try:
            points = self.measure(settings, zone)
            if not isinstance(points, (tuple, list)) or len(points) > 24 or any(
                        not isinstance(point, (tuple, list)) or len(point) != 2 or
                        any(type(value) is not int or not -32768 <= value <= 32767 for value in point)
                        for point in points):
                raise RadarError("雷达返回无效坐标或数量")
        except (RadarError, ValueError, OSError, ImportError) as exc:
            with self.state:
                self.radar_error = str(exc)
            raise
        with self.state:
            self.radar_error = "-"
        return points

    def map_scan(self, unused_settings, zone):
        if not self.devices.acquire(blocking=False):
            raise RadarError("设备正在现场标定")
        try:
            settings = self.config.radar(zone)
            if not settings.getboolean("verified"):
                with self.state:
                    self.radar_error = "启停区 %d 雷达坐标未标定" % zone
                raise RadarError(self.radar_error)
            points = self.valid_scan(settings, zone)
            try:
                return transform(points, settings)
            except RadarError as exc:
                with self.state:
                    self.radar_error = str(exc)
                raise
        finally:
            self.devices.release()

    @contextmanager
    def maintenance(self, operation):
        with self.state:
            if (self.closing.is_set() or self.operation != "-" or
                    monotonic() - self.last_rx < LINK_LIFETIME or
                    not self.devices.acquire(blocking=False)):
                raise FieldError(HTTPStatus.CONFLICT, "主控或设备正在工作。结束自检或任务后重试。")
            self.operation = operation
            self.bridge.reset()
        try:
            yield
        finally:
            with self.state:
                self.operation = "-"
                self.devices.release()

    def scan(self, zone):
        with self.maintenance("scan"):
            settings = self.config.radar(zone)
            self.samples.pop(zone, None)
            try:
                points = self.valid_scan(settings, zone)
            except ImportError as exc:
                raise FieldError(HTTPStatus.SERVICE_UNAVAILABLE, "请安装 pyserial") from exc
            except (RadarError, ValueError, OSError) as exc:
                code = HTTPStatus.GATEWAY_TIMEOUT if "超时" in str(exc) else HTTPStatus.BAD_GATEWAY
                raise FieldError(code, str(exc)) from exc
            self.samples[zone] = points
            return "\n".join([f"RAW {zone} {len(points)}", *[f"{x} {y}" for x, y in points]]) + "\n"

    def calibrate(self, zone, swap, fx, fy, bx, by):
        with self.maintenance("radar-calibration"):
            candidate = self.config.update_radar(zone, swap, fx, fy, bx, by)
            if zone in self.samples:
                transform(self.samples[zone], self.config.radar(zone, candidate))
            self.config.save(candidate)
            with self.state:
                self.radar_error = "-"
            return f"CALIBRATED {zone} swap={swap} fx={fx} fy={fy} bx={bx} by={by}\n"

    def camera_tag(self):
        """调用者持有状态锁。每个现场进程具有独立版本。"""
        return f'"{self.instance}-{self.camera_revision}"'

    def camera_settings(self):
        with self.state:
            return self.config.camera_text(), self.camera_tag()

    def configure_camera(self, content, tag=None):
        with self.maintenance("camera-calibration"):
            with self.state:
                if self.recording.status()["recording"] == "active":
                    raise FieldError(HTTPStatus.CONFLICT, "请先结束取料记录，再修改相机配置")
                if tag is not None and tag != self.camera_tag():
                    raise FieldError(HTTPStatus.PRECONDITION_FAILED, "相机配置已变化，请重新读取后再提交")
            previous = self.config.current
            candidate = self.config.update_camera(content)
            with self.state:
                self.config.save(candidate)
                self.camera_revision += 1
                self.last_obs = self.obs_request = "-"
                self.obs_at = -float("inf")
                self.obs_ticket = None
            self.replace_cameras(self.config.effective(), previous)
            if not self.radar_only and not self.camera_ready:
                raise FieldError(HTTPStatus.SERVICE_UNAVAILABLE, "配置已保存。相机未就绪。 " + self.camera_error)
            return self.camera_settings()

    def picture(self, name):
        with self.state:
            camera = getattr(self.cameras, name) if self.camera_ready else None
            picture = camera.latest if camera is not None else None
        if picture is None or picture.age() > 1000:
            raise FieldError(HTTPStatus.SERVICE_UNAVAILABLE, "没有可预览的新画面")
        with self.jpeg_lock:
            previous, jpeg = self.jpeg_cache.get(name, (None, None))
            if previous is not picture:
                height, width = picture.image.shape[:2]
                scale = min(1280 / width, 1)
                image = picture.image if scale == 1 else cv2.resize(
                    picture.image, (1280, max(1, round(height * scale))), interpolation=cv2.INTER_AREA)
                try:
                    good, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 78])
                except cv2.error as exc:
                    raise FieldError(HTTPStatus.SERVICE_UNAVAILABLE, "JPEG 编码失败") from exc
                if not good:
                    raise FieldError(HTTPStatus.SERVICE_UNAVAILABLE, "JPEG 编码失败")
                jpeg = encoded.tobytes()
                self.jpeg_cache[name] = (picture, jpeg)
        height, width = picture.image.shape[:2]
        return jpeg, {"X-Frame": str(picture.number), "X-Age-Ms": str(picture.age()),
                      "X-Width": str(width), "X-Height": str(height)}

    def status(self):
        with self.state:
            config = self.config.current
            now = monotonic()
            link = self.config.port_overrides["link"] or config["link"]["port"]
            radar = self.config.port_overrides["radar"] or config["radar"]["port"]
            lines = {
                "service": "gongxun-field-v1", "mode": "radar-only" if self.radar_only else "camera-radar",
                "operation": self.operation, "uart": self.uart, "uart_port": link, "uart_baud": config["link"]["baud"],
                "uart_recent": int(now - self.last_rx < LINK_LIFETIME),
                "uart_business": int(now - self.last_business < LINK_LIFETIME),
                "uart_counts": f"{self.rx}/{self.tx}", "uart_error": self.uart_error,
                "request": self.last_request, "result": self.last_result,
                "obs": self.last_obs, "obs_request": self.obs_request,
                "obs_age_ms": "-" if self.last_obs == "-" else int(1000 * (now - self.obs_at)),
                "error": self.last_error, "radar_error": self.radar_error, "camera_error": self.camera_error,
                "radar_port": radar, "radar_node": config["radar"]["node"],
                "camera_verified": int(config["video"].getboolean("verified")),
            }
            for name in ("front", "hand"):
                camera = getattr(self.cameras, name) if self.camera_ready else None
                picture = camera.latest if camera is not None else None
                lines[name + "_device"] = config["video"][name]
                lines[name + "_age_ms"] = "-" if picture is None else picture.age()
            for zone in (1, 2):
                settings = config[f"radar_zone{zone}"]
                lines[f"radar_zone{zone}"] = (
                    f"verified={int(settings.getboolean('verified'))} "
                    f"swap={int(settings.getboolean('swap_xy'))} fx={int(settings.getboolean('flip_x'))} "
                    f"fy={int(settings.getboolean('flip_y'))} bx={settings.getint('bias_x')} by={settings.getint('bias_y')}"
                )
            lines.update(self.recording.status())
            return "".join(f"{name}={one_line(value)}\n" for name, value in lines.items())

    def response(self, data, now):
        if data is None:
            return None
        self.tx += 1
        text = data.decode("ascii").split("*", 1)[0].split(" ", 2)[2]
        if text.startswith("PONG "):
            return data
        self.last_result = text
        if text.startswith("OBS "):
            request = self.bridge.request
            if request.ticket != self.obs_ticket or text != self.last_obs:
                self.last_obs = text
                self.obs_ticket = request.ticket
                self.obs_request = " ".join((request.command, *request.arguments))
                self.obs_at = now - int(text.split()[2]) / 1000.0
                self.recording.observe(now, request.ticket, self.obs_request, text)
        if text.startswith("ERR "):
            self.last_error = text
            if self.bridge.request is not None and self.bridge.request.command == "WATCH":
                request = self.bridge.request
                self.recording.observe(now, request.ticket,
                                       " ".join((request.command, *request.arguments)), text)
        return data

    def accept(self, request, now):
        with self.state:
            self.last_rx = now
            self.rx += 1
            if request.command != "PING":
                self.last_business = now
                self.last_request = " ".join((request.command, *request.arguments))
            if self.operation != "-" or self.closing.is_set():
                return None
            return self.response(self.bridge.accept(request, now), now)

    def poll(self, now):
        with self.state:
            if self.operation != "-" or self.closing.is_set():
                return None
            return self.response(self.bridge.poll(now), now)

    def serial_loop(self):
        try:
            import serial
        except ImportError:
            with self.state:
                self.uart, self.uart_error = "off", "请安装 pyserial"
            return

        link = self.config.effective()["link"]
        while not self.closing.is_set():
            try:
                with serial.Serial(link["port"], link.getint("baud"), timeout=0.004,
                                   write_timeout=0.20, exclusive=True) as port:
                    port.reset_input_buffer()
                    with self.state:
                        self.uart, self.uart_error = "open", "-"
                    reader = Reader()
                    while not self.closing.is_set():
                        data = port.read(min(512, port.in_waiting or 1))
                        for request in reader.feed(data):
                            answer = self.accept(request, monotonic())
                            if answer is not None:
                                port.write(answer)
                        answer = self.poll(monotonic())
                        if answer is not None:
                            port.write(answer)
            except (ValueError, OSError) as exc:
                with self.state:
                    self.uart, self.uart_error = "retry", str(exc)
                    self.bridge.reset()
                    self.bridge.last_ping = None
                self.closing.wait(1)

    def close(self):
        self.closing.set()
        self.recording.close()
        self.bridge.close()
        with self.devices:
            if self.cameras is not None:
                self.cameras.close()


def one_line(value):
    return " ".join(str(value).splitlines())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=user_path(), help="现场配置文件")
    parser.add_argument("--uart", help="覆盖 U10 对应的树莓派串口")
    parser.add_argument("--radar", help="覆盖雷达串口路径")
    parser.add_argument("--radar-only", action="store_true", help="雷达联调，不打开双摄")
    parser.add_argument("--no-uart", action="store_true", help="只用 HTTP，不打开 U10")
    parser.add_argument("--check", action="store_true", help="只验证配置，不打开设备或写文件")
    args = parser.parse_args()
    config = FieldConfig(args.config, args.uart, args.radar)
    if args.check:
        print("现场配置有效")
        return
    if not config.path.exists():
        config.save(config.current)
    def stop_service(signum, stack):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop_service)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, stop_service)
    service = FieldService(config, radar_only=args.radar_only, uart=not args.no_uart)
    worker = None
    try:
        with FieldServer(("127.0.0.1", 8765), service) as server:
            if not args.no_uart:
                worker = Thread(target=service.serial_loop, name="U10", daemon=True)
                worker.start()
            print("现场服务 http://127.0.0.1:8765/", flush=True)
            server.serve_forever(poll_interval=0.2)
    finally:
        service.closing.set()
        if worker:
            worker.join()
        service.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (ConfigError, ValueError, OSError, RuntimeError, KeyError) as exc:
        raise SystemExit(str(exc)) from exc
