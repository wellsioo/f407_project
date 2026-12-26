"""现场配置保存在个人目录。两区外参独立，提交时原子替换。"""
from configparser import ConfigParser
from copy import deepcopy
from io import StringIO
import os
from pathlib import Path
import re
from tempfile import NamedTemporaryFile

from settings import bounded, check, load, validate


CAMERA_SECTIONS = ("video", "planes", "colors")
RADAR_FIELDS = ("swap_xy", "flip_x", "flip_y", "bias_x", "bias_y")
DEVICE_PATH = re.compile(r"/dev/[A-Za-z0-9_.+:/-]+")


def user_path():
    folder = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    return folder / "gongxun" / "field.ini"


class FieldConfig:
    def __init__(self, path, uart=None, radar=None):
        self.path = Path(path)
        if self.path.exists():
            self.current = load(self.path)
        else:
            self.current = load()
            self.current["link"]["port"] = "/dev/ttyAMA0"
            self.current["video"]["front"] = "/dev/video0"
            self.current["video"]["hand"] = "/dev/video2"
        for zone in (1, 2):
            name = "radar_zone" + str(zone)
            if name not in self.current:
                self.current[name] = {key: self.current["radar"][key] for key in RADAR_FIELDS}
                self.current[name]["verified"] = "no"
            section = self.current[name]
            check(set(section) == set(RADAR_FIELDS) | {"verified"}, name + " 字段不完整")
            for key in ("swap_xy", "flip_x", "flip_y", "verified"):
                section.getboolean(key)
            for key in ("bias_x", "bias_y"):
                bounded(section, key, -2400, 2400)
        self.validate_devices(self.current)
        self.port_overrides = {"link": uart, "radar": radar}
        self.effective()

    @staticmethod
    def validate_devices(config):
        for section in ("link", "radar"):
            check(DEVICE_PATH.fullmatch(config[section]["port"]) is not None, section + " 需要 /dev/ 串口路径")
        for camera in ("front", "hand"):
            device = config["video"][camera]
            check((device.isascii() and device.isdecimal() and len(device) < 4)
                  or (DEVICE_PATH.fullmatch(device) and ".." not in Path(device).parts),
                  camera + " 需要 /dev/ 设备路径或设备编号")
        def device_path(value):
            return os.path.realpath("/dev/video" + str(int(value)) if value.isdecimal() else value)

        check(device_path(config["video"]["front"]) != device_path(config["video"]["hand"]),
              "前摄与夹爪摄像头需要独立设备")
        check(os.path.realpath(config["link"]["port"]) != os.path.realpath(config["radar"]["port"]),
              "车板与雷达需要独立串口")
        check(config["link"].getint("baud") == 115200, "现场服务要求 U10 主控与树莓派使用 115200")

    def effective(self, config=None):
        config = deepcopy(self.current if config is None else config)
        for key, override in self.port_overrides.items():
            if override is not None:
                config[key]["port"] = override
        validate(config)
        self.validate_devices(config)
        return config

    def radar(self, zone, config=None):
        config = self.effective(config)
        hardware = config["radar"]
        hardware.update(config["radar_zone" + str(zone)])
        return hardware

    def camera_text(self):
        stream = StringIO()
        editable = ConfigParser(interpolation=None)
        for section in CAMERA_SECTIONS:
            editable[section] = self.current[section]
        editable.write(stream)
        return stream.getvalue()

    def update_camera(self, content):
        editable = ConfigParser(interpolation=None, inline_comment_prefixes=(";",))
        editable.read_string(content)
        check(not editable.defaults() and editable.sections(), "需要有效的相机配置节")
        result = deepcopy(self.current)
        for section in editable.sections():
            check(section in CAMERA_SECTIONS, "该接口只能编辑相机配置")
            check(set(editable[section]) <= set(result[section]), section + " 含未知配置项")
            result[section].update(editable[section])
        self.effective(result)
        return result

    def update_radar(self, zone, swap, fx, fy, bx, by):
        check(zone in (1, 2) and all(flag in (0, 1) for flag in (swap, fx, fy)) and
              all(type(offset) is int and -2400 <= offset <= 2400 for offset in (bx, by)), "雷达标定值无效")
        result = deepcopy(self.current)
        result["radar_zone" + str(zone)] = dict(zip(
            (*RADAR_FIELDS, "verified"), (str(swap), str(fx), str(fy), str(bx), str(by), "yes")))
        return result

    def save(self, config):
        self.path.parent.mkdir(mode=0o700, exist_ok=True, parents=True)
        temporary = None
        try:
            with NamedTemporaryFile("w", dir=self.path.parent, encoding="utf-8", delete=False) as stream:
                temporary = Path(stream.name)
                config.write(stream)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        self.current = config
