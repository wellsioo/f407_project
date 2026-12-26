"""树莓派侧的单一参数入口。检查数值合法和确认实测是两件事。"""
from configparser import ConfigParser
from pathlib import Path

DEFAULT = Path(__file__).with_name("settings.ini")
COLORS = ("red", "yellow", "blue", "green", "black", "cyan")
PLANES = ("raw", "tray", "ring", "base", "top")


def vector(section, name):
    return tuple(int(x.strip()) for x in section[name].split(","))


def check(condition, reason):
    if not condition:
        raise ValueError(reason)


def bounded(section, key, low, high):
    value = section.getint(key)
    check(value is not None and low <= value <= high, f"{section.name}.{key} 应在 {low} 到 {high} 之间")
    return value


def load(path=DEFAULT):
    config = ConfigParser(inline_comment_prefixes=(";",), interpolation=None)
    with open(path, encoding="utf-8-sig") as stream:
        config.read_file(stream)
    return validate(config)


def validate(config):
    """现场设置编辑与文件启动共用检查。"""
    link, radar, video = config["link"], config["radar"], config["video"]
    planes, colors, screen = config["planes"], config["colors"], config["display"]
    for section in (video, radar, screen):
        check(section.getboolean("verified") is not None, section.name + " 缺少实测标记")
    check(link["port"] and radar["port"] and link["port"] != radar["port"], "车板和雷达需要各自的端口")
    bounded(link, "baud", 9600, 460800)
    bounded(radar, "node", 1, 254)
    for key in ("swap_xy", "flip_x", "flip_y"):
        check(radar.getboolean(key) is not None, "雷达参数缺失 " + key)
    for key in ("bias_x", "bias_y"):
        bounded(radar, key, -2400, 2400)

    check(video["front"] and video["hand"] and video["front"] != video["hand"], "请分配两路相机")
    width = bounded(video, "width", 160, 4096)
    height = bounded(video, "height", 120, 4096)
    bounded(video, "fps", 1, 120)
    bounded(video, "max_age_ms", 10, 500)
    bounded(video, "still_frames", 2, 15)
    bounded(video, "still_px", 0, 30)
    bounded(video, "max_offset_px", 1, max(width, height))
    bounded(video, "min_fill", 40, 100)
    for name in COLORS:
        limits = vector(colors, name)
        check(len(limits) in (6, 12), name + " 需要一到两对 HSV 范围")
        for i in range(0, len(limits), 6):
            for channel, ceiling in enumerate((179, 255, 255)):
                check(0 <= limits[i + channel] <= limits[i + channel + 3] <= ceiling, name + " HSV 上下限错误")
    for name in PLANES:
        x, y, small, large = vector(planes, name)
        check(0 <= x < width and 0 <= y < height and 4 <= small < large <= min(width, height)//2,
              name + " 中心或半径越界")
    check(vector(planes, "base")[3] < vector(planes, "top")[2], "下层与上层的半径区间必须可区分")
    for zone in ("process_deg", "store_deg"):
        bounded(planes, zone, -360, 360)
    bounded(planes, "digit_score", 20, 100)
    bounded(planes, "digit_margin", 1, 80)
    bounded(planes, "hough_threshold", 5, 255)
    bounded(screen, "width", 320, 4096)
    bounded(screen, "height", 180, 4096)
    bounded(screen, "code_px", 12, 400)
    bounded(screen, "count_px", 12, 400)
    check(screen.getboolean("fullscreen") is not None, "缺少全屏设置")
    return config


def require_measured(config):
    missing = [key for key in ("radar", "video", "display") if not config[key].getboolean("verified")]
    check(not missing, "实车服务需先实测并确认 " + ", ".join(missing))
