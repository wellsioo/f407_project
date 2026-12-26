"""CY-Lidar01 协议 6。只选择区域和采集，不保存位姿、不修改雷达配置。"""
from binascii import crc_hqx
from struct import pack, unpack, unpack_from
from time import monotonic

HELLO, HEARTBEAT, STOP, SELECT_ZONE, SCAN_LOCKED, GET_SAVED = 1, 2, 4, 5, 7, 0x13
INFO, ACK, STATUS, RESULT, STATS, ERROR, GRID, SAVED = 0x81, 0x82, 0x83, 0x87, 0x89, 0x8A, 0x8D, 0x8E


class RadarError(RuntimeError):
    pass


def require(condition, reason):
    if not condition:
        raise RadarError(reason)


def encode(node, command, sequence, payload=b""):
    """协议最大原始帧 235 字节，COBS 无须拆分超过 254 字节的段。"""
    valid_node = 1 <= node <= 254 or (node == 0 and command == STOP and not payload)
    require(valid_node and len(payload) <= 224, "节点或载荷越界")
    raw = pack("<2sBBBHH", b"LR", 6, node, command, sequence, len(payload)) + payload
    raw += pack("<H", crc_hqx(raw, 0xFFFF))
    parts = (bytes([len(part) + 1]) + part for part in raw.split(b"\0"))
    return b"".join(parts) + b"\0"


def decode(segment, node):
    """输入不含末尾 00。坏帧直接丢弃，下一段重新同步。"""
    if len(segment) > 236:
        return None
    parts = []
    i = 0
    while i < len(segment):
        size = segment[i]
        if not size or i + size > len(segment):
            return None
        parts.append(segment[i + 1:i + size])
        i += size
    raw = b"\0".join(parts)
    if len(raw) < 11:
        return None
    magic, version, node_id, kind, _, size = unpack_from("<2sBBBHH", raw)
    if (magic, version, node_id) != (b"LR", 6, node) or size > 224 or len(raw) != size + 11:
        return None
    if crc_hqx(raw[:-2], 0xFFFF) != unpack_from("<H", raw, len(raw) - 2)[0]:
        return None
    return kind, raw[9:-2]


class Scan:
    """一笔 14 圈扫描。只有 ACK、进度、配套结果和锁定全部通过才可交付。"""

    def __init__(self):
        self.accepted = False
        self.progress = -1
        self.grid = None
        self.points = None
        self.sequence = None
        self.complete = False

    def accept(self, kind, data):
        if kind == ACK:
            require(len(data) == 2 and data[1] == 0, "雷达拒绝命令")
            if data[0] == SCAN_LOCKED:
                self.accepted = True
        if not self.accepted:
            return
        if kind == STATUS:
            require(len(data) == 5, "状态帧长度")
            state, mode, running, count, overflow = data
            require(not overflow and running <= 1, "扫描溢出或无效")
            if mode == 1 and state != 4:
                require(self.progress <= count <= 14, "圈数异常")
                self.progress = count
            if state == 4 and mode in (1, 4):
                require(self.progress == 14 and self.points is not None, "缺少完整扫描")
                self.complete = True
        elif kind == STATS:
            require(len(data) == 25 and not (data[-1] & 3), "点云溢出")
        elif kind == GRID:
            require(self.grid is None and self.progress == 14 and len(data) >= 5, "无完整圈数或格号")
            self.sequence, count = unpack_from("<IB", data)
            self.grid = data[5:]
            require(len(self.grid) == count and all(x < 25 or x == 255 for x in self.grid),
                    "格号数据不完整")
        elif kind == RESULT:
            require(self.points is None and self.grid is not None and len(data) >= 8, "缺少配套方格")
            sequence, frames, locked, overflow, count = unpack_from("<IBBBB", data)
            require(sequence == self.sequence and (frames, locked, overflow) == (14, 1, 0),
                    "扫描序号、圈数或锁定状态错误")
            require(len(data) == 8 + 8 * count and count == len(self.grid) and count <= 24,
                    "障碍数不一致或超过 F407 地图容量")
            points = []
            for i in range(count):
                x, y, hits, confidence, point_count = unpack_from("<hhBBH", data, 8 + i*8)
                require(0 < hits <= 14 and confidence <= 100 and point_count > 0, "障碍记录无效")
                # 0xFF 是配置格外的有效坐标。保留低置信度点，不将其视为畅通。
                points.append((x, y))
            self.points = points


def transform(points, settings):
    """将厂商坐标转成命题图左下角坐标。用三个不共线的已知点实测后启用。"""
    require(settings.getboolean("verified"), "雷达位姿与坐标系尚未确认")
    output = []
    for x, y in points:
        if settings.getboolean("swap_xy"):
            x, y = y, x
        x = (2400 - x if settings.getboolean("flip_x") else x) + settings.getint("bias_x")
        y = (2400 - y if settings.getboolean("flip_y") else y) + settings.getint("bias_y")
        require(0 <= x <= 2400 and 0 <= y <= 2400, "转换后坐标越界")
        output.append((x, y))
    return output


class Radar:
    def __init__(self, port, node):
        self.port = port
        self.node = node
        self.sequence = 0
        self.tail = bytearray()
        self.discard = False
        self.last_heartbeat = self.last_hello = monotonic()

    def send(self, command, data=b""):
        self.sequence = (self.sequence + 1) & 0xFFFF
        self.port.write(encode(self.node, command, self.sequence, data))
        if command == HELLO:
            self.last_hello = monotonic()

    def events(self, timeout, scanning=False):
        deadline = monotonic() + timeout
        last_progress = monotonic()
        while monotonic() < deadline:
            now = monotonic()
            if now - self.last_heartbeat >= 0.45:
                self.send(HEARTBEAT)
                self.last_heartbeat = now
            if scanning and now - last_progress > 3.5:
                raise RadarError("扫描进度静默超时")
            if scanning and now - self.last_hello >= 1.8:
                self.send(HELLO)
            for b in self.port.read(min(2048, self.port.in_waiting or 1)):
                if b:
                    if len(self.tail) < 236:
                        self.tail.append(b)
                    else:
                        self.discard = True
                    continue
                result = None if self.discard else decode(bytes(self.tail), self.node)
                self.tail.clear()
                self.discard = False
                if result:
                    kind, data = result
                    if kind == STATUS and len(data) == 5 and data[1] == 1 and data[3] <= 14:
                        last_progress = monotonic()
                    if kind == ERROR:
                        raise RadarError("雷达错误 " + data.hex())
                    yield kind, data
        raise RadarError("雷达事务超时")

    def exchange(self, cmd, response, data=b"", timeout=1.5):
        self.send(cmd, data)
        accepted = False
        result = None
        for kind, payload in self.events(timeout):
            if kind == ACK and len(payload) == 2 and payload[0] == cmd:
                require(payload[1] == 0, "雷达拒绝命令 " + hex(cmd))
                accepted = True
            elif kind == response:
                result = payload
            if accepted and result is not None:
                return result

    @staticmethod
    def check_info(payload):
        require(len(payload) == 13, "设备信息长度")
        _, _, protocol, zone, _, _, angle, running, _ = unpack("<BBBBhhHBH", payload)
        require(protocol == 6 and zone <= 2 and angle < 23040 and running <= 1, "协议版本或区域无效")
        return zone, running

    def stop(self):
        self.send(STOP)
        for kind, data in self.events(0.4):
            if (kind == ACK and data == bytes([STOP, 0])) or (kind == STATUS and len(data) == 5 and data[0] == 3):
                return

    def measure(self, zone):
        require(zone in (1, 2), "启停区无效")
        self.port.reset_input_buffer()
        current, running = self.check_info(self.exchange(HELLO, INFO, timeout=1.5))
        if running:
            self.stop()
        saved = self.exchange(GET_SAVED, SAVED)
        require(len(saved) >= 33 and len(saved) == 33 + saved[10] and saved[9] <= 1 and
                len(set(saved[33:])) == saved[10] and all(i < 25 for i in saved[33:]), "保存状态非法")
        if current != zone:
            info = self.exchange(SELECT_ZONE, INFO, bytes([zone]))
            require(self.check_info(info) == (zone, 0), "启停区确认失败")

        scan = Scan()
        self.send(SCAN_LOCKED)
        for kind, data in self.events(8.0, scanning=True):
            if kind == INFO:
                require(self.check_info(data)[0] == zone, "启动区发生变化")
            scan.accept(kind, data)
            if scan.complete:
                return scan.points


def measure_raw(settings, zone, confirm_stop=False):
    import serial
    with serial.Serial(settings["port"], 115200, timeout=0.015, write_timeout=0.25,
                       exclusive=True if confirm_stop else None) as port:
        radar = Radar(port, settings.getint("node"))
        try:
            points = radar.measure(zone)
        except BaseException:
            try:
                radar.stop()
            except (RadarError, OSError) as exc:
                print("停止雷达未得到确认", exc, flush=True)
            raise
        try:
            radar.stop()
        except (RadarError, OSError) as exc:
            if confirm_stop:
                raise RadarError("扫描完成，但停止雷达未得到确认") from exc
            print("停止雷达未得到确认", exc, flush=True)
        return points



def scan_field(settings, zone):
    require(settings.getboolean("verified"), "未确认雷达设置")
    return transform(measure_raw(settings, zone), settings)
