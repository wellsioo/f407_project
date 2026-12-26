"""车板只有一笔待完成的请求。慢速的锁图和图像计算不能阻塞心跳。"""
from concurrent.futures import ThreadPoolExecutor
from time import monotonic

from radar import scan_field


class Bridge:
    def __init__(self, settings, cameras, screen, scan=scan_field, heartbeat=None):
        self.settings = settings
        self.cameras = cameras
        self.screen = screen
        self.scan = scan
        self.heartbeat = heartbeat
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.last_ping = None
        self.last_tick = None
        self.request = None
        self.response = None
        self.job = None
        self.next_attempt = 0.0

    def reset(self):
        if self.job:
            self.job.cancel()
        self.request = self.job = self.response = None
        self.next_attempt = 0.0

    def accept(self, request, now):
        if request.command == "PING":
            tick = int(request.arguments[0])
            if (self.last_ping is None or now - self.last_ping > 1.2
                    or (tick - self.last_tick) % (1 << 32) > 0x7FFFFFFF):
                # 车板复位后会从小序号重新开始，不沿用上一轮雷达地图。
                self.reset()
            self.last_ping = now
            self.last_tick = tick
            probe = self.cameras.healthy if self.heartbeat is None else self.heartbeat
            if probe():
                return request.answer("PONG " + request.arguments[0])
            return None
        if self.last_ping is None or now - self.last_ping > 1.2:
            return None
        if request == self.request:
            return self.response  # 重发同一条应答，绝不重复扫描
        if self.request is not None:
            diff = (request.ticket - self.request.ticket) % (1 << 32)
            if not 0 < diff < 0x80000000:
                return None
        self.reset()
        self.request = request
        self.received_at = now
        if request.command == "SHOW":
            try:
                self.screen.show(request.arguments)
                self.response = request.answer("SHOWN")
            except Exception as exc:
                print("显示失败", exc, flush=True)
                self.response = request.answer("ERR display")
            return self.response
        return self.poll(now)

    def map_payload(self, zone):
        obstacles = self.scan(self.settings["radar"], zone)
        if len(obstacles) > 24:
            raise ValueError("障碍数量超过地图容量")
        payload = f"MAP {zone} {len(obstacles)}"
        for x, y in obstacles:
            payload += f" {x} {y}"
        return payload

    def poll(self, now):
        if not self.request or self.response:
            return None
        if now - self.last_ping > 1.2:
            self.reset()
            return None
        is_map = self.request.command == "MAP"
        if self.job is None:
            if now < self.next_attempt:
                return None
            if is_map:
                self.job = self.pool.submit(self.map_payload, int(self.request.arguments[0]))
            else:
                self.job = self.pool.submit(self.cameras.process, self.request, self.received_at)
        if not self.job.done():
            return None
        try:
            payload = self.job.result()
        except Exception as exc:
            print(self.request.command, exc, flush=True)
            payload = "ERR radar" if is_map else "ERR camera"
        self.job = None
        if payload is None:
            # 尚无新画面或者码不可读，保留请求，截止时间由 F407 决定。
            self.next_attempt = now + 0.010
            return None
        self.response = self.request.answer(payload)
        return self.response

    def close(self):
        self.reset()
        self.pool.shutdown(wait=True)


def serve(port, bridge, reader):
    while True:
        data = port.read(min(512, port.in_waiting or 1))
        for request in reader.feed(data):
            response = bridge.accept(request, monotonic())
            if response:
                port.write(response)
        response = bridge.poll(monotonic())
        if response:
            port.write(response)
        bridge.screen.refresh()
