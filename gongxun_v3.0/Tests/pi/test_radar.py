"""只在内存中接收雷达帧，包含厂商《雷达调用与使用说明》V1.3 第 14 节向量。"""
import sys
import unittest
from contextlib import nullcontext
from struct import pack
from types import SimpleNamespace
from unittest.mock import patch

import radar
from settings import load


class FakeSerial:
    """用 7 字节一块的连续数据覆盖握手、切区、扫描和停止。"""
    def __init__(self):
        self.rx = bytearray()
        self.commands = []
        self.zone = 0

    def reset_input_buffer(self):
        self.rx.clear()

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        size = min(n, 7)
        data = self.rx[:size]
        del self.rx[:size]
        return bytes(data)

    def write(self, message):
        command, data = radar.decode(message[:-1], 1)
        self.commands.append(command)
        if command == radar.HEARTBEAT:
            return
        if command == radar.SELECT_ZONE:
            self.zone = data[0]

        def send(event, payload):
            self.rx.extend(radar.encode(1, event, 42, payload))

        info = pack("<BBBBhhHBH", 1, 37, 6, self.zone, 150, 150, 0, 0, 0)
        if command == radar.HELLO:
            self.rx.extend(b"bad\x00" + b"a"*260 + b"\x00")
            send(radar.INFO, info)
        if command == radar.GET_SAVED:
            send(radar.SAVED, bytes(33))
        send(radar.ACK, bytes([command, 0]))
        if command == radar.SELECT_ZONE:
            send(radar.INFO, info)
        if command == radar.SCAN_LOCKED:
            for count in range(15):
                send(radar.STATUS, bytes([2, 1, 1, count, 0]))
            send(radar.GRID, pack("<IBB", 99, 1, 255))
            send(radar.RESULT, pack("<IBBBBhhBBH", 99, 14, 1, 0, 1, 220, 1200, 10, 87, 50))
            send(radar.STATUS, bytes([4, 4, 0, 14, 0]))


class RadarTest(unittest.TestCase):
    def test_vectors(self):
        cases = [
            (1, radar.HELLO, 0, b"", "064C5206010101010103ADF800"),
            (1, radar.SELECT_ZONE, 1, b"\x02", "074C520601050102010402957800"),
            (0, radar.STOP, 2, b"", "044C5206030402010103327300"),
        ]
        for node, kind, seq, data, wire in cases:
            raw = bytes.fromhex(wire)
            self.assertEqual(radar.encode(node, kind, seq, data), raw)
            self.assertEqual(radar.decode(raw[:-1], node), (kind, data))
            self.assertIsNone(radar.decode(raw[:-1], 7))
            broken = bytearray(raw[:-1])
            broken[-1] ^= 8
            self.assertIsNone(radar.decode(broken, node))

    def test_complete_transaction(self):
        for zone in (1, 2):
            port = FakeSerial()
            scanner = radar.Radar(port, 1)
            self.assertEqual(scanner.measure(zone), [(220, 1200)])
            scanner.stop()
            self.assertEqual(port.zone, zone)
            self.assertEqual(port.commands, [1, 19, 5, 7, 4])

    def test_field_scan_requires_stop_confirmation(self):
        settings = load()["radar"]
        opened = []

        def open_serial(port, baud, **options):
            opened.append(options)
            return nullcontext(FakeSerial())

        with patch.dict(sys.modules, serial=SimpleNamespace(Serial=open_serial)):
            self.assertEqual(radar.measure_raw(settings, 1, confirm_stop=True), [(220, 1200)])
            self.assertTrue(opened[0]["exclusive"])
            with patch.object(radar.Radar, "stop", side_effect=radar.RadarError("模拟未应答")):
                with self.assertRaisesRegex(radar.RadarError, "未得到确认"):
                    radar.measure_raw(settings, 1, confirm_stop=True)

    @staticmethod
    def ready():
        scan = radar.Scan()
        scan.accept(radar.ACK, bytes([7, 0]))
        scan.accept(radar.STATUS, bytes([2, 1, 1, 14, 0]))
        return scan

    def test_empty_map_and_transform(self):
        scan = self.ready()
        scan.accept(radar.GRID, pack("<IB", 300, 0))
        scan.accept(radar.RESULT, pack("<IBBBB", 300, 14, 1, 0, 0))
        self.assertFalse(scan.complete)
        scan.accept(radar.STATUS, bytes([4, 4, 0, 14, 0]))
        self.assertTrue(scan.complete)
        self.assertEqual(scan.points, [])
        config = load()["radar"]
        with self.assertRaises(radar.RadarError):
            radar.transform([], config)
        config["verified"] = "yes"
        self.assertEqual(radar.transform([(150, 170)], config), [(2250, 170)])
        config["flip_y"] = config["swap_xy"] = "yes"
        config["bias_y"] = "-5"
        self.assertEqual(radar.transform([(150, 170)], config), [(2230, 2245)])
        with self.assertRaises(radar.RadarError):
            radar.transform([(2600, 0)], config)

    def test_reject_incomplete_or_dangerous_map(self):
        for kind, data in [(radar.ACK, bytes([7, 1])), (radar.STATUS, bytes([2, 1, 1, 14, 1])),
                           (radar.STATS, bytes(24) + b"\x01"), (radar.GRID, pack("<IBB", 1, 1, 25)),
                           (radar.STATUS, bytes([4, 4, 0, 14, 0])),
                           (radar.RESULT, pack("<IBBBB", 1, 14, 1, 0, 0))]:
            with self.assertRaises(radar.RadarError):
                self.ready().accept(kind, data)
        for seq, scans, locked, overflow, count in [
                (2, 14, 1, 0, 0), (1, 13, 1, 0, 0), (1, 14, 0, 0, 0),
                (1, 14, 1, 1, 0), (1, 14, 1, 0, 25)]:
            scan = self.ready()
            scan.accept(radar.GRID, pack("<IB", 1, count) + bytes(count))
            with self.assertRaises(radar.RadarError):
                scan.accept(radar.RESULT, pack("<IBBBB", seq, scans, locked, overflow, count) + bytes(8*count))
