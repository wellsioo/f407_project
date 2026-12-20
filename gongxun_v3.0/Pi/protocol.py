"""车载两板间的文本帧。调试串口和电机协议都不经过这里。"""
from binascii import crc_hqx
from dataclasses import dataclass
import re


def valid_code(code):
    if not re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", code):
        return False
    groups = code.split("+")
    return all(len(set(g)) == 3 for g in groups) and set(groups[0]) == set(groups[2])


def frame(body):
    data = body.encode("ascii")
    if len(data) > 313 or any(b < 32 or b > 126 for b in data):
        raise ValueError("帧长度或字符无效")
    return data + f"*{crc_hqx(data, 0xFFFF):04X}\n".encode("ascii")


@dataclass(frozen=True)
class Request:
    ticket: int
    command: str
    arguments: tuple

    def answer(self, payload):
        return frame(f"R {self.ticket} {payload}")


def parse(raw):
    """坏帧和未知请求不执行。业务字段在交给相机或雷达之前校验。"""
    try:
        body, checksum = raw.rstrip(b"\r\n").rsplit(b"*", 1)
        if checksum != f"{crc_hqx(body, 0xFFFF):04X}".encode() or len(body) > 111:
            return None
        prefix, ticket, cmd, *args = body.decode("ascii").split(" ")
        if prefix != "Q" or not ticket.isdecimal() or int(ticket) > 0xFFFFFFFF:
            return None
        if cmd == "PING":
            if int(ticket) or len(args) != 1 or not args[0].isdecimal() or int(args[0]) > 0xFFFFFFFF:
                return None
        elif not int(ticket):
            return None
        elif cmd == "MAP":
            if args not in (["1"], ["2"]):
                return None
        elif cmd == "QR":
            if args:
                return None
        elif cmd == "WATCH":
            kind, place, slot, color, batch = args
            if kind not in ("aim", "slot", "verify") or place not in ("raw", "tray", "process", "store", "stack"):
                return None
            if slot not in ("1", "2", "3") or not re.fullmatch("[0-6]", color) or batch not in ("1", "2"):
                return None
            if color == "0" and (place not in ("process", "store") or kind != "aim"):
                return None
        elif cmd == "SHOW":
            code, picked, placed, state = args
            is_fault = bool(re.fullmatch(r"fault:E\d{2}", state))
            if not (valid_code(code) or (is_fault and code == "---+---+---+---")):
                return None
            if not all(s.isdecimal() and int(s) <= 12 for s in (picked, placed)):
                return None
            if state not in ("run", "trial", "finish") and not is_fault:
                return None
        else:
            return None
        return Request(int(ticket), cmd, tuple(args))
    except (ValueError, UnicodeError):
        return None


class Reader:
    def __init__(self):
        self.tail = bytearray()
        self.discard = False

    def feed(self, data):
        for byte in data:
            if byte in (10, 13):
                request = None if self.discard else parse(bytes(self.tail))
                self.discard = False
                self.tail.clear()
                if request:
                    yield request
            elif len(self.tail) >= 128:
                self.discard = True
            elif not self.discard:
                self.tail.append(byte)
