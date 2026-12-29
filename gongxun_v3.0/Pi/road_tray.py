"""Physical tray contents in slot order 1, 2, 3. Zero means empty."""
from threading import Lock


class Tray:
    def __init__(self, path=None):
        self.path = path
        self.lock = Lock()
        self.slots = "000"
        if path is not None and path.exists():
            self.slots = path.read_text(encoding="ascii").strip()
            colors = self.slots.replace("0", "")
            if (len(self.slots) != 3 or any(c not in "123456" for c in colors)
                    or len(set(colors)) != len(colors)):
                raise ValueError("车槽记录损坏，请核对实物和存档")

    def request(self, args=None):
        with self.lock:
            if args is None:
                return "TRAY " + self.slots
            if args["before"] != self.slots:
                raise ValueError("车槽记录已改变，请重新读取")
            op = args["op"]
            slots = list(self.slots)
            if op == "clear":
                slots = list("000")
            else:
                i = int(args["slot"]) - 1
                color = args["color"]
                if not 0 <= i < 3 or len(color) != 1 or color not in "123456":
                    raise ValueError("车槽号或颜色编号无效")
                if op == "place":
                    if slots[i] != color:
                        raise ValueError("出槽颜色不匹配")
                    slots[i] = "0"
                elif op in ("load", "take"):
                    if slots[i] != "0" or color in slots:
                        raise ValueError("车槽已占用或颜色重复")
                    if op == "load" and ("0" in slots[i+1:] or any(c != "0" for c in slots[:i])):
                        raise ValueError("转盘入槽顺序必须为 3、2、1")
                    slots[i] = color
                else:
                    raise ValueError("未知车槽操作")
            updated = "".join(slots)
            if self.path is not None:
                self.path.parent.mkdir(parents=True, exist_ok=True)
                temp = self.path.with_suffix(".tmp")
                temp.write_text(updated+"\n", encoding="ascii")
                temp.replace(self.path)
            self.slots = updated
            return "TRAY " + updated
