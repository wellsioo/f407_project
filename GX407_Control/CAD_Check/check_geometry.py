"""Read-only cross-check of desktop assembly evidence. No serial or firmware writes."""
import argparse
import hashlib
import json
import math
from pathlib import Path


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def check(root):
    model = root / "2027工创赛.SLDASM"
    digest = hashlib.sha256(model.read_bytes()).hexdigest()
    audit = root / "说明/串口屏支架易打印改型_20261207/17_磁盘重开及上下板原件保护验收.json"
    if digest not in audit.read_text(encoding="utf-8-sig").lower():
        raise ValueError("总装版本变化，请重新核对历史记录。")
    path = root / "说明/放料对中修正_20261128/核验数据"
    cups = load(path / "table-index.json")["indices"]
    if len(cups)!=3:
        raise ValueError("料盘数量不符")
    angles = [math.degrees(math.atan2(*row["cup_local_point_m"][1::-1])) % 360
              for row in cups]
    delta = [abs(math.remainder(b-a,360)) for a,b in zip(angles,angles[1:])]
    if any(abs(a-90)>0.01 for a in delta):
        raise ValueError("三盘分度变化")
    material = load(path / "最终总装对中与引用.json")["material"]
    x,y,z = material["grasp_center_mm"]
    bottom = material["material_bottom_mm"][1]
    error = max(math.dist((x,z), (row["center_world_mm"][0],row["center_world_mm"][2]))
                for row in cups)
    if error>0.01 or abs(y-bottom-57.5)>0.01:
        raise ValueError("对中点或夹持高度与历史记录不符")
    print("Desktop assembly SHA-256",digest)
    print("Tray increments (deg)",[round(a,3) for a in delta])
    print(f"Historical X/Y/Z (mm) {x:.3f} {y:.3f} {z:.3f}, jaw lower edge {y-bottom-5:.3f} above base")
    print("Fore-aft rack (mm -> pinion deg), historical pitch diameter 20 mm")
    for mm in (0,25,50,75,100):
        print(f"{mm:3} -> {-math.degrees(mm/10):9.3f}")
    print("Offline geometry only. No actuator commands.")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--root",type=Path,default=Path.home()/"Desktop/2027智能搬运小车")
    check(parser.parse_args().root)
