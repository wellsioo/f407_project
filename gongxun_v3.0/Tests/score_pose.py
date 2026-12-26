"""Score independent tape/protractor measurements, grouped by test conditions."""
import csv
import math
import sys
from collections import defaultdict
from statistics import mean


def summarize(values):
    return (mean(values), mean(map(abs, values)),
            math.sqrt(mean(x*x for x in values)), max(map(abs, values)))


def score(path):
    groups = defaultdict(lambda: defaultdict(list))
    with open(path, encoding="utf-8-sig", newline="") as stream:
        for line, row in enumerate(csv.DictReader(stream), 2):
            def number(key):
                v = float(row[key])
                if not math.isfinite(v):
                    raise ValueError(key)
                return v

            try:
                action = row["action"].strip().lower()
                mode, load = row["mode"].strip(), row["load"].strip()
                target, est, actual = map(number, ("target", "estimate", "actual"))
                rpm = number("rpm")
                if not mode or not load or rpm <= 0 or target <= 0:
                    raise ValueError("mode/load/rpm/target")
                g = groups[mode, action, load, rpm, target]
                if action in ("cw", "ccw"):
                    # Measured angles must retain their sign and complete revolutions.
                    goal = target if action == "ccw" else -target
                    g["航向估计 °"].append(est-actual)
                    g["转角控制 °"].append(actual-goal)
                elif action in ("f", "b", "l", "r"):
                    cross = number("actual_cross_mm")
                    est_cross = number("estimated_cross_mm")
                    g["沿程估计 mm"].append(est-actual)
                    g["横偏估计 mm"].append(est_cross-cross)
                    g["沿程控制 mm"].append(actual-target)
                    g["垂直偏移 mm"].append(cross)
                    g["定位误差 mm"].append(math.hypot(est-actual, est_cross-cross))
                    g["停车误差 mm"].append(math.hypot(actual-target, cross))
                    g["停车偏航 °"].append(number("actual_yaw_deg"))
                else:
                    raise ValueError("action")
            except (ValueError, TypeError, KeyError, AttributeError) as exc:
                raise SystemExit(f"第 {line} 行有误，请核对列名、单位和数值 ({exc})") from exc
    if not groups:
        raise SystemExit("没有记录，请先填写实车测量值。")
    for key, metrics in sorted(groups.items()):
        print("\n%s / %s / %s / %g RPM / 目标 %g" % key)
        print("指标                 次数    均值     MAE     RMSE   最大绝对值")
        for name, vals in metrics.items():
            print(f"{name:16} {len(vals):3}" + "".join(f"{x:8.2f}" for x in summarize(vals)))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("python Tests/score_pose.py <实测.csv>")
    score(sys.argv[1])
