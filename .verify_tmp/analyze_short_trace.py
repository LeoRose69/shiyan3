"""只读分析短程悬空往返 CSV。仅使用 Python 标准库，不启动控制程序。"""
import bisect
import csv
import math
import statistics
import sys
from pathlib import Path


def z_mm(q):
    """按 general_6s_new.cpp 的修正 DH 计算法兰 Z。"""
    b, c, d, e = map(math.radians, q[1:5])
    return (425 * math.cos(b) + 330 * math.cos(b + c) + 164 * math.cos(b + c + d)
            + 166.5 * math.sin(e) * math.sin(b + c + d))


def equivalent_lag(rows, joint):
    # 只适用于命令角单调且变化明显的单程。此值含摩擦、伺服和采样影响。
    angle = [float(r[f"qcmd_deg_{joint}"]) for r in rows]
    times = [float(r["t_ms"]) for r in rows]
    if abs(angle[-1] - angle[0]) < 0.05:
        return None
    sign = 1 if angle[-1] > angle[0] else -1
    angle = [sign * a for a in angle]
    if any(a > b for a, b in zip(angle, angle[1:])):
        return None
    delays = []
    for row in rows:
        if not 500 <= int(row["k"]) <= 4650:
            continue
        a = sign * float(row[f"qfb_deg_{joint}"])
        i = bisect.bisect_left(angle, a)
        if 0 < i < len(angle) and angle[i] > angle[i - 1]:
            frac = (a - angle[i - 1]) / (angle[i] - angle[i - 1])
            delays.append(float(row["t_ms"]) - times[i - 1] - frac * (times[i] - times[i - 1]))
    return round(statistics.median(delays), 1) if delays else None


def analyze(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        data = list(csv.DictReader(f))
    if not data or len({(r["mode"], r["source"]) for r in data}) != 1:
        raise ValueError("缺少单一来源记录")
    axis = data[0]["mode"]
    if axis not in ("X", "Y") or data[0]["source"] != "ethercat":
        raise ValueError("仅分析真机 X/Y 悬空记录")
    print(path, len(data), "EtherCAT", axis)
    key = axis + "fb_mm"
    start = float(data[0][key])
    for r in data:
        for kind in ("cmd", "fb"):
            q = [float(r[f"q{kind}_deg_{i}"]) for i in range(1, 7)]
            if not abs(z_mm(q) - float(r["Z" + kind + "_mm"])) < 0.00001:
                raise ValueError("关节正解与记录不符，请核实机型及模型")
        if not abs(float(r["Zfb_mm"]) - float(r["Zcmd_mm"]) - float(r["dZ_mm"])) < 1e-6:
            raise ValueError("Z 偏差与记录不符")
    if any(r["phase"] in {"trip", "after_stop"} for r in data):
        print("已触发保护，以下仅列已有数据。")
    for stroke in ("1", "2"):
        seg = [r for r in data if r["stroke"] == stroke]
        if not seg:
            continue
        moving = [r for r in seg if r["phase"] in ("move", "trip")]
        hold = [r for r in seg if r["phase"] == "hold"]
        if not moving:
            continue
        mid = [float(r["dZ_mm"]) for r in moving if 1 < float(r[key]) - start < 4]
        peak = max((float(r["dZ_mm"]) for r in moving), key=abs)
        print("+" if stroke == "1" else "-", axis, "peak_mm", peak,
              "mid_n", len(mid), "mid_mean_mm", round(statistics.mean(mid), 5) if mid else None,
              "hold_last_mm", hold[-1]["dZ_mm"] if hold else None,
              "J2/J3/J4_equivalent_ms", [equivalent_lag(moving, j) for j in (2, 3, 4)])


if __name__ == "__main__":
    for filename in sys.argv[1:]:
        analyze(filename)
