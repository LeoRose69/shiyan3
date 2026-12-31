"""从已下载的短程记录对比 J2、J3。只读 CSV，输出汇总，无设备接口。"""
import csv
import math
import statistics
import sys
from pathlib import Path

from analyze_short_trace import equivalent_lag

STEP = 360.0 / 2**19


def metrics(rows, j):
    n = sum(r["phase"] == "move" for r in rows)
    t = [float(r["t_ms"]) for r in rows]
    c = [float(r[f"qcmd_deg_{j}"]) for r in rows]
    f = [float(r[f"qfb_deg_{j}"]) for r in rows]
    if not (n >= 4 and len(rows) > n and t[-1] - t[n - 1] >= 480):
        raise ValueError("未完整记录往返运动和端点观察")
    if not all(0 < b - a < 15 for a, b in zip(t, t[1:])):
        raise ValueError("时间戳不连续")
    if any(r["phase"] != ("move" if i < n else "hold") for i, r in enumerate(rows)):
        raise ValueError("阶段异常，请检查停止记录")
    if not all(math.isfinite(v) for col in (t, c, f) for v in col):
        raise ValueError("记录包含非有限数值")
    if max(abs(v - c[-1]) for v in c[n - 1:]) > 1e-6:
        raise ValueError("端点目标不稳定")
    sign = 1 if c[-1] > c[0] else -1

    # 启动指标为相对各自初始值，连续三个样本沿运动方向至少移动五个编码器计数。
    def onset(q):
        return next(t[i] for i in range(n - 2)
                    if min(sign * (v - q[0]) for v in q[i:i+3]) >= 5 * STEP - 1e-7)

    mid = [i for i in range(n) if 1000 <= int(rows[i]["k"]) <= 4100]
    if len(mid) < 290:
        raise ValueError("不符合 5 mm、1 mm/s 短程数据")
    a, b = mid[0], mid[-1]
    velocity = abs(c[b] - c[a]) * 1000 / (t[b] - t[a])
    med = statistics.median(abs(c[i] - f[i]) for i in mid)
    # 停车从 k 到达末点起计，不等同于物理停止。只在此记录的观察期内判断。
    def settle(counts):
        last_out = max((i for i in range(n - 1, len(rows))
                        if abs(f[i] - c[-1]) > counts * STEP + 1e-7), default=n-2)
        return round(t[last_out + 1] - t[n-1]) if last_out + 1 < len(t) else None

    # 匹配 axis.cpp 对目标角作向零截断，检查 19 位量化能解释的误差上限。
    zero, direction = {2: (142.877884, -1), 3: (70.585785, 1)}[j]
    def quantize(deg):
        return (int((deg * direction + zero) / STEP) * STEP - zero) / direction

    if any(abs((v * direction + zero) / STEP - round((v * direction + zero) / STEP)) > 0.001 for v in f):
        raise ValueError("反馈与本机编码器配置不符")
    quantized_med = statistics.median(abs(quantize(c[i]) - f[i]) for i in mid)
    return [f"J{j}", round(f[-1] - f[0], 6), round(onset(f) - onset(c)),
            round(velocity, 6), round(med, 6), round(med / STEP, 1), equivalent_lag(rows[:n], j),
            settle(5), settle(4), settle(8), round(quantized_med, 6)]


def process(path, out):
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        data = list(csv.DictReader(f))
    axis = data[0]["mode"]
    if axis not in ("X", "Y") or not all(r["source"] == "ethercat" and r["mode"] == axis for r in data):
        raise ValueError("需同一方向的 EtherCAT 记录")
    if {r["stroke"] for r in data} != {"1", "2"}:
        raise ValueError("必须包含两段")
    for s in ("1", "2"):
        rows = [r for r in data if r["stroke"] == s]
        for j in (2, 3):
            out.writerow([("+" if s == "1" else "-") + axis] + metrics(rows, j))


if __name__ == "__main__":
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow("direction,joint,travel_deg,onset_gap_ms,cmd_speed_abs_deg_s,median_abs_err_deg,"
                    "median_abs_err_counts,equiv_lag_ms,within_5_counts_ms,within_4_counts_ms,"
                    "within_8_counts_ms,median_abs_err_quantized_deg".split(","))
    for name in sys.argv[1:]:
        process(name, writer)
