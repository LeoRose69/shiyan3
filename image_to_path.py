#!/usr/bin/env python3
"""把黑白线稿图片转换为机器人绘图 CSV。

输入图片先被二值化并细化为（约）1 像素宽的中心线，随后按连通路径拆成
一笔一笔的轨迹，简化并重采样，最后映射到固定纸面坐标。

坐标约定：
  * 图片 X 向右增大，对应机器人纸面局部 X 向右增大；
  * 图片 Y 向下增大，对应机器人纸面局部 Y 向下减小（所以输出时翻转）；
  * 输出的 x_mm/y_mm 已经加上纸面中心，不包含落笔/抬笔的 Z。

依赖：优先使用 OpenCV，其次 Pillow；本地测试也支持 PPM/PGM。
工控机上已有 OpenCV 时无需联网安装。
"""

import argparse
import binascii
import csv
import math
import struct
import sys
import zlib
from pathlib import Path

import numpy as np

try:
    import cv2
except Exception:
    cv2 = None


# ---------------------------------------------------------------------------
# 图片读取
# ---------------------------------------------------------------------------

def _ppm_tokens(data: bytes, needed: int):
    tokens = []
    i = 0
    n = len(data)
    while len(tokens) < needed:
        while i < n and chr(data[i]).isspace():
            i += 1
        if i < n and data[i] == 35:  # '#'
            while i < n and data[i] not in (10, 13):
                i += 1
            continue
        start = i
        while i < n and not chr(data[i]).isspace():
            i += 1
        if start == i:
            break
        tokens.append(data[start:i].decode("ascii"))
    return tokens, i


def load_ppm_pgm(path: Path) -> np.ndarray:
    data = path.read_bytes()
    tokens, idx = _ppm_tokens(data, 4)
    if len(tokens) < 4 or tokens[0] not in ("P6", "P5", "P3", "P2"):
        raise ValueError("不是 PPM/PGM 文件")
    magic = tokens[0]
    width = int(tokens[1])
    height = int(tokens[2])
    maxval = int(tokens[3])
    channels = 3 if magic in ("P6", "P3") else 1
    count = width * height * channels

    if magic in ("P6", "P5"):
        if idx < len(data) and chr(data[idx]).isspace():
            idx += 1  # 头部与二进制数据之间只有一个空白分隔符
        if maxval > 255:
            raw = np.frombuffer(data[idx:idx + count * 2], dtype=">u2")
            if raw.size < count:
                raise ValueError("PPM/PGM 数据不完整")
            vals = raw.astype(np.float32) * (255.0 / float(maxval))
        else:
            raw = np.frombuffer(data[idx:idx + count], dtype=np.uint8)
            if raw.size < count:
                raise ValueError("PPM/PGM 数据不完整")
            vals = raw.astype(np.float32) * (255.0 / float(maxval)) if maxval != 255 else raw.astype(np.float32)
    else:
        vals = np.array([int(x) for x in data[idx:].split()[:count]], dtype=np.float32)
        if vals.size < count:
            raise ValueError("PPM/PGM 数据不完整")
        vals = vals * (255.0 / float(maxval))

    if channels == 3:
        img = vals[:count].reshape(height, width, 3)
        gray = img[:, :, 0] * 0.299 + img[:, :, 1] * 0.587 + img[:, :, 2] * 0.114
    else:
        gray = vals[:count].reshape(height, width)
    return np.clip(np.rint(gray), 0, 255).astype(np.uint8)


def _downscale_slice(gray: np.ndarray, max_dim: int = 2400) -> np.ndarray:
    h, w = gray.shape[:2]
    m = max(h, w)
    if m <= max_dim:
        return gray
    step = int(math.ceil(m / float(max_dim)))
    return gray[::step, ::step].copy()


def load_gray(path: Path) -> np.ndarray:
    suffix = path.suffix.lower()
    if suffix in (".ppm", ".pgm"):
        return _downscale_slice(load_ppm_pgm(path))

    if cv2 is not None:
        img = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        if img is None:
            raise ValueError("OpenCV 无法读取图片（文件损坏或格式不支持）")
        if img.ndim == 3 and img.shape[2] == 4:
            alpha = img[:, :, 3:4].astype(np.float32) / 255.0
            img = img[:, :, :3].astype(np.float32) * alpha + 255.0 * (1.0 - alpha)
            img = np.clip(img, 0, 255).astype(np.uint8)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        if max(gray.shape) > 2400:
            scale = 2400.0 / max(gray.shape)
            gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        return gray

    try:
        from PIL import Image
    except Exception:
        # 无 OpenCV/Pillow 时再试纯 PPM/PGM（便于本地离线测试）
        try:
            return _downscale_slice(load_ppm_pgm(path))
        except Exception as exc:
            raise RuntimeError(
                "缺少图片读取依赖：请在工控机上安装 python3-opencv 或 python3-pil"
            ) from exc

    with Image.open(path) as im:
        if im.mode in ("RGBA", "LA") or (im.mode == "P" and "transparency" in im.info):
            rgba = im.convert("RGBA")
            background = Image.new("RGBA", rgba.size, (255, 255, 255, 255))
            im = Image.alpha_composite(background, rgba).convert("L")
        else:
            im = im.convert("L")
        im.thumbnail((2400, 2400))
        return np.array(im)


# ---------------------------------------------------------------------------
# 二值化、去小噪点、细化
# ---------------------------------------------------------------------------

def otsu_threshold(gray: np.ndarray) -> int:
    hist = np.bincount(gray.ravel(), minlength=256).astype(np.float64)
    total = gray.size
    if total == 0:
        return 127
    prob = hist / float(total)
    omega = np.cumsum(prob)
    levels = np.arange(256, dtype=np.float64)
    mu = np.cumsum(prob * levels)
    mu_total = mu[-1]
    denom = omega * (1.0 - omega)
    valid = denom > 1e-12
    between = np.zeros(256, dtype=np.float64)
    between[valid] = ((mu_total * omega[valid] - mu[valid]) ** 2) / denom[valid]
    return int(np.argmax(between))


def remove_small_components(fg: np.ndarray) -> np.ndarray:
    if cv2 is None or not np.any(fg):
        return fg
    num, labels, stats, _ = cv2.connectedComponentsWithStats(
        fg.astype(np.uint8), connectivity=8
    )
    if num <= 1:
        return fg
    min_area = max(10, int(round(fg.size * 0.00002)))
    keep = np.zeros(num, dtype=bool)
    keep[0] = False
    for i in range(1, num):
        keep[i] = stats[i, cv2.CC_STAT_AREA] >= min_area
    out = keep[labels]
    return out if np.any(out) else fg


def neighbors8(img: np.ndarray):
    """返回 P2..P9 八邻域（从正北开始顺时针），均为 uint8 切片。"""
    p = np.pad(img, 1)
    return [
        p[:-2, 1:-1],   # P2 北
        p[:-2, 2:],     # P3 东北
        p[1:-1, 2:],    # P4 东
        p[2:, 2:],      # P5 东南
        p[2:, 1:-1],    # P6 南
        p[2:, :-2],     # P7 西南
        p[1:-1, :-2],   # P8 西
        p[:-2, :-2],    # P9 西北
    ]


def zhang_suen(fg: np.ndarray) -> np.ndarray:
    img = fg.astype(np.uint8).copy()
    for _ in range(10000):
        changed = False
        for step in (0, 1):
            ns = neighbors8(img)
            p2, p3, p4, p5, p6, p7, p8, p9 = ns
            seq = ns + [p2]
            transitions = np.zeros(img.shape, dtype=np.uint8)
            for i in range(8):
                transitions += ((seq[i] == 0) & (seq[i + 1] == 1)).astype(np.uint8)
            neigh_sum = sum(ns).astype(np.uint8)
            if step == 0:
                cond = (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0)
            else:
                cond = (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)
            remove = (img == 1) & cond & (neigh_sum >= 2) & (neigh_sum <= 6) & (transitions == 1)
            if np.any(remove):
                img[remove] = 0
                changed = True
        if not changed:
            break
    return img.astype(bool)


# ---------------------------------------------------------------------------
# 中心线追踪：把骨架像素变成一笔画路径
# ---------------------------------------------------------------------------

OFFSETS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def trace_segments(skel: np.ndarray):
    """像素链追踪：沿骨架逐像素连成整笔路径。

    旧做法按“度数不等于 2 的像素”切段，但斜线/圆弧的楼梯状骨架里这类像素
    非常多（实测上千个），会把圆和斜线切成几千段小碎片。这里改为贪心链追踪：
    从剩余骨架的端点出发，每一步优先走未访问的相邻像素，并按当前方向选
    最直的下一个像素；到交叉点时直行通过，支路留作下一笔。这样圆、直线和
    斜线都是一笔走完，只有真正的分叉处才会分笔。
    """
    points = set((int(y), int(x)) for y, x in np.column_stack(np.where(skel)))
    visited = set()
    segments = []

    def near_candidates(cur, radius):
        out = []
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dy == 0 and dx == 0:
                    continue
                q = (cur[0] + dy, cur[1] + dx)
                if q in points and q not in visited:
                    out.append(q)
        return out

    def pick_start():
        best = None
        best_key = None
        for p in points:
            if p in visited:
                continue
            deg = 0
            for dy, dx in OFFSETS:
                q = (p[0] + dy, p[1] + dx)
                if q in points and q not in visited:
                    deg += 1
            key = (deg, p)
            if best_key is None or key < best_key:
                best_key = key
                best = p
                if deg == 0:
                    break
        return best

    while True:
        start = pick_start()
        if start is None:
            break
        path = [start]
        visited.add(start)
        cur = start
        while True:
            if len(path) > 10 and max(abs(cur[0] - start[0]), abs(cur[1] - start[1])) <= 2:
                path.append(start)
                break
            cand = near_candidates(cur, 1)
            if not cand:
                cand = near_candidates(cur, 2)
            if not cand:
                break
            if len(path) >= 2:
                ref = path[max(0, len(path) - 4)]
                vy, vx = cur[0] - ref[0], cur[1] - ref[1]
                vlen = math.hypot(vy, vx)

                def score(q):
                    wy, wx = q[0] - cur[0], q[1] - cur[1]
                    wlen = math.hypot(wy, wx) or 1.0
                    cosang = (vy * wy + vx * wx) / (vlen * wlen) if vlen > 0 else 1.0
                    return (1.0 - cosang) + 0.05 * (wlen - 1.0)

                nxt = min(cand, key=lambda q: (score(q), q))
            else:
                nxt = min(cand)
            # 跳步(半径2)时把中间经过的骨架像素一并标记，避免留小碎片。
            # 同时标记沿途像素的八邻域（走廊）：楼梯状骨架旁常有未走的平行
            # 像素，不标记会残留成贴着主线的 1~5mm 碎笔，真机上会画成墨点。
            steps = max(abs(nxt[0] - cur[0]), abs(nxt[1] - cur[1]), 1)
            for i in range(steps + 1):
                mx = cur[0] + round((nxt[0] - cur[0]) * i / steps)
                my = cur[1] + round((nxt[1] - cur[1]) * i / steps)
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        q = (mx + dy, my + dx)
                        if q in points:
                            visited.add(q)
            path.append(nxt)
            cur = nxt
        if len(path) >= 2:
            segments.append(path)
    return segments


def prune_spur_segments(segments):
    """剪掉贴着主线的短碎笔。

    追踪楼梯状骨架时偶尔会留下紧贴主线的平行小段（实测在圆周上留下
    1.6~5.3mm 的碎笔，真机上会被画成一串墨点）。判定：像素长度不足
    40px，且至少 80% 的点在半径 2px 内邻近另一条更长（2 倍以上）的
    segment，则认为是主线旁的碎屑，丢弃。
    """
    if len(segments) <= 1:
        return segments
    owner = {}
    lengths = []
    for idx, seg in enumerate(segments):
        total = 0.0
        for a, b in zip(seg, seg[1:]):
            total += math.hypot(b[0] - a[0], b[1] - a[1])
        lengths.append(total)
        for p in seg:
            owner.setdefault(p, idx)
    keep = []
    for idx, seg in enumerate(segments):
        length = lengths[idx]
        if length >= 40.0:
            keep.append(seg)
            continue
        near = 0
        for y, x in seg:
            found = False
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    other = owner.get((y + dy, x + dx))
                    if other is not None and other != idx and lengths[other] > length * 2.0:
                        found = True
                        break
                if found:
                    break
            if found:
                near += 1
        if near >= max(1, int(0.8 * len(seg))):
            continue
        keep.append(seg)
    return keep if keep else segments


def split_sharp_corners(pts, threshold_deg=50.0, min_segment_mm=2.0):
    """在尖角处拆分子笔（机器人端不抬笔、原地停一下再转弯）。

    在 RDP 简化后的折线上计算每处顶点的转角，转角 ≥50° 且两侧都至少
    留 2mm 才拆。圆弧上相邻弦的转角只有约 10°，不会被误拆；房屋的
    直角、屋顶尖顶和三角顶点会被拆开，避免整笔用五次曲线把直角画圆。
    """
    if len(pts) < 3:
        return [pts]
    cum = [0.0]
    for a, b in zip(pts, pts[1:]):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    total = cum[-1]
    cos_threshold = math.cos(math.radians(threshold_deg))
    splits = []
    last = 0
    for i in range(1, len(pts) - 1):
        if cum[i] - cum[last] < min_segment_mm or total - cum[i] < min_segment_mm:
            continue
        ax, ay = pts[i - 1]
        bx, by = pts[i]
        cx, cy = pts[i + 1]
        v1x, v1y = bx - ax, by - ay
        v2x, v2y = cx - bx, cy - by
        n1 = math.hypot(v1x, v1y)
        n2 = math.hypot(v2x, v2y)
        if n1 < 1e-12 or n2 < 1e-12:
            continue
        cosang = (v1x * v2x + v1y * v2y) / (n1 * n2)
        if cosang <= cos_threshold:
            splits.append(i)
            last = i
    if not splits:
        return [pts]
    out = []
    start = 0
    for idx in splits:
        out.append(pts[start:idx + 1])
        start = idx
    out.append(pts[start:])
    return out


# ---------------------------------------------------------------------------
# 路径简化与重采样
# ---------------------------------------------------------------------------

def path_length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def rdp(pts, epsilon):
    if len(pts) <= 2:
        return list(pts)
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i0, i1 = stack.pop()
        if i1 <= i0 + 1:
            continue
        ax, ay = pts[i0]
        bx, by = pts[i1]
        dx, dy = bx - ax, by - ay
        line_len = math.hypot(dx, dy)
        best_i = -1
        best_d = -1.0
        for i in range(i0 + 1, i1):
            px, py = pts[i]
            if line_len < 1e-12:
                d = math.hypot(px - ax, py - ay)
            else:
                d = abs(dy * px - dx * py + bx * ay - by * ax) / line_len
            if d > best_d:
                best_d = d
                best_i = i
        if best_i > 0 and best_d > epsilon:
            keep[best_i] = True
            stack.append((i0, best_i))
            stack.append((best_i, i1))
    return [p for p, k in zip(pts, keep) if k]


def resample(pts, spacing):
    if len(pts) < 2:
        return list(pts)
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(1, int(math.ceil(dist / max(spacing, 1e-6))))
        for i in range(1, steps + 1):
            t = i / float(steps)
            p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > 1e-9:
                out.append(p)
    return out


# ---------------------------------------------------------------------------
# 预览图（纯 Python 写 PNG，不依赖额外库）
# ---------------------------------------------------------------------------

def _png_chunk(tag: bytes, data: bytes) -> bytes:
    return (struct.pack(">I", len(data)) + tag + data +
            struct.pack(">I", binascii.crc32(tag + data) & 0xffffffff))


def write_preview(path: Path, rgb: np.ndarray):
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.suffix.lower() == ".ppm":
        header = f"P6\n{rgb.shape[1]} {rgb.shape[0]}\n255\n".encode("ascii")
        path.write_bytes(header + rgb.astype(np.uint8).tobytes())
        return
    height, width = rgb.shape[:2]
    raw = b"".join(b"\x00" + rgb[y].astype(np.uint8).tobytes() for y in range(height))
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    png = (b"\x89PNG\r\n\x1a\n" +
           _png_chunk(b"IHDR", ihdr) +
           _png_chunk(b"IDAT", zlib.compress(raw, 6)) +
           _png_chunk(b"IEND", b""))
    path.write_bytes(png)


def make_preview(gray, strokes_rel_mm, scale, cx_px, cy_px, out_path):
    rgb = np.repeat(gray[:, :, None], 3, axis=2).copy()
    height, width = gray.shape

    def plot(px, py):
        xi, yi = int(round(px)), int(round(py))
        for yy in (yi - 1, yi, yi + 1):
            for xx in (xi - 1, xi, xi + 1):
                if 0 <= yy < height and 0 <= xx < width:
                    rgb[yy, xx] = (255, 0, 0)

    for pts in strokes_rel_mm:
        px_pts = [(x / scale + cx_px, cy_px - y / scale) for x, y in pts]
        for (x0, y0), (x1, y1) in zip(px_pts, px_pts[1:]):
            dist = math.hypot(x1 - x0, y1 - y0)
            steps = max(1, int(math.ceil(dist / 0.5)))
            for i in range(steps + 1):
                t = i / float(steps)
                plot(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t)
    write_preview(out_path, rgb)


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------

def main(argv=None):
    parser = argparse.ArgumentParser(description="黑白线稿图片转机器人绘图 CSV")
    parser.add_argument("input", help="输入图片（PNG/JPG/BMP/PPM 等）")
    parser.add_argument("output", help="输出 CSV 路径")
    parser.add_argument("preview", help="输出预览 PNG 路径")
    parser.add_argument("--width-mm", type=float, default=220.0, help="绘图区宽度 mm")
    parser.add_argument("--height-mm", type=float, default=160.0, help="绘图区高度 mm")
    parser.add_argument("--center-x-mm", type=float, default=0.0, help="纸面中心机器人 X mm")
    parser.add_argument("--center-y-mm", type=float, default=0.0, help="纸面中心机器人 Y mm")
    parser.add_argument("--spacing-mm", type=float, default=2.5, help="路径点最大间距 mm")
    parser.add_argument("--epsilon-mm", type=float, default=0.8, help="路径简化容差 mm")
    parser.add_argument("--min-length-mm", type=float, default=3.0, help="最短笔画 mm")
    parser.add_argument("--max-points", type=int, default=12000, help="最大路径点数")
    args = parser.parse_args(argv)

    if args.width_mm <= 0 or args.height_mm <= 0 or args.spacing_mm <= 0:
        parser.error("--width-mm/--height-mm/--spacing-mm 必须为正数")
    if args.epsilon_mm < 0 or args.min_length_mm < 0 or args.max_points <= 0:
        parser.error("--epsilon-mm/--min-length-mm 不得为负，--max-points 须为正数")

    try:
        gray = load_gray(Path(args.input))
    except Exception as exc:
        print(f"读取图片失败: {exc}", file=sys.stderr)
        return 2

    thr = otsu_threshold(gray)
    fg = gray <= thr
    if fg.mean() > 0.55:
        fg = ~fg  # 白线黑底时翻转
    if not np.any(fg) or fg.mean() < 1e-5:
        print("图片中没有识别到线条（请使用白底黑线的清晰线稿）", file=sys.stderr)
        return 2
    fg = remove_small_components(fg)

    skel = zhang_suen(fg)
    if not np.any(skel):
        print("细化后没有中心线", file=sys.stderr)
        return 2

    segments = prune_spur_segments(trace_segments(skel))
    if not segments:
        print("没有追踪到连续笔画", file=sys.stderr)
        return 2

    xs = [x for seg in segments for _, x in seg]
    ys = [y for seg in segments for y, _ in seg]
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    cx_px = (xmin + xmax) / 2.0
    cy_px = (ymin + ymax) / 2.0
    bbox_w = max(1.0, float(xmax - xmin))
    bbox_h = max(1.0, float(ymax - ymin))
    scale = min(args.width_mm / bbox_w, args.height_mm / bbox_h)

    # 每条原始笔画先做 RDP 简化, 再在尖角处拆成子笔:
    # 同一原始笔画的子笔用 join 衔接 (机器人不抬笔, 只在尖角处短暂停顿),
    # 不同原始笔画之间才抬笔。rel_groups 的元素是 [(点列, 是否join), ...]。
    rel_groups = []
    for seg in segments:
        rel = [((x - cx_px) * scale, (cy_px - y) * scale) for y, x in seg]
        simplified = rdp(rel, args.epsilon_mm)
        sampled_subs = []
        for sub in split_sharp_corners(simplified):
            sampled = resample(sub, args.spacing_mm)
            if len(sampled) >= 2:
                sampled_subs.append(sampled)
        merged = []
        for pts in sampled_subs:
            if merged and path_length(pts) < 3.0:
                merged[-1].extend(pts[1:])
            else:
                merged.append(list(pts))
        if len(merged) > 1 and path_length(merged[0]) < 3.0:
            merged[1] = merged[0][:-1] + merged[1]
            merged.pop(0)
        if merged and sum(path_length(p) for p in merged) >= args.min_length_mm:
            rel_groups.append([(pts, idx > 0) for idx, pts in enumerate(merged)])

    if not rel_groups:
        print("没有达到最小长度的有效笔画，请检查图片", file=sys.stderr)
        return 2

    # 贪心排序整组笔画：下一组优先选离当前笔尖最近的端点；组内子笔顺序不变
    ordered = []
    current = (0.0, 0.0)
    remaining = rel_groups[:]
    while remaining:
        best_i = 0
        best_d = None
        best_rev = False
        for i, group in enumerate(remaining):
            first = group[0][0][0]
            last = group[-1][0][-1]
            d0 = math.hypot(first[0] - current[0], first[1] - current[1])
            d1 = math.hypot(last[0] - current[0], last[1] - current[1])
            if best_d is None or min(d0, d1) < best_d:
                best_d = min(d0, d1)
                best_i = i
                best_rev = d1 < d0
        group = remaining.pop(best_i)
        if best_rev:
            group = [(list(reversed(pts)), True) for pts, _join in reversed(group)]
            if group:
                group[0] = (group[0][0], False)
        ordered.append(group)
        current = group[-1][0][-1]

    total_points = sum(len(pts) for group in ordered for pts, _join in group)
    if total_points > args.max_points:
        print(f"路径点过多: {total_points} > {args.max_points}，请增大 --spacing-mm 或减小绘图区",
              file=sys.stderr)
        return 2

    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    total_length = 0.0
    sid = 0
    with out_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["stroke", "x_mm", "y_mm", "action"])
        for group in ordered:
            for pts, join in group:
                sid += 1
                total_length += path_length(pts)
                for j, (x, y) in enumerate(pts):
                    if j == 0:
                        action = "join" if join else "move"
                    else:
                        action = "draw"
                    writer.writerow([sid, f"{x + args.center_x_mm:.3f}",
                                     f"{y + args.center_y_mm:.3f}", action])
            last_pts = group[-1][0]
            writer.writerow([sid, f"{last_pts[-1][0] + args.center_x_mm:.3f}",
                             f"{last_pts[-1][1] + args.center_y_mm:.3f}", "up"])

    preview_strokes = [pts for group in ordered for pts, _join in group]
    make_preview(gray, preview_strokes, scale, cx_px, cy_px, Path(args.preview))
    print(f"STROKES={sid} POINTS={total_points} "
          f"GROUPS={len(ordered)} LENGTH_MM={total_length:.1f} SCALE_MM_PER_PX={scale:.4f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
