#!/usr/bin/env python3
"""用“像素点 -> 目标TCP XY”对应点拟合单应性矩阵，写出 vision_calib.txt。

CSV 每行格式（首行可为标题）：
    pu,pv,x,y
其中 pu/pv 是固定拍照位姿下测得的像素中心，x/y 是该像素对应目标应到达的
TCP 基坐标（米）。至少 4 点，推荐 6~10 点且不要共线。

示例：
    python3 calibrate_vision.py points.csv --capture-x -0.0375 \
        --capture-y -0.4555 --capture-z 0.3094
"""

import argparse
import csv
import sys

try:
    import numpy as np
except ImportError:
    print("缺少 numpy，请先安装 python3-numpy", file=sys.stderr)
    raise SystemExit(1)


def normalize(points):
    centroid = points.mean(axis=0)
    shifted = points - centroid
    mean_dist = np.mean(np.sqrt(np.sum(shifted * shifted, axis=1)))
    if mean_dist < 1e-12:
        raise ValueError("对应点过于集中，无法归一化")
    scale = np.sqrt(2.0) / mean_dist
    transform = np.array(
        [
            [scale, 0.0, -scale * centroid[0]],
            [0.0, scale, -scale * centroid[1]],
            [0.0, 0.0, 1.0],
        ]
    )
    homogeneous = np.column_stack([points, np.ones(len(points))])
    normalized = (transform @ homogeneous.T).T
    return normalized[:, :2], transform


def fit_homography(src, dst):
    src_n, t_src = normalize(src)
    dst_n, t_dst = normalize(dst)
    rows = []
    for (x, y), (u, v) in zip(src_n, dst_n):
        rows.append([-x, -y, 1.0, 0.0, 0.0, 0.0, u * x, u * y, u])
        rows.append([0.0, 0.0, 0.0, -x, -y, 1.0, v * x, v * y, v])
    matrix = np.asarray(rows, dtype=float)
    _, _, vt = np.linalg.svd(matrix)
    h_norm = vt[-1].reshape(3, 3)
    h = np.linalg.inv(t_dst) @ h_norm @ t_src
    if abs(h[2, 2]) < 1e-15:
        raise ValueError("拟合矩阵 h22 过小，拒绝写出")
    return h / h[2, 2]


def project(h, points):
    homogeneous = np.column_stack([points, np.ones(len(points))])
    projected = (h @ homogeneous.T).T
    return projected[:, :2] / projected[:, 2:3]


def main():
    parser = argparse.ArgumentParser(description="拟合像素到目标TCP XY的单应性矩阵")
    parser.add_argument("csv_file", help="pu,pv,x,y 对应点CSV")
    parser.add_argument("-o", "--output", default="vision_calib.txt")
    parser.add_argument("--capture-x", type=float, default=0.0)
    parser.add_argument("--capture-y", type=float, default=0.0)
    parser.add_argument("--capture-z", type=float, default=0.0)
    parser.add_argument("--camera-index", type=int, default=0)
    args = parser.parse_args()

    src = []
    dst = []
    with open(args.csv_file, newline="", encoding="utf-8-sig") as f:
        for row in csv.reader(f):
            if len(row) < 4:
                continue
            try:
                pu, pv, x, y = (float(row[0]), float(row[1]), float(row[2]), float(row[3]))
            except ValueError:
                continue  # 标题行
            src.append([pu, pv])
            dst.append([x, y])
    if len(src) < 4:
        print("至少需要4个对应点，建议6~10个不共线点", file=sys.stderr)
        return 1

    src_arr = np.asarray(src, dtype=float)
    dst_arr = np.asarray(dst, dtype=float)
    h = fit_homography(src_arr, dst_arr)
    errors = np.sqrt(np.sum((project(h, src_arr) - dst_arr) ** 2, axis=1)) * 1000.0
    print(f"点数={len(src)} 重投影误差(mm): 平均={errors.mean():.3f} 最大={errors.max():.3f}")

    lines = [
        "# 由 calibrate_vision.py 生成；放入工控机运行目录后重启后端",
        "valid=1",
    ]
    names = ["h00", "h01", "h02", "h10", "h11", "h12", "h20", "h21", "h22"]
    for name, value in zip(names, h.reshape(-1)):
        lines.append(f"{name}={value:.12g}")
    lines.append(f"capture_x={args.capture_x:.12g}")
    lines.append(f"capture_y={args.capture_y:.12g}")
    lines.append(f"capture_z={args.capture_z:.12g}")
    lines.append(f"camera_index={args.camera_index}")
    with open(args.output, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"已写出 {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
