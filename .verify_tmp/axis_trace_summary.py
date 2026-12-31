"""只读复算法兰 Z 及刚性工具姿态的高度影响，无设备接口。"""
import csv
import math
import statistics
import sys
from pathlib import Path


def height_and_zrow(row, kind):
    # general_6s_new.cpp 的修正 DH，长度单位 mm。只需齐次矩阵的第 3 行。
    x, y, z, h = 0., 0., 1., 0.
    params = [(0, 0, 0, 0), (-90, 0, 0, -90), (0, 425, 0, 0),
              (0, 330, 191, 90), (90, 0, 164, 0), (-90, 0, 166.5, 0)]
    for j, (alpha, a, d, offset) in enumerate(params, 1):
        q = math.radians(float(row[f'q{kind}_deg_{j}']) + offset)
        sa, ca = math.sin(math.radians(alpha)), math.cos(math.radians(alpha))
        sq, cq = math.sin(q), math.cos(q)
        y, z = y * ca + z * sa, -y * sa + z * ca
        h += a * x + d * z
        x, y = x * cq + y * sq, -x * sq + y * cq
    if not abs(h - float(row[f'Z{kind}_mm'])) < 1e-5:
        raise ValueError('关节反馈与当前法兰模型不符')
    return h, (x, y, z)


def summarize(path):
    with Path(path).open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows or len({(r['source'], r['mode']) for r in rows}) != 1 or rows[0]['mode'] not in 'XY':
        raise ValueError('需要单次 X 或 Y 往返的原始记录')
    name = rows[0]['mode']
    print(Path(path).name, rows[0]['source'], len(rows), 'rows')
    for r in rows:
        cmd, ref = height_and_zrow(r, 'cmd')
        fb, act = height_and_zrow(r, 'fb')
        if not abs(fb-cmd-float(r['dZ_mm'])) < 2e-5:
            raise ValueError('记录的 Z 偏差与正解不符')
        # 任意方向的长度 L 刚性偏置 t 满足 |(act-ref)·t| ≤ L * ||act-ref||。
        r['per100'] = 100 * math.dist(ref, act)
    for n in ('1', '2'):
        leg = [r for r in rows if r['stroke'] == n]
        if not leg:
            print('missing leg', n)
            continue
        target = [float(r[name+'cmd_mm']) for r in leg]
        dz = [float(r['dZ_mm']) for r in leg]
        print(('+' if n == '1' else '-')+name, 'cmd_travel_mm=%.4f peak_mm=%+.5f last_mm=%+.5f' %
              (target[-1]-target[0], max(dz, key=abs), dz[-1]),
              'max_extra_mm_per_100mm=%.6f' % max(r['per100'] for r in leg),
              'last_phase='+leg[-1]['phase'])
        if leg[-1]['phase'] != 'hold' or any(r['phase'] not in ('move','hold') for r in leg):
            print('incomplete or stopped, no inference beyond available samples')
            continue
        span = max(target)-min(target)
        if span < 0.1:
            continue
        bins = [[] for i in range(5)]
        for r in leg:
            if r['phase'] == 'move':
                u = (float(r[name+'cmd_mm'])-min(target))/span
                bins[min(int(u*5), 4)].append(float(r['dZ_mm']))
        print('mean dZ, 5 equal bins by increasing commanded position (mm)',
              [round(statistics.mean(b), 4) if b else None for b in bins])


if __name__ == '__main__':
    for f in sys.argv[1:]:
        summarize(f)
