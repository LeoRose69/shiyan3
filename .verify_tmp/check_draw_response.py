"""离线复核悬空运动。只用 +Y 估计时间，保留 -Y 和 ±X 作对照。
输出高度均指机器人模型，不包含纸面、夹持变形或外部测量。
"""
import csv
import math
import statistics
import sys
from pathlib import Path

from analyze_short_trace import equivalent_lag, z_mm

# general_6s_new.cpp 的改进 DH 转动部分，最后一行将法兰坐标投影到基座 Z。
def vertical(q):
    x, y, z = 0., 0., 1.
    for j, angle in enumerate(q):
        if j in (1, 5):
            y, z = -z, y
        elif j == 4:
            y, z = z, -y
        a = math.radians(angle + (0, -90, 0, 90, 0, 0)[j])
        x, y = x*math.cos(a) + y*math.sin(a), -x*math.sin(a) + y*math.cos(a)
    return x, y, z


def angles(r, kind):
    return [float(r[f"q{kind}_deg_{i}"]) for i in range(1, 7)]


def read(path, axis):
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        raw = list(csv.DictReader(f))
    if not raw or any(r['source'] != 'ethercat' or r['mode'] != axis or
                      r['phase'] not in ('move','hold') for r in raw):
        raise ValueError("需要未触发保护的短程真机记录")
    legs = []
    for side in ('1','2'):
        leg = [r for r in raw if r['stroke'] == side]
        if not leg or leg[0]['phase'] != 'move' or leg[-1]['phase'] != 'hold':
            raise ValueError('缺少运动或端点')
        for a,b in zip(leg,leg[1:]):
            if not 0 < float(b['t_ms']) - float(a['t_ms']) < 15:
                raise ValueError("记录存在时间间断")
        for r in leg:
            for kind in ('cmd','fb'):
                if not abs(z_mm(angles(r,kind)) - float(r[f'Z{kind}_mm'])) < 1e-5:
                    raise ValueError('模型与记录不匹配')
            q, fb = angles(r, 'cmd'), angles(r, 'fb')
            if not abs(z_mm(fb) - z_mm(q) - float(r['dZ_mm'])) < 1e-5:
                raise ValueError('偏差与关节记录不一致')
            for j in range(6):
                mixed = q.copy()
                mixed[j] = fb[j]
                signed = float(r[f'single_axis_dZ_mm_{j+1}'])
                if not abs(z_mm(mixed) - z_mm(q) - signed) < 1e-5:
                    raise ValueError('单轴高度与关节记录不一致')
        legs.append(leg)
    return legs


def predict(leg, tau):
    # 用各段首帧指令作为初始值，仅输入指令和时刻，不使用被预测段的反馈。
    state = angles(leg[0], 'cmd')
    last = float(leg[0]['t_ms'])
    result = []
    for r in leg:
        now = float(r['t_ms'])
        q = angles(r,'cmd')
        for j in range(6):
            state[j] += (q[j]-state[j]) * (1-math.exp(-(now-last)/tau[j]))
        last = now
        result.append(z_mm(state)-z_mm(q))
    return result


def stats(leg, tau):
    values = [float(r['dZ_mm']) for r in leg]
    nominal = predict(leg, [tau[2]] * 6)
    model = predict(leg, tau)
    def rmse(estimate):
        return math.sqrt(statistics.mean((a-b)**2 for a,b in zip(estimate, values)))

    cruise = [i for i,r in enumerate(leg) if 1000 <= int(r['k']) <= 4100 and r['phase']=='move']
    if len(cruise) < 290:
        raise ValueError("中段数据不足")
    def mean_mid(v):
        return statistics.mean(v[i] for i in cruise)
    # 固定刚性工具偏置 u 的额外高度误差是 (Rfb[2,:]-Rcmd[2,:])·u。
    # Cauchy-Schwarz 上界适用于长度 <= 200 mm、任意安装朝向的工具。
    rotation_error = max(math.dist(vertical(angles(r,'cmd')),vertical(angles(r,'fb'))) for r in leg)
    z_peak = max(values,key=abs)
    return [mean_mid(values), mean_mid(model), rmse(nominal), rmse(model),
            z_peak, max(model, key=abs), rotation_error * 200, abs(z_peak)+rotation_error*200]


def ripple(leg):
    # 检查约 3.9 秒稳速窗口。主频只用于描述这次记录，不判别共振。
    mid = [r for r in leg if r['phase'] == 'move' and 600 <= int(r['k']) <= 4500]
    if len(mid) < 370:
        raise ValueError('缺少稳速段')
    t = [(float(r['t_ms']) - float(mid[0]['t_ms'])) / 1000 for r in mid]
    window = [0.5 - 0.5 * math.cos(2 * math.pi * i / (len(mid) - 1)) for i in range(len(mid))]

    def spectrum(key):
        series = [float(r[key]) for r in mid]
        average = statistics.mean(series)
        values = [(x - average) * w for x,w in zip(series, window)]

        def amplitude(freq):
            omega = 2 * math.pi * freq
            a = sum(z * math.sin(omega * s) for z,s in zip(values,t))
            b = sum(z * math.cos(omega * s) for z,s in zip(values,t))
            return 2 * math.hypot(a,b) / sum(window)

        maximum, freq = max((amplitude(i / 20), i / 20) for i in range(20,401))
        return freq, maximum, amplitude(10)

    peak = max(leg, key=lambda r: abs(float(r['dZ_mm'])))
    excess = []
    for j in (2,3,4):
        key = 'single_axis_dZ_mm_' + str(j)
        excess.append(float(peak[key]) - statistics.mean(float(r[key]) for r in mid))
    worst_sum_error = max(abs(sum(float(r['single_axis_dZ_mm_' + str(j)]) for j in range(1,7))
                              - float(r['dZ_mm'])) for r in leg)
    tick_gap = max(abs(int(b['k']) - int(a['k']) - (float(b['t_ms']) - float(a['t_ms'])))
                   for a,b in zip(mid,mid[1:]))
    return [*spectrum('dZ_mm'), spectrum('single_axis_dZ_mm_3')[0], tick_gap, int(peak['k']),
            float(peak['dZ_mm']), statistics.mean(float(r['dZ_mm']) for r in mid),
            *excess, worst_sum_error]


def crossings(leg):
    """按同一轨迹点比较两轴实测过点时刻，不假设滤波形式或绝对延迟。"""
    mid = [r for r in leg if r['phase'] == 'move' and 1000 <= int(r['k']) <= 4100]
    if len(mid) < 290:
        raise ValueError('需完整的 5 mm、1 mm/s 短程记录')
    clock = [float(r['t_ms']) for r in leg]
    count = 360.0 / 2**19

    def passage(j, shift):
        cmd = [float(r[f'qcmd_deg_{j}']) for r in mid]
        direction = 1 if cmd[-1] > cmd[0] else -1
        if any((b-a)*direction <= 0 for a,b in zip(cmd, cmd[1:])):
            raise ValueError('中段目标角须严格单调')
        fb = [direction*float(r[f'qfb_deg_{j}']) for r in leg]
        times = []
        for q in cmd:
            target = direction*q + shift*count
            if not fb[0] < target <= min(fb[-3:]):
                raise ValueError('反馈未覆盖目标')
            # 以连续 3 帧达到或越过目标的首帧计时。时间分辨率约 10 ms。
            i = next(i for i in range(len(fb)-2)
                     if min(fb[i],fb[i+1],fb[i+2]) >= target)
            times.append(clock[i])
        return times

    def gaps(shift):
        return [a-b for a,b in zip(passage(2,-shift), passage(3,shift))]

    dt = gaps(0)
    # 把 J2 判定提前、J3 推后各一个编码器计数，检验量化敏感性。
    strict = gaps(1)
    peak = max(range(len(leg)), key=lambda i: abs(float(leg[i]['dZ_mm'])))
    if peak < 5 or peak + 5 >= len(leg):
        raise ValueError('峰值前后不足 5 帧')
    around = leg[peak-5:peak+6]
    return [len(dt), sum(t > 0 for t in dt), min(dt), statistics.median(dt), max(dt),
            sum(t > 0 for t in strict), sum(t == 0 for t in strict), min(strict),
            int(leg[peak]['k']), clock[peak+5] - clock[peak-5],
            statistics.mean(float(r['dZ_mm']) for r in around)]


def run(xpath, ypath, mode='summary'):
    y = read(ypath,'Y')
    x = read(xpath,'X')
    out = csv.writer(sys.stdout,lineterminator='\n')
    if mode == 'crossings':
        out.writerow(('leg,n,j2_later,min_ms,median_ms,max_ms,shifted_j2_later,shifted_ties,'
                      'shifted_min_ms,peak_k,span_11_frames_ms,mean_11_frames_mm').split(','))
        for name, leg in zip(('+Y','-Y','+X','-X'), y+x):
            out.writerow([name]+[round(v,6) for v in crossings(leg)])
        return
    ref = [r for r in y[0] if r['phase']=='move']
    effective = [equivalent_lag(ref, i) for i in (2,3,4)]
    if not all(v and v > 0 for v in effective):
        raise ValueError("无法估算有效的时间差")
    # J1/J6 不影响法兰 Z，J5 基本不动。后三者假设与 J3 相同。
    b,c,d = effective
    tau = [c,b,c,d,c,c]
    if mode == 'ripple':
        out.writerow(('leg,peak_hz,amplitude_mm,amplitude_10hz_mm,j3_peak_hz,max_tick_mismatch_ms,'
                      'peak_k,peak_mm,steady_mean_mm,extra_j2_mm,extra_j3_mm,extra_j4_mm,'
                      'max_single_axis_sum_error_mm').split(','))
        for name, leg in zip(('+Y','-Y','+X','-X'), y+x):
            out.writerow([name]+[round(v,6) for v in ripple(leg)])
        return
    if mode != 'summary':
        raise ValueError('仅支持 summary、ripple 和 crossings')
    out.writerow('leg,set,j2_ms,j3_ms,j4_ms,mid_observed_mm,mid_model_mm,rmse_common_mm,rmse_individual_mm,peak_observed_mm,peak_model_mm,extra_bound_200mm,tip_bound_200mm'.split(','))
    for name, leg in zip(('+Y','-Y','+X','-X'), y+x):
        out.writerow([name,'fit' if name=='+Y' else 'held_out',b,c,d] +
                     [round(v,6) for v in stats(leg,tau)])


if __name__ == "__main__":
    run(*sys.argv[1:])
