"""离线对照。用 1 mm/s 的两轴等效落后预测其余速度的法兰高度，不生成控制量。"""
import bisect
import csv
import itertools
import math
from pathlib import Path
import statistics as stats
from analyze_short_trace import z_mm
from trace_speed_v14 import fit

root = Path('assets/diagnostics/20261231')
files = sorted(root.glob('Y-v15-10mm-*mmps-*.csv'),
               key=lambda p: float(p.name.split('10mm-')[1].split('mmps-')[0]))


def at(xs, ys, x):
    i = bisect.bisect_left(xs, x)
    if i == 0 or i == len(xs):
        return ys[0] if i == 0 else ys[-1]
    return ys[i-1] + (ys[i]-ys[i-1])*(x-xs[i-1])/(xs[i]-xs[i-1])


def analyze():
    baseline, starts, results = {}, [], []
    for path in files:
        with path.open(encoding='utf-8-sig', newline='') as f:
            data = list(csv.DictReader(f))
        speed = float(data[0]['requested_speed_mm_s'])
        assert all(r['mode']=='Y' and r['source']=='ethercat' and r['phase'] in ('move','hold')
                   and float(r['check_distance_mm'])==10 and float(r['requested_speed_mm_s'])==speed for r in data)
        assert all(float(a['t_ms'])<float(b['t_ms']) for a,b in zip(data,data[1:]))
        starts.append([float(data[0][c+'fb_mm']) for c in 'XYZ'])
        for n in ('1','2'):
            leg = [r for r in data if r['stroke']==n]
            move = [r for r in leg if r['phase']=='move']
            hold = [r for r in leg if r['phase']=='hold']
            assert leg == move + hold and float(hold[-1]['t_ms'])-float(hold[0]['t_ms']) > 440
            t = [float(r['t_ms']) for r in leg]
            cmd = [[float(r['qcmd_deg_'+str(j)]) for r in leg] for j in range(1,7)]
            y0, y1 = (float(leg[i]['Ycmd_mm']) for i in (0,-1))
            assert abs(abs(y1-y0)-10) < .002
            mid = [i for i,r in enumerate(move) if .2 < (float(r['Ycmd_mm'])-y0)/(y1-y0) < .8]
            lag = []
            for j in (1,2):
                sign = 1 if cmd[j][-1]>cmd[j][0] else -1
                angles = [sign*q for q in cmd[j]]
                assert all(a<=b for a,b in zip(angles,angles[1:]))
                lag.append(stats.median(t[i]-at(angles,t,sign*float(leg[i]['qfb_deg_'+str(j+1)])) for i in mid))
            if speed == 1:
                assert n not in baseline
                baseline[n] = lag
            # 每个方向固定采用基准档参数，只对 J2、J3 历史指令做时间插值。
            predicted = []
            for i,r in enumerate(leg):
                q = [axis[i] for axis in cmd]
                assert abs(z_mm(q)-float(r['Zcmd_mm']))<1e-5
                for j in (1,2):
                    q[j] = at(t,cmd[j],t[i]-baseline[n][j-1])
                predicted.append(z_mm(q)-float(r['Zcmd_mm']))
            actual = [float(r['dZ_mm']) for r in leg]
            values = dict(file=path.name, direction='+Y' if n=='1' else '-Y', speed_mm_s=speed,
                          fitted_mm_s=abs(fit([leg[i] for i in mid],'Yfb_mm')),
                          j2_ms=lag[0], j3_ms=lag[1], gap_ms=lag[0]-lag[1],
                          actual_mid_mm=stats.mean(actual[i] for i in mid),
                          model_mid_mm=stats.mean(predicted[i] for i in mid),
                          actual_peak_mm=max(actual,key=abs),model_peak_mm=max(predicted,key=abs),
                          last_mm=actual[-1])
            results.append({k:round(v,6) if isinstance(v,float) else v for k,v in values.items()})
    assert len(results)==8
    print('start span (mm)',max(math.dist(a,b) for a,b in itertools.combinations(starts,2)))
    print('held-out worst middle mean error (mm)',max(abs(r['actual_mid_mm']-r['model_mid_mm']) for r in results if r['speed_mm_s']>1))
    with (root/'delay-v15.csv').open('w', encoding='utf8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=results[0].keys())
        writer.writeheader()
        writer.writerows(results)


if __name__=='__main__':
    analyze()
