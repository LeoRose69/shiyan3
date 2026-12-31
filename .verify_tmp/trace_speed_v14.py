"""按每段目标位置的 20% 至 80% 选样，用时间拟合指令、反馈的轴向速度。无设备访问。"""
import csv
import math
import sys
from pathlib import Path
from statistics import mean


def fit(rows, key):
    t = [float(r['t_ms']) * .001 for r in rows]
    p = [float(r[key]) for r in rows]
    t0, p0 = mean(t), mean(p)
    return sum((x-t0)*(y-p0) for x,y in zip(t,p)) / sum((x-t0)**2 for x in t)


def legs(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        data = list(csv.DictReader(f))
    axis = data[0]['mode']
    assert axis in ('X','Y')
    assert all(r['source']=='ethercat' and r['mode']==axis and r['phase'] in ('move','hold')
               and abs(float(r['Zfb_mm'])-float(r['Zcmd_mm'])-float(r['dZ_mm']))<1e-6 for r in data)
    assert all(float(u['t_ms']) < float(v['t_ms']) for u,v in zip(data,data[1:]))
    cmd, fb = axis+'cmd_mm', axis+'fb_mm'
    span = max(float(r[cmd]) for r in data)-min(float(r[cmd]) for r in data)
    assert abs(span-round(span))<.001
    for stroke, sign in [('1',1),('2',-1)]:
        segment = [r for r in data if r['stroke']==stroke]
        steps = [r for r in segment if r['phase']=='move']
        holds = [r for r in segment if r['phase']=='hold']
        assert segment==steps+holds and float(holds[-1]['t_ms'])-float(holds[0]['t_ms'])>440
        start = float(steps[0][cmd])
        assert abs(sign*(float(holds[-1][cmd])-start)-span)<.002
        mid = [r for r in steps if .2 < sign*(float(r[cmd])-start)/span < .8]
        z = [float(r['dZ_mm']) for r in segment]
        out = dict(file=path.name, direction=('+' if sign>0 else '-')+axis,
                   mm=round(span), seconds_roundtrip=float(data[-1]['t_ms'])/1000,
                   samples=len(segment), mid_samples=len(mid),
                   vcmd_mm_s=abs(fit(mid,cmd)), vfb_mm_s=abs(fit(mid,fb)),
                   dz_peak_mm=max(z,key=abs), dz_end_mm=z[-1])
        for k,label in [('dZ_mm','dz_mid_mm'),('single_axis_dZ_mm_2','j2_mid_mm'),('single_axis_dZ_mm_3','j3_mid_mm')]:
            out[label]=mean(float(r[k]) for r in mid)
        yield {k:round(v,6) if isinstance(v,float) else v for k,v in out.items()}


if __name__ == '__main__':
    rows = [r for arg in sys.argv[1:] for r in legs(Path(arg))]
    writer = csv.DictWriter(sys.stdout,fieldnames=rows[0].keys(),lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
