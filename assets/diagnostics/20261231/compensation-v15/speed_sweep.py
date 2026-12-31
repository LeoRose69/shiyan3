"""Offline v15 replay. Only summary statistics, no bus, sockets or setpoint export."""
import csv, hashlib, subprocess
from pathlib import Path
import numpy as np
from study import ROOT, OUT, TRAIN, TEST, Trace, peak

def scalar_profiles(speeds):
    # Run only the pure path interpolator from the checked v15 source.
    repo = ROOT.parents[2]
    src = (repo / "web_control.cpp").read_bytes()
    assert hashlib.sha256(src).hexdigest() == "86f65110b560c8bf417284ef34141e9c815f6f5a16b91fa0f940405ccec7a7ff"
    code = src.decode("utf-8")
    code = code[code.index("struct DrawIkPoint {"):code.index("// 保护比较始终")]
    preamble = """#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <vector>
using namespace std;
"""
    # The dummy first coordinate tracks 0..1 of the 10 mm line.
    main = """
int main() {
    vector<DrawIkPoint> p(2);
    p[1].cum = 0.010;
    p[1].q[0] = 1.0;
    double speed;
    while(scanf("%lf", &speed)==1) {
        deque<double> u;
        if(!buildDrawStrokeTraj(p,speed,u)) return 1;
        for(size_t k=0;k<u.size();k+=6) printf("%.12f ",u[k]);
        puts("");
    }
}
"""
    exe = repo/".verify_tmp"/"v15_scalar_profile.exe"
    exe.parent.mkdir(exist_ok=True)
    subprocess.run(["clang++","-std=c++11","-O1","-static","-x","c++","-","-o",str(exe)],
                   input=preamble+code+main,text=True,check=True)
    result = subprocess.run([str(exe)],input=" ".join(map(str,speeds)),text=True,
                            capture_output=True,check=True)
    profiles = [np.fromstring(line,sep=" ") for line in result.stdout.splitlines()]
    assert len(profiles)==len(speeds)
    return dict(zip(speeds,profiles))

def z(q):
    b,c,d,e = np.deg2rad(q[:,1:5]).T
    return 425*np.cos(b)+330*np.cos(b+c)+164*np.cos(b+c+d)+166.5*np.sin(e)*np.sin(b+c+d)

def simulate(tr, leg, fraction, lags):
    # Replay recorded command geometry, no inverse kinematics or new robot points.
    ids = tr.legs[leg]
    end0, end1 = tr.ends[1-leg], tr.ends[leg]
    y0, y1 = tr.ref[[end0,end1],1]
    ids = np.r_[end0,ids[~tr.hold[ids]]]
    u = (tr.ref[ids,1]-y0)/(y1-y0)
    assert np.all(np.diff(u)>0)
    f = np.r_[fraction,np.ones(500)]
    q = np.column_stack([np.interp(f,u,c) for c in tr.cmd[ids].T])
    assert peak(np.diff(q,axis=0))<.05
    assert peak(z(q)-z(q)[0])<.001
    d = q.copy()
    t = np.arange(len(f))
    for j,lag in enumerate(lags,1):
        d[:,j] = np.interp(t-lag,t,q[:,j])
    lp = q.copy()
    alpha = 1-np.exp(-1./np.asarray(lags))
    for k in range(1,len(lp)):
        lp[k,1:3] = lp[k-1,1:3]+alpha*(q[k,1:3]-lp[k-1,1:3])
    ref = z(q)
    return z(d)-ref, z(lp)-ref, (f>.2)&(f<.8)

def main():
    traces=[Trace(n) for n in [TRAIN]+TEST]
    with (ROOT/"delay-v15.csv").open(encoding="utf-8-sig") as fp:
        stats=list(csv.DictReader(fp))
    lags = [[float(r["j2_ms"]),float(r["j3_ms"])] for r in stats if r["file"]==TRAIN]
    assert len(lags)==2
    speeds=[1.,1.25,1.5,2.,2.5,3.,4.,5.,6.,10.]
    profiles=scalar_profiles(speeds)
    rows=[]
    for speed,profile in profiles.items():
        tr=next((x for x in traces if x.speed==speed),traces[-1])
        with (ROOT/tr.name).open(encoding="utf-8-sig") as fp:
            k=np.array([int(r["k"]) for r in csv.DictReader(fp)])
        for leg in (0,1):
            a,b=tr.ends[1-leg],tr.ends[leg]
            ids=tr.legs[leg]
            if speed<=2:
                assert len(profile)==k[b]
                y=tr.ref[a,1]+profile[k[ids]-1]*(tr.ref[b,1]-tr.ref[a,1])
                assert peak(y-tr.ref[ids,1])<.001
            delay,lp,mid=simulate(tr,leg,profile,lags[leg])
            measured = tr.xyz[ids,2]-tr.ref[ids,2]
            m=tr.mid[leg]
            if speed<=2:
                assert abs((tr.xyz[m,2]-tr.ref[m,2]).mean()-delay[mid].mean())<.008
            def crossing(values):
                ix=np.flatnonzero(np.abs(values)>.5)
                return int(ix[0]) if len(ix) else None
            rows.append(dict(speed_mm_s=speed,leg=("+Y","-Y")[leg],duration_ms=len(profile),
                measured_peak_abs_mm=peak(measured) if speed<=2 else None,
                model_mid_mm=delay[mid].mean(),delay_peak_abs_mm=peak(delay),
                lowpass_peak_abs_mm=peak(lp),delay_over_05_ms=crossing(delay),lowpass_over_05_ms=crossing(lp)))
    for leg in ("+Y","-Y"):
        gap=max(r["measured_peak_abs_mm"]-r["delay_peak_abs_mm"] for r in rows
                if r["leg"]==leg and r["speed_mm_s"]<=2)
        for r in rows:
            if r["leg"]==leg:
                # Sensitivity only, not an error bound or a predicted maximum.
                r["scenario_repeat_largest_peak_gap_mm"]=r["delay_peak_abs_mm"]+gap
    print("speed   leg  measured   delay   lowpass   gap_scenario")
    for r in rows:
        print(r['speed_mm_s'],r['leg'],*(round(r[key],4) if r[key]!=None else "-" for key in
          ["measured_peak_abs_mm","delay_peak_abs_mm","lowpass_peak_abs_mm","scenario_repeat_largest_peak_gap_mm"]))
    with (OUT/"speed-sweep.csv").open("w",newline="",encoding="utf8") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0],lineterminator="\n")
        writer.writeheader()
        for r in rows:
            writer.writerow({k:round(x,7) if isinstance(x,float) else x for k,x in r.items()})
if __name__=="__main__":
    main()
