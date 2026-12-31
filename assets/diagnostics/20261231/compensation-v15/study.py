"""Offline aggregate comparison for the archived S5 traces. Requires Python 3 + NumPy.

No network, controller dependencies or trajectory export. The original Cartesian
path is the reference in every case. Values after correction are simulations.
"""
import csv
from pathlib import Path

import numpy as np


OUT = Path(__file__).resolve().parent
ROOT = OUT.parent
TRAIN = "Y-v15-10mm-1mmps-165527.csv"
TEST = ["Y-v15-10mm-1.25mmps-165600.csv", "Y-v15-10mm-1.5mmps-165640.csv",
        "Y-v15-10mm-2mmps-165706.csv"]
EXTRA = ["Y-v14-10mm-162006.csv", "Y-v14-20mm-162137.csv", "Y-v14-40mm-162359.csv",
         "X-v14-5mm-162031.csv", "X-v14-5mm-162209.csv", "X-v14-5mm-163428.csv",
         "Y-124039.csv", "X-123827.csv"]
# Bound on the lever arm for each joint, converted to mm/degree.
# The 191 mm offset is parallel to both of these axes.
# Keep the previous study's 0.15 mm geometric budget, shared between both axes.
SENSITIVITY = np.deg2rad([425+330+164+166.5, 330+164+166.5])
MAX_SHIFT = 0.15
MATCHED_Z = 0.06  # Sensitivity check: compare a common nominal height allowance.
FADE_MS = 150.
SPLITS = {"J2": 1., "half": .5, "J3": 0.}


def fk(q):
    """Modified DH used in general_6s_new.cpp. Degrees in, positions in mm."""
    angles = np.deg2rad(q + [0, -90, 0, 90, 0, 0])
    rot = np.tile(np.eye(3), (len(q), 1, 1))
    xyz = np.zeros((len(q), 3))
    for theta, alpha, a, d in zip(angles.T, [0,-90,0,0,90,-90],
                                  [0,0,425,330,0,0], [0,0,0,191,164,166.5]):
        sa, ca = np.sin(np.deg2rad(alpha)), np.cos(np.deg2rad(alpha))
        s, c = np.sin(theta), np.cos(theta)
        xyz += rot @ np.array([a, -sa*d, ca*d])
        r = np.empty_like(rot)
        r[:,0,0], r[:,0,1], r[:,0,2] = c, -s, 0
        r[:,1,0], r[:,1,1], r[:,1,2] = s*ca, c*ca, -sa
        r[:,2,0], r[:,2,1], r[:,2,2] = s*sa, c*sa, ca
        rot = rot @ r
    return xyz, rot


def peak(x):
    return float(np.max(np.abs(x)))


def rms(x):
    return float(np.sqrt(np.mean(x*x)))


class Trace:
    def __init__(self, name):
        self.name = name
        with (ROOT/name).open(encoding="utf-8-sig", newline="") as f:
            rows = list(csv.DictReader(f))
        def col(key):
            return np.array([float(r[key]) for r in rows])
        self.t = t = col("t_ms")
        assert np.all((np.diff(t)>0) & (np.diff(t)<15))
        assert all(r["source"]=="ethercat" and r["mode"]==name[0]
                   and r["phase"] in ("move","hold") for r in rows)
        # Pre-v15 files have no speed column. Check the archived 1 mm/s
        # setting against both command slopes before using that label.
        self.speed = float(rows[0].get("requested_speed_mm_s", 1))
        if name in [TRAIN]+TEST:
            assert np.all(col("requested_speed_mm_s")==self.speed)
            assert np.all(col("check_distance_mm")==10)
        self.cmd, self.fb = (np.array([col(f"q{k}_deg_{j}") for j in range(1,7)]).T
                             for k in ("cmd","fb"))
        self.ref, self.rot = fk(self.cmd)
        self.xyz, self.fbrot = fk(self.fb)
        for k, pos in (("cmd",self.ref),("fb",self.xyz)):
            assert peak(pos-np.array([col(a+k+"_mm") for a in "XYZ"]).T) < 1e-5
        assert peak(self.xyz[:,2]-self.ref[:,2]-col("dZ_mm")) < 2e-5
        self.legs, self.mid, self.ends, self.stops = [], [], [], []
        self.fade = np.zeros(len(t))
        self.edge = np.zeros(len(t),dtype=bool)
        self.hold = np.array([r["phase"]=="hold" for r in rows])
        for n in (1,2):
            idx = np.flatnonzero(col("stroke")==n)
            moving, hold = idx[~self.hold[idx]], idx[self.hold[idx]]
            assert np.array_equal(idx,np.r_[moving,hold]) and t[hold[-1]]-t[hold[0]]>440
            a,b = moving[0],moving[-1]
            assert peak(self.cmd[hold]-self.cmd[b]) < 1e-5
            u = self.ref[moving,"XYZ".index(name[0])]
            if name in [TRAIN]+TEST:
                assert abs(u[-1]-u[0]-(10 if n==1 else -10))<.002
            fraction = (u-u[0])/(u[-1]-u[0])
            self.mid.append(moving[(fraction>.2)&(fraction<.8)])
            mid = self.mid[-1]
            slope = np.polyfit(t[mid]/1000, self.ref[mid,"XY".index(name[0])],1)[0]
            assert abs(slope-(self.speed if n==1 else -self.speed)) < .005
            self.legs.append(idx)
            self.ends.append(idx[-1])
            self.stops.append(b)
            fade = np.clip(np.minimum(t[moving]-t[a], t[b]-t[moving])/FADE_MS,0,1)
            self.fade[moving] = fade**2*(3-2*fade)
            self.edge[idx] = (t[idx]<=t[a]+500) | (t[idx]>=t[b]-500)
        assert np.array_equal(np.concatenate(self.legs),np.arange(len(rows)))
        # Include the entire first hold and the next launch, without resetting the model.
        self.turn = (t>=t[self.stops[0]]-500) & (t<=t[self.legs[1][0]]+500)


def estimate(trace):
    """Only the 1 mm/s reference run identifies the time parameters."""
    assert trace.name==TRAIN
    lags = []
    for idx,mid in zip(trace.legs,trace.mid):
        values = []
        for j in (1,2):
            angle = trace.cmd[idx,j]
            sign = np.sign(angle[-1]-angle[0])
            assert np.all(np.diff(sign*angle)>=0)
            crossing = np.interp(sign*trace.fb[mid,j],sign*angle,trace.t[idx])
            values.append(np.median(trace.t[mid]-crossing))
        lags.append(values)
    print("Baseline effective lag by leg (J2, J3), ms:", np.round(lags,3))
    return np.mean(lags,axis=0)


def perturbation(tr, lags, share, matched):
    # Offline phase alignment on reference angles only. No measured errors used.
    gap = lags[0]-lags[1]
    offsets = (share*gap, -(1-share)*gap)
    delta = np.column_stack([np.interp(tr.t+off,tr.t,q)-q
                             for off,q in zip(offsets,tr.cmd[:,1:3].T)])
    bound = np.abs(delta) @ SENSITIVITY
    scale = MAX_SHIFT / np.maximum(bound,MAX_SHIFT)
    if matched:
        # A single linear rescaling can overshoot slightly because FK is
        # nonlinear. Refine at full amplitude, then apply the endpoint fade.
        for _ in range(3):
            virtual = tr.cmd.copy()
            virtual[:,1:3] += delta*scale[:,None]
            change = np.abs(fk(virtual)[0][:,2]-tr.ref[:,2])
            if peak(change) <= MATCHED_Z+1e-10:
                break
            scale *= MATCHED_Z / np.maximum(change,MATCHED_Z)
    delta *= (scale*tr.fade)[:,None]
    assert peak(delta[tr.hold])==0 and peak(delta[tr.stops])==0
    assert peak(np.abs(delta) @ SENSITIVITY)<=MAX_SHIFT+1e-10
    return delta, float(np.mean(scale[np.concatenate(tr.mid)]<1))


def response(t, delta, lags, scenario):
    # Keep all observed residuals. Only the incremental response is hypothetical.
    if scenario=="lowpass":
        out = np.zeros_like(delta)
        a = np.exp(-np.diff(t)[:,None]/lags)
        # Exact first-order response to a linearly interpolated input.
        beta = 1-(1-a)*lags/np.diff(t)[:,None]
        offset = (1-a)*delta[:-1]+beta*np.diff(delta,axis=0)
        for k in range(len(t)-1):
            out[k+1] = a[k]*out[k]+offset[k]
        return out
    gain, extra = {"delay":(1,0), "early":(1.25,-40), "late":(.75,40),
                   "weak":(.5,0), "quantized":(1,0), "none":(0,0)}[scenario]
    out = gain*np.column_stack([np.interp(t-lag-extra,t,q,left=0,right=0)
                                for lag,q in zip(lags,delta.T)])
    if scenario=="quantized":
        step = 360./2**19
        out = step*np.rint(out/step)
    return out


def measure(tr, strategy, scenario, changed, impact, saturation):
    # All accuracy metrics use the ORIGINAL reference, never a shifted target.
    fb = tr.fb.copy()
    fb[:,1:3] += impact
    pos, rot = fk(fb)
    err = pos-tr.ref
    dz = err[:,2]
    changed_pos = changed-tr.ref
    assert peak(np.linalg.norm(changed_pos,axis=1))<=MAX_SHIFT+1e-5
    orientation = np.rad2deg(np.arccos(np.clip(
        (np.sum(rot*tr.rot,axis=(1,2))-1)/2,-1.,1.)))
    along = "XY".index(tr.name[0])
    across = 1-along
    out = dict(file=tr.name, speed_mm_s=tr.speed, method=strategy, model=scenario,
               plus_mid_mm=dz[tr.mid[0]].mean(), minus_mid_mm=dz[tr.mid[1]].mean(),
               rms_mm=rms(dz), abs_peak_mm=peak(dz), p95_mm=np.percentile(abs(dz),95),
               pos_leg_peak_mm=peak(dz[tr.legs[0]]), neg_leg_peak_mm=peak(dz[tr.legs[1]]),
               turn_peak_mm=peak(dz[tr.turn]), edge_peak_mm=peak(dz[tr.edge]),
               hold_peak_mm=peak(dz[tr.hold]), end_peak_mm=peak(dz[tr.ends]),
               along_peak_mm=peak(err[:,along]), cross_peak_mm=peak(err[:,across]),
               cross_rms_mm=rms(err[:,across]), along_rms_mm=rms(err[:,along]),
               xy_peak_mm=peak(np.linalg.norm(err[:,:2],axis=1)),
               xy_rms_mm=rms(np.linalg.norm(err[:,:2],axis=1)), angle_peak_deg=peak(orientation),
               virtual_cmd_xyz_mm=peak(np.linalg.norm(changed_pos,axis=1)),
               virtual_cmd_z_mm=peak(changed_pos[:,2]),
               virtual_follow_z_mm=peak(pos[:,2]-changed[:,2]), mid_limited_pct=100*saturation)
    assert all(np.isfinite(x) for x in list(out.values())[4:])
    if strategy=="original":
        assert peak(tr.xyz-pos)==0
    return out


def run(tr, lags):
    raw = measure(tr,"original","measured",tr.ref,np.zeros((len(tr.t),2)),0)
    yield raw
    for method,share in SPLITS.items():
        delta, saturation = perturbation(tr,lags,share,False)
        cmd = tr.cmd.copy()
        cmd[:,1:3] += delta
        changed,_ = fk(cmd)
        for scenario in ("delay","lowpass","early","late","weak","quantized","none"):
            impact = response(tr.t,delta,lags,scenario)
            entry = measure(tr,method,scenario,changed,impact,saturation)
            if scenario=="none":
                assert entry["abs_peak_mm"] == raw["abs_peak_mm"]
            yield entry
        delta, saturation = perturbation(tr,lags,share,True)
        cmd = tr.cmd.copy()
        cmd[:,1:3] += delta
        changed,_ = fk(cmd)
        assert peak(changed[:,2]-tr.ref[:,2]) <= MATCHED_Z+1e-10
        for scenario in ("delay","lowpass","early","late","weak","quantized","none"):
            label = "matched" if scenario=="delay" else "matched_"+scenario
            entry = measure(tr,method,label,changed,response(tr.t,delta,lags,scenario),saturation)
            if scenario=="none":
                assert entry["abs_peak_mm"] == raw["abs_peak_mm"]
            yield entry


def paired_y(traces):
    """Compare observed passes over the same central ranges of feedback Y."""
    with (OUT/"paired_y.csv").open("w", encoding="utf8",newline="") as f:
        writer = csv.writer(f,lineterminator="\n")
        writer.writerow(["file","speed_mm_s","from_mm","to_mm","plus_count","minus_count",
                         "plus_median_dz_mm","minus_median_dz_mm","difference_mm"])
        for tr in traces:
            y = tr.xyz[:,1]-tr.ref[0,1]
            dz = tr.xyz[:,2]-tr.ref[:,2]
            for start in range(3,7):
                groups = [idx[(y[idx]>=start)&(y[idx]<start+1)] for idx in tr.mid]
                assert min(map(len,groups)) >= 30
                a,b = (np.median(dz[g]) for g in groups)
                writer.writerow([tr.name, tr.speed, start, start+1, *map(len,groups),
                                 round(a,7), round(b,7), round(a-b,7)])


def report_changes(rows):
    """Compare each hypothetical response with its own measured baseline."""
    base = {r["file"]:r for r in rows if r["method"]=="original"}
    for method in SPLITS:
        selected = [r for r in rows if r["file"] in TEST and r["method"]==method
                    and r["model"].startswith("matched") and r["model"]!="matched_none"]
        assert len(selected)==18
        for key in ("abs_peak_mm","turn_peak_mm","cross_peak_mm","xy_peak_mm","virtual_follow_z_mm"):
            d = np.array([r[key]-base[r["file"]][key] for r in selected])
            print(f"{method} {key}: {sum(d<0)} lower, {sum(d>0)} higher, "
                  f"range {d.min():+.6f} to {d.max():+.6f} mm")


def main():
    train = Trace(TRAIN)
    lags = estimate(train)
    assert 0 < lags[1] < lags[0]
    print("Pooled lag difference (ms):",round(lags[0]-lags[1],3))
    traces = [train]+[Trace(p) for p in TEST+EXTRA]
    assert sum(len(t.t) for t in traces[:4])==6472
    assert [t.speed for t in traces[:4]] == [1,1.25,1.5,2]
    # Sanity checks: no relative delay, no virtual shift. Verify that the
    # evaluation feedback does not enter the calculation of the perturbation.
    for strategy in SPLITS.values():
        assert peak(perturbation(train,np.array([90.,90.]),strategy,False)[0])==0
        before = perturbation(traces[1],lags,strategy,False)[0]
        saved = traces[1].fb
        traces[1].fb = None
        assert np.array_equal(before,perturbation(traces[1],lags,strategy,False)[0])
        traces[1].fb = saved
    rows = [row for tr in traces for row in run(tr,lags)]
    assert len(rows)==len(traces)*(1+14*len(SPLITS))
    paired_y(traces[:4])
    report_changes(rows)
    with (OUT/"comparison.csv").open("w", encoding="utf8",newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys(),lineterminator="\n")
        writer.writeheader()
        for r in rows:
            writer.writerow({k:round(v,7) if isinstance(v,(float,np.floating)) else v for k,v in r.items()})
    # Concise comparison for the four main runs. No averaged or simulated row
    # may replace a raw measurement in the "before" column.
    with (OUT/"summary.csv").open("w", encoding="utf-8-sig",newline="") as f:
        writer = csv.writer(f,lineterminator="\n")
        metrics = ["abs_peak_mm","rms_mm","turn_peak_mm","cross_peak_mm","xy_peak_mm",
                   "angle_peak_deg","virtual_follow_z_mm","virtual_cmd_z_mm"]
        writer.writerow(["来源","速度 mm/s","类别","Z 绝对峰值 mm","Z 均方根 mm","换向 Z 峰值 mm",
                         "横向 X 峰值 mm","平面 XY 峰值 mm","姿态角峰值 °","跟随 Z 峰值 mm","指令 Z 变化峰值 mm"])
        for r in rows:
            if r["file"] not in [TRAIN]+TEST or r["model"] not in ("measured","delay","matched"):
                continue
            name = {"J2":"J2 提前","half":"两轴分担","J3":"J3 延后","original":"原始实测"}[r["method"]]
            prefix = {"measured":"","delay":"主模型 · ","matched":"同等高度限幅 · "}[r["model"]]
            writer.writerow(["估参" if r["file"]==TRAIN else "对照",r["speed_mm_s"],prefix+name]
                            +[round(r[k],6) for k in metrics])
    print(len(traces),"round trips,",len(rows),"aggregate rows. No machine instructions exported.")


if __name__=="__main__":
    main()
