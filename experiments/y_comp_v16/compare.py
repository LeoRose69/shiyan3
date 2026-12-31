"""只读比较已完成的 Y 10 mm 记录。A 也可用 v15 的同条件原始记录。"""
import argparse
import csv
import math
from statistics import mean


def check(ok, message):
    if not ok:
        raise ValueError(message)


def read(path, group):
    with open(path, encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
        legacy = "experiment" not in (reader.fieldnames or [])
    check(rows and not (legacy and group != "A"), "没有数据或 B 组缺少组别")
    if legacy:
        check("cmd_shift_z_mm" not in rows[0] and "dZ_path_mm" not in rows[0], "不完整的实验列")
    speed = float(rows[0]["requested_speed_mm_s"])
    source = rows[0]["source"]
    check(source in ("demo","ethercat") and speed in (1,1.25,1.5,2), "来源或速度不符")
    prev = None
    legs = [[],[]]
    for r in rows:
        check(r.get("experiment","A")==group and r["mode"]=="Y" and r["source"]==source
              and float(r["check_distance_mm"])==10 and float(r["requested_speed_mm_s"])==speed,
              "组别、方向、距离、速度或来源不一致")
        check(r["phase"] in ("move","hold") and r["stroke"] in ("1","2"), "记录含停止或异常段，不能按完整往返比较")
        t = float(r["t_ms"])
        check(math.isfinite(t) and (prev is None or 0<t-prev<=20), "时间不连续")
        prev = t
        i = int(r["stroke"])-1
        check(i==1 or not legs[1], "去回程顺序错误")
        xyz = [float(r[a+("cmd_mm" if legacy else "path_mm")]) for a in "XYZ"]
        actual = [float(r[a+"fb_mm"]) for a in "XYZ"]
        cmd_z = float(r["Zcmd_mm"])
        dz, shift, follow = actual[2]-xyz[2], cmd_z-xyz[2], float(r["dZ_mm"])
        check(all(map(math.isfinite,xyz+actual+[cmd_z,follow])) and abs(dz-shift-follow)<1e-5,
              "高度列不匹配")
        if not legacy:
            check(abs(shift-float(r["cmd_shift_z_mm"]))<1e-5 and abs(dz-float(r["dZ_path_mm"]))<1e-5,
                  "原路径和实际指令列不匹配")
        check(abs(shift)<=.060001 and (group=="B" or abs(shift)<1e-6) and
              (r["phase"]!="hold" or abs(shift)<1e-6), "指令偏移越界或端点未归零")
        legs[i].append((t,r["phase"],xyz[1],dz,follow,actual[0]-xyz[0],shift))
    result = []
    for i,leg in enumerate(legs):
        move = [p for p in leg if p[1]=="move"]
        hold = [p for p in leg if p[1]=="hold"]
        sign = 1 if i==0 else -1
        check(move and hold and leg==move+hold and hold[-1][0]-hold[0][0]>440, "缺少完整运动或端点观察")
        length=sign*(move[-1][2]-move[0][2])
        check(abs(length-10)<.005, "单程行程不足或方向不符")
        if group=="B":
            check(max(-sign*p[6] for p in move)>.001 and max(sign*p[6] for p in move)<1e-5, "B 组指令方向不符")
        mid=[p[3] for p in move if .2<sign*(p[2]-move[0][2])/length<.8]
        result.append([mean(mid),*(max(abs(p[k]) for p in leg) for k in (3,4,5)),leg[-1][3]])
    first = rows[0]
    start = [float(first[a+("cmd_mm" if legacy else "path_mm")]) for a in "XYZ"]
    q = [float(first[("qcmd" if legacy else "qpath")+"_deg_"+str(j)]) for j in range(1,7)]
    return source,speed,start,q,result


def compare(a,b):
    src,speed,xyz,q,base = read(a,"A")
    src2,v,pos,q2,test = read(b,"B")
    check((src,speed)==(src2,v), "不能混用不同速度或演示与真机记录")
    check(math.dist(xyz,pos)<=.2 and all(abs(x-y)<=.05 for x,y in zip(q,q2)), "起点相距超过 0.2 mm 或关节相差超过 0.05°，不宜直接比较")
    print(f"{src}   Y 10 mm   {speed:g} mm/s   单位 mm")
    print("方向 组别   中段均值   路径Z峰值   跟随Z峰值    横向X峰值   末次路径Z")
    for i,axis in enumerate(("+Y","−Y")):
        for label,values in (("A",base[i]),("B",test[i])):
            print(axis, label, " ".join(f"{v:10.4f}" for v in values))
    if src=="demo":
        print("理想跟随模拟，只能验证记录与计算。")
    print("法兰数据不能测量笔尖间隙或压力。")


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("A")
    ap.add_argument("B")
    args=ap.parse_args()
    try:
        compare(args.A,args.B)
    except (ValueError, KeyError, OSError, csv.Error) as e:
        ap.error(str(e))
