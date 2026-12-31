"""PC only. Read the existing pendant's public status, then archive the final trace as-is."""
import csv,datetime,hashlib,http.client,io,json,sys,time
from pathlib import Path
out=Path("assets/diagnostics/20261231")
conn=http.client.HTTPConnection("192.168.137.27",8080, timeout=2.0)
def get(route):
    assert route in ("/status","/draw/trace.csv")
    conn.request("GET",route)
    r=conn.getresponse()
    raw=r.read()
    if r.status != 200:raise OSError(str(r.status))
    return raw

def save_trace():
    raw=get("/draw/trace.csv")
    rows=list(csv.DictReader(io.StringIO(raw.decode("utf-8-sig"))))
    assert rows and all(r["source"]=="ethercat" and r["mode"] in ("D","X","Y") for r in rows)
    h=hashlib.sha256(raw).hexdigest()
    path=out/("ipc-"+rows[0]["mode"]+"-"+h[:12]+".csv")
    if not path.exists():
        with path.open("xb") as f:f.write(raw)
    assert path.read_bytes()==raw
    print("trace",path,len(rows),h,flush=True)

def monitor():
    now=lambda:datetime.datetime.now().astimezone()
    t0=time.monotonic()
    file=None
    errors=0
    end=None
    last=""
    try:
        while time.monotonic()-t0<900:
            t=time.monotonic()
            try:
                s=json.loads(get("/status"))
                if s["demo"] or s.get("draw_trace_version")!=4:break
                errors=0
            except (OSError,http.client.HTTPException,ValueError) as e:
                print("GET status",e,flush=True)
                conn.close()
                errors+=1
                if errors>=3:break
                time.sleep(.5)
                continue
            stamp=now()
            desc=s["draw_text"]
            active=(s["busy"] or s["moving"]) and ("绘画" in s["current_cmd"] or "绘画中" in desc or file is not None)
            if desc!=last:
                print(stamp,desc,flush=True)
                last=desc
            if active and not file:
                p=out/("status-only-"+stamp.strftime("%Y%m%d-%H%M%S-%f")+".csv")
                file=p.open("x",encoding="utf-8",newline="")
                w=csv.writer(file)
                w.writerow(["pc_time","ipc_sample_us","Xfb_mm","Yfb_mm","Zfb_mm",*["qfb_deg_"+str(j) for j in range(1,7)],"busy","moving","powered","current_cmd","draw_text","last_error"])
                print(p,flush=True)
            if file:
                w.writerow([stamp.isoformat(),s["check_sample_us"],*[round(v*1000,3) for v in s["tool_xyz"]],*s["joints"],s["busy"],s["moving"],s["powered"],s["current_cmd"],desc,s["last_error"]])
                file.flush()
                if active:end=None
                elif end is None:end=t
                elif t-end>0.6:
                    save_trace()
                    return
            elif not s["powered"] or t-t0>180:break
            time.sleep(max(0,(.1 if file else .5)-(time.monotonic()-t)))
    finally:
        if file:file.close()
        conn.close()
if __name__=="__main__":monitor()
