"""PC only. Read status and save the finished trace, no control requests."""
import csv,datetime,hashlib,http.client,io,json,time
from pathlib import Path
out=Path("assets/diagnostics/20261231")
def get(route):
    assert route in ("/status","/draw/trace.csv")
    conn=http.client.HTTPConnection("192.168.137.27",8080,timeout=12 if route.endswith("csv") else 2)
    try:
        conn.request("GET",route)
        r=conn.getresponse()
        if r.status!=200:raise OSError("HTTP "+str(r.status))
        return r.read()
    finally:conn.close()
def monitor():
    t0=time.monotonic()
    last=None
    deadline=t0+230
    errors=0
    seen=False
    while time.monotonic()<deadline:
        try:
            s=json.loads(get("/status"))
            if s["demo"] or s.get("draw_trace_limit")!=250000:
                print("Unexpected version or demo",s.get("draw_trace_limit"),s["demo"],flush=True)
                return
            if not seen:deadline=time.monotonic()+220
            seen=True
            errors=0
            key=(s['powered'],s['busy'],s["draw_text"],s['draw_trace_status'])
            if key!=last: print(datetime.datetime.now(),*key,flush=True)
            last=key
            if s['busy']:deadline=time.monotonic()+75
            if s["draw_trace_status"] and "条。" in s["draw_trace_status"] and not s['busy'] and not s["moving"]:
                if "归档中" in s["draw_trace_status"]:
                    time.sleep(.6)
                    continue
                raw=get("/draw/trace.csv")
                name=hashlib.sha256(raw).hexdigest()
                rows=csv.DictReader(io.StringIO(raw.decode("utf-8-sig")))
                first=next(rows)
                assert first["source"]=="ethercat" and first["mode"] in ("D","X","Y")
                path=out/("ipc-"+first["mode"]+"-"+name[:12]+".csv")
                if not path.exists():
                    with path.open("xb") as f:f.write(raw)
                assert path.read_bytes()==raw
                print("ARCHIVED",path,name,len(raw),raw.count(b"\n")-1,flush=True)
                status=path.with_suffix(".json")
                if not status.exists():status.write_text(json.dumps(s,ensure_ascii=False,indent=2),encoding='utf8')
                if first['mode']=='D':return
            time.sleep(2.5)
        except (OSError,http.client.HTTPException,ValueError) as e:
            errors+=1
            if errors==1:print(datetime.datetime.now(),e,flush=True)
            if seen and errors>=4:break
            time.sleep(2)
    print('End of read-only check')
if __name__=="__main__":monitor()
