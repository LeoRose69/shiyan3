# Verified yq2-pc deployment. Back up first, compile as seuauto, test --demo-local before publishing.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-ipc-trace-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
$Host.UI.RawUI.WindowTitle = 'S5 - yq2-pc - trace archive - backup, isolated demo and update'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$contents = @(Get-Content -LiteralPath $hostFile)
if ($contents.Count -ne 1 -or $contents[0] -notmatch '^192\.168\.137\.27 ssh-ed25519 [a-zA-Z0-9+/=]+$') { throw 'Unexpected host record' }
$show = & $keygen -l -f $hostFile
if ($LASTEXITCODE -ne 0 -or ($show -split ' ')[1] -cne $expected) { throw 'Unexpected host fingerprint' }

$remote = @'
export LC_ALL=C.UTF-8
set -eu
umask 077
exec 2>&1
test "$(hostname -s)" = yq2-pc && test "$(id -un)" = seuauto && test "$HOME" = /home/seuauto || exit 30
cd /home/seuauto/桌面/shiyan3
test "$(pwd -P)" = /home/seuauto/桌面/shiyan3 || exit 31
printf 'HOST '; hostname; date -Is; uname -r
df -h .
test "$(id -u)" -ne 0
test "$(df -Pk . | awk 'NR==2 {print $4}')" -gt 1048576 || { echo 'Not enough free space'; exit 33; }
idle() {
  if pgrep -x 'web_robot[.]out|test[.]out|web_robot_v16[.]out' >/dev/null || ss -Hltn '( sport = :8080 or sport = :18089 )' | grep -q .; then
    echo 'STOP: controller or port in use'; exit 32
  fi
}
idle
test -d web && test ! -L web || exit 33
test -f web_robot.out && test ! -L web_robot.out && test -x web_robot.out || exit 33
stat -c 'current %n %y %s bytes' web_robot.out
sha256sum web_robot.out
readelf -d web_robot.out | grep libethercat
for marker in '/draw/trace.csv' '/draw/check/x-5' 'draw_trace_version' '--demo-local'; do
    grep -aFq -- "$marker" web_robot.out || { echo "Unexpected binary: $marker missing"; exit 33; }
done
old_binary=$(sha256sum web_robot.out)
old_cpp=$(sha256sum web_control.cpp)
echo "$old_cpp"
echo "Current source checks"
grep -nE 'DRAW_Z_LIMIT_MM|if \(r.maxJoint > 2.0' web_control.cpp || true
check_original() {
test ! -e draw_trace.h && test ! -L draw_trace.h || { echo 'draw_trace.h already exists'; exit 33; }
printf '%s\n' "$old_binary" "$old_cpp" | sha256sum -c -
sha256sum -c - <<'PRE'
5d0e2be855867f80c275250ec57146b2c77385b58a28015dcc0aa4ba7469c573  web/index.html
30df611bd3ae957d3e2b6e52b6e982be14a7fb7ebfa502951a3e098f548e3444  web/app.js
PRE
}
check_original
for f in web_control.cpp web_robot.out web/index.html web/app.js; do
    test -f "$f" && test ! -L "$f" && test -w "$(dirname "$f")" && test ! -u "$f" && test ! -g "$f" || exit 33
    stat -c '%n owner=%U mode=%a bytes=%s' "$f"
done
for f in g++ python3 ss readelf; do command -v "$f"; done
g++ -dumpfullversion
readelf -d web_robot.out | grep -E 'libethercat|libMvCamera|libopencv' || true
bdir=$(mktemp -d .s5-update-XXXXXXXX)
echo "BACKUP_DIR=$PWD/$bdir"
mkdir -p "$bdir/old/web" "$bdir/stage/web"
cp -p web_control.cpp web_robot.out "$bdir/old/"
cp -p web/index.html web/app.js "$bdir/old/web/"
(cd "$bdir/old"; check_original; sha256sum web_control.cpp web_robot.out web/index.html web/app.js > SHA256SUMS)
echo 'PASS prior files backed up'
python3 -c 'import sys,pathlib,base64
for name in ["draw_trace_edits.json","draw_trace.h","web/index.html","web/app.js"]:
    data=base64.b64decode(sys.stdin.buffer.readline().strip(),validate=True)
    (pathlib.Path(sys.argv[1])/name).write_bytes(data)' "$bdir/stage"
(
cd "$bdir/stage"
sha256sum -c - <<'NEW'
6228839548fb8b32e469510df9138a6299ac253a1c32e409ab8aec041f688089  draw_trace_edits.json
6113f504df93c57489a654d69539115845a53c847d0a2073535e4d9324e732ba  draw_trace.h
8b073d16038c7da83f5c7a34f5615fa4ccfaaddf37707b8ee3f441bae45e771c  web/index.html
d547acb060b4b84aa7ff8d88e6c41437d8ba66e1e452975281901a62fd0bb8b7  web/app.js
NEW
python3 - <<'EDIT'
from pathlib import Path
import json
base=Path("../old/web_control.cpp").read_text()
edits=json.loads(Path("draw_trace_edits.json").read_text())
result=base
for was,now in edits:
    if result.count(was)!=1: raise ValueError("Source mismatch at "+was[:50])
    result=result.replace(was,now)
for begin,end in [("static bool moveToDrawPoint(","struct DrawReading {"),("static bool streamDrawStroke(","    setDrawText(check ? \"悬空往返诊断完成。")]:
    block=base[base.index(begin):base.index(end,base.index(begin))]
    if block not in result: raise ValueError("Motion logic changed")
Path("web_control.cpp").write_text(result)
print("PASS recording-only changes, motion and stop conditions unchanged")
EDIT
chmod 644 draw_trace.h
)
for f in web_control.cpp web/index.html web/app.js; do
  diff -u "$f" "$bdir/stage/$f" >> "$bdir/changes.diff" || test "$?" = 1
  chmod --reference="$f" "$bdir/stage/$f"
done
sha256sum -c - <<'SUMS'
1e8c05b93ab2403dc93d0e65cfc04b93a21c83c429ff34a3368b0bf55b2dad35  axis.cpp
5e18943b2b8575451d3ed643cc04debd2e2278ebe860a9cb6d43bad59ff2d9e8  axis.h
9e0b1c2730d1abf88127fb04fc32672b960da815e83a8a813a421521b893fd53  general_6s_new.cpp
74b167397356f98e6c52068691621cadc4ab834daa9f423de369c32dead463ed  general_6s.h
0e4b2aeacf9865949cb159428deed10a2b80b9d4c6f38d1c3f098aa87616194e  roscomm.cpp
f259536c710903294c62b745807f8e138f6263c6d74eac749ca88c58ca38f08e  roscomm.h
a2474e9a0461433d8cfbdbc3be70a1f8e480f518f95adddbf49287c8457a01b1  vision_detect.cpp
1e5e2aa69614a8ee815e808494b8601eed471a6ceb71afe852cdea4d4f53c335  vision_detect.h
eef0567d2adc2b280c273c2fda2417da0f263292acf87bc8622545590c8943e8  ecrt.h
ee063c204671348bbf43c33d99b1e97617102b3631a48e3658fa7def48fca31d  httplib.h
SUMS
sha256sum axis.cpp axis.h general_6s_new.cpp general_6s.h roscomm.cpp roscomm.h vision_detect.cpp vision_detect.h ecrt.h httplib.h > "$bdir/input.sha256"
for f in teach_points.txt draw_path.csv vision_calib.txt; do
  if test -f "$f"; then sha256sum "$f" >> "$bdir/input.sha256"; fi
done
idle
echo 'START native build'
set -- -std=c++11 -O2 -pthread -I. "$bdir/stage/web_control.cpp" vision_detect.cpp general_6s_new.cpp axis.cpp roscomm.cpp -o "$bdir/stage/web_robot.out" -lrt /usr/lib/x86_64-linux-gnu/libethercat.so.1
if readelf -d web_robot.out | grep -q 'libMvCameraControl'; then
    echo 'HAVE_VISION=1 preserving MVS and OpenCV'
    pkg-config --modversion opencv4
    set -- "$@" -DHAVE_VISION=1 -I/opt/MVS/include -L/opt/MVS/lib/64 -Wl,-rpath,/opt/MVS/lib/64 -lMvCameraControl $(pkg-config --cflags --libs opencv4)
else
    echo 'HAVE_VISION=0 previous executable has no MVS dependency'
fi
printf '%s\n' "$@" > "$bdir/build.args"
if ! nice -n 10 g++ "$@" > "$bdir/build.log" 2>&1; then tail -65 "$bdir/build.log"; exit 34; fi
tail -10 "$bdir/build.log"
readelf -d "$bdir/stage/web_robot.out" | grep -E 'libethercat|libMvCamera|libopencv'
if readelf -d web_robot.out | grep -q libMvCameraControl; then readelf -d "$bdir/stage/web_robot.out" | grep -q libMvCameraControl; fi
chmod --reference=web_control.cpp "$bdir/stage/web_control.cpp"
chmod --reference=web_robot.out "$bdir/stage/web_robot.out"
echo 'START isolated demo test'
idle
(
cd "$bdir/stage"
python3 -u - <<'PYSMOKE'
import csv, hashlib, http.client, io, json, math, os, pathlib, subprocess, tempfile, time
from pathlib import Path

def check(ok, reason):
    if not ok:
        raise RuntimeError(reason)

with tempfile.TemporaryDirectory(prefix="demo-", dir=".") as tmp:
    # Only the staged binary and a copy of the two static pages are visible to the test.
    work = Path(tmp)
    (work/"web").mkdir()
    for f in ["web/index.html","web/app.js"]:
        (work/f).write_bytes(Path(f).read_bytes())
    exe = Path("web_robot.out").resolve()
    log = open("demo.log","wb")
    p = subprocess.Popen([str(exe),"--demo","--demo-local"],cwd=work,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
    def get(path, data=None, code=200):
        check(p.poll() is None, "demo exited unexpectedly")
        conn = http.client.HTTPConnection("127.0.0.1",18089,timeout=3)
        try:
            if data is None:
                conn.request("GET",path)
            else:
                conn.request("POST",path,json.dumps(data,separators=(",",":")),{"Content-Type":"application/json"})
            r=conn.getresponse()
            body=r.read()
            check(r.status==code, (path,r.status,body[:100]))
            return body
        finally:
            conn.close()
    def status():
        s=json.loads(get("/status"))
        check(s["demo"] is True and s["ethercat"] is None and s["draw_trace_version"]==4,"not the expected isolated demo")
        return s
    def post(path,data,expect=True):
        status()
        r=json.loads(get(path,data))
        check(r["ok"] is expect,(path,r))
        return r
    def wait(pred,seconds=32):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            time.sleep(.04)
            s=status()
            if pred(s):return s
        raise RuntimeError(("demo timeout",s.get("last_error"),s.get("draw_text")))
    try:
        for _ in range(100):
            time.sleep(.07)
            listeners=subprocess.check_output(["ss","-Hltnp","sport = :18089"],text=True).splitlines()
            if listeners:break
            check(p.poll() is None,"demo not running")
        check(len(listeners)==1 and "127.0.0.1:18089" in listeners[0] and ("pid=%d,"%p.pid) in listeners[0],("unexpected listener",listeners))
        print("LOOPBACK_ONLY",listeners[0])
        s=status()
        check(not s["powered"] and not s["busy"],"unexpected initial state")
        check(s["draw_trace_limit"]==250000 and "draw_trace_status" in s,"trace version")
        check(b"drawTraceState" in get("/index.html") and b"draw_trace_limit" in get("/app.js"),"trace frontend")
        check(b"app.js?v=15" in get("/index.html") and b"/draw/check/" in get("/app.js?v=15"),"wrong frontend")
        get("/draw/trace.csv",code=404)
        def body(s,axis="Y",mm=5,speed=1):
            return {"preview_speed_mm_s":speed,"preview_axis":axis,"preview_mm":mm,"start_joints":s["joints"],"start_xyz":s["tool_xyz"],"source":"demo","revision":s["check_revision"],"preview_us":s["check_sample_us"]}
        post("/draw/check/y-5",body(s),False)
        check(not status()["powered"],"unpowered guard")
        print("PASS v15, empty trace, unpowered guard")
        goal=[59.996,.332,82.706,6.961,-89.999,.002]
        post("/movej",{"joints":goal,"speed":40})
        wait(lambda s:s["powered"] and not s["busy"] and not s["moving"] and abs(s["tool_xyz"][1]-.5233)<.0002)
        start=status()
        for path in ["/draw/short-y","/draw/y-return","/draw/check/y-10","/draw/check/x-5","/draw/check/y-80"]:
            post(path,body(start),False)
        for bad in [dict(start_joints=[0]*6),dict(source="ethercat"),dict(revision="0"),dict(preview_us=0)]:
            post("/draw/check/y-5",dict(body(start),**bad),False)
        stale=body(start)
        stale.pop("preview_axis")
        stale.pop("preview_mm")
        post("/draw/check/y-5",stale,False)
        v14body=body(start)
        v14body.pop("preview_speed_mm_s")
        post("/draw/check/y-5",v14body,False)
        for wrong in (0,0.5,1.2,-1,2.1,5,30,"1",None):
            post("/draw/check/y-5",body(start,speed=wrong),False)
        print("PASS missing or unsupported speed, legacy body")
        for bad in ("/draw/check/x-10","/draw/check/y-15","/draw/check/y-800"):
            get(bad,body(start),code=404)
        print("PASS mixed versions, stale start, wrong source, expiry, direction, distance and whitelist guards")
        for axis,mm,speed in [("y",5,2)]:
            start=status()
            post("/draw/check/%s-%d"%(axis,mm),body(start,axis.upper(),mm,speed))
            wait(lambda s:s["busy"],3)
            post("/draw/check/y-5",body(start),False)
            end=wait(lambda s: not s["moving"] and not s["busy"],40)
            check(end["check_max_y_mm"]==80,("unexpected limit",end))
            post("/draw/check/%s-%d"%(axis,mm),body(start,axis.upper(),mm,speed),False)
            check(not end["last_error"] and "往返诊断完成" in end["draw_text"], end["last_error"] or end["draw_text"])
            check(max(abs(x-y) for x,y in zip(start["tool_xyz"],end["tool_xyz"]))<.0002,"return to origin failed")
            raw=get("/draw/trace.csv").decode()
            first=wait(lambda s:"已保存到" in s["draw_trace_status"],5)
            before=list((work/"draw_traces").glob("*-complete-*.csv"))
            check(len(before)==1 and before[0].read_bytes()==raw.encode(),"archive differs from download")
            print("PASS completed archive and download",first["draw_trace_status"])
            rows=list(csv.DictReader(io.StringIO(raw)))
            check(len(rows)>200*mm/speed and rows[0]["stroke"]=="1" and rows[-1]["stroke"]=="2" and all(len(r)==33 and float(r["requested_speed_mm_s"])==speed and float(r["check_distance_mm"])==mm and r["mode"]==axis.upper() and r["source"]=="demo" for r in rows),"bad trace")
            check(all(float(r["t_ms"])<float(n["t_ms"]) for r,n in zip(rows,rows[1:])),"non-monotonic time")
            peak=max(abs(float(r["dZ_mm"])) for r in rows)
            delta=max(float(r[axis.upper()+"cmd_mm"]) for r in rows)-float(rows[0][axis.upper()+"cmd_mm"])
            check(peak<.01 and abs(delta-mm)<.01,"height or travel mismatch")
            for n in ("1","2"):
                holds=[float(r["t_ms"]) for r in rows if r["phase"]=="hold" and r["stroke"]==n]
                check(len(holds)>15 and holds[-1]-holds[0]>440,"missing endpoint observation")
            duration=float(rows[-1]["t_ms"])/1000
            check(abs(duration-2*mm/speed-1.32)<.35,("unexpected duration",duration))
            check(f"{speed:g} mm/s" in end["draw_text"],"summary missing speed")
            print("PASS",axis,mm,"speed",speed,"s",duration,"rows",len(rows),"travel_mm",round(delta,5),"peak_dZ_mm",peak)
        before_stop=body(status(),"Y",80,2)
        post("/draw/check/y-80",before_stop)
        wait(lambda s:s["busy"] and s["moving"],4)
        time.sleep(.38)
        post("/stop",{})
        stop=wait(lambda s:not s["busy"] and not s["moving"],3)
        time.sleep(.25)
        check(status()["joints"]==stop["joints"],"unexpected motion after stop")
        check(status()["check_max_y_mm"]==80,"distance settings")
        post("/draw/check/y-80",before_stop,False)
        post("/power",{"on":False})
        wait(lambda s:not s["powered"],3)
        wait(lambda s:"partial-" in s["draw_trace_status"],5)
        second=list((work/"draw_traces").glob("*-partial-*.csv"))
        check(len(second)==1 and second[0].read_bytes()==get("/draw/trace.csv") and before[0].read_bytes()==raw.encode(),"partial archive")
        print("PASS simulated cancel, distinct archives, power off")
    finally:
        if p.poll() is None:
            p.terminate()
            try:p.wait(timeout=6)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        log.close()
    check(not subprocess.check_output(["ss","-Hltn","sport = :18089"]).strip(),"demo port still active")
    print("PASS demo terminated")
PYSMOKE
) || { echo 'Demo failed, no deployment'; tail -15 "$bdir/stage/demo.log"; exit 35; }
echo 'PASS all isolated checks; rechecking originals'
check_original
sha256sum -c "$bdir/input.sha256"
(cd "$bdir/stage"; sha256sum web_control.cpp draw_trace.h web_robot.out web/index.html web/app.js > ../new.sha256)
idle
python3 - "$bdir" <<'PUBLISH'
from pathlib import Path
import os,sys,shutil
directory=Path(sys.argv[1])
files=["draw_trace.h","web_control.cpp","web/app.js","web/index.html","web_robot.out"]
def verify(root,manifest):
    import hashlib
    for entry in manifest.read_text().splitlines():
        want,name=entry.split()
        f=Path(root)/name
        if f.is_symlink() or name not in files or hashlib.sha256(f.read_bytes()).hexdigest()!=want:
            raise RuntimeError("changed file: "+name)
verify(".",directory/"old"/"SHA256SUMS")
verify(directory/"stage",directory/"new.sha256")
installed=[]
try:
    for name in files:
        os.replace(directory/"stage"/name,name)
        installed.append(name)
    verify(".",directory/"new.sha256")
except BaseException:
    for name in reversed(installed):
        if name=="draw_trace.h":
            os.replace(name,directory/"stage"/name)
            continue
        shutil.copy2(directory/"old"/name,directory/"stage"/("rollback-"+Path(name).name))
        os.replace(directory/"stage"/("rollback-"+Path(name).name),name)
    raise
PUBLISH
sha256sum -c "$bdir/new.sha256"
sha256sum web_control.cpp web_robot.out web/index.html web/app.js
(cd "$bdir/old"; sha256sum -c SHA256SUMS)
sha256sum -c "$bdir/input.sha256"
ss -Hltn '( sport = :8080 or sport = :18089 )'
df -h .
date -Is
echo DEPLOY_VERIFIED
'@
$remote = $remote.Replace([string][char]13, '')
$opts = @('-4','-T','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$hostFile.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
Write-Host "Verified host: $show"
Write-Host 'Only enter your Linux password at the OpenSSH password prompt. It will not echo.'
Write-Host 'Trace-only change. Archive, build, test demo on localhost, then update. No real controller start.'
# PowerShell 7.3+ preserves quotes in the fixed remote command.
if ($PSVersionTable.PSVersion -lt [version]'7.3') { throw 'This helper uses PowerShell 7.3 or later.' }
$PSNativeCommandArgumentPassing = 'Standard'
$root = Split-Path -Parent $PSScriptRoot
$inputs = [ordered]@{
    '.verify_tmp/draw_trace_edits.json' = '6228839548fb8b32e469510df9138a6299ac253a1c32e409ab8aec041f688089'
    'draw_trace.h' = '6113f504df93c57489a654d69539115845a53c847d0a2073535e4d9324e732ba'
    'web/index.html' = '8b073d16038c7da83f5c7a34f5615fa4ccfaaddf37707b8ee3f441bae45e771c'
    'web/app.js' = 'd547acb060b4b84aa7ff8d88e6c41437d8ba66e1e452975281901a62fd0bb8b7'
}
$lines = foreach ($f in $inputs.Keys) {
    $p=Join-Path $root $f
    $bytes=[IO.File]::ReadAllBytes($p)
    if ([Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($bytes)) -ne $inputs[$f]) { throw "PC file changed: $f" }
    [Convert]::ToBase64String($bytes)
}
$OutputEncoding = [Text.UTF8Encoding]::new($false)
$lines | & $ssh @opts "seuauto@$ipc" $remote | Tee-Object -FilePath $report
if ($LASTEXITCODE -ne 0) {
    Write-Host "SSH or report failed: $LASTEXITCODE"
    Start-Sleep -Seconds 10
    exit 1
}
Write-Host "SSH session finished. Local report: $report"
Start-Sleep -Seconds 4
