# Verified yq2-pc deployment. Back up first, compile as seuauto, test --demo-local before publishing.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-ipc-deploy-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
$Host.UI.RawUI.WindowTitle = 'S5 - yq2-pc - Backend backup and local demo test'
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
idle() {
  if pgrep -x 'web_robot.out|test.out' >/dev/null || ss -Hltn '( sport = :8080 or sport = :18089 )' | grep -q .; then
    echo 'STOP: controller or port in use'; exit 32
  fi
}
idle
before=96ee4d6a6405198a162801ab2fbd5ecc645b9376ee261c679661a3d7fbc300db
oldbin=ab17ea9f12e34bedbfd9f16e67f58cf96cdd24f24a032ab5e7b43d430a091d71
after=55992e659a5d7d08c663650d1afb7c10132bebb22ef5d4cfb300d6d988613fca
check_original() {
    printf '%s  web_control.cpp\n%s  web_robot.out\n' "$before" "$oldbin" | sha256sum -c -
}
check_original
for f in web_control.cpp web_robot.out; do
    test -f "$f" && test ! -L "$f" || exit 33
    stat -c '%n owner=%U mode=%a bytes=%s' "$f"
done
for f in g++ python3 ss readelf; do command -v "$f"; done
g++ -dumpfullversion
readelf -d web_robot.out | grep -E 'libethercat|libMvCamera|libopencv' || true
bdir=$(mktemp -d .s5-update-XXXXXXXX)
echo "BACKUP_DIR=$PWD/$bdir"
mkdir "$bdir/old" "$bdir/stage"
cp -p web_control.cpp web_robot.out "$bdir/old/"
(cd "$bdir/old"; check_original; sha256sum web_control.cpp web_robot.out > SHA256SUMS)
echo 'PASS old files backed up'
python3 -c 'import sys,pathlib,hashlib
data=sys.stdin.buffer.read()
if data.endswith(b"\r\n"): data=data[:-2]
elif data.endswith(b"\n"): data=data[:-1]
for v in (data,data.replace(b"\r\n",b"\n"),data.rstrip(b"\r\n")+b"\n"):
    if hashlib.sha256(v).hexdigest()==sys.argv[2]:
        pathlib.Path(sys.argv[1]).write_bytes(v)
        print("PASS received source",len(v))
        break
else: raise RuntimeError(("input transfer mismatch",len(data)))' "$bdir/stage/web_control.cpp" "$after"
printf '%s  %s\n' "$after" "$bdir/stage/web_control.cpp" | sha256sum -c -
diff -u web_control.cpp "$bdir/stage/web_control.cpp" > "$bdir/changes.diff" || test "$?" = 1
sha256sum axis.cpp general_6s_new.cpp vision_detect.cpp vision_detect.h web/index.html web/app.js roscomm.cpp ecrt.h httplib.h
sha256sum -c - <<'SUMS'
9e0b1c2730d1abf88127fb04fc32672b960da815e83a8a813a421521b893fd53  general_6s_new.cpp
1e8c05b93ab2403dc93d0e65cfc04b93a21c83c429ff34a3368b0bf55b2dad35  axis.cpp
b221e30e7650637d699cf7e8c9088c1ae8c3cab604c11d216eb79d9441f4f935  web/index.html
570c794ad0299936babc59bfc8164da38f0a0796dcbfd260a5df82eb6be778f9  web/app.js
SUMS
sha256sum axis.cpp axis.h general_6s_new.cpp general_6s.h roscomm.cpp roscomm.h vision_detect.cpp vision_detect.h ecrt.h httplib.h web/index.html web/app.js > "$bdir/input.sha256"
for f in teach_points.txt draw_path.csv vision_calib.txt; do
  if test -f "$f"; then sha256sum "$f" >> "$bdir/input.sha256"; fi
done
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
        (work/f).write_bytes((Path("../..")/f).read_bytes())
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
        check(s["demo"] is True and s["ethercat"] is None and s["draw_trace_version"]==1,"not the expected isolated demo")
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
        check(b"app.js?v=12" in get("/index.html") and b"/draw/short-" in get("/app.js?v=12"),"wrong frontend")
        get("/draw/trace.csv",code=404)
        post("/draw/short-y",{"start_joints":s["joints"]},False)
        check(not status()["powered"],"unpowered guard")
        print("PASS v12, empty trace, unpowered guard")
        goal=[.14,.437,.288,-math.pi/2,0,-math.pi]
        q=post("/ik",{"pose":goal})["joints"]
        post("/movej",{"joints":q,"speed":40})
        wait(lambda s: s["powered"] and not s["busy"] and not s["moving"] and abs(s["tool_xyz"][1]-.437)<.0001)
        post("/draw/short-y",{"start_joints":[0]*6})
        wait(lambda s: not s["busy"] and not s["moving"] and "起点" in s["last_error"],3)
        print("PASS stale start rejected")
        for i,axis in enumerate(["x","y"]):
            start=status()
            post("/draw/short-"+axis,{"start_joints":start["joints"]})
            wait(lambda s:s["busy"],3)
            end=wait(lambda s: not s["moving"] and not s["busy"])
            check(not end["last_error"] and "往返诊断完成" in end["draw_text"], end["last_error"] or end["draw_text"])
            check(max(abs(x-y) for x,y in zip(start["tool_xyz"],end["tool_xyz"]))<.0002,"return to origin failed")
            raw=get("/draw/trace.csv").decode()
            rows=list(csv.DictReader(io.StringIO(raw)))
            check(len(rows)>500 and all(len(r)==31 and r["mode"]==axis.upper() and r["source"]=="demo" for r in rows),"bad trace")
            check(all(float(r["t_ms"])<float(n["t_ms"]) for r,n in zip(rows,rows[1:])),"non-monotonic time")
            peak=max(abs(float(r["dZ_mm"])) for r in rows)
            delta=max(float(r[axis.upper()+"cmd_mm"]) for r in rows)-float(rows[0][axis.upper()+"cmd_mm"])
            check(peak<.01 and abs(delta-5)<.01,"height or travel mismatch")
            for n in ("1","2"):
                holds=[float(r["t_ms"]) for r in rows if r["phase"]=="hold" and r["stroke"]==n]
                check(len(holds)>15 and holds[-1]-holds[0]>440,"missing endpoint observation")
            print("PASS",axis,"rows",len(rows),"travel_mm",round(delta,5),"peak_dZ_mm",peak)
        post("/draw/short-x",{"start_joints":status()["joints"]})
        wait(lambda s:s["busy"] and s["moving"],4)
        time.sleep(.38)
        post("/stop",{})
        stop=wait(lambda s:not s["busy"] and not s["moving"],3)
        time.sleep(.25)
        check(status()["joints"]==stop["joints"],"unexpected motion after stop")
        post("/power",{"on":False})
        wait(lambda s:not s["powered"],3)
        print("PASS simulated stop and power off")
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
(cd "$bdir/stage"; sha256sum web_control.cpp web_robot.out > ../new.sha256)
idle
python3 - "$bdir" <<'PUBLISH'
from pathlib import Path
import os,sys,shutil
directory=Path(sys.argv[1])
files=["web_control.cpp","web_robot.out"]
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
    for name in installed:
        shutil.copy2(directory/"old"/name,directory/"stage"/("rollback-"+name))
        os.replace(directory/"stage"/("rollback-"+name),name)
    raise
PUBLISH
sha256sum -c "$bdir/new.sha256"
sha256sum web_control.cpp web_robot.out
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
Write-Host 'Update web_control.cpp and web_robot.out only after backup and local demo tests. No live robot.'
# PowerShell 7.3+ preserves quotes in the fixed remote command.
if ($PSVersionTable.PSVersion -lt [version]'7.3') { throw 'This helper uses PowerShell 7.3 or later.' }
$PSNativeCommandArgumentPassing = 'Standard'
$source=Join-Path (Split-Path -Parent $PSScriptRoot) 'web_control.cpp'
if ((Get-FileHash -LiteralPath $source).Hash -ne '55992E659A5D7D08C663650D1AFB7C10132BEBB22EF5D4CFB300D6D988613FCA') { throw 'PC source changed' }
$OutputEncoding = [Text.UTF8Encoding]::new($false)
Get-Content -Raw -Encoding UTF8 -LiteralPath $source | & $ssh @opts "seuauto@$ipc" $remote | Tee-Object -FilePath $report
if ($LASTEXITCODE -ne 0) {
    Write-Host "SSH or report failed: $LASTEXITCODE"
    Start-Sleep -Seconds 10
    exit 1
}
Write-Host "SSH session finished. Local report: $report"
Start-Sleep -Seconds 4
