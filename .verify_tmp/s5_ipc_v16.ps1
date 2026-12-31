# Verified yq2-pc deployment. Back up first, compile as seuauto, test --demo-local before publishing.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-ipc-v16-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
$Host.UI.RawUI.WindowTitle = 'S5 - yq2-pc - v16 backup, separate build and demo'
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
  if pgrep -f '(^|/)(web_robot[.]out|web_robot_v16[.]out|test[.]out)( |$)' >/dev/null || ss -Hltn '( sport = :8080 or sport = :18089 or sport = :18096 )' | grep -q .; then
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
test "$(id -u)" -ne 0
check_original() {
sha256sum -c - <<'PRE'
9268e8e1ddbf821298b81b7a15541c0136eb762028d307e3147254a7913f362f  web_robot.out
86f65110b560c8bf417284ef34141e9c815f6f5a16b91fa0f940405ccec7a7ff  web_control.cpp
5d0e2be855867f80c275250ec57146b2c77385b58a28015dcc0aa4ba7469c573  web/index.html
30df611bd3ae957d3e2b6e52b6e982be14a7fb7ebfa502951a3e098f548e3444  web/app.js
PRE
}
check_original
for f in web_control.cpp web_robot.out web/index.html web/app.js; do
    test -f "$f" && test ! -L "$f" || exit 33
done
g++ -dumpfullversion
root=$PWD
bdir=$(mktemp -d "$root/.s5-v16-XXXXXXXX")
echo "BUILD_DIR=$bdir"
stage=$bdir/stage
rel=experiments/y_comp_v16
mkdir -p "$bdir/old/web" "$stage/$rel/web" "$stage/web"
cp -p web_control.cpp web_robot.out "$bdir/old/"
cp -p web/index.html web/app.js "$bdir/old/web/"
(cd "$bdir/old"; check_original; sha256sum web_control.cpp web_robot.out web/index.html web/app.js > SHA256SUMS)
echo 'PASS v15 backup'
python3 -c 'import sys,pathlib,base64
for name in ["web_control.cpp","y_compensation.h","web/index.html","web/app.js","compare.py","README.md"]:
    data=base64.b64decode(sys.stdin.buffer.readline().strip(),validate=True)
    (pathlib.Path(sys.argv[1])/name).write_bytes(data)' "$stage/$rel"
(
cd "$stage/$rel"
sha256sum -c - <<'NEW'
ab2a0c87021df80c553983c19262447d0034efe9a53a596237df02227e530701  web_control.cpp
cfb78306114c73c3d1501a1140809f4653d4834fdf1f16a86659be95d51c6313  y_compensation.h
f2246d89e59d2f036c0bc44544b31ee7125e5e61287cf568bc01b8a0d188439b  web/index.html
8e2b2b7ebb2418177f8c7702f5d1a77b79bfba44cf4c27e9502d520c8777f098  web/app.js
a365b84138c14025d83493012e6a81edf961b5250987b66e6796db19b89abd8b  compare.py
bdb745535288365b74df76df5c1db36440a159f119e48585bcf306a3b8485e29  README.md
NEW
)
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
echo 'START v16 native build, unprivileged, separate from v15'
test -f 'web/libs/three-0.140.2/three.min.js'
test -f 'web/S5-90 Eco/S5-90 Eco 2024.10.11.urdf'
cp -r web/libs 'web/S5-90 Eco' "$stage/web/"
test ! -L "$stage/web/libs" && test ! -L "$stage/web/S5-90 Eco" || exit 34
set -- -std=c++11 -O2 -pthread -DS5_V16_LAB -I. "$stage/$rel/web_control.cpp" vision_detect.cpp general_6s_new.cpp axis.cpp roscomm.cpp -o "$stage/web_robot_v16.out" -lrt /usr/lib/x86_64-linux-gnu/libethercat.so.1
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
readelf -d "$stage/web_robot_v16.out" | grep -E 'libethercat|libMvCamera|libopencv'
if readelf -d web_robot.out | grep -q libMvCameraControl; then readelf -d "$stage/web_robot_v16.out" | grep -q libMvCameraControl; fi
idle
cd "$stage"
sha256sum web_robot_v16.out "$rel/web_control.cpp" "$rel/y_compensation.h" "$rel/web/index.html" "$rel/web/app.js" "$rel/compare.py" "$rel/README.md" > "$bdir/v16.sha256"
echo "START --demo --demo-local only on loopback"
python3 -u - <<'PYSMOKE'
import csv, http.client, io, json, math, os, subprocess, time
from pathlib import Path
def check(ok, reason):
    if not ok: raise RuntimeError(reason)
def isolated_test():
    exe=Path("web_robot_v16.out").resolve()
    log=open("../demo.log","wb")
    p=subprocess.Popen([str(exe),"--demo","--demo-local"],stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
    def get(path, data=None, code=200):
        check(p.poll() is None, "demo exited unexpectedly")
        conn = http.client.HTTPConnection("127.0.0.1",18096,timeout=3)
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
        check(s["demo"] is True and s["ethercat"] is None and s["draw_trace_version"]==5,"not the expected isolated demo")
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
            listeners=subprocess.check_output(["ss","-Hltnp","sport = :18096"],text=True).splitlines()
            if listeners:break
            check(p.poll() is None,"demo not running")
        check(len(listeners)==1 and "127.0.0.1:18096" in listeners[0] and ("pid=%d,"%p.pid) in listeners[0],("unexpected listener",listeners))
        print("LOOPBACK_ONLY",listeners[0])
        s=status()
        check(not s["powered"] and not s["busy"],"unexpected initial state")
        check(b"app.js?v=16" in get("/index.html") and b"/draw/check/v16/" in get("/app.js?v=16"),"wrong frontend")
        check(len(get("/libs/three-0.140.2/three.min.js"))>100000,"3D library")
        check(b"<robot" in get("/S5-90%20Eco/S5-90%20Eco%202024.10.11.urdf"),"3D model")
        check(not any("EtherCAT" in os.readlink(f) for f in Path("/proc/%d/fd"%p.pid).iterdir()),"hardware handle")
        get("/draw/trace.csv",code=404)
        def body(s,g="A",speed=2):
            return {"preview_group":g,"preview_speed_mm_s":speed,"preview_axis":"Y","preview_mm":10,"start_joints":s["joints"],"start_xyz":s["tool_xyz"],"source":"demo","revision":s["check_revision"],"preview_us":s["check_sample_us"]}
        a,b="/draw/check/v16/A/y-10","/draw/check/v16/B/y-10"
        post(a,body(s),False)
        check(not status()["powered"],"unpowered guard")
        print("PASS v16 loopback, demo=true, EtherCAT absent, assets and unpowered guard")
        post("/movej",{"joints":[59.996,.332,82.706,6.961,-89.999,.002],"speed":40})
        wait(lambda s:s["powered"] and not s["busy"] and not s["moving"] and abs(s["tool_xyz"][1]-.5233)<.0002)
        start=status()
        get("/draw/check/y-10",body(start),code=404)
        post(b,body(start),False)
        post(a,body(start,"B"),False)
        post(b,body(start,"B",5),False)
        post(b,dict(body(start,"B"),source="ethercat"),False)
        post(b,dict(body(start,"B"),preview_us=0),False)
        post("/draw/check/v16/B/y-20",dict(body(start,"B"),preview_mm=20),False)
        post("/draw/check/v16/B/x-5",dict(body(start,"B"),preview_mm=5,preview_axis="X"),False)
        print("PASS mismatched group, speed, source, expired, axis and distance guards")
        for group,route in [("A",a),("B",b)]:
            start=status()
            payload=body(start,group)
            post(route,payload)
            wait(lambda s:s["busy"],3)
            end=wait(lambda s:not s["moving"] and not s["busy"],35)
            check(not end["last_error"] and "往返诊断完成" in end["draw_text"],end["last_error"] or end["draw_text"])
            post(route,payload,False)
            raw=get("/draw/trace.csv")
            rows=list(csv.DictReader(io.StringIO(raw.decode())))
            check(len(rows)>1000 and all(len(r)==45 and r["source"]=="demo" and r["experiment"]==group and r["phase"] in ("move","hold") and r["mode"]=="Y" for r in rows),"invalid trace")
            for leg,sign in [("1",-1),("2",1)]:
                values=[r for r in rows if r["stroke"]==leg]
                holds=[r for r in values if r["phase"]=="hold"]
                check(len(holds)>15 and float(holds[-1]["t_ms"])-float(holds[0]["t_ms"])>440 and all(float(r["cmd_shift_z_mm"])==0 for r in holds),"hold")
                shifts=[sign*float(r["cmd_shift_z_mm"]) for r in values]
                check(min(shifts)>=-0.000001 and max(shifts)<=.06 and (max(shifts)>.05 if group=="B" else max(shifts)==0),"incorrect adjustment")
            Path("../demo_"+group+".csv").write_bytes(raw)
            print("PASS simulated",group,len(rows),"rows, peak shift",max(abs(float(r["cmd_shift_z_mm"])) for r in rows))
        req=body(status(),"B",1)
        post(b,req)
        wait(lambda s:s["busy"] and s["moving"],4)
        time.sleep(.4)
        post("/stop",{})
        stop=wait(lambda s:not s["busy"] and not s["moving"],3)
        time.sleep(.25)
        check(status()["joints"]==stop["joints"],"unexpected motion after stop")
        post(b,req,False)
        post("/power",{"on":False})
        wait(lambda s:not s["powered"],3)
        print("PASS simulated B stop, replay rejected and demo power off")
    finally:
        if p.poll() is None:
            p.terminate()
            try:p.wait(timeout=6)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        log.close()
    check(not subprocess.check_output(["ss","-Hltn","sport = :18096"]).strip(),"demo port still active")
    print("PASS demo terminated")
isolated_test()
PYSMOKE
python3 -B "$rel/compare.py" ../demo_A.csv ../demo_B.csv
sha256sum -c "$bdir/v16.sha256"
sha256sum web_robot_v16.out
cd "$root"
check_original
sha256sum -c "$bdir/input.sha256"
(cd "$bdir/old"; sha256sum -c SHA256SUMS)
idle
echo "STAGED_DIR=$stage"
date -Is
echo V16_BUILD_AND_DEMO_VERIFIED_V15_UNCHANGED
'@
$remote = $remote.Replace([string][char]13, '')
$opts = @('-4','-T','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$hostFile.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
Write-Host "Verified host: $show"
Write-Host 'Only enter your Linux password at the OpenSSH password prompt. It will not echo.'
Write-Host 'Backup v15, build v16 separately and verify local demo only. No controller start.'
# PowerShell 7.3+ preserves quotes in the fixed remote command.
if ($PSVersionTable.PSVersion -lt [version]'7.3') { throw 'This helper uses PowerShell 7.3 or later.' }
$PSNativeCommandArgumentPassing = 'Standard'
$root = Join-Path (Split-Path -Parent $PSScriptRoot) 'experiments/y_comp_v16'
$inputs = [ordered]@{
    'web_control.cpp' = 'ab2a0c87021df80c553983c19262447d0034efe9a53a596237df02227e530701'
    'y_compensation.h' = 'cfb78306114c73c3d1501a1140809f4653d4834fdf1f16a86659be95d51c6313'
    'web/index.html' = 'f2246d89e59d2f036c0bc44544b31ee7125e5e61287cf568bc01b8a0d188439b'
    'web/app.js' = '8e2b2b7ebb2418177f8c7702f5d1a77b79bfba44cf4c27e9502d520c8777f098'
    'compare.py' = 'a365b84138c14025d83493012e6a81edf961b5250987b66e6796db19b89abd8b'
    'README.md' = 'bdb745535288365b74df76df5c1db36440a159f119e48585bcf306a3b8485e29'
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
