# Compare browser trace downloads with PC copies, no robot requests.
$ErrorActionPreference = 'Stop'
$Host.UI.RawUI.WindowTitle = 'S5 - match draw_trace files - read only'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$ipc = '192.168.137.27'
$record = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$bin = Join-Path $env:SystemRoot 'System32\OpenSSH'
$lines = @(Get-Content -LiteralPath $record)
if ($lines.Count -ne 1 -or $lines[0] -notmatch '^192\.168\.137\.27 ssh-ed25519 [a-zA-Z0-9+/=]+$') { throw 'Unexpected host record' }
$show = & "$bin\ssh-keygen.exe" -l -f $record
if ($LASTEXITCODE -ne 0 -or ($show -split ' ')[1] -cne 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8') { throw 'Unexpected host fingerprint' }
$opts = @('-4','-T','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$record.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
$remote = @'
export LC_ALL=C.UTF-8
test "$(hostname -s)" = "yq2-pc" && test "$(id -un)" = "seuauto" || exit 3
nice -n 15 python3 -I -B - <<'PY'
import csv,datetime,hashlib,io,re,json,base64,unicodedata,os
from pathlib import Path
home=Path.home()
known={'381e306097bff7ad8727eddcf59157edba8cb09a6b4e9b00a66f2b0f18f8c1ad','f4be07d08f72463e844f40786862be330350b8de135ba224dc851b8c8f0787b4'}
for d in (home/'下载',home/'Downloads'):
    if not d.is_dir() or d.is_symlink(): continue
    for root,dirs,names in os.walk(d):
      dirs[:]=[x for x in dirs if not x.startswith('.') and len(Path(root).relative_to(d).parts)<3]
      for name in sorted(names):
        p=Path(root)/name
        normal=unicodedata.normalize('NFKC',name).lower()
        if not re.search(r'draw[\s_-]*trace|^[xy][ _-]?[0-9]|10mm|mmps',normal): continue
        if p.is_symlink() or not p.is_file() or datetime.datetime.fromtimestamp(p.stat().st_mtime).isoformat()[:19] < '2026-12-31T16:50:00': continue
        if p.stat().st_size>12000000 or not normal.endswith('.csv'):
            print(json.dumps(dict(name=str(p.relative_to(home)),bytes=p.stat().st_size)))
            continue
        data=p.read_bytes()
        sig=hashlib.sha256(data).hexdigest()
        info=dict(name=str(p.relative_to(home)),mtime=datetime.datetime.fromtimestamp(p.stat().st_mtime).astimezone().isoformat(),bytes=len(data),sha256=sig)
        if data.startswith(b'mode,t_ms,stroke,k,phase,Xcmd_mm,Ycmd_mm,Zcmd_mm,'):
            rows=list(csv.DictReader(io.StringIO(data.decode('utf-8'))))
            info['rows']=len(rows)
            info['axes']=sorted(set(r['mode'] for r in rows))
            info['source']=sorted(set(r['source'] for r in rows))
            info['phases']=sorted(set(r['phase'] for r in rows))
            if info["mtime"][:19] >= "2026-12-31T16:50:00" and info['source']==['ethercat'] and info['axes']==['Y']:
                info['csv64']=base64.b64encode(data).decode('ascii')
        print(json.dumps(info))
print('END_S5_TRACES')
PY
'@
$PSNativeCommandArgumentPassing = 'Standard'
$tag = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$report = Join-Path $PSScriptRoot ("speed-v15-check-$tag.txt")
Write-Host "Verified Linux host: $show"
Write-Host 'Reading v15 Y diagnostic CSVs in Downloads. No sudo or motion.'
Write-Host 'Enter the Linux password only at the OpenSSH prompt. Input is hidden.'
$out = @(& "$bin\ssh.exe" @opts "seuauto@$ipc" $remote.Replace([string][char]13, ''))
if ($LASTEXITCODE -ne 0 -or $out[-1] -ne 'END_S5_TRACES') {
    Write-Host 'SSH check failed or was cancelled.'
    Start-Sleep -Seconds 4
    exit 1
}
foreach ($item in $out) {
    if (!$item.StartsWith('{"name":')) {continue}
    $obj = $item | ConvertFrom-Json
    if ($obj.csv64) {
        $raw = [Convert]::FromBase64String($obj.csv64)
        $hash = [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($raw))
        if ($obj.sha256 -ne $hash) {throw 'CSV mismatch'}
        $dest = Join-Path $PSScriptRoot ("ipc-draw-"+$hash.Substring(0,12)+".csv")
        if (!(Test-Path -LiteralPath $dest)) {[IO.File]::WriteAllBytes($dest,$raw)}
    }
    $obj | Select-Object name,mtime,bytes,sha256,rows,axes,source,phases | ConvertTo-Json -Compress | Add-Content -LiteralPath $report -Encoding utf8
}
'END_S5_TRACES' | Add-Content -LiteralPath $report -Encoding utf8
Write-Host "Check completed. SSH closed."
Start-Sleep -Seconds 2
